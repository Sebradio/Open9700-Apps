/*
 * DMR demodulation (dmr_demod.h) at 24 kHz, 5 samples a symbol: OpenDMR's method (dsp/dv/dmr_demod.c) without what
 * its 8 kHz needed.
 *
 * - the samples through a root raised cosine (alpha 0.2, the transmitter's: the two make a raised cosine, no
 *   intersymbol interference at the symbols' times), into fsk4.c's ring.
 * - hunting: at every sample, the 24 symbols of each SYNC pattern (voice: BS, MS, TDMA direct TS1, TS2; data their
 *   negatives) first by their signs at their own samples (every 5th), then a least squares fit of gain and DC; the best
 *   of those close together, refined to a tenth of a symbol (half a sample, by fsk4.c's cubic interpolation), starts
 *   the time line.
 * - locked: a burst every 30 ms (720 samples, 144 symbols: 12 of CACH or guard time, then the burst's 132). Each
 *   burst's sync looked for within TRACK half samples of where it is due (its timing, gain and DC then from it); the
 *   symbols scaled to levels, then per burst decision directed (fsk4_relevel(): the FM's non-linearity and DC); then
 *   the decisions. No sync for MAX_SLOTS bursts: the signal lost, hunting again.
 */

#include <string.h>

#include "dmr_demod.h"
#include "txmod.h"

#define Q          FSK4_Q
#define ONE        FSK4_ONE
#define SPS        DMR_DEMOD_SPS
#define SYM        (SPS * ONE)       // a symbol, Q12 samples
#define SLOT_T     (144 * SYM)       // 30 ms
#define HALF       (ONE / 2)
#define TRACK      6                 // a burst's sync looked for within +-TRACK half samples (0.6 symbol)
#define CLOSE      (2 * SYM)         // hunting: candidates this close together are one
#define G_MIN      (80 << 8)         // gain at least (Q8 a level; a strong signal's +-3 is ~10000)
#define HUNT_ERR   154               // the fit's mean squared error under 0.6 level^2 (Q8) hunting ...
#define TRACK_ERR  200               // ... 0.78 where a sync is due
#define HUNT_SIGNS 21                // of the 24 symbols' signs at least (or at most 24 - this: the data sync)
#define MAX_SLOTS  26                // bursts without a sync: lost (a voice superframe has one every 12 slots)
#define CACH_SYMS  12
#define BURST_SYMS 132
#define SYNC_AT    54                // the sync's first symbol in the burst
#define REBASE_AT  (1U << 18)        // samples: the Q12 times kept within int32
#define REBASE_BY  (1U << 17)        // a multiple of the ring

// the voice patterns' symbols (dibit 01 +3, 00 +1, 10 -1, 11 -3); the data ones are their negatives
static const uint8_t voice_kinds[4] = {DMR_SYNC_BS_VOICE, DMR_SYNC_MS_VOICE, DMR_SYNC_TS1_VOICE, DMR_SYNC_TS2_VOICE};
static int8_t patterns[4][24], data_patterns[4][24];
static uint32_t positive[4];         // bit k: pattern p's symbol k positive
static int16_t rrc[DMR_RRC_TAPS];    // Q12, sum 4096
static bool ready;

static int8_t level_of(unsigned dibit)
{
    static const int8_t lv[4] = {1, 3, -1, -3};
    return lv[dibit & 3];
}

static void make_tables(void)
{
    if (ready) {
        return;
    }
    for (int p = 0; p < 4; p++) {
        uint64_t w = dmr_sync_word[voice_kinds[p]];
        for (int k = 0; k < 24; k++) {
            patterns[p][k] = level_of((unsigned)(w >> (46 - 2 * k)));
            data_patterns[p][k] = (int8_t)-patterns[p][k];
            if (patterns[p][k] > 0) {
                positive[p] |= 1U << k;
            }
        }
    }
    txmod_rrc_taps(rrc, DMR_RRC_TAPS, SPS, 0.2f); // the receive filter, its sum 1 (a symbol's level kept)
    ready = true;
}

#define sym_t(t, k) ((t) + (int32_t)(k) * SYM)

void dmr_demod_init(dmr_demod *d, dmr_demod_cb cb, void *ctx)
{
    make_tables();
    memset(d, 0, sizeof(*d));
    fsk4_fir_init(&d->rrc, rrc, d->hist, DMR_RRC_TAPS, 12);
    fsk4_ring_init(&d->x, d->buf, DMR_DEMOD_RING);
    d->cb = cb;
    d->ctx = ctx;
    d->hunt_t = DMR_RRC_TAPS << Q;
}

// The sync at t (its first symbol) fitted to pattern p (sign: +1 voice, -1 data); true: under max
static bool fit_sync(const dmr_demod *d, int32_t t, int p, int sign, int32_t max, fsk4_fit_t *f)
{
    int32_t v[24];
    for (int k = 0; k < 24; k++) {
        v[k] = fsk4_at(&d->x, sym_t(t, k));
    }
    return fsk4_fit(v, (sign > 0) ? patterns[p] : data_patterns[p], 24, G_MIN, max, f);
}

static inline int kind_of(int p, int sign)
{
    return voice_kinds[p] + ((sign < 0) ? 1 : 0);
}

// how far t (a sync's start) is from the time line's syncs, Q12, within +-SLOT_T / 2
static int32_t off_line(const dmr_demod *d, int32_t t)
{
    int32_t off = (t - (d->t + sym_t(0, SYNC_AT))) % SLOT_T;
    if (off > SLOT_T / 2) {
        off -= SLOT_T;
    } else if (off < -SLOT_T / 2) {
        off += SLOT_T;
    }
    return off;
}

// hunting, also while locked (another transmission starting with another timing); locked, the starts near the time
// line are the tracking's
static void hunt(dmr_demod *d)
{
    while (fsk4_have(&d->x, sym_t(d->hunt_t, 24) + ONE)) {
        int32_t t = d->hunt_t;
        if (d->budget <= 0) {
            return; // the rest in the next call
        }
        d->budget--;
        if (d->locked && (t + 3 * SYM > d->t + sym_t(0, SYNC_AT))) {
            return; // not ahead of the tracking: what it hasn't looked at yet stays for it
        }
        d->hunt_t += ONE;
        if (d->locked) {
            int32_t off = off_line(d, t);
            if ((off > -2 * SYM) && (off < 2 * SYM)) {
                continue;
            }
        }
        // the 24 symbols' signs at their samples
        uint32_t i = (uint32_t)(t >> Q), w = 0;
        for (int k = 0; k < 24; k++) {
            w |= (uint32_t)d->above[(i + (uint32_t)(SPS * k)) & d->x.mask] << k;
        }
        for (int p = 0; p < 4; p++) {
            int same = 24 - __builtin_popcount(w ^ positive[p]);
            int sign = (same >= HUNT_SIGNS) ? 1 : (same <= 24 - HUNT_SIGNS) ? -1 : 0;
            fsk4_fit_t f;
            if (sign && fit_sync(d, t, p, sign, HUNT_ERR, &f) && (!d->cand || (f.err < d->cand_fit.err))) {
                d->cand = true;
                d->cand_t = t;
                d->cand_kind = kind_of(p, sign);
                d->cand_fit = f;
            }
        }
        if (d->cand && ((t - d->cand_t) > CLOSE)) { // the best of those close together, refined
            int p = 0, voice = (d->cand_kind & 1) ? d->cand_kind : (d->cand_kind - 1);
            while (voice_kinds[p] != voice) {
                p++;
            }
            int sign = (d->cand_kind & 1) ? 1 : -1;
            int32_t c = d->cand_t;
            for (int s = -1; s <= 1; s += 2) {
                fsk4_fit_t f;
                if (fit_sync(d, c + s * HALF, p, sign, d->cand_fit.err, &f)) {
                    d->cand_t = c + s * HALF;
                    d->cand_fit = f;
                }
            }
            int32_t t0 = d->cand_t - sym_t(0, SYNC_AT);
            if (d->locked) { // a new time line: its first burst not before the next one due on the old line
                d->relocks++;
                while (t0 < d->t - SLOT_T / 2) {
                    t0 += SLOT_T;
                }
            }
            d->locked = true;
            d->cand = false;
            d->t = t0;
            d->g = d->cand_fit.g;
            d->dc = d->cand_fit.dc;
            d->since_sync = 0;
            d->syncs++;
        }
    }
}

static unsigned dibit_of(int32_t z)
{
    return (z >= 512) ? 1 : (z >= 0) ? 0 : (z >= -512) ? 2 : 3;
}

// the burst at d->t: its sync looked for, its symbols out
static void burst(dmr_demod *d)
{
    dmr_burst_t b;
    memset(&b, 0, sizeof(b));
    // the sync where it is due: timing, gain and DC from it
    int32_t due = d->t + sym_t(0, SYNC_AT);
    int32_t best_err = TRACK_ERR, best_t = 0;
    fsk4_fit_t best = {0, 0, 0};
    for (int s = -TRACK; s <= TRACK; s++) {
        int32_t tt = due + s * HALF;
        for (int p = 0; p < 4; p++) {
            for (int sign = 1; sign >= -1; sign -= 2) {
                fsk4_fit_t f;
                if (fit_sync(d, tt, p, sign, best_err, &f)) {
                    best_err = f.err;
                    best = f;
                    best_t = tt;
                    b.sync = kind_of(p, sign);
                }
            }
        }
    }
    if (b.sync != DMR_SYNC_NONE) {
        d->t = best_t - sym_t(0, SYNC_AT);
        d->g = best.g;
        d->dc = best.dc;
        d->since_sync = 0;
    } else {
        d->since_sync++;
    }
    b.since_sync = d->since_sync;
    b.g = d->g;
    // the CACH and the burst as levels (Q8)
    int32_t z[CACH_SYMS + BURST_SYMS];
    int32_t gs = (d->g >> 8) ? (d->g >> 8) : 1;
    int32_t t0 = d->t - sym_t(0, CACH_SYMS);
    for (int k = 0; k < CACH_SYMS + BURST_SYMS; k++) {
        z[k] = (fsk4_at(&d->x, sym_t(t0, k)) - d->dc) * 256 / gs;
    }
    fsk4_relevel(&z[CACH_SYMS], BURST_SYMS);
    fsk4_relevel(z, CACH_SYMS);
    int32_t *y = &z[CACH_SYMS];
    int64_t e2 = 0;
    for (int k = 0; k < BURST_SYMS; k++) {
        unsigned db = dibit_of(y[k]);
        b.bits[k >> 2] |= (uint8_t)(db << (6 - 2 * (k & 3)));
        int32_t e = y[k] - level_of(db) * 256;
        e2 += (int64_t)e * e;
    }
    b.mse = (int32_t)((e2 / BURST_SYMS) >> 8);
    for (int k = 0; k < CACH_SYMS; k++) {
        b.cach = (b.cach << 2) | dibit_of(z[k]);
    }
    d->bursts++;
    d->cb(d->ctx, &b);
}

static void track(dmr_demod *d)
{
    // a burst needs its samples up to its end (and the sync search's margin)
    while (d->locked && fsk4_have(&d->x, d->t + sym_t(0, BURST_SYMS + 1) + TRACK * HALF)) {
        burst(d);
        d->t += SLOT_T;
        if (d->since_sync >= MAX_SLOTS) {
            d->locked = false;
            d->lost++;
            d->hunt_t = d->t & ~(ONE - 1);
            return;
        }
    }
}

void dmr_demod_samples(dmr_demod *d, const int16_t *x, int count)
{
    for (int k = 0; k < count; k++) {
        int32_t s = fsk4_fir_step(&d->rrc, x[k]);
        s = (s > 65535) ? 65535 : (s < -65535) ? -65535 : s;
        d->above[d->x.n & d->x.mask] = (uint8_t)(s > (d->dc_slow >> 8));
        fsk4_put(&d->x, s);
        d->dc_slow += ((s << 8) - d->dc_slow) >> 10;
    }
    // never further back than the ring holds
    int32_t oldest = (d->x.n > DMR_DEMOD_RING - 16) ? (int32_t)((d->x.n - DMR_DEMOD_RING + 16) << Q) : 0;
    if (d->hunt_t < oldest) {
        d->hunt_t = oldest;
        d->cand = false;
    }
    if (d->locked && ((d->t - sym_t(0, CACH_SYMS)) < oldest)) { // fell behind: hunting again
        d->locked = false;
        d->lost++;
        d->hunt_t = oldest;
    }
    d->budget = 3 * count; // hunting at most 3 times as fast as real time
    hunt(d);
    track(d);
    hunt(d); // after a loss
    if (d->x.n >= REBASE_AT) {
        fsk4_rebase(&d->x, REBASE_BY);
        int32_t by = (int32_t)(REBASE_BY << Q);
        d->hunt_t -= by;
        d->t -= by;
        d->cand_t -= by;
    }
}
