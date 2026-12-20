/*
 * C4FM demodulation (p25_demod.h) at 24 kHz, 5 samples a symbol: OpenDMR's method (dsp/dv/p25_demod.c) on whole
 * samples.
 *
 * - the samples through a root raised cosine 0.2 into fsk4.c's ring.
 * - hunting: at every sample, the frame sync's symbols (both polarities) first by their signs at their own samples
 *   (every 5th), then a least squares fit of gain and DC; the best of those close together, refined to a tenth of a
 *   symbol (half a sample, fsk4.c's cubic interpolation), starts the time line at its first symbol.
 * - locked: each symbol from the time line, scaled by the gain and DC, through the levels' running means (the
 *   thresholds evenly spaced between the outer two) and the 3-tap equaliser (one symbol late, its middle tap the
 *   mode's), decided, out. The last n dibits out the sync (2 wrong at most): it is fitted again within TRACK half
 *   samples of where it is (the timing, gain and DC from it; a sync still when the fit is not good enough, the time
 *   line kept). No sync for LOST_SYMS: lost. The hunt goes on while locked once no sync came for HUNT_SYMS (another
 *   transmitter, its timing).
 */

#include <string.h>

#include "p25_demod.h"
#include "txmod.h"

#define Q          FSK4_Q
#define ONE        FSK4_ONE
#define SPS        P25_DEMOD_SPS
#define SYM        (SPS * ONE)
#define HALF       (ONE / 2)
#define TRACK      6                 // a sync refined within +-TRACK half samples (0.6 symbol)
#define CLOSE      (2 * SYM)         // hunting: candidates this close together are one
#define G_MIN      (80 << 8)         // gain at least (Q8 a level)
#define HUNT_ERR   154               // the fit's mean squared error under 0.6 level^2 (Q8) hunting ...
#define TRACK_ERR  200               // ... 0.78 where the dibits say a sync is
#define SYNC_WRONG 2                 // dibits of the sync wrong at most, locked
#define HUNT_SYMS  900               // locked without a sync this long: hunting too (longer than an LDU, 864)
#define LOST_SYMS  2000              // ... and lost
#define REBASE_AT  (1U << 18)        // samples: the Q12 times kept within int32
#define REBASE_BY  (1U << 17)        // a multiple of the ring
#define LEVEL_RATE 5                 // the levels' running means: 1/32 of each symbol

// P25's frame sync: 24 dibits; hunting, of their signs at least 21 right (or at most 3: the other polarity)
static const p25_demod_sync P25_SYNC = {0x5575F5FF77FFULL, 24, 21, 243};
static int16_t rrc[P25_RRC_TAPS];
static bool rrc_made;

static int8_t level_of(unsigned dibit)
{
    static const int8_t lv[4] = {1, 3, -1, -3}; // 00 +1, 01 +3, 10 -1, 11 -3
    return lv[dibit & 3];
}

#define sym_t(t, k) ((t) + (int32_t)(k) * SYM)

void p25_demod_init(p25_demod *d, p25_demod_cb cb, void *ctx)
{
    p25_demod_init_sync(d, cb, ctx, &P25_SYNC);
}

void p25_demod_init_sync(p25_demod *d, p25_demod_cb cb, void *ctx, const p25_demod_sync *sync)
{
    if (!rrc_made) {
        txmod_rrc_taps(rrc, P25_RRC_TAPS, SPS, 0.2f);
        rrc_made = true;
    }
    memset(d, 0, sizeof(*d));
    d->sync = sync;
    for (int k = 0; k < sync->n; k++) {
        d->pattern[k] = level_of((unsigned)(sync->word >> (2 * (sync->n - 1 - k))));
        if (d->pattern[k] > 0) {
            d->positive |= 1U << k;
        }
    }
    fsk4_fir_init(&d->rrc, rrc, d->hist, P25_RRC_TAPS, 12);
    for (int i = 0; i < 4; i++) {
        d->m[i] = (2 * i - 3) * 256;
    }
    fsk4_ring_init(&d->x, d->buf, P25_DEMOD_RING);
    d->cb = cb;
    d->ctx = ctx;
    d->hunt_t = P25_RRC_TAPS << Q;
    d->sign = 1;
}

// the sync at t (its first symbol) fitted with sign; true: under max
static bool fit_sync(const p25_demod *d, int32_t t, int sign, int32_t max, fsk4_fit_t *f)
{
    int32_t v[24];
    int8_t p[24];
    int n = d->sync->n;
    for (int k = 0; k < n; k++) {
        v[k] = fsk4_at(&d->x, sym_t(t, k));
        p[k] = (int8_t)(sign * d->pattern[k]);
    }
    return fsk4_fit(v, p, n, G_MIN, max, f);
}

static int32_t oldest_t(const p25_demod *d)
{
    return (d->x.n > P25_DEMOD_RING - 16) ? (int32_t)((d->x.n - P25_DEMOD_RING + 16) << Q) : 0;
}

// symbol k in levels Q8 (+3: 768) from the time line, gain and DC; then through the levels' running means, the
// thresholds from the outer means only, evenly spaced (OpenDMR's)
static int32_t symbol(p25_demod *d, int k)
{
    int32_t gs = (d->g >> 8) ? (d->g >> 8) : 1;
    int32_t v = d->sign * (fsk4_at(&d->x, sym_t(d->t, k)) - d->dc) * 256 / gs;
    int32_t *m = d->m;
    int i = (v >= 512) ? 3 : (v >= 0) ? 2 : (v >= -512) ? 1 : 0;
    m[i] += (v - m[i]) >> LEVEL_RATE;
    int32_t step = (m[3] - m[0]) / 6; // a level
    int32_t tn = m[0] + step, t0 = (m[0] + m[3]) / 2, tp = m[3] - step;
    if (v >= tp) {
        return 512 + (v - tp) * 256 / ((m[3] - tp > 1) ? (m[3] - tp) : 1);
    }
    if (v >= t0) {
        return 512 * (v - t0) / ((tp - t0 > 1) ? (tp - t0) : 1);
    }
    if (v >= tn) {
        return -512 * (t0 - v) / ((t0 - tn > 1) ? (t0 - tn) : 1);
    }
    return -512 - (tn - v) * 256 / ((tn - m[0] > 1) ? (tn - m[0]) : 1);
}

// symbol out next: out (its neighbours read again, the equaliser's)
static void restart(p25_demod *d, int out)
{
    d->z2 = symbol(d, out - 1);
    d->z1 = symbol(d, out);
    d->k = out + 1;
}

// a time line from a sync starting at t. Locked already: the dibits go on from where they are (none twice, none
// skipped: the receiver needs them in a row), on the new line
static void lock_at(p25_demod *d, int32_t t, int sign, const fsk4_fit_t *f)
{
    int out = 0;
    if (d->locked) {
        d->relocks++;
        int32_t ahead = t - sym_t(d->t, d->k - 1); // the sync's start from the next symbol due out, Q12
        out = -((ahead + (ahead >= 0 ? SYM / 2 : -SYM / 2)) / SYM);
    }
    d->locked = true;
    d->t = t;
    d->sign = sign;
    d->g = f->g;
    d->dc = f->dc;
    d->since_sync = 0;
    d->syncs++;
    restart(d, out);
}

// hunting (not locked, or locked without a sync for HUNT_SYMS): the candidates whose symbols are all in
static void hunt(p25_demod *d)
{
    int n = d->sync->n, hunt_signs = d->sync->hunt_signs;
    while (fsk4_have(&d->x, sym_t(d->hunt_t, n) + ONE)) {
        if (d->locked && (d->since_sync < HUNT_SYMS)) {
            d->cand = false;
            d->hunt_t = sym_t(d->t, d->k) & ~(ONE - 1); // kept up with the time line
            return;
        }
        int32_t t = d->hunt_t;
        d->hunt_t += ONE;
        uint32_t i = (uint32_t)(t >> Q), w = 0;
        for (int k = 0; k < n; k++) {
            w |= (uint32_t)d->above[(i + (uint32_t)(SPS * k)) & d->x.mask] << k;
        }
        int same = n - __builtin_popcount(w ^ d->positive);
        int sign = (same >= hunt_signs) ? 1 : (same <= n - hunt_signs) ? -1 : 0;
        fsk4_fit_t f;
        if (sign && fit_sync(d, t, sign, HUNT_ERR, &f) && (!d->cand || (f.err < d->cand_fit.err))) {
            d->cand = true;
            d->cand_t = t;
            d->cand_sign = sign;
            d->cand_fit = f;
        }
        if (d->cand && ((t - d->cand_t) > CLOSE)) { // the best of those close together, refined
            int32_t c = d->cand_t;
            for (int s = -1; s <= 1; s += 2) {
                fsk4_fit_t g;
                if (fit_sync(d, c + s * HALF, d->cand_sign, d->cand_fit.err, &g)) {
                    d->cand_t = c + s * HALF;
                    d->cand_fit = g;
                }
            }
            d->cand = false;
            lock_at(d, d->cand_t, d->cand_sign, &d->cand_fit);
        }
    }
}

static unsigned decide(int32_t z) // z: Q8 levels
{
    return (z >= 512) ? 1 : (z >= 0) ? 0 : (z >= -512) ? 2 : 3;
}

// locked: the symbols whose samples are in, out
static void track(p25_demod *d)
{
    while (d->locked && fsk4_have(&d->x, sym_t(d->t, d->k + 1) + TRACK * HALF)) {
        int32_t z0 = symbol(d, d->k);
        unsigned db = decide((d->sync->eq_center * d->z1 - 13 * (d->z2 + z0)) >> 8); // symbol k - 1, equalised
        d->z2 = d->z1;
        d->z1 = z0;
        d->k++;
        d->since_sync++;
        d->symbols++;
        d->last = (d->last << 2) | db;
        d->cb(d->ctx, (int)db);
        // the sync just out (its last symbol k - 2): its place and the levels again from it
        int n = d->sync->n;
        uint64_t diff = (d->last ^ d->sync->word) & ((1ULL << (2 * n)) - 1);
        int wrong = 0;
        for (int i = 0; (i < n) && (wrong <= SYNC_WRONG); i++) {
            wrong += ((diff >> (2 * i)) & 3) != 0;
        }
        if ((wrong <= SYNC_WRONG) && (d->since_sync >= n)) {
            int32_t due = sym_t(d->t, d->k - 1 - n), best_t = 0, best_err = TRACK_ERR;
            fsk4_fit_t best = {0, 0, 0};
            for (int s = -TRACK; s <= TRACK; s++) {
                fsk4_fit_t f;
                if (fit_sync(d, due + s * HALF, d->sign, best_err, &f)) {
                    best_err = f.err;
                    best = f;
                    best_t = due + s * HALF;
                }
            }
            if (best_err < TRACK_ERR) {
                d->t = best_t;
                d->g = best.g;
                d->dc = best.dc;
                restart(d, n);
            }
            d->since_sync = 0;
            d->syncs++;
        }
        if (d->since_sync >= LOST_SYMS) {
            d->locked = false;
            d->lost++;
            d->hunt_t = sym_t(d->t, d->k) & ~(ONE - 1);
            d->cb(d->ctx, P25_DEMOD_LOST);
        }
    }
}

void p25_demod_samples(p25_demod *d, const int16_t *x, int count)
{
    for (int k = 0; k < count; k++) {
        int32_t s = fsk4_fir_step(&d->rrc, x[k]);
        s = (s > 65535) ? 65535 : (s < -65535) ? -65535 : s;
        d->above[d->x.n & d->x.mask] = (uint8_t)(s > (d->dc_slow >> 8));
        fsk4_put(&d->x, s);
        d->dc_slow += ((s << 8) - d->dc_slow) >> 10;
    }
    int32_t oldest = oldest_t(d);
    if (d->hunt_t < oldest) {
        d->hunt_t = oldest;
        d->cand = false;
    }
    if (d->locked && (sym_t(d->t, d->k) < oldest)) { // fell behind (the task late): hunting again
        d->locked = false;
        d->lost++;
        d->hunt_t = oldest;
        d->cb(d->ctx, P25_DEMOD_LOST);
    }
    hunt(d);
    track(d);
    hunt(d); // after a loss, or once no sync came for a while
    if (d->x.n >= REBASE_AT) {
        fsk4_rebase(&d->x, REBASE_BY);
        int32_t by = (int32_t)(REBASE_BY << Q);
        d->hunt_t -= by;
        d->t -= by;
        d->cand_t -= by;
    }
}
