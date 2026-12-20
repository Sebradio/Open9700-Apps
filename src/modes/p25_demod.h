// C4FM demodulation (P25 Phase 1, and YSF with its own sync) from the FM discriminator at LINK_RATE (24 kHz, 5 samples
// a symbol; modes.h): the dibits on the air out one by one for p25_frame.c's receiver (p25_rx_dibit()) or YSF's. Ours
// for the IC-705's ARM, after OpenDMR's (dsp/dv's copy, at the HR_C7000's 8 kHz): whole samples a symbol.
#ifndef P25_DEMOD_H
#define P25_DEMOD_H

#include <stdbool.h>
#include <stdint.h>

#include "fsk4.h"

#define P25_DEMOD_SPS  5
#define P25_DEMOD_RING 8192 // samples kept (341 ms: an LDU is 4320)
#define P25_RRC_TAPS   41   // the receive filter: +-4 symbols
#define P25_DEMOD_LOST (-1) // the callback's dibit: the signal lost (the receiver hunts again)

typedef void (*p25_demod_cb)(void *ctx, int dibit);

// The frame sync hunted for and fitted again at each one: P25's (p25_demod_init()) or another C4FM mode's (YSF's)
typedef struct {
    uint64_t word;  // n dibits, the first sent the highest
    int n;          // 24 at most
    int hunt_signs; // hunting: of the n symbols' signs at least this many right
    int eq_center;  // the equaliser's middle tap (Q8; the outer two -13 each): P25 243, YSF 259 (OpenDMR's)
} p25_demod_sync;

// Times in samples Q12
typedef struct {
    fsk4_fir rrc;
    int32_t hist[2 * P25_RRC_TAPS]; // the RRC's input, twice (fsk4_fir)
    int32_t buf[P25_DEMOD_RING];
    fsk4_ring x;
    uint8_t above[P25_DEMOD_RING]; // each sample above dc_slow or not: hunting's first look
    int32_t dc_slow;           // the long-term mean, Q8
    int32_t hunt_t;            // hunting: the next sync start to try (whole samples)
    bool cand;                 // hunting: the best sync among those close together
    int32_t cand_t;
    int cand_sign;
    fsk4_fit_t cand_fit;
    bool locked;
    int32_t t;                 // locked: the last sync's start (symbol 0)
    int k;                     // locked: the next symbol read, counted from t (the one out is k - 2: the equaliser)
    int sign;                  // the polarity: +1, or -1 (the levels turned over)
    int32_t g, dc;             // the levels (fsk4_fit())
    int32_t z1, z2;            // symbols k - 1 and k - 2 (Q8 levels, releveled)
    int32_t m[4];              // the four levels' running means after g and dc (Q8: -3 .. +3 is -768 .. 768)
    int since_sync;            // symbols out since the last sync
    uint64_t last;             // the last 32 dibits out (2 bits each, the newest lowest)
    const p25_demod_sync *sync;
    int8_t pattern[24];        // the sync's levels
    uint32_t positive;         // bit k: the sync's symbol k positive
    p25_demod_cb cb;
    void *ctx;
    uint32_t syncs, lost, relocks, symbols; // counters
} p25_demod;

void p25_demod_init(p25_demod *d, p25_demod_cb cb, void *ctx);
void p25_demod_init_sync(p25_demod *d, p25_demod_cb cb, void *ctx, const p25_demod_sync *sync);
void p25_demod_samples(p25_demod *d, const int16_t *x, int count);

#endif
