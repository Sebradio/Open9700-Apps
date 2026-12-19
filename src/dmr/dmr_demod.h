// DMR 4FSK demodulation from the FM discriminator at LINK_RATE (24 kHz, 5 samples a symbol; modes.h): the bursts of
// the TDMA time line, 30 ms each, out as bits for dmr_l2.c. Ours for the IC-705's ARM, after OpenDMR's (dsp/dv's copy,
// at the HR_C7000's 8 kHz): with whole samples a symbol the hunting looks at a symbol's sample itself, and the
// receive filter is the transmitter's root raised cosine, so the symbols come without intersymbol interference.
#ifndef DMR_DEMOD_H
#define DMR_DEMOD_H

#include <stdbool.h>
#include <stdint.h>

#include "fsk4.h"
#include "dmr_l2.h"

#define DMR_DEMOD_SPS  5     // samples a symbol
#define DMR_DEMOD_RING 4096  // samples kept (171 ms; a burst's slot is 720)
#define DMR_RRC_TAPS   41    // the receive filter: +-4 symbols

typedef struct {
    uint8_t bits[DMR_BURST_BYTES]; // the burst (dmr_l2.h)
    uint32_t cach;    // the 24 bits before it (a BS signal's CACH), the first sent the MSB
    int sync;         // DMR_SYNC_*: the sync found in it (timing it); DMR_SYNC_NONE: none
    int since_sync;   // slots since the last burst with a sync (0: this one)
    int32_t mse;      // the symbols' mean squared distance from their levels (Q8, level^2)
    int32_t g;        // the gain (Q8, sample units per symbol level)
} dmr_burst_t;

typedef void (*dmr_demod_cb)(void *ctx, const dmr_burst_t *b);

// Times in samples Q12
typedef struct {
    int32_t hist[2 * DMR_RRC_TAPS]; // the RRC's input, twice (fsk4_fir)
    fsk4_fir rrc;
    int32_t buf[DMR_DEMOD_RING];
    fsk4_ring x;               // the filtered samples
    uint8_t above[DMR_DEMOD_RING]; // each sample above dc_slow or not: hunting's first look
    int32_t dc_slow;           // the long-term mean, Q8
    int32_t hunt_t;            // hunting: the next sync start time to try (whole samples)
    bool cand;                 // hunting: the best sync found among those close together
    int32_t cand_t;
    int cand_kind;
    fsk4_fit_t cand_fit;
    bool locked;
    int32_t t;                 // locked: the next slot's burst start (its symbol 0)
    int32_t g, dc;             // the levels (fsk4_fit())
    int since_sync;
    dmr_demod_cb cb;
    void *ctx;
    uint32_t syncs, lost, bursts, relocks; // counters (relocks: another time line found while locked)
    int32_t budget;            // hunting starts this call may still try
} dmr_demod;

void dmr_demod_init(dmr_demod *d, dmr_demod_cb cb, void *ctx);
void dmr_demod_samples(dmr_demod *d, const int16_t *x, int count);

#endif
