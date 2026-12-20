/*
 * test_if12_dmr.c - End-to-end host test for IC-9700 12 kHz IF @ 48 kHz
 * -> quadrature FM discriminator -> DMR 4FSK demod -> DMR L2 -> AMBE+2 voice.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

#include "ic9700_audio.h"
#include "dmr_demod.h"
#include "dmr_l2.h"
#include "txmod.h"
#include "ambe.h"

static int got_hdr = 0, got_voice = 0;
static uint32_t dec_cc = 0, dec_dst = 0, dec_src = 0;
static int pcm_nonzero = 0;
static ambe_decoder g_ambe;

static void on_burst(void *ctx, const dmr_burst_t *b) {
    (void)ctx;
    if (DMR_SYNC_IS_DATA(b->sync)) {
        uint8_t cc = 0, dt = 0;
        if (dmr_slot_type(b->bits, &cc, &dt) && dt == DMR_DT_VOICE_LC_HEADER) {
            uint8_t lc12[12];
            if (dmr_bptc196(b->bits, lc12) && dmr_full_lc_check(lc12, DMR_MASK_VOICE_LC_HEADER)) {
                dmr_lc_t lc;
                dmr_lc_parse(lc12, &lc);
                got_hdr++;
                dec_cc = cc;
                dec_dst = lc.dst;
                dec_src = lc.src;
            }
        }
    } else if (DMR_SYNC_IS_VOICE(b->sync)) {
        uint8_t ambe_fr[3][DMR_AMBE_BYTES];
        dmr_voice_frames(b->bits, ambe_fr);
        for (int f = 0; f < 3; f++) {
            int16_t pcm[AMBE_N];
            int k = ambe_dec_frame(&g_ambe, ambe_fr[f], pcm);
            if (k == 'V' || k == 'R' || k == 'T') {
                got_voice++;
                for (int i = 0; i < AMBE_N; i++) {
                    if (pcm[i] != 0) pcm_nonzero = 1;
                }
            }
        }
    }
}

/* Pack 264 DMR bits (MSB first) to 132 4FSK symbols in {-3, -1, +1, +3} */
static void bits_to_syms(const uint8_t b[DMR_BURST_BYTES], int8_t syms[132]) {
    static const int8_t map[4] = { 1, 3, -1, -3 }; /* 00:+1, 01:+3, 10:-1, 11:-3 */
    for (int i = 0; i < 132; i++) {
        int b0 = (b[(2 * i) >> 3] >> (7 - ((2 * i) & 7))) & 1;
        int b1 = (b[(2 * i + 1) >> 3] >> (7 - ((2 * i + 1) & 7))) & 1;
        syms[i] = map[(b0 << 1) | b1];
    }
}

/* Build a minimal BS Voice burst with valid BS Voice sync + valid AMBE frames */
static void make_voice_burst(uint8_t out[DMR_BURST_BYTES]) {
    memset(out, 0, DMR_BURST_BYTES);
    /* Put BS Voice sync (48 bits) at bits 108..155 */
    uint64_t sw = dmr_sync_word[DMR_SYNC_BS_VOICE];
    for (int i = 0; i < 48; i++) {
        int bit = (int)((sw >> (47 - i)) & 1);
        int pos = 108 + i;
        if (bit) out[pos >> 3] |= (uint8_t)(1u << (7 - (pos & 7)));
    }
    /* Encode a valid voiced AMBE+2 frame (non-silent, clean Golay FEC) */
    uint8_t d49[49];
    int b[9] = { 40, 12, 30, 120, 40, 8, 8, 8, 4 };
    ambe_pack_b(b, d49);
    uint8_t f9[9];
    ambe_encode_frame(d49, f9);
    /* Place 3 copies into DMR voice burst positions:
     * Frame 0: bits 0..71, Frame 1: bits 72..107 + 156..191, Frame 2: bits 192..263 */
    for (int i = 0; i < 72; i++) {
        int bit = (f9[i >> 3] >> (7 - (i & 7))) & 1;
        if (bit) {
            out[i >> 3] |= (uint8_t)(1u << (7 - (i & 7)));
            int p2 = 192 + i;
            out[p2 >> 3] |= (uint8_t)(1u << (7 - (p2 & 7)));
            int p1 = (i < 36) ? (72 + i) : (156 + (i - 36));
            out[p1 >> 3] |= (uint8_t)(1u << (7 - (p1 & 7)));
        }
    }
}

static int8_t g_syms[132];
static int g_sym_pos = 0;

static float next_dmr_sym(void) {
    int s = g_sym_pos % 144;
    g_sym_pos++;
    return (s >= 6 && s < 138) ? (float)g_syms[s - 6] : 1.0f;
}

int main(void) {
    /* Verify fast_atan2_q15 accuracy */
    int32_t a45 = fast_atan2_q15(1000, 1000);
    int32_t a90 = fast_atan2_q15(1000, 0);
    printf("fast_atan2(1,1)=%d (expect ~8192), (1,0)=%d (expect 16384)\n", a45, a90);
    assert(abs(a45 - 8192) < 100);
    assert(a90 == 16384);

    /* Synthesize 4 consecutive DMR BS Voice bursts modulated on a 6 kHz IF @ 24 kHz
     * (exact IC-9700 LAN AF/IF = IF format verified from DVRAW.BIN!).
     * 5 samples/symbol at 24 kHz = 4800 sym/s.
     * Deviation: +-1944 Hz for +-3 symbols => 648 Hz per unit symbol. */
    uint8_t burst[DMR_BURST_BYTES];
    make_voice_burst(burst);
    bits_to_syms(burst, g_syms);
    g_sym_pos = 0;

    int total_syms = 144 * 4;
    int total_24k  = total_syms * 5;
    int16_t *if24  = (int16_t *)calloc((size_t)total_24k, sizeof(int16_t));
    assert(if24 != NULL);

    struct txmod tm;
    assert(txmod_rrc(&tm, 24000, 4800, 0.2f, 648.0f) == 0);

    double phase = 0.0;
    const double two_pi = 6.28318530717958647692;
    for (int idx = 0; idx < total_24k; idx++) {
        double dev_hz = (double)txmod_sample(&tm, next_dmr_sym);
        double f_inst = 6000.0 + dev_hz;
        phase += two_pi * f_inst / 24000.0;
        if (phase > two_pi) phase -= two_pi;
        if24[idx] = (int16_t)(15000.0 * cos(phase));
    }

    /* Run exact IC-9700 v1.1 pipeline: 36-sample blocks @ 24 kHz -> if6_demod -> dmr_demod -> ambe_dec */
    if6_demod_t ifd;
    if6_demod_init(&ifd, 0);
    dmr_demod demod;
    ambe_dec_init(&g_ambe);
    dmr_demod_init(&demod, on_burst, NULL);

    for (int p = 0; p + 36 <= total_24k; p += 36) {
        int16_t disc24[36];
        if6_demod_block36(&ifd, &if24[p], disc24);
        dmr_demod_samples(&demod, disc24, 36);
    }

    printf("DMR demod stats: syncs=%u bursts=%u got_voice=%d pcm_nonzero=%d\n",
           demod.syncs, demod.bursts, got_voice, pcm_nonzero);
    free(if24);

    assert(demod.syncs >= 1);
    assert(demod.bursts >= 3);
    assert(got_voice >= 9);
    assert(pcm_nonzero == 1);
    printf("PASS: 6 kHz IF @ 24 kHz -> FM disc -> DMR 4FSK -> AMBE+2 OK!\n");
    return 0;
}
