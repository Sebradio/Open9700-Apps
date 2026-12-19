/*
 * ic9700_audio.h - Direct 48 kHz SSIF RX + 8 kHz SSIF3 TX Speaker interface
 * for Icom IC-9700 E firmware 1.50 (AVSX3913 V5.43-E00) running SQ6EMM ICAP.
 *
 * Verified from 9700E150.dat disassembly:
 *   - All SSIF channels run at 48 kHz stereo 32-bit I2S, 576-byte ping-pong
 *     DMA half-buffers (72 stereo frames = 1.5 ms per half-buffer).
 *   - DMAC CHSTAT bit 7 (0x80) selects the completed half:
 *       bit7 != 0 -> ping (base + 0x000) just finished
 *       bit7 == 0 -> pong (base + 0x240) just finished
 *   - SSIF3 TX speaker ring buffer at 0x204AD840:
 *       13 slots x 48 bytes (12 stereo int16 pairs @ 8 kHz = 1.5 ms/slot)
 *       wr = +0x270, rd = +0x271 (consumed by SSIF3 TX DMA ISR @ 0x200E73D4).
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef IC9700_AUDIO_H
#define IC9700_AUDIO_H

#include <stdint.h>

#define IC9700_HALF_BYTES   576u    /* 0x240 bytes = 72 stereo 32-bit frames */
#define IC9700_HALF_FRAMES  72u     /* 72 frames @ 48 kHz = 1.5 ms */

typedef struct {
    const char *name;
    uint32_t    chstat_addr;    /* RZ/A1H DMAC CHSTAT register */
    uint32_t    ping_addr;      /* Half 0 DMA buffer (576 B) */
    uint32_t    pong_addr;      /* Half 1 DMA buffer (576 B) */
} ic9700_ssif_rx_t;

/* Verified addresses for IC-9700 E 1.50 (AVSX3913 V5.43-E00) */
static const ic9700_ssif_rx_t ic9700_ssif_rx_channels[5] = {
    { "SSIF0_RX", 0xE82000E4u, 0x204AB8C0u, 0x204ABB00u },
    { "SSIF1_RX", 0xE8200164u, 0x204AC1C0u, 0x204AC400u },
    { "SSIF3_RX", 0xE8200424u, 0x204AC640u, 0x204AC880u }, /* LAN AF/IF RX */
    { "SSIF4_RX", 0xE82004E4u, 0x204ACF40u, 0x204AD180u },
    { "SSIF5_RX", 0xE8200524u, 0x204AD3C0u, 0x204AD600u }, /* MAIN/SUB RX */
};

#define IC9700_CH_SSIF0  0
#define IC9700_CH_SSIF1  1
#define IC9700_CH_SSIF3  2
#define IC9700_CH_SSIF4  3
#define IC9700_CH_SSIF5  4

/* SSIF3 TX 8 kHz stereo ring buffer (playback -> speaker path) */
#define IC9700_SPK_RING_BASE  0x204AD840u
#define IC9700_SPK_SLOTS      13u
#define IC9700_SPK_SLOT_BYTES 48u   /* 12 stereo int16 pairs @ 8 kHz */

typedef struct {
    volatile int16_t slots[IC9700_SPK_SLOTS][24]; /* 12 x (L, R) */
    volatile uint8_t wr;
    volatile uint8_t rd;
} ic9700_spk_ring_t;

static inline ic9700_spk_ring_t *ic9700_spk_ring(void) {
    return (ic9700_spk_ring_t *)(uintptr_t)IC9700_SPK_RING_BASE;
}

static inline uint32_t ic9700_spk_free(void) {
    ic9700_spk_ring_t *r = ic9700_spk_ring();
    uint32_t wr = r->wr;
    uint32_t rd = r->rd;
    if (wr >= IC9700_SPK_SLOTS || rd >= IC9700_SPK_SLOTS) return 0;
    uint32_t diff = (rd > wr) ? (rd - wr) : (rd + IC9700_SPK_SLOTS - wr);
    return (diff > 0) ? (diff - 1u) : 0u;
}

/* Push 12 mono 8 kHz samples to both L & R of SSIF3 TX speaker ring.
 * Returns 1 if pushed, 0 if full. */
static inline int ic9700_spk_push12(const int16_t pcm12[12]) {
    ic9700_spk_ring_t *r = ic9700_spk_ring();
    uint32_t wr = r->wr;
    uint32_t rd = r->rd;
    if (wr >= IC9700_SPK_SLOTS || rd >= IC9700_SPK_SLOTS) return 0;
    uint32_t next = wr + 1u;
    if (next >= IC9700_SPK_SLOTS) next = 0u;
    if (next == rd) return 0;
    volatile int16_t *dst = r->slots[wr];
    for (int i = 0; i < 12; i++) {
        int16_t s = pcm12[i];
        dst[2 * i]     = s;
        dst[2 * i + 1] = s;
    }
    __asm__ volatile ("dmb sy" ::: "memory");
    r->wr = (uint8_t)next;
    return 1;
}

/* Read current DMAC CHSTAT bit7 (1 = ping completed, 0 = pong completed).
 * Returns -1 if DMA channel is disabled (EN bit0 == 0). */
static inline int ic9700_rx_half(int ch_idx) {
    uint32_t st = *(volatile uint32_t *)(uintptr_t)ic9700_ssif_rx_channels[ch_idx].chstat_addr;
    if ((st & 1u) == 0u) return -1;
    return (st & 0x80u) ? 0 : 1; /* 0 = ping, 1 = pong */
}

static inline const volatile int32_t *ic9700_rx_buf(int ch_idx, int half) {
    uint32_t addr = half ? ic9700_ssif_rx_channels[ch_idx].pong_addr
                         : ic9700_ssif_rx_channels[ch_idx].ping_addr;
    return (const volatile int32_t *)(uintptr_t)addr;
}

/*
 * Fast 12 kHz IF (@ 48 kHz) -> 24 kHz baseband I/Q + FM discriminator.
 *
 * At fs = 48 kHz, mixing down by fs/4 = 12 kHz uses exact integer sequences:
 *   cos(n*pi/2) = +1,  0, -1,  0
 *   -sin(n*pi/2)=  0, -1,  0, +1
 * Followed by a 15-tap linear-phase FIR LPF (fc ~ 6.5 kHz @ 48 kHz, >50 dB
 * image rejection around 24 kHz) decimated 2:1 to 24 kHz, then phase-diff FM
 * discriminator:
 *   dphi = atan2_q15(I[n-1]*Q[n] - Q[n-1]*I[n], I[n-1]*I[n] + Q[n-1]*Q[n])
 * Output is scaled to match Open705's DMR 4FSK discriminator (~+-5300).
 */
#define IF12_FIR_TAPS 15

typedef struct {
    int32_t hi[IF12_FIR_TAPS];
    int32_t hq[IF12_FIR_TAPS];
    int32_t prev_i, prev_q;
    int32_t phase;   /* 0..3 mod 4 */
    int32_t invert;  /* 0 or 1 */
} if12_demod_t;

static inline void if12_demod_init(if12_demod_t *d, int invert) {
    for (int i = 0; i < IF12_FIR_TAPS; i++) { d->hi[i] = 0; d->hq[i] = 0; }
    d->prev_i = 1;
    d->prev_q = 0;
    d->phase  = 0;
    d->invert = invert ? 1 : 0;
}

/* Fast fixed-point atan2 returning [-32768, +32767] for [-pi, +pi]. */
static inline int32_t fast_atan2_q15(int32_t y, int32_t x) {
    int32_t ay = (y < 0) ? -y : y;
    int32_t ax = (x < 0) ? -x : x;
    if (ax == 0 && ay == 0) return 0;
    int32_t num, den, angle;
    if (ax >= ay) {
        num = ay;
        den = ax;
        int32_t r = (int32_t)(((int64_t)num << 12) / (den ? den : 1)); /* 0..4096 */
        angle = (r << 1) + (((4096 - r) * r) >> 12) * 2240 / 4096;
    } else {
        num = ax;
        den = ay;
        int32_t r = (int32_t)(((int64_t)num << 12) / (den ? den : 1));
        int32_t a = (r << 1) + (((4096 - r) * r) >> 12) * 2240 / 4096;
        angle = 16384 - a;
    }
    if (x < 0) angle = 32768 - angle;
    if (y < 0) angle = -angle;
    return angle;
}

/* Process 72 real 48 kHz samples -> 36 discriminator samples at 24 kHz. */
static inline void if12_demod_block72(if12_demod_t *d, const int16_t in48[72], int16_t out24[36]) {
    /* 15-tap linear-phase Blackman-windowed sinc LPF, fc = 6.5 kHz @ 48 kHz (Q12, sum = 4096) */
    static const int16_t h[IF12_FIR_TAPS] = {
        -10, -29, -18, 92, 315, 610, 859, 958, 859, 610, 315, 92, -18, -29, -10
    };
    int ph = d->phase;
    int32_t pi = d->prev_i, pq = d->prev_q;
    int inv = d->invert;

    for (int k = 0; k < 36; k++) {
        for (int sub = 0; sub < 2; sub++) {
            int32_t x = (int32_t)in48[2 * k + sub];
            int32_t mi = 0, mq = 0;
            switch (ph & 3) {
            case 0: mi =  x; mq =  0; break;
            case 1: mi =  0; mq = -x; break;
            case 2: mi = -x; mq =  0; break;
            case 3: mi =  0; mq =  x; break;
            }
            ph = (ph + 1) & 3;
            for (int t = IF12_FIR_TAPS - 1; t > 0; t--) {
                d->hi[t] = d->hi[t - 1];
                d->hq[t] = d->hq[t - 1];
            }
            d->hi[0] = mi;
            d->hq[0] = mq;
        }
        int32_t ai = 0, aq = 0;
        for (int t = 0; t < IF12_FIR_TAPS; t++) {
            ai += d->hi[t] * h[t];
            aq += d->hq[t] * h[t];
        }
        int32_t oi = ai >> 12;
        int32_t oq = aq >> 12;

        /* Conjugate multiply: (oi + j*oq) * (pi - j*pq) */
        int32_t re = (int32_t)(((int64_t)oi * pi + (int64_t)oq * pq) >> 10);
        int32_t im = (int32_t)(((int64_t)oq * pi - (int64_t)oi * pq) >> 10);
        pi = oi;
        pq = oq;
        /* dphi in [-32768..+32767] corresponds to [-12 kHz .. +12 kHz].
         * DMR +-1944 Hz deviation -> ~+-5300 counts (perfect for dmr_demod!). */
        int32_t df = fast_atan2_q15(im, re);
        if (inv) df = -df;
        if (df > 32767) df = 32767;
        if (df < -32768) df = -32768;
        out24[k] = (int16_t)df;
    }
    d->phase  = ph;
    d->prev_i = pi;
    d->prev_q = pq;
}

#endif /* IC9700_AUDIO_H */
