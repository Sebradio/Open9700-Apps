/*
 * ic9700_audio.h - Verified 24 kHz (6 kHz IF) SSIF RX + 8 kHz SSIF3 TX Speaker
 * interface for Icom IC-9700 E 1.50 (AVSX3913 V5.43-E00) + SQ6EMM ICAP.
 *
 * Hardware-verified from DVTEST.LOG + DVRAW.BIN on a real IC-9700:
 *   - SSIF3_RX (LAN AF/IF = IF) delivers 36 unique samples per 1.5 ms DMA
 *     half-buffer (24,000 Hz effective, duplicated 2x on the 48 kHz I2S wire
 *     at odd indices 1, 3, 5, ..., 71 on Left channel).
 *   - The IF carrier in SSIF3_RX is centered at 6,000 Hz (fs/4 @ 24 kHz),
 *     constant-envelope +-15,000 full scale.
 *   - SSIF3_TX speaker ring @ 0x204AD840 (13 slots x 12 stereo int16 @ 8 kHz)
 *     is hardware-verified audible through the IC-9700 internal speaker!
 *   - IC-9700 ICAP fixed window = 84 KiB, icap_heap() = 244 KiB free!
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef IC9700_AUDIO_H
#define IC9700_AUDIO_H

#include <stdint.h>

#define IC9700_HALF_BYTES   576u    /* 0x240 bytes = 72 I2S stereo 32-bit frames */
#define IC9700_HALF_FRAMES  72u     /* 72 I2S frames = 36 unique 24 kHz samples */
#define IC9700_HALF_24K     36u     /* 36 samples @ 24 kHz = 1.5 ms */

typedef struct {
    const char *name;
    uint32_t    chstat_addr;    /* RZ/A1H DMAC CHSTAT register */
    uint32_t    ping_addr;      /* Half 0 DMA buffer (576 B) */
    uint32_t    pong_addr;      /* Half 1 DMA buffer (576 B) */
} ic9700_ssif_rx_t;

static const ic9700_ssif_rx_t ic9700_ssif_rx_channels[5] = {
    { "SSIF0_RX", 0xE82000E4u, 0x204AB8C0u, 0x204ABB00u },
    { "SSIF1_RX", 0xE8200164u, 0x204AC1C0u, 0x204AC400u },
    { "SSIF3_RX", 0xE8200424u, 0x204AC640u, 0x204AC880u }, /* LAN AF/IF RX (6 kHz IF @ 24 kHz) */
    { "SSIF4_RX", 0xE82004E4u, 0x204ACF40u, 0x204AD180u },
    { "SSIF5_RX", 0xE8200524u, 0x204AD3C0u, 0x204AD600u }, /* MAIN/SUB RX */
};

#define IC9700_CH_SSIF0  0
#define IC9700_CH_SSIF1  1
#define IC9700_CH_SSIF3  2
#define IC9700_CH_SSIF4  3
#define IC9700_CH_SSIF5  4

/* SSIF3 TX 8 kHz stereo speaker ring buffer (hardware-verified audible) */
#define IC9700_SPK_RING_BASE  0x204AD840u
#define IC9700_SPK_SLOTS      13u

typedef struct {
    volatile int16_t slots[IC9700_SPK_SLOTS][24]; /* 12 x (L, R) @ 8 kHz */
    volatile uint8_t wr;
    volatile uint8_t rd;
} ic9700_spk_ring_t;

static inline ic9700_spk_ring_t *ic9700_spk_ring(void) {
    return (ic9700_spk_ring_t *)(uintptr_t)IC9700_SPK_RING_BASE;
}

static inline uint32_t ic9700_spk_free(void) {
    ic9700_spk_ring_t *r = ic9700_spk_ring();
    uint32_t wr = r->wr, rd = r->rd;
    if (wr >= IC9700_SPK_SLOTS || rd >= IC9700_SPK_SLOTS) return 0;
    uint32_t diff = (rd > wr) ? (rd - wr) : (rd + IC9700_SPK_SLOTS - wr);
    return (diff > 0) ? (diff - 1u) : 0u;
}

static inline int ic9700_spk_push12(const int16_t pcm12[12]) {
    ic9700_spk_ring_t *r = ic9700_spk_ring();
    uint32_t wr = r->wr, rd = r->rd;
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

/* Extract the 36 unique 24 kHz samples from a 72-frame DMA half-buffer.
 * Hardware-verified: odd frames 1, 3, ..., 71 carry the unique 24 kHz stream. */
static inline int32_t ic9700_extract_24k(const volatile int32_t *dma, int lane, int16_t out36[36]) {
    int32_t pk = 0;
    for (int k = 0; k < 36; k++) {
        int16_t s = (int16_t)(dma[2 * (2 * k + 1) + lane] >> 16);
        out36[k] = s;
        int32_t a = s < 0 ? -s : s;
        if (a > pk) pk = a;
    }
    return pk;
}

/*
 * Fast 6 kHz IF (@ 24 kHz) -> 24 kHz baseband I/Q + FM discriminator.
 *
 * At fs = 24 kHz, mixing down by fs/4 = 6 kHz uses exact integer sequences:
 *   cos(n*pi/2)  = +1,  0, -1,  0
 *   -sin(n*pi/2) =  0, -1,  0, +1
 * Followed by a 15-tap linear-phase FIR LPF (fc = 3.25 kHz @ 24 kHz, >50 dB
 * rejection of the 12 kHz image), NO decimation (stays directly at 24 kHz!),
 * then phase-difference FM discriminator:
 *   dphi = atan2_q15(I[n-1]*Q[n] - Q[n-1]*I[n], I[n-1]*I[n] + Q[n-1]*Q[n])
 * Output scale: [-32768..+32767] = [-12 kHz .. +12 kHz]:
 *   DMR  +-1944 Hz -> +-5308
 *   YSF  +-2700 Hz -> +-7372
 *   P25  +-1800 Hz -> +-4915
 *   NXDN +-1050/2400 Hz -> +-2867/6553
 * All match Open705's 24 kHz 4FSK/C4FM demodulators directly!
 */
#define IF6_FIR_TAPS 15

typedef struct {
    int32_t hi[IF6_FIR_TAPS];
    int32_t hq[IF6_FIR_TAPS];
    int32_t prev_i, prev_q;
    int32_t phase;   /* 0..3 mod 4 */
    int32_t invert;  /* 0 or 1 */
} if6_demod_t;

static inline void if6_demod_init(if6_demod_t *d, int invert) {
    for (int i = 0; i < IF6_FIR_TAPS; i++) { d->hi[i] = 0; d->hq[i] = 0; }
    d->prev_i = 1;
    d->prev_q = 0;
    d->phase  = 0;
    d->invert = invert ? 1 : 0;
}

static inline int32_t fast_atan2_q15(int32_t y, int32_t x) {
    int32_t ay = (y < 0) ? -y : y;
    int32_t ax = (x < 0) ? -x : x;
    if (ax == 0 && ay == 0) return 0;
    int32_t num, den, angle;
    if (ax >= ay) {
        num = ay; den = ax;
        int32_t r = (int32_t)(((int64_t)num << 12) / (den ? den : 1));
        angle = (r << 1) + (((4096 - r) * r) >> 12) * 2240 / 4096;
    } else {
        num = ax; den = ay;
        int32_t r = (int32_t)(((int64_t)num << 12) / (den ? den : 1));
        int32_t a = (r << 1) + (((4096 - r) * r) >> 12) * 2240 / 4096;
        angle = 16384 - a;
    }
    if (x < 0) angle = 32768 - angle;
    if (y < 0) angle = -angle;
    return angle;
}

/* Process 36 real 24 kHz IF samples (centered at 6 kHz) -> 36 FM disc samples @ 24 kHz. */
static inline void if6_demod_block36(if6_demod_t *d, const int16_t in24[36], int16_t out24[36]) {
    static const int16_t h[IF6_FIR_TAPS] = {
        -10, -29, -18, 92, 315, 610, 859, 958, 859, 610, 315, 92, -18, -29, -10
    };
    int ph = d->phase;
    int32_t pi = d->prev_i, pq = d->prev_q;
    int inv = d->invert;

    for (int k = 0; k < 36; k++) {
        int32_t x = (int32_t)in24[k];
        int32_t mi = 0, mq = 0;
        switch (ph & 3) {
        case 0: mi =  x; mq =  0; break;
        case 1: mi =  0; mq = -x; break;
        case 2: mi = -x; mq =  0; break;
        case 3: mi =  0; mq =  x; break;
        }
        ph = (ph + 1) & 3;
        for (int t = IF6_FIR_TAPS - 1; t > 0; t--) {
            d->hi[t] = d->hi[t - 1];
            d->hq[t] = d->hq[t - 1];
        }
        d->hi[0] = mi;
        d->hq[0] = mq;

        int32_t ai = 0, aq = 0;
        for (int t = 0; t < IF6_FIR_TAPS; t++) {
            ai += d->hi[t] * h[t];
            aq += d->hq[t] * h[t];
        }
        int32_t oi = ai >> 12;
        int32_t oq = aq >> 12;

        int32_t re = (int32_t)(((int64_t)oi * pi + (int64_t)oq * pq) >> 10);
        int32_t im = (int32_t)(((int64_t)oq * pi - (int64_t)oi * pq) >> 10);
        pi = oi;
        pq = oq;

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

/* ---- Reusable 8 kHz speaker PCM FIFO (lives in icap_heap) ---- */
#define DV_PCM_FIFO_SIZE 2048u /* power of 2, 256 ms @ 8 kHz */

typedef struct {
    int16_t  buf[DV_PCM_FIFO_SIZE];
    uint32_t wr, rd;
} dv_pcm_fifo_t;

static inline void dv_pcm_init(dv_pcm_fifo_t *f) { f->wr = f->rd = 0; }

static inline void dv_pcm_push(dv_pcm_fifo_t *f, const int16_t *samples, int n) {
    for (int i = 0; i < n; i++) {
        uint32_t next = (f->wr + 1u) & (DV_PCM_FIFO_SIZE - 1u);
        if (next == f->rd) f->rd = (f->rd + 1u) & (DV_PCM_FIFO_SIZE - 1u);
        f->buf[f->wr] = samples[i];
        f->wr = next;
    }
}

static inline void dv_pcm_drain(dv_pcm_fifo_t *f, int audio_en) {
    if (!audio_en) { f->rd = f->wr; return; }
    while (((f->wr - f->rd) & (DV_PCM_FIFO_SIZE - 1u)) >= 12u) {
        if (ic9700_spk_free() == 0u) break;
        int16_t blk[12];
        for (int i = 0; i < 12; i++) {
            blk[i] = f->buf[f->rd];
            f->rd = (f->rd + 1u) & (DV_PCM_FIFO_SIZE - 1u);
        }
        ic9700_spk_push12(blk);
    }
}

/* ---- Zero-drop ISR ring buffer for SSIF3_RX (4096 samples = 170 ms @ 24 kHz) ---- */
#define IC9700_ISR_RING_SIZE   4096u
#define IC9700_SSIF3_HOOK_ADDR 0x200E72A0u
#define IC9700_SSIF3_ORIG_INSN 0xE51F01CCu  /* ldr r0, [pc, #-460] -> 0x204811AB */

typedef struct {
    int16_t           buf[IC9700_ISR_RING_SIZE]; /* +0x0000 (8192 bytes) */
    volatile uint32_t wr;                        /* +0x2000 */
    volatile uint32_t rd;                        /* +0x2004 */
    volatile uint32_t blocks;                    /* +0x2008 */
    volatile uint32_t drops;                     /* +0x200C */
    volatile uint32_t lane;                      /* +0x2010 (0=L, 1=R) */
} ic9700_isr_ring_t;

extern volatile ic9700_isr_ring_t *ic9700_isr_ring_ptr;
extern void ic9700_ssif3_tap_trampoline(void);
extern void ic9700_patch_code_word(uint32_t addr, uint32_t word);

#ifdef ICAP_H
static inline int ic9700_isr_tap_install(ic9700_isr_ring_t *ring, int lane) {
    if (*(volatile uint32_t *)(uintptr_t)IC9700_SSIF3_HOOK_ADDR != IC9700_SSIF3_ORIG_INSN) {
        return 0; /* firmware mismatch: refuse safely */
    }
    ring->wr = ring->rd = ring->blocks = ring->drops = 0;
    ring->lane = lane ? 1u : 0u;
    ic9700_isr_ring_ptr = ring;
    __asm__ volatile ("dmb sy" ::: "memory");

    int32_t diff = (int32_t)((uintptr_t)&ic9700_ssif3_tap_trampoline - (IC9700_SSIF3_HOOK_ADDR + 8u));
    if (diff < -33554432 || diff > 33554428) {
        ic9700_isr_ring_ptr = (ic9700_isr_ring_t *)0;
        return 0;
    }
    uint32_t bl_insn = 0xEB000000u | (((uint32_t)diff >> 2) & 0x00FFFFFFu);
    ic9700_patch_code_word(IC9700_SSIF3_HOOK_ADDR, bl_insn);
    return 1;
}

static inline void ic9700_isr_tap_uninstall(void) {
    if (*(volatile uint32_t *)(uintptr_t)IC9700_SSIF3_HOOK_ADDR != IC9700_SSIF3_ORIG_INSN) {
        ic9700_patch_code_word(IC9700_SSIF3_HOOK_ADDR, IC9700_SSIF3_ORIG_INSN);
    }
    ic9700_isr_ring_ptr = (ic9700_isr_ring_t *)0;
    __asm__ volatile ("dmb sy" ::: "memory");
    icap_sleep_ms(10);
}

static inline int ic9700_isr_ring_pop36(ic9700_isr_ring_t *ring, int16_t out36[36], int32_t *peak_io) {
    uint32_t wr = ring->wr;
    uint32_t rd = ring->rd;
    uint32_t avail = (wr - rd) & (IC9700_ISR_RING_SIZE - 1u);
    if (avail < 36u) return 0;
    __asm__ volatile ("dmb sy" ::: "memory");
    int32_t pk = peak_io ? *peak_io : 0;
    for (int k = 0; k < 36; k++) {
        int16_t s = ring->buf[rd];
        rd = (rd + 1u) & (IC9700_ISR_RING_SIZE - 1u);
        out36[k] = s;
        int32_t a = s < 0 ? -s : s;
        if (a > pk) pk = a;
    }
    __asm__ volatile ("dmb sy" ::: "memory");
    ring->rd = rd;
    if (peak_io) *peak_io = pk;
    return 1;
}
#endif

/* ---- Shared CFG parser for DMR/NXDN/YSF/P25 ---- */
typedef struct {
    int ssif_idx;   /* default IC9700_CH_SSIF3 */
    int chan_r;     /* 0 = L, 1 = R */
    int mode_base;  /* 0 = if6 @ 24k, 1 = base24 */
    int invert;     /* -1 = auto (default), 0 = normal, 1 = inverted */
    int slot_mask;  /* DMR: 0=both, 1=TS1, 2=TS2 */
    int nxdn96;     /* NXDN: 0=4800, 1=9600 */
    int audio_en;   /* 1 = speaker output ON */
} dv_cfg_t;

static inline int dv_parse_int(const char *s) {
    int neg = 0, v = 0;
    if (*s == '-') { neg = 1; s++; }
    while (*s >= '0' && *s <= '9') { v = v * 10 + (*s - '0'); s++; }
    return neg ? -v : v;
}

static inline int dv_starts_with(const char *s, const char *p) {
    while (*p) { if (*s++ != *p++) return 0; }
    return 1;
}

#ifdef ICAP_H
static inline void dv_load_cfg(const char *fname, dv_cfg_t *c) {
    c->ssif_idx  = IC9700_CH_SSIF3;
    c->chan_r    = 0;
    c->mode_base = 0;
    c->invert    = -1; /* auto polarity by default */
    c->slot_mask = 0;
    c->nxdn96    = 0;
    c->audio_en  = 1;

    int fd = icap_open(fname, ICAP_O_READ);
    if (fd < 0) return;
    char buf[512];
    int n = icap_read(fd, buf, sizeof(buf) - 1);
    icap_close(fd);
    if (n <= 0) return;
    buf[n] = '\0';

    char *p = buf;
    while (*p) {
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
        if (!*p) break;
        char *line = p;
        while (*p && *p != '\r' && *p != '\n') p++;
        if (*p) *p++ = '\0';
        if (line[0] == '#') continue;

        if (dv_starts_with(line, "ssif=")) {
            int s = dv_parse_int(line + 5);
            if      (s == 0) c->ssif_idx = IC9700_CH_SSIF0;
            else if (s == 1) c->ssif_idx = IC9700_CH_SSIF1;
            else if (s == 3) c->ssif_idx = IC9700_CH_SSIF3;
            else if (s == 4) c->ssif_idx = IC9700_CH_SSIF4;
            else if (s == 5) c->ssif_idx = IC9700_CH_SSIF5;
        } else if (dv_starts_with(line, "chan=")) {
            c->chan_r = (line[5] == 'R' || line[5] == 'r') ? 1 : 0;
        } else if (dv_starts_with(line, "mode=")) {
            c->mode_base = dv_starts_with(line + 5, "base") ? 1 : 0;
        } else if (dv_starts_with(line, "invert=")) {
            if (dv_starts_with(line + 7, "auto")) c->invert = -1;
            else c->invert = dv_parse_int(line + 7) ? 1 : 0;
        } else if (dv_starts_with(line, "slot=")) {
            int sl = dv_parse_int(line + 5);
            if (sl >= 0 && sl <= 2) c->slot_mask = sl;
        } else if (dv_starts_with(line, "rate=")) {
            c->nxdn96 = (dv_parse_int(line + 5) >= 9600) ? 1 : 0;
        } else if (dv_starts_with(line, "audio=")) {
            c->audio_en = dv_parse_int(line + 6) ? 1 : 0;
        }
    }
}
#endif

#endif /* IC9700_AUDIO_H */
