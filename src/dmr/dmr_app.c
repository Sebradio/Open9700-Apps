/*
 * dmr_app.c - DMR 4FSK + AMBE+2 Voice Receiver ICAP App for Icom IC-9700
 *
 * Uses direct 48 kHz SSIF DMA capture (default: SSIF3 RX with LAN AF/IF = IF,
 * 12 kHz IF -> 24 kHz baseband FM discriminator) and pushes decoded 8 kHz
 * AMBE+2 speech directly into the IC-9700 SSIF3 TX speaker ring (0x204AD840).
 *
 * Optional DMR.CFG keys (in \IC-9700\Apps\DMR.CFG):
 *   ssif=3        (0,1,3,4,5 - default 3 = LAN AF/IF)
 *   chan=L        (L or R - default L)
 *   mode=if12     (if12 = 12 kHz IF @ 48 kHz, base24 = direct 24 kHz baseband)
 *   invert=0      (0 or 1 - invert 4FSK polarity)
 *   slot=0        (0 = both TS1+TS2, 1 = TS1 only, 2 = TS2 only)
 *   audio=1       (1 = speaker output on SSIF3 TX, 0 = text decode only)
 *
 * SPDX-License-Identifier: MIT (app wrapper); DMR L2/demod & AMBE+2 retain
 * their original Open705 / VA3BPF headers.
 */
#include "icap.h"
#include "ic9700_audio.h"
#include "mini_libc.h"
#include "dmr_demod.h"
#include "dmr_l2.h"
#include "ambe.h"

/* ---- configuration ---- */
typedef struct {
    int ssif_idx;   /* IC9700_CH_SSIF* */
    int chan_r;     /* 0 = L, 1 = R */
    int mode_base;  /* 0 = if12 @ 48k, 1 = base24 */
    int invert;     /* 0 or 1 */
    int slot_mask;  /* 0 = both, 1 = TS1, 2 = TS2 */
    int audio_en;   /* 1 = push 8 kHz PCM to SSIF3 TX */
} dmr_cfg_t;

static dmr_cfg_t g_cfg;

static int parse_int(const char *s) {
    int neg = 0, v = 0;
    if (*s == '-') { neg = 1; s++; }
    while (*s >= '0' && *s <= '9') { v = v * 10 + (*s - '0'); s++; }
    return neg ? -v : v;
}

static int starts_with(const char *s, const char *p) {
    while (*p) {
        if (*s++ != *p++) return 0;
    }
    return 1;
}

static void load_cfg(void) {
    g_cfg.ssif_idx  = IC9700_CH_SSIF3;
    g_cfg.chan_r    = 0;
    g_cfg.mode_base = 0;
    g_cfg.invert    = 0;
    g_cfg.slot_mask = 0;
    g_cfg.audio_en  = 1;

    int fd = icap_open("DMR.CFG", ICAP_O_READ);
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

        if (starts_with(line, "ssif=")) {
            int s = parse_int(line + 5);
            if      (s == 0) g_cfg.ssif_idx = IC9700_CH_SSIF0;
            else if (s == 1) g_cfg.ssif_idx = IC9700_CH_SSIF1;
            else if (s == 3) g_cfg.ssif_idx = IC9700_CH_SSIF3;
            else if (s == 4) g_cfg.ssif_idx = IC9700_CH_SSIF4;
            else if (s == 5) g_cfg.ssif_idx = IC9700_CH_SSIF5;
        } else if (starts_with(line, "chan=")) {
            g_cfg.chan_r = (line[5] == 'R' || line[5] == 'r') ? 1 : 0;
        } else if (starts_with(line, "mode=")) {
            g_cfg.mode_base = starts_with(line + 5, "base") ? 1 : 0;
        } else if (starts_with(line, "invert=")) {
            g_cfg.invert = parse_int(line + 7) ? 1 : 0;
        } else if (starts_with(line, "slot=")) {
            int sl = parse_int(line + 5);
            if (sl >= 0 && sl <= 2) g_cfg.slot_mask = sl;
        } else if (starts_with(line, "audio=")) {
            g_cfg.audio_en = parse_int(line + 6) ? 1 : 0;
        }
    }
}

/* ---- 8 kHz speaker PCM FIFO (feeds 12 samples/1.5 ms to SSIF3 TX) ---- */
#define PCM_FIFO_SIZE 1024u /* power of 2, 128 ms @ 8 kHz */
static int16_t  g_pcm[PCM_FIFO_SIZE];
static uint32_t g_pcm_wr, g_pcm_rd;

static void pcm_push(const int16_t *samples, int n) {
    for (int i = 0; i < n; i++) {
        uint32_t next = (g_pcm_wr + 1u) & (PCM_FIFO_SIZE - 1u);
        if (next == g_pcm_rd) g_pcm_rd = (g_pcm_rd + 1u) & (PCM_FIFO_SIZE - 1u);
        g_pcm[g_pcm_wr] = samples[i];
        g_pcm_wr = next;
    }
}

static void pcm_drain_to_spk(void) {
    if (!g_cfg.audio_en) return;
    while (((g_pcm_wr - g_pcm_rd) & (PCM_FIFO_SIZE - 1u)) >= 12u) {
        if (ic9700_spk_free() == 0u) break;
        int16_t blk[12];
        for (int i = 0; i < 12; i++) {
            blk[i] = g_pcm[g_pcm_rd];
            g_pcm_rd = (g_pcm_rd + 1u) & (PCM_FIFO_SIZE - 1u);
        }
        ic9700_spk_push12(blk);
    }
}

/* ---- DMR decoder state ---- */
static dmr_demod    g_demod;
static ambe_decoder g_ambe;
static dmr_emb_lc   g_emb_lc[2];
static if12_demod_t g_if12;

static uint32_t g_syncs, g_voice_frames, g_hdrs;
static uint8_t  g_cc;
static uint8_t  g_ts;          /* 1 or 2 */
static uint8_t  g_flco;
static uint32_t g_src, g_dst;
static uint32_t g_last_call_src, g_last_call_dst;
static uint32_t g_last_voice_tick;
static int      g_ui_dirty;

static void emit_call_line(void) {
    if (g_src == 0 && g_dst == 0) return;
    if (g_src == g_last_call_src && g_dst == g_last_call_dst) return;
    g_last_call_src = g_src;
    g_last_call_dst = g_dst;

    char msg[64];
    const char *kind = (g_flco == DMR_FLCO_UNIT) ? "PRIV" : "TG";
    mini_snprintf(msg, sizeof(msg), "DMR CC%u TS%u %s:%u SRC:%u",
                  (uint32_t)g_cc, (uint32_t)g_ts, kind, g_dst, g_src);
    icap_decode_out(msg);
    g_ui_dirty = 1;
}

static void on_dmr_burst(void *ctx, const dmr_burst_t *b) {
    (void)ctx;
    uint8_t ts = 1;
    uint8_t at = 0, tc = 0, tact_lcss = 0;
    if (dmr_tact(b->cach, &at, &tc, &tact_lcss)) {
        ts = (uint8_t)(tc + 1); /* 1 or 2 */
    }
    if (g_cfg.slot_mask != 0 && ts != (uint8_t)g_cfg.slot_mask) {
        return;
    }

    if (b->sync != DMR_SYNC_NONE) {
        g_syncs++;
        g_ui_dirty = 1;
    }

    int slot_idx = (ts == 2) ? 1 : 0;

    if (DMR_SYNC_IS_DATA(b->sync)) {
        uint8_t cc = 0, dt = 0;
        if (dmr_slot_type(b->bits, &cc, &dt)) {
            g_cc = cc;
            g_ts = ts;
            if (dt == DMR_DT_VOICE_LC_HEADER || dt == DMR_DT_TERMINATOR_LC) {
                uint8_t lc12[12];
                if (dmr_bptc196(b->bits, lc12)) {
                    uint32_t mask = (dt == DMR_DT_VOICE_LC_HEADER)
                                  ? DMR_MASK_VOICE_LC_HEADER
                                  : DMR_MASK_TERMINATOR_LC;
                    if (dmr_full_lc_check(lc12, mask)) {
                        dmr_lc_t lc;
                        dmr_lc_parse(lc12, &lc);
                        if (dt == DMR_DT_VOICE_LC_HEADER) {
                            g_hdrs++;
                            g_flco = lc.flco;
                            g_dst  = lc.dst;
                            g_src  = lc.src;
                            dmr_emb_lc_reset(&g_emb_lc[slot_idx]);
                            emit_call_line();
                        } else {
                            g_last_call_src = 0;
                            g_last_call_dst = 0;
                            g_ui_dirty = 1;
                        }
                    }
                }
            }
        }
        return;
    }

    /* Voice burst: either voice SYNC (burst A) or continuation burst (B..F) */
    if (DMR_SYNC_IS_VOICE(b->sync) || (b->sync == DMR_SYNC_NONE && b->since_sync <= 5)) {
        g_ts = ts;
        if (b->sync == DMR_SYNC_NONE) {
            uint8_t cc = 0, pi = 0, lcss = 0;
            if (dmr_emb(b->bits, &cc, &pi, &lcss)) {
                g_cc = cc;
                uint8_t frag[4], lc9[9];
                dmr_embedded(b->bits, frag);
                if (dmr_emb_lc_add(&g_emb_lc[slot_idx], lcss, frag, lc9)) {
                    dmr_lc_t lc;
                    dmr_lc_parse(lc9, &lc);
                    g_flco = lc.flco;
                    g_dst  = lc.dst;
                    g_src  = lc.src;
                    emit_call_line();
                }
            }
        } else {
            dmr_emb_lc_reset(&g_emb_lc[slot_idx]);
        }

        uint8_t ambe_fr[3][DMR_AMBE_BYTES];
        dmr_voice_frames(b->bits, ambe_fr);
        for (int f = 0; f < 3; f++) {
            int16_t pcm[AMBE_N];
            int kind = ambe_dec_frame(&g_ambe, ambe_fr[f], pcm);
            if (kind == 'V' || kind == 'R' || kind == 'T') {
                pcm_push(pcm, AMBE_N);
                g_voice_frames++;
                g_last_voice_tick = icap_ticks();
            }
        }
        g_ui_dirty = 1;
    }
}

static void refresh_ui(uint32_t dma_blks, int32_t peak) {
    char line[64];
    struct icap_radio rs;
    memset(&rs, 0, sizeof(rs));
    icap_radio_state(&rs);

    mini_snprintf(line, sizeof(line), "DMR RX v1.0 (IC-9700 F4JGF)");
    icap_set_line(0, line);

    mini_snprintf(line, sizeof(line), "F:%u.%03u MHz  %s %c %s",
                  rs.freq_hz / 1000000u, (rs.freq_hz / 1000u) % 1000u,
                  ic9700_ssif_rx_channels[g_cfg.ssif_idx].name,
                  g_cfg.chan_r ? 'R' : 'L',
                  g_cfg.mode_base ? "B24" : "IF12");
    icap_set_line(1, line);

    mini_snprintf(line, sizeof(line), "DMA:%u  PK:%d  HP:%s",
                  dma_blks, peak, g_cfg.audio_en ? "ON" : "OFF");
    icap_set_line(2, line);

    mini_snprintf(line, sizeof(line), "SYNC:%u  HDR:%u  VOIX:%u",
                  g_syncs, g_hdrs, g_voice_frames);
    icap_set_line(3, line);

    if (g_src || g_dst) {
        mini_snprintf(line, sizeof(line), "CC:%u  TS:%u  %s:%u",
                      (uint32_t)g_cc, (uint32_t)g_ts,
                      (g_flco == DMR_FLCO_UNIT) ? "PRIV" : "TG", g_dst);
        icap_set_line(4, line);
        mini_snprintf(line, sizeof(line), "SRC ID: %u", g_src);
        icap_set_line(5, line);
    } else {
        icap_set_line(4, "En attente signal DMR...");
        icap_set_line(5, "Menu: LAN AF/IF Output = IF");
    }

    int active = (g_voice_frames > 0 && (uint32_t)(icap_ticks() - g_last_voice_tick) < 1200u);
    icap_set_line(6, active ? ">>> VOIX EN COURS <<<" : "Pret (reglages: DMR.CFG)");
    icap_set_line(7, "EXIT pour masquer / STOP arret");
}

int app_main(const struct icap_svc *svc) {
    icap_use(svc);
    icap_clear();
    load_cfg();

    if (!icap_is_ic9700()) {
        icap_set_line(0, "DMR.APP: IC-9700 uniquement!");
        while (!icap_should_stop()) icap_sleep_ms(100);
        return 0;
    }

    g_pcm_wr = g_pcm_rd = 0;
    g_syncs = g_voice_frames = g_hdrs = 0;
    g_cc = 0; g_ts = 1; g_flco = 0;
    g_src = g_dst = g_last_call_src = g_last_call_dst = 0;
    g_last_voice_tick = 0;
    g_ui_dirty = 1;

    if12_demod_init(&g_if12, g_cfg.invert);
    dmr_demod_init(&g_demod, on_dmr_burst, (void *)0);
    ambe_dec_init(&g_ambe);
    dmr_emb_lc_reset(&g_emb_lc[0]);
    dmr_emb_lc_reset(&g_emb_lc[1]);

    int prev_half = ic9700_rx_half(g_cfg.ssif_idx);
    uint32_t dma_blks = 0;
    int32_t  peak = 0;
    uint32_t last_ui = icap_ticks();

    refresh_ui(0, 0);

    while (!icap_should_stop()) {
        pcm_drain_to_spk();

        int cur_half = ic9700_rx_half(g_cfg.ssif_idx);
        if (cur_half >= 0 && cur_half != prev_half) {
            prev_half = cur_half;
            dma_blks++;

            const volatile int32_t *dma = ic9700_rx_buf(g_cfg.ssif_idx, cur_half);
            int16_t raw48[IC9700_HALF_FRAMES];
            int16_t disc24[36];
            int lane = g_cfg.chan_r ? 1 : 0;

            for (int i = 0; i < (int)IC9700_HALF_FRAMES; i++) {
                int16_t s = (int16_t)(dma[2 * i + lane] >> 16);
                raw48[i] = s;
                int32_t a = s < 0 ? -s : s;
                if (a > peak) peak = a;
            }

            if (g_cfg.mode_base) {
                /* Direct 24 kHz baseband (2:1 average) */
                for (int k = 0; k < 36; k++) {
                    int32_t v = ((int32_t)raw48[2 * k] + (int32_t)raw48[2 * k + 1]) >> 1;
                    disc24[k] = (int16_t)(g_cfg.invert ? -v : v);
                }
            } else {
                if12_demod_block72(&g_if12, raw48, disc24);
            }

            dmr_demod_samples(&g_demod, disc24, 36);
            pcm_drain_to_spk();
        }

        uint32_t now = icap_ticks();
        if (g_ui_dirty || (uint32_t)(now - last_ui) >= 500u) {
            refresh_ui(dma_blks, peak);
            peak = 0;
            g_ui_dirty = 0;
            last_ui = now;
        }

        icap_yield();
    }

    return 0;
}
