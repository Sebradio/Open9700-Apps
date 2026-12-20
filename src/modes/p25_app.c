/*
 * p25_app.c - APCO P25 Phase 1 (C4FM) + IMBE Voice Receiver ICAP App v1.1 for IC-9700
 *
 * Verified 6 kHz IF @ 24 kHz (SSIF3_RX) -> p25_demod (auto-polarity) -> p25_rx -> IMBE -> SSIF3_TX HP.
 *
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"
#include "ic9700_audio.h"
#include "mini_libc.h"
#include "p25_demod.h"
#include "p25_frame.h"
#include "imbe.h"

typedef struct {
    p25_demod     demod;
    p25_rx        rx;
    imbe_decoder  imbe;
    if6_demod_t   if6;
    dv_pcm_fifo_t pcm;
    dv_cfg_t      cfg;
    uint32_t      frames, voice_frames;
    uint16_t      nac, tgid;
    uint32_t      src, last_src, last_tgid;
    int           ldu_played;
    uint32_t      last_voice_tick;
    int           ui_dirty;
} p25_state_t;

static p25_state_t *S;

static void emit_call(void) {
    if (S->src == 0 && S->tgid == 0) return;
    if (S->src == S->last_src && S->tgid == S->last_tgid) return;
    S->last_src = S->src;
    S->last_tgid = S->tgid;
    char msg[64];
    mini_snprintf(msg, sizeof(msg), "P25 NAC:%03x TG:%u SRC:%u",
                  (uint32_t)S->nac, (uint32_t)S->tgid, S->src);
    icap_decode_out(msg);
    S->ui_dirty = 1;
}

static void on_p25_dibit(void *ctx, int dibit) {
    (void)ctx;
    if (dibit == P25_DEMOD_LOST) {
        p25_rx_init(&S->rx, P25_NAC_ANY);
        S->ldu_played = 0;
        S->last_src = S->last_tgid = 0;
        S->ui_dirty = 1;
        return;
    }
    int duid = p25_rx_dibit(&S->rx, (uint8_t)dibit);

    /* Stream IMBE voice frames as soon as each 20 ms frame finishes inside LDU1/LDU2 */
    int avail = p25_rx_ldu_frames(&S->rx);
    if (avail > 0) {
        while (S->ldu_played < avail && S->ldu_played < 9) {
            uint8_t f18[18];
            int16_t pcm[IMBE_N];
            p25_rx_ldu_frame(&S->rx, S->ldu_played++, f18);
            int kind = imbe_dec_frame(&S->imbe, f18, pcm);
            if (kind == 'V' || kind == 'R') {
                dv_pcm_push(&S->pcm, pcm, IMBE_N);
                S->voice_frames++;
                S->last_voice_tick = icap_ticks();
            }
        }
    } else if (avail < 0) {
        S->ldu_played = 0;
    }

    if (duid >= 0) {
        S->frames++;
        S->nac = S->rx.frame.nac;
        if (duid == P25_DUID_HDU) {
            S->tgid = S->rx.frame.tgid;
            emit_call();
        } else if (duid == P25_DUID_LDU1 && S->rx.frame.lc.ok) {
            S->tgid = S->rx.frame.lc.tgid;
            S->src  = S->rx.frame.lc.src;
            emit_call();
        } else if (duid == P25_DUID_TDU || duid == P25_DUID_TDULC) {
            S->last_src = S->last_tgid = 0;
        }
        S->ldu_played = 0;
        S->ui_dirty = 1;
    }
}

static void refresh_ui(uint32_t dma_blks, int32_t peak) {
    char line[64];
    struct icap_radio rs;
    memset(&rs, 0, sizeof(rs));
    icap_radio_state(&rs);

    icap_set_line(0, "P25 Ph1 RX v1.1 (IC-9700)");
    mini_snprintf(line, sizeof(line), "F:%u.%03u MHz %s %s",
                  rs.freq_hz / 1000000u, (rs.freq_hz / 1000u) % 1000u,
                  ic9700_ssif_rx_channels[S->cfg.ssif_idx].name,
                  S->cfg.mode_base ? "B24" : "IF6k");
    icap_set_line(1, line);
    mini_snprintf(line, sizeof(line), "DMA:%u PK:%d HP:%s", dma_blks, peak, S->cfg.audio_en ? "ON" : "OFF");
    icap_set_line(2, line);
    mini_snprintf(line, sizeof(line), "SYNC:%u DUID:%u VOIX:%u", S->demod.syncs, S->frames, S->voice_frames);
    icap_set_line(3, line);

    if (S->nac || S->tgid || S->src) {
        mini_snprintf(line, sizeof(line), "NAC:%03x  TG:%u", (uint32_t)S->nac, (uint32_t)S->tgid);
        icap_set_line(4, line);
        mini_snprintf(line, sizeof(line), "SRC ID: %u", S->src);
        icap_set_line(5, line);
    } else {
        icap_set_line(4, "Attente signal P25 (FM)...");
        icap_set_line(5, "Menu: LAN AF/IF=IF, NR=OFF");
    }
    int active = (S->voice_frames > 0 && (uint32_t)(icap_ticks() - S->last_voice_tick) < 1200u);
    icap_set_line(6, active ? ">>> VOIX P25 EN COURS <<<" : "Pret (P25.CFG)");
    icap_set_line(7, "EXIT masquer / STOP arret");
}

int app_main(const struct icap_svc *svc) {
    icap_use(svc);
    icap_clear();

    if (!icap_is_ic9700() || icap_heap_size() < sizeof(p25_state_t)) {
        icap_set_line(0, "P25.APP: IC-9700/heap requis!");
        while (!icap_should_stop()) icap_sleep_ms(100);
        return 0;
    }

    S = (p25_state_t *)icap_heap();
    memset(S, 0, sizeof(*S));
    dv_load_cfg("P25.CFG", &S->cfg);
    dv_pcm_init(&S->pcm);
    if6_demod_init(&S->if6, S->cfg.invert);
    p25_demod_init(&S->demod, on_p25_dibit, (void *)0);
    p25_rx_init(&S->rx, P25_NAC_ANY);
    imbe_dec_init(&S->imbe);
    S->ui_dirty = 1;

    int prev_half = ic9700_rx_half(S->cfg.ssif_idx);
    uint32_t dma_blks = 0;
    int32_t peak = 0;
    uint32_t last_ui = icap_ticks();

    refresh_ui(0, 0);

    while (!icap_should_stop()) {
        dv_pcm_drain(&S->pcm, S->cfg.audio_en);
        int cur_half = ic9700_rx_half(S->cfg.ssif_idx);
        if (cur_half >= 0 && cur_half != prev_half) {
            prev_half = cur_half;
            dma_blks++;
            const volatile int32_t *dma = ic9700_rx_buf(S->cfg.ssif_idx, cur_half);
            int16_t raw24[IC9700_HALF_24K], disc24[IC9700_HALF_24K];
            int32_t pk = ic9700_extract_24k(dma, S->cfg.chan_r ? 1 : 0, raw24);
            if (pk > peak) peak = pk;
            if (S->cfg.mode_base) {
                for (int k = 0; k < 36; k++) disc24[k] = (int16_t)(S->cfg.invert ? -raw24[k] : raw24[k]);
            } else {
                if6_demod_block36(&S->if6, raw24, disc24);
            }
            p25_demod_samples(&S->demod, disc24, 36);
            dv_pcm_drain(&S->pcm, S->cfg.audio_en);
        }
        uint32_t now = icap_ticks();
        if (S->ui_dirty || (uint32_t)(now - last_ui) >= 500u) {
            refresh_ui(dma_blks, peak);
            peak = 0;
            S->ui_dirty = 0;
            last_ui = now;
        }
        icap_yield();
    }
    return 0;
}
