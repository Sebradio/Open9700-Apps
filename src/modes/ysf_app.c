/*
 * ysf_app.c - C4FM / Yaesu System Fusion (YSF) + AMBE+2 Receiver ICAP App v1.2 for IC-9700
 *
 * Zero-drop ISR ring tap on SSIF3_RX (0x200E72A0) + 6 kHz IF @ 24 kHz -> C4FM -> ysf_rx -> AMBE+2 -> HP.
 *
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"
#include "ic9700_audio.h"
#include "mini_libc.h"
#include "p25_demod.h"
#include "ysf_core.h"
#include "ambe.h"

typedef struct {
    ic9700_isr_ring_t isr_ring;
    p25_demod         demod;
    ysf_rx            ysf;
    ambe_decoder      ambe;
    if6_demod_t       if6;
    dv_pcm_fifo_t     pcm;
    dv_cfg_t          cfg;
    int               isr_ok;
    uint32_t          frames, voice_frames;
    uint8_t           dgid, dt;
    char              src[12], dst[12], last_src[12];
    uint32_t          last_voice_tick;
    int               ui_dirty;
} ysf_state_t;

static ysf_state_t *S;

static const p25_demod_sync ysf_sync_def = {
    .word       = YSF_SYNC,
    .n          = YSF_SYNC_DIBITS,
    .hunt_signs = 17,
    .eq_center  = 259,
};

static void emit_call(void) {
    if (!S->src[0]) return;
    if (memcmp(S->src, S->last_src, 11) == 0) return;
    memcpy(S->last_src, S->src, 12);
    char msg[64];
    mini_snprintf(msg, sizeof(msg), "YSF DG%u SRC:%s DST:%s",
                  (uint32_t)S->dgid, S->src, S->dst[0] ? S->dst : "ALL");
    icap_decode_out(msg);
    S->ui_dirty = 1;
}

static void on_ysf_dibit(void *ctx, int dibit) {
    (void)ctx;
    if (dibit == P25_DEMOD_LOST) {
        ysf_rx_reset(&S->ysf);
        S->last_src[0] = '\0';
        S->ui_dirty = 1;
        return;
    }
    ysf_rx_event_t ev = ysf_rx_dibit(&S->ysf, (uint8_t)dibit);
    if (ev == YSF_RX_FICH) {
        S->dgid = S->ysf.fich.sc;
        S->dt   = S->ysf.fich.dt;
        S->ui_dirty = 1;
    } else if (ev == YSF_RX_VOICE || ev == YSF_RX_FRAME) {
        if (ev == YSF_RX_VOICE || (ev == YSF_RX_FRAME && S->ysf.voices > 0)) {
            int j = S->ysf.voice_j;
            if (j >= 0 && j < 5) {
                int16_t pcm[AMBE_N];
                int kind = ambe_dec_frame(&S->ambe, S->ysf.voice[j], pcm);
                if (kind == 'V' || kind == 'R' || kind == 'T') {
                    dv_pcm_push(&S->pcm, pcm, AMBE_N);
                    S->voice_frames++;
                    S->last_voice_tick = icap_ticks();
                }
            }
        }
        if (ev == YSF_RX_FRAME) {
            S->frames++;
            if (S->ysf.dch_n >= 1 && S->ysf.dch_ok[0]) {
                if (S->ysf.fich.fi == YSF_FI_HC || S->ysf.fich.fi == YSF_FI_TC) {
                    ysf_callsign(&S->ysf.dch[0][0], S->dst);
                    ysf_callsign(&S->ysf.dch[0][10], S->src);
                    if (S->ysf.fich.fi == YSF_FI_HC) emit_call();
                    else S->last_src[0] = '\0';
                } else if (S->ysf.fich.dt == YSF_DT_VD2) {
                    if (S->ysf.fich.fn == 0) ysf_callsign(S->ysf.dch[0], S->dst);
                    else if (S->ysf.fich.fn == 1) { ysf_callsign(S->ysf.dch[0], S->src); emit_call(); }
                } else if (S->ysf.fich.dt == YSF_DT_VD1) {
                    ysf_callsign(&S->ysf.dch[0][0], S->dst);
                    ysf_callsign(&S->ysf.dch[0][10], S->src);
                    emit_call();
                }
            }
            S->ui_dirty = 1;
        }
    } else if (ev == YSF_RX_LOST) {
        S->last_src[0] = '\0';
        S->ui_dirty = 1;
    }
}

static void refresh_ui(uint32_t blks, uint32_t drops, int32_t peak) {
    char line[64];
    struct icap_radio rs;
    memset(&rs, 0, sizeof(rs));
    icap_radio_state(&rs);

    icap_set_line(0, "C4FM / YSF RX v1.2 (IC-9700)");
    mini_snprintf(line, sizeof(line), "F:%u.%03u %s %s",
                  rs.freq_hz / 1000000u, (rs.freq_hz / 1000u) % 1000u,
                  S->isr_ok ? "ISR:OK" : "POLL",
                  S->cfg.mode_base ? "B24" : "IF6k");
    icap_set_line(1, line);
    mini_snprintf(line, sizeof(line), "BLK:%u DRP:%u PK:%d", blks, drops, peak);
    icap_set_line(2, line);
    mini_snprintf(line, sizeof(line), "SYNC:%u TRAMES:%u VOIX:%u", S->demod.syncs, S->frames, S->voice_frames);
    icap_set_line(3, line);

    if (S->src[0]) {
        mini_snprintf(line, sizeof(line), "SRC: %s  DG-ID:%u", S->src, (uint32_t)S->dgid);
        icap_set_line(4, line);
        mini_snprintf(line, sizeof(line), "DST: %s", S->dst[0] ? S->dst : "ALL");
        icap_set_line(5, line);
    } else {
        icap_set_line(4, "Attente signal C4FM / YSF...");
        icap_set_line(5, "Menu: LAN AF/IF=IF, NR=OFF");
    }
    int active = (S->voice_frames > 0 && (uint32_t)(icap_ticks() - S->last_voice_tick) < 1200u);
    icap_set_line(6, active ? ">>> VOIX C4FM EN COURS <<<" : "Pret (YSF.CFG)");
    icap_set_line(7, "EXIT masquer / STOP arret");
}

int app_main(const struct icap_svc *svc) {
    icap_use(svc);
    icap_clear();

    if (!icap_is_ic9700() || icap_heap_size() < sizeof(ysf_state_t)) {
        icap_set_line(0, "YSF.APP: IC-9700/heap requis!");
        while (!icap_should_stop()) icap_sleep_ms(100);
        return 0;
    }

    S = (ysf_state_t *)icap_heap();
    memset(S, 0, sizeof(*S));
    dv_load_cfg("YSF.CFG", &S->cfg);
    int inv = (S->cfg.invert == 1) ? 1 : 0;
    dv_pcm_init(&S->pcm);
    if6_demod_init(&S->if6, inv);
    p25_demod_init_sync(&S->demod, on_ysf_dibit, (void *)0, &ysf_sync_def);
    ysf_rx_init(&S->ysf);
    ambe_dec_init(&S->ambe);
    S->ui_dirty = 1;

    if (S->cfg.ssif_idx == IC9700_CH_SSIF3) {
        S->isr_ok = ic9700_isr_tap_install(&S->isr_ring, S->cfg.chan_r);
    }

    int prev_half = ic9700_rx_half(S->cfg.ssif_idx);
    uint32_t poll_blks = 0;
    int32_t peak = 0;
    uint32_t last_ui = icap_ticks();

    refresh_ui(0, 0, 0);

    while (!icap_should_stop()) {
        dv_pcm_drain(&S->pcm, S->cfg.audio_en);
        int16_t raw24[IC9700_HALF_24K], disc24[IC9700_HALF_24K];
        int got = 0;
        if (S->isr_ok) {
            for (int n = 0; n < 8 && ic9700_isr_ring_pop36(&S->isr_ring, raw24, &peak); n++) {
                got = 1;
                if (S->cfg.mode_base) {
                    for (int k = 0; k < 36; k++) disc24[k] = (int16_t)(inv ? -raw24[k] : raw24[k]);
                } else {
                    if6_demod_block36(&S->if6, raw24, disc24);
                }
                p25_demod_samples(&S->demod, disc24, 36);
                dv_pcm_drain(&S->pcm, S->cfg.audio_en);
            }
        } else {
            int cur_half = ic9700_rx_half(S->cfg.ssif_idx);
            if (cur_half >= 0 && cur_half != prev_half) {
                prev_half = cur_half; poll_blks++; got = 1;
                const volatile int32_t *dma = ic9700_rx_buf(S->cfg.ssif_idx, cur_half);
                int32_t pk = ic9700_extract_24k(dma, S->cfg.chan_r ? 1 : 0, raw24);
                if (pk > peak) peak = pk;
                if (S->cfg.mode_base) {
                    for (int k = 0; k < 36; k++) disc24[k] = (int16_t)(inv ? -raw24[k] : raw24[k]);
                } else {
                    if6_demod_block36(&S->if6, raw24, disc24);
                }
                p25_demod_samples(&S->demod, disc24, 36);
                dv_pcm_drain(&S->pcm, S->cfg.audio_en);
            }
        }
        uint32_t now = icap_ticks();
        if (S->ui_dirty || (uint32_t)(now - last_ui) >= 500u) {
            refresh_ui(S->isr_ok ? S->isr_ring.blocks : poll_blks,
                       S->isr_ok ? S->isr_ring.drops : 0u, peak);
            peak = 0; S->ui_dirty = 0; last_ui = now;
        }
        if (!got) icap_yield();
    }
    if (S->isr_ok) ic9700_isr_tap_uninstall();
    return 0;
}
