/*
 * nxdn_app.c - NXDN48 / NXDN96 + AMBE+2 Voice Receiver ICAP App v1.2 for IC-9700
 *
 * Zero-drop ISR ring tap on SSIF3_RX (0x200E72A0) + 6 kHz IF @ 24 kHz -> nxdn_rx -> AMBE+2 -> HP.
 *
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"
#include "ic9700_audio.h"
#include "mini_libc.h"
#include "nxdn_core.h"
#include "ambe.h"

typedef struct {
    ic9700_isr_ring_t isr_ring;
    nxdn_rx           rx;
    nxdn_sacch_super  sacch;
    ambe_decoder      ambe;
    if6_demod_t       if6;
    dv_pcm_fifo_t     pcm;
    dv_cfg_t          cfg;
    int               isr_ok;
    uint32_t          frames, voice_frames;
    uint8_t           ran, call_type;
    uint16_t          src, dst, last_src, last_dst;
    uint32_t          last_voice_tick;
    int               ui_dirty;
} nxdn_state_t;

static nxdn_state_t *S;

static void emit_call(void) {
    if (S->src == 0 && S->dst == 0) return;
    if (S->src == S->last_src && S->dst == S->last_dst) return;
    S->last_src = S->src;
    S->last_dst = S->dst;
    char msg[64];
    const char *kind = (S->call_type == NXDN_CALL_INDIVIDUAL) ? "PRIV" : "TG";
    mini_snprintf(msg, sizeof(msg), "NXDN%u RAN%u %s:%u SRC:%u",
                  S->cfg.nxdn96 ? 96u : 48u, (uint32_t)S->ran, kind,
                  (uint32_t)S->dst, (uint32_t)S->src);
    icap_decode_out(msg);
    S->ui_dirty = 1;
}

static void handle_l3(const uint8_t *msg, int len) {
    uint8_t type = 0; uint16_t src = 0, dst = 0;
    if (nxdn_msg_call(msg, len, &type, &src, &dst)) {
        if ((msg[0] & 0x3Fu) == NXDN_MSG_TX_REL) {
            S->last_src = S->last_dst = 0;
            S->ui_dirty = 1;
        } else {
            S->call_type = type; S->src = src; S->dst = dst;
            emit_call();
        }
    }
}

static void on_nxdn_frame(void *ctx, const nxdn_frame_t *f) {
    (void)ctx;
    S->frames++;
    if (f->sacch_ok) {
        S->ran = (uint8_t)(f->sacch_sr & 0x3Fu);
        uint8_t l3[9];
        if (nxdn_sacch_add(&S->sacch, f, l3)) handle_l3(l3, 9);
    }
    for (int h = 0; h < 2; h++) {
        if (f->halves & (1u << h)) {
            for (int j = 0; j < 2; j++) {
                int16_t pcm[AMBE_N];
                int kind = ambe_dec_frame(&S->ambe, f->vch[h * 2 + j], pcm);
                if (kind == 'V' || kind == 'R' || kind == 'T') {
                    dv_pcm_push(&S->pcm, pcm, AMBE_N);
                    S->voice_frames++;
                    S->last_voice_tick = icap_ticks();
                }
            }
        } else if (f->facch_ok & (1u << h)) {
            handle_l3(f->facch[h], 10);
        }
    }
    S->ui_dirty = 1;
}

static void refresh_ui(uint32_t blks, uint32_t drops, int32_t peak) {
    char line[64];
    struct icap_radio rs;
    memset(&rs, 0, sizeof(rs));
    icap_radio_state(&rs);

    mini_snprintf(line, sizeof(line), "NXDN%u RX v1.2 (IC-9700 F4JGF)", S->cfg.nxdn96 ? 96u : 48u);
    icap_set_line(0, line);
    mini_snprintf(line, sizeof(line), "F:%u.%03u %s %s",
                  rs.freq_hz / 1000000u, (rs.freq_hz / 1000u) % 1000u,
                  S->isr_ok ? "ISR:OK" : "POLL",
                  S->cfg.mode_base ? "B24" : "IF6k");
    icap_set_line(1, line);
    mini_snprintf(line, sizeof(line), "BLK:%u DRP:%u PK:%d", blks, drops, peak);
    icap_set_line(2, line);
    mini_snprintf(line, sizeof(line), "TRAMES:%u VOIX:%u", S->frames, S->voice_frames);
    icap_set_line(3, line);

    if (S->src || S->dst) {
        mini_snprintf(line, sizeof(line), "RAN:%u %s:%u",
                      (uint32_t)S->ran, (S->call_type == NXDN_CALL_INDIVIDUAL) ? "PRIV" : "TG", (uint32_t)S->dst);
        icap_set_line(4, line);
        mini_snprintf(line, sizeof(line), "SRC ID: %u", (uint32_t)S->src);
        icap_set_line(5, line);
    } else {
        icap_set_line(4, "Attente signal NXDN (FM)...");
        icap_set_line(5, "LAN AF/IF=IF (rate=4800/9600)");
    }
    int active = (S->voice_frames > 0 && (uint32_t)(icap_ticks() - S->last_voice_tick) < 1200u);
    icap_set_line(6, active ? ">>> VOIX NXDN EN COURS <<<" : "Pret (NXDN.CFG)");
    icap_set_line(7, "EXIT masquer / STOP arret");
}

int app_main(const struct icap_svc *svc) {
    icap_use(svc);
    icap_clear();

    if (!icap_is_ic9700() || icap_heap_size() < sizeof(nxdn_state_t)) {
        icap_set_line(0, "NXDN.APP: IC-9700/heap requis!");
        while (!icap_should_stop()) icap_sleep_ms(100);
        return 0;
    }

    S = (nxdn_state_t *)icap_heap();
    memset(S, 0, sizeof(*S));
    dv_load_cfg("NXDN.CFG", &S->cfg);
    int inv = (S->cfg.invert == 1) ? 1 : 0;
    dv_pcm_init(&S->pcm);
    if6_demod_init(&S->if6, inv);
    nxdn_rx_init(&S->rx, on_nxdn_frame, (void *)0, S->cfg.nxdn96 ? true : false);
    S->rx.deemph_q4 = 0;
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
                nxdn_rx_samples(&S->rx, disc24, 36);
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
                nxdn_rx_samples(&S->rx, disc24, 36);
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
