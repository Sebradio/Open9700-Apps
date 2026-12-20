/*
 * dmr_app.c - DMR 4FSK + AMBE+2 Voice Receiver ICAP App v1.1 for IC-9700
 *
 * Uses verified 6 kHz IF @ 24 kHz on SSIF3_RX (LAN AF/IF = IF) and pushes
 * decoded 8 kHz AMBE+2 speech directly to SSIF3_TX speaker ring (0x204AD840).
 * All large buffers live in icap_heap() (244 KiB) so DMR.APP stays ~50 KiB
 * inside the 84 KiB IC-9700 app window.
 *
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"
#include "ic9700_audio.h"
#include "mini_libc.h"
#include "dmr_demod.h"
#include "dmr_l2.h"
#include "ambe.h"

typedef struct {
    dmr_demod     demod;
    ambe_decoder  ambe;
    dmr_emb_lc    emb_lc[2];
    if6_demod_t   if6;
    dv_pcm_fifo_t pcm;
    dv_cfg_t      cfg;
    uint32_t      syncs, voice_frames, hdrs;
    uint8_t       cc, ts, flco;
    uint32_t      src, dst, last_call_src, last_call_dst;
    uint32_t      last_voice_tick;
    int           ui_dirty;
} dmr_state_t;

static dmr_state_t *S;

static void emit_call_line(void) {
    if (S->src == 0 && S->dst == 0) return;
    if (S->src == S->last_call_src && S->dst == S->last_call_dst) return;
    S->last_call_src = S->src;
    S->last_call_dst = S->dst;

    char msg[64];
    const char *kind = (S->flco == DMR_FLCO_UNIT) ? "PRIV" : "TG";
    mini_snprintf(msg, sizeof(msg), "DMR CC%u TS%u %s:%u SRC:%u",
                  (uint32_t)S->cc, (uint32_t)S->ts, kind, S->dst, S->src);
    icap_decode_out(msg);
    S->ui_dirty = 1;
}

static void on_dmr_burst(void *ctx, const dmr_burst_t *b) {
    (void)ctx;
    uint8_t ts = 1, at = 0, tc = 0, tact_lcss = 0;
    if (dmr_tact(b->cach, &at, &tc, &tact_lcss)) ts = (uint8_t)(tc + 1);
    if (S->cfg.slot_mask != 0 && ts != (uint8_t)S->cfg.slot_mask) return;

    if (b->sync != DMR_SYNC_NONE) {
        S->syncs++;
        S->ui_dirty = 1;
    }

    int slot_idx = (ts == 2) ? 1 : 0;

    if (DMR_SYNC_IS_DATA(b->sync)) {
        uint8_t cc = 0, dt = 0;
        if (dmr_slot_type(b->bits, &cc, &dt)) {
            S->cc = cc; S->ts = ts;
            if (dt == DMR_DT_VOICE_LC_HEADER || dt == DMR_DT_TERMINATOR_LC) {
                uint8_t lc12[12];
                if (dmr_bptc196(b->bits, lc12)) {
                    uint32_t mask = (dt == DMR_DT_VOICE_LC_HEADER)
                                  ? DMR_MASK_VOICE_LC_HEADER : DMR_MASK_TERMINATOR_LC;
                    if (dmr_full_lc_check(lc12, mask)) {
                        dmr_lc_t lc;
                        dmr_lc_parse(lc12, &lc);
                        if (dt == DMR_DT_VOICE_LC_HEADER) {
                            S->hdrs++;
                            S->flco = lc.flco; S->dst = lc.dst; S->src = lc.src;
                            dmr_emb_lc_reset(&S->emb_lc[slot_idx]);
                            emit_call_line();
                        } else {
                            S->last_call_src = S->last_call_dst = 0;
                            S->ui_dirty = 1;
                        }
                    }
                }
            }
        }
        return;
    }

    if (DMR_SYNC_IS_VOICE(b->sync) || (b->sync == DMR_SYNC_NONE && b->since_sync <= 5)) {
        S->ts = ts;
        if (b->sync == DMR_SYNC_NONE) {
            uint8_t cc = 0, pi = 0, lcss = 0;
            if (dmr_emb(b->bits, &cc, &pi, &lcss)) {
                S->cc = cc;
                uint8_t frag[4], lc9[9];
                dmr_embedded(b->bits, frag);
                if (dmr_emb_lc_add(&S->emb_lc[slot_idx], lcss, frag, lc9)) {
                    dmr_lc_t lc;
                    dmr_lc_parse(lc9, &lc);
                    S->flco = lc.flco; S->dst = lc.dst; S->src = lc.src;
                    emit_call_line();
                }
            }
        } else {
            dmr_emb_lc_reset(&S->emb_lc[slot_idx]);
        }

        uint8_t ambe_fr[3][DMR_AMBE_BYTES];
        dmr_voice_frames(b->bits, ambe_fr);
        for (int f = 0; f < 3; f++) {
            int16_t pcm[AMBE_N];
            int kind = ambe_dec_frame(&S->ambe, ambe_fr[f], pcm);
            if (kind == 'V' || kind == 'R' || kind == 'T') {
                dv_pcm_push(&S->pcm, pcm, AMBE_N);
                S->voice_frames++;
                S->last_voice_tick = icap_ticks();
            }
        }
        S->ui_dirty = 1;
    }
}

static void refresh_ui(uint32_t dma_blks, int32_t peak) {
    char line[64];
    struct icap_radio rs;
    memset(&rs, 0, sizeof(rs));
    icap_radio_state(&rs);

    icap_set_line(0, "DMR RX v1.1 (IC-9700 F4JGF)");
    mini_snprintf(line, sizeof(line), "F:%u.%03u MHz %s %s",
                  rs.freq_hz / 1000000u, (rs.freq_hz / 1000u) % 1000u,
                  ic9700_ssif_rx_channels[S->cfg.ssif_idx].name,
                  S->cfg.mode_base ? "B24" : "IF6k");
    icap_set_line(1, line);
    mini_snprintf(line, sizeof(line), "DMA:%u PK:%d HP:%s INV:%d",
                  dma_blks, peak, S->cfg.audio_en ? "ON" : "OFF", S->cfg.invert);
    icap_set_line(2, line);
    mini_snprintf(line, sizeof(line), "SYNC:%u HDR:%u VOIX:%u",
                  S->syncs, S->hdrs, S->voice_frames);
    icap_set_line(3, line);

    if (S->src || S->dst) {
        mini_snprintf(line, sizeof(line), "CC:%u TS:%u %s:%u",
                      (uint32_t)S->cc, (uint32_t)S->ts,
                      (S->flco == DMR_FLCO_UNIT) ? "PRIV" : "TG", S->dst);
        icap_set_line(4, line);
        mini_snprintf(line, sizeof(line), "SRC ID: %u", S->src);
        icap_set_line(5, line);
    } else {
        icap_set_line(4, "Attente signal DMR (FM)...");
        icap_set_line(5, "LAN AF/IF=IF, NR=OFF");
    }
    int active = (S->voice_frames > 0 && (uint32_t)(icap_ticks() - S->last_voice_tick) < 1200u);
    icap_set_line(6, active ? ">>> VOIX DMR EN COURS <<<" : "Pret (DMR.CFG)");
    icap_set_line(7, "EXIT masquer / STOP arret");
}

int app_main(const struct icap_svc *svc) {
    icap_use(svc);
    icap_clear();

    if (!icap_is_ic9700()) {
        icap_set_line(0, "DMR.APP: IC-9700 uniquement!");
        while (!icap_should_stop()) icap_sleep_ms(100);
        return 0;
    }
    if (icap_heap_size() < sizeof(dmr_state_t)) {
        icap_set_line(0, "DMR.APP: heap insuffisant!");
        while (!icap_should_stop()) icap_sleep_ms(100);
        return 0;
    }

    S = (dmr_state_t *)icap_heap();
    memset(S, 0, sizeof(*S));
    dv_load_cfg("DMR.CFG", &S->cfg);
    dv_pcm_init(&S->pcm);
    if6_demod_init(&S->if6, S->cfg.invert);
    dmr_demod_init(&S->demod, on_dmr_burst, (void *)0);
    ambe_dec_init(&S->ambe);
    dmr_emb_lc_reset(&S->emb_lc[0]);
    dmr_emb_lc_reset(&S->emb_lc[1]);
    S->ts = 1;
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
            int16_t raw24[IC9700_HALF_24K];
            int16_t disc24[IC9700_HALF_24K];
            int32_t pk = ic9700_extract_24k(dma, S->cfg.chan_r ? 1 : 0, raw24);
            if (pk > peak) peak = pk;

            if (S->cfg.mode_base) {
                for (int k = 0; k < 36; k++)
                    disc24[k] = (int16_t)(S->cfg.invert ? -raw24[k] : raw24[k]);
            } else {
                if6_demod_block36(&S->if6, raw24, disc24);
            }

            dmr_demod_samples(&S->demod, disc24, 36);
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
