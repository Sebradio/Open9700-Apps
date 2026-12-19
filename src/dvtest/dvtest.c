/*
 * dvtest.c - IC-9700 48 kHz SSIF RX + 8 kHz Speaker TX Diagnostic ICAP App
 *
 * Writes DVTEST.LOG (and optionally a short raw 48 kHz snippet DVRAW.BIN)
 * into \IC-9700\Apps\ on the SD card so the user can return DVTEST.LOG.
 *
 * Zero flash modification: runs purely as an SD-card ICAP app on
 * IC-9700 E 1.50 + SQ6EMM custom firmware (20261119v14).
 *
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"
#include "ic9700_audio.h"
#include "mini_libc.h"

/* 1000 Hz sine table at 8000 Hz (8 samples/cycle, gentle amplitude) */
static const int16_t sine1k_8k[8] = {
    0, 4242, 6000, 4242, 0, -4242, -6000, -4242
};

static char log_buf[3072];
static int  log_len;

static void log_append(const char *s) {
    while (*s && log_len < (int)sizeof(log_buf) - 1) {
        log_buf[log_len++] = *s++;
    }
    log_buf[log_len] = '\0';
}

static void log_line(const char *s) {
    log_append(s);
    log_append("\r\n");
}

/* Simple integer square root for RMS reporting */
static uint32_t isqrt32(uint32_t x) {
    uint32_t r = 0, b = 1u << 30;
    while (b > x) b >>= 2;
    while (b) {
        if (x >= r + b) { x -= r + b; r = (r >> 1) + b; }
        else r >>= 1;
        b >>= 2;
    }
    return r;
}

typedef struct {
    int32_t  toggles;
    int32_t  peak_l, peak_r;
    uint32_t rms_l, rms_r;
    uint32_t if12_l, if12_r;   /* energy near 12 kHz (fs/4 mixer) */
    uint32_t low_l, low_r;     /* energy near DC..3 kHz */
    int      enabled;
} ssif_probe_t;

/* Probe one 48 kHz SSIF RX DMA channel for ~300 ms */
static void probe_ssif(int ch, ssif_probe_t *out, int16_t *raw_dst, int raw_max_frames, int *raw_got) {
    memset(out, 0, sizeof(*out));
    int prev = ic9700_rx_half(ch);
    if (prev < 0) {
        out->enabled = 0;
        return;
    }
    out->enabled = 1;

    uint64_t sumsq_l = 0, sumsq_r = 0;
    uint64_t if12_acc_l = 0, if12_acc_r = 0;
    uint64_t low_acc_l = 0, low_acc_r = 0;
    uint32_t n_samp = 0;
    uint32_t t0 = icap_ticks();
    int got = 0;

    while ((uint32_t)(icap_ticks() - t0) < 300u && !icap_should_stop()) {
        int cur = ic9700_rx_half(ch);
        if (cur < 0) break;
        if (cur == prev) {
            icap_yield();
            continue;
        }
        prev = cur;
        out->toggles++;

        const volatile int32_t *dma = ic9700_rx_buf(ch, cur);
        /* Compute 12 kHz (fs/4) quadrature energy & low-band energy over this 72-frame block */
        int32_t il_i = 0, il_q = 0, ir_i = 0, ir_q = 0;
        int32_t ll_a = 0, lr_a = 0;

        for (int i = 0; i < (int)IC9700_HALF_FRAMES; i++) {
            int16_t sl = (int16_t)(dma[2 * i]     >> 16);
            int16_t sr = (int16_t)(dma[2 * i + 1] >> 16);
            int32_t al = sl < 0 ? -sl : sl;
            int32_t ar = sr < 0 ? -sr : sr;
            if (al > out->peak_l) out->peak_l = al;
            if (ar > out->peak_r) out->peak_r = ar;
            sumsq_l += (uint64_t)((int32_t)sl * sl);
            sumsq_r += (uint64_t)((int32_t)sr * sr);
            ll_a += sl;
            lr_a += sr;

            switch (i & 3) {
            case 0: il_i += sl; ir_i += sr; break;
            case 1: il_q -= sl; ir_q -= sr; break;
            case 2: il_i -= sl; ir_i -= sr; break;
            case 3: il_q += sl; ir_q += sr; break;
            }

            if (raw_dst && got < raw_max_frames) {
                raw_dst[2 * got]     = sl;
                raw_dst[2 * got + 1] = sr;
                got++;
            }
            n_samp++;
        }
        /* Average magnitudes per 72-sample block */
        if12_acc_l += (uint64_t)((il_i < 0 ? -il_i : il_i) + (il_q < 0 ? -il_q : il_q)) / 72u;
        if12_acc_r += (uint64_t)((ir_i < 0 ? -ir_i : ir_i) + (ir_q < 0 ? -ir_q : ir_q)) / 72u;
        low_acc_l  += (uint64_t)(ll_a < 0 ? -ll_a : ll_a) / 72u;
        low_acc_r  += (uint64_t)(lr_a < 0 ? -lr_a : lr_a) / 72u;

        icap_yield();
    }

    if (n_samp > 0) {
        out->rms_l = isqrt32((uint32_t)(sumsq_l / n_samp));
        out->rms_r = isqrt32((uint32_t)(sumsq_r / n_samp));
    }
    if (out->toggles > 0) {
        out->if12_l = (uint32_t)(if12_acc_l / (uint32_t)out->toggles);
        out->if12_r = (uint32_t)(if12_acc_r / (uint32_t)out->toggles);
        out->low_l  = (uint32_t)(low_acc_l  / (uint32_t)out->toggles);
        out->low_r  = (uint32_t)(low_acc_r  / (uint32_t)out->toggles);
    }
    if (raw_got) *raw_got = got;
}

/* Capture buffer for ~150 ms of 48 kHz stereo (7200 frames = 28.8 KB) */
static int16_t raw_cap[7200 * 2];

int app_main(const struct icap_svc *svc) {
    icap_use(svc);
    icap_clear();
    log_len = 0;
    log_buf[0] = '\0';

    char line[96];
    icap_set_line(0, "DVTEST v1.0 - IC-9700 F4JGF");
    icap_set_line(1, "Diagnostic audio 48k + HP...");

    log_line("=== DVTEST v1.0 (IC-9700 Digital Apps by F4JGF) ===");

    struct icap_radio rs;
    struct icap_meminfo mi;
    memset(&rs, 0, sizeof(rs));
    memset(&mi, 0, sizeof(mi));
    icap_radio_state(&rs);
    icap_mem_info(&mi);

    mini_snprintf(line, sizeof(line), "RADIO=0x%x FW=0x%x ABI=%u AUDIO_RATE=%d",
                  icap_radio_id(), icap_fw_build(), svc->abi_version, icap_audio_rate());
    log_line(line);

    mini_snprintf(line, sizeof(line), "FREQ_MAIN=%u FREQ_SUB=%u MODE=%u TX=%u",
                  rs.freq_hz, rs.sub_freq_hz, (uint32_t)rs.mode, (uint32_t)rs.is_tx);
    log_line(line);

    mini_snprintf(line, sizeof(line), "MEM app=0x%x..0x%x free=%u heap=%u",
                  mi.app_base, mi.app_limit,
                  (uint32_t)(mi.free_hi - mi.free_lo), icap_heap_size());
    log_line(line);

    int raw_got = 0;
    int best_ch = IC9700_CH_SSIF3;
    if (!icap_is_ic9700()) {
        icap_set_line(2, "ERREUR: IC-9700 requis!");
        log_line("ERROR: Not an IC-9700");
        goto save_and_wait;
    }

    /* 1. Test HP speaker injection via SSIF3 TX (0x204AD840) */
    icap_set_line(2, "1/3 Test bip haut-parleur...");
    ic9700_spk_ring_t *spk = ic9700_spk_ring();
    uint32_t rd_before = spk->rd;
    uint32_t wr_before = spk->wr;
    uint32_t pushed = 0, rd_moves = 0, last_rd = rd_before;
    uint32_t t0 = icap_ticks();
    int ph = 0;

    while ((uint32_t)(icap_ticks() - t0) < 500u && !icap_should_stop()) {
        int16_t blk[12];
        for (int i = 0; i < 12; i++) blk[i] = sine1k_8k[(ph + i) & 7];
        if (ic9700_spk_push12(blk)) {
            ph = (ph + 12) & 7;
            pushed++;
        }
        uint32_t cur_rd = spk->rd;
        if (cur_rd != last_rd) {
            rd_moves++;
            last_rd = cur_rd;
        }
        icap_yield();
    }
    mini_snprintf(line, sizeof(line), "SPK_SSIF3_TX wr0=%u rd0=%u pushed=%u rd_moves=%u",
                  wr_before, rd_before, pushed, rd_moves);
    log_line(line);
    mini_snprintf(line, sizeof(line), "HP: push=%u dma=%u", pushed, rd_moves);
    icap_set_line(2, line);

    /* 2. Test ICAP 8 kHz standard audio */
    int16_t a8[128];
    int n8 = icap_audio_read(a8, 128);
    int32_t pk8 = 0;
    if (n8 > 0) {
        for (int i = 0; i < n8; i++) {
            int32_t a = a8[i] < 0 ? -a8[i] : a8[i];
            if (a > pk8) pk8 = a;
        }
    }
    mini_snprintf(line, sizeof(line), "ICAP_AUDIO_8K n=%d peak=%d", n8, pk8);
    log_line(line);

    /* 3. Probe all 5 SSIF RX DMA channels @ 48 kHz */
    icap_set_line(3, "2/3 Scan DMA 48 kHz...");
    for (int ch = 0; ch < 5 && !icap_should_stop(); ch++) {
        ssif_probe_t pr;
        int got = 0;
        int16_t *dst = (ch == IC9700_CH_SSIF3) ? raw_cap : (int16_t *)0;
        probe_ssif(ch, &pr, dst, 7200, &got);
        if (ch == IC9700_CH_SSIF3) raw_got = got;

        mini_snprintf(line, sizeof(line),
                      "%s en=%d tog=%d L(pk=%d rms=%u if12=%u) R(pk=%d rms=%u if12=%u)",
                      ic9700_ssif_rx_channels[ch].name,
                      pr.enabled, pr.toggles,
                      pr.peak_l, pr.rms_l, pr.if12_l,
                      pr.peak_r, pr.rms_r, pr.if12_r);
        log_line(line);

        if (ch == IC9700_CH_SSIF3) {
            mini_snprintf(line, sizeof(line), "SSIF3: t=%d pk=%d if12=%u", pr.toggles, pr.peak_l, pr.if12_l);
            icap_set_line(4, line);
        } else if (ch == IC9700_CH_SSIF5) {
            mini_snprintf(line, sizeof(line), "SSIF5: t=%d pk=%d if12=%u", pr.toggles, pr.peak_l, pr.if12_l);
            icap_set_line(5, line);
            if (raw_got == 0 && pr.toggles > 0) best_ch = IC9700_CH_SSIF5;
        }
    }

    /* If SSIF3 had no toggles, capture raw from SSIF5 */
    if (raw_got == 0 && best_ch == IC9700_CH_SSIF5 && !icap_should_stop()) {
        ssif_probe_t pr2;
        probe_ssif(IC9700_CH_SSIF5, &pr2, raw_cap, 7200, &raw_got);
    }

    mini_snprintf(line, sizeof(line), "RAW_CAP ch=%s frames=%d",
                  ic9700_ssif_rx_channels[best_ch].name, raw_got);
    log_line(line);

save_and_wait:
    icap_set_line(6, "3/3 Ecriture DVTEST.LOG...");
    int fd = icap_open("DVTEST.LOG", ICAP_O_WRITE);
    if (fd >= 0) {
        icap_write(fd, log_buf, (uint32_t)log_len);
        icap_close(fd);
    }
    if (raw_got > 0) {
        int rfd = icap_open("DVRAW.BIN", ICAP_O_WRITE);
        if (rfd >= 0) {
            /* Write up to 16 KB (4096 stereo int16 frames = 85 ms @ 48 kHz) */
            int frames = raw_got > 4096 ? 4096 : raw_got;
            icap_write(rfd, raw_cap, (uint32_t)(frames * 4));
            icap_close(rfd);
        }
    }

    icap_set_line(6, fd >= 0 ? "OK! DVTEST.LOG enregistre." : "ERREUR ecriture SD!");
    icap_set_line(7, "Appuyer EXIT puis renvoyer LOG.");

    while (!icap_should_stop()) {
        icap_sleep_ms(100);
    }
    return 0;
}
