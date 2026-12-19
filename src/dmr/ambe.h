/*
 * The AMBE+2 vocoder (DMR's 3600x2450 rate) for the ARM, in single-precision floating point: the encoder and
 * decoder of OpenDMR's dmr-vocoder (py/ambe_encoder.py, py/ambe_analysis.py, py/ambe_decoder.py are the
 * reference), first made for the SHARC and measured there.
 *
 * Frames are 9 bytes, the 72 channel bits MSB first (as a DMR voice burst carries three of them).
 */
#ifndef AMBE_H
#define AMBE_H

#include <stdint.h>

typedef float ambe_real;

#define AMBE_N 160   /* samples a frame, 20 ms at 8 kHz */

/* ---- frame layer (ambe_frame.c) ---- */

/* 49 vocoder bits (one a byte, 0 / 1) -> 9 bytes */
void ambe_encode_frame(const uint8_t d49[49], uint8_t out9[9]);
/* 9 bytes -> 49 vocoder bits; returns the bit errors corrected in C0 + C1 */
int ambe_decode_frame(const uint8_t in9[9], uint8_t d49[49]);
/* b0..b8 <-> 49 bits */
void ambe_unpack_b(const uint8_t d49[49], int b[9]);
void ambe_pack_b(const int b[9], uint8_t d49[49]);
/* D-STAR's AMBE 3600x2400: its own interleave (bytes LSB first) and C1 parity bit, the same Golay codes */
void ambe_dstar_encode_frame(const uint8_t d49[49], uint8_t out9[9]);
int ambe_dstar_decode_frame(const uint8_t in9[9], uint8_t d49[49]);
/* b[0..8] (b0 7 bits, b1 4, b2 6, b3 9, b4 7, b5 - b7 4, b8 3) -> D-STAR's 49 bits */
void ambe_dstar_pack_b(const int b[9], uint8_t d49[49]);

/* ---- parameters (shared by the decoder and the encoder's decoder mirror) ---- */

typedef struct {
    ambe_real w0;
    int L;
    ambe_real gamma;
    int repeat;
    int Vl[58];
    ambe_real Ml[58];
    ambe_real log2Ml[58];
    ambe_real PHIl[58];
    ambe_real PSIl[58];
} ambe_parms;

void ambe_parms_init(ambe_parms *p);
/* 0 voice / silence, 2 erasure, 3 tone; updates prev as mbelib (py decode_parms, unvc_scale False) */
int ambe_decode_parms(const uint8_t d49[49], ambe_parms *cur, ambe_parms *prev);
/* D-STAR's parameters (no silence frames; 3: a tone frame, not played) */
int ambe_dstar_decode_parms(const uint8_t d49[49], ambe_parms *cur, ambe_parms *prev);

/* ---- decoder (ambe_dec.c) ---- */

typedef struct {
    ambe_parms cur, prev, prev_enh;
    ambe_real noise_tail[AMBE_N];
    ambe_real hp[2][4];          /* the two high-pass sections' x1 x2 y1 y2 */
    int ntones;                  /* tone synthesis: frequencies playing, their phase and level */
    ambe_real tone_f[4], tone_phase[4], tone_level[4];
    uint32_t rng;
} ambe_decoder;

void ambe_dec_init(ambe_decoder *d);
/* 9 bytes -> 160 samples; returns the frame kind: 'V' voice, 'R' repeat, 'E' erasure, 'T' tone, 'M' muted */
int ambe_dec_frame(ambe_decoder *d, const uint8_t in9[9], int16_t out[AMBE_N]);
/* the same for a D-STAR AMBE frame (9 bytes as on the air) */
int ambe_dec_frame_dstar(ambe_decoder *d, const uint8_t in9[9], int16_t out[AMBE_N]);

/* ---- encoder (ambe_enc.c) ---- */

#define AMBE_ENC_HIST 1024   /* input history kept (samples) */

typedef struct {
    /* input: x[0..AMBE_ENC_HIST) the latest samples,  */
    ambe_real x[AMBE_ENC_HIST];
    long n_in;                   /* samples received */
    int32_t dc_x;                /* the input's DC blocker: the last input sample */
    int64_t dc_y;                /* and the last output, Q15 */
    long k;                      /* the next frame to encode */
    /* pitch tracker */
    ambe_real E[3][217];         /* E(P) of frames k, k + 1, k + 2 */
    long E_frame;                /* the frame E[0] belongs to */
    int E_need;                  /* the E[i] still to compute, a bit each (ambe_enc_step) */
    int hist_i[2];
    ambe_real hist_e[2];
    ambe_real track_e, last_w0, prev_p;
    int have_last;
    int prev_bands[8];
    /* voice activity */
    ambe_real floor_db, peak_db;
    int have_level, last_raw;
    /* quantizer: the decoder mirror */
    ambe_parms qcur, qprev;
    int dstar;                   /* D-STAR's AMBE 3600x2400 (ambe_enc_init_dstar()), else AMBE+2 */
    /* the frame in progress (ambe_enc_put, ambe_enc_step) */
    int st;                      /* its next step; 0 none */
    long fk;                     /* its number */
    int speech, m;               /* voice in it; the sub-multiple to try next */
    int b0, voiced[64];          /* harmonics(): the pitch's index, the voicing, */
    ambe_real log2a[64], en[64]; /* the amplitudes (log2), the bands' energies, for quantize() */
    ambe_real level, err, w0;    /* its level below the peak, dB; the pitch so far and its fit's error */
    ambe_real fr[1024], fi[1024]; /* its spectrum, [0, 513) (the FFT's buffers) */
    struct ambe_refine {         /* refine() in progress */
        int ph, i;
        ambe_real p, e, q, q0, em, step, el;
    } rf;
} ambe_encoder;

void ambe_enc_init(ambe_encoder *e);
/* the same encoder for D-STAR (AMBE 3600x2400: the frames as sent; no speech: D-STAR's standard silence frame) */
void ambe_enc_init_dstar(ambe_encoder *e);
/* 160 input samples in; a frame out (returns 1) once the look-ahead is there: the output lags the input by
   AMBE_ENC_DELAY frames. At the end, push AMBE_ENC_DELAY frames of zeros to get the last ones. */
#define AMBE_ENC_DELAY 1
int ambe_enc_frame(ambe_encoder *e, const int16_t in[AMBE_N], uint8_t out9[9]);
/* The same in steps, so that no one call takes long: ambe_enc_put() takes the 160 samples (and does the
   frame's spectrum); returns 1 when a frame is to come. ambe_enc_step() then does the next part of it: 0 while
   more is to do, 1 with the frame's bits in out9, -1 when no frame waits. */
int ambe_enc_put(ambe_encoder *e, const int16_t in[AMBE_N]);
int ambe_enc_step(ambe_encoder *e, uint8_t out9[9]);

#endif
