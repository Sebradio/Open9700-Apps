/* The SHARC program's float helpers on the ARM (dsp_math.c): dsp/filt.h's
 * low-pass and functions, dsp/fmath.h's log2f_(). */
#ifndef DSP_MATH_H
#define DSP_MATH_H

#define FS 48000.0f             /* the sample rate: one per audio frame */

#define LP_NBQ 4
struct lp {
    float c[LP_NBQ][5];         /* b0, b1, b2, a1, a2 (a0 = 1) */
    float s1[LP_NBQ], s2[LP_NBQ]; /* states, transposed direct form II */
};
void lp_design(struct lp *f, float hz);  /* the 8th order elliptic low-pass, cut-off @hz */
#define LP_SHARP 0                      /* lp_design's */
#define LP_SOFT  1                      /* the inverse Chebyshev (the receive filter's SOFT) */
void lp_design_shape(struct lp *f, float hz, int shape);
float lp_power(const struct lp *f, float hz);   /* |H|^2 at @hz */
float lp_run(struct lp *f, float x);

float sin_(float x);            /* |x| <= pi */
float cos_(float x);
float atan2_(float y, float x);
float sqrt_(float x);
float log2f_(float x);

#endif
