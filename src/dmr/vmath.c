/* Float maths for the vocoders (vmath.h): polynomials after a range
   reduction, and the float's exponent field for log2 and exp2. */
#include "vmath.h"

#define LN2 0.693147180559945f
#define TWO_PI 6.28318530717959f

typedef union {
  float f;
  int i;
} fbits;

float vm_floor(float x)
{
  float t;

  if (x >= 8388608.0f || x <= -8388608.0f)
    return x;                   /* whole already (2^23) */
  t = (float)(int)x;            /* towards 0 */
  return t > x ? t - 1.0f : t;
}

float vm_fmod(float x, float y)
{
  float q = x / y;

  return x - y * (float)(int)q; /* the sign of x, as C's fmod */
}

/* sin on [-pi/2, pi/2]: Taylor to x^15, under 1e-9 off at pi/2. Products
   by the reciprocals, not quotients: a division is slow on the SHARC. */
static float sin_half(float x)
{
  float x2 = x * x;

  return x * (1.0f - x2 * (1.0f / 6) * (1.0f - x2 * (1.0f / 20) * (1.0f - x2 * (1.0f / 42) *
         (1.0f - x2 * (1.0f / 72) * (1.0f - x2 * (1.0f / 110) * (1.0f - x2 * (1.0f / 156) *
         (1.0f - x2 * (1.0f / 210))))))));
}

float vm_sin(float x)
{
  x -= TWO_PI * vm_floor(x * (1.0f / TWO_PI) + 0.5f);   /* to [-pi, pi] */
  if (x > 0.5f * VM_PI)
    x = VM_PI - x;              /* sin(pi - x) = sin(x) */
  else if (x < -0.5f * VM_PI)
    x = -VM_PI - x;
  return sin_half(x);
}

float vm_cos(float x)
{
  return vm_sin(x + 0.5f * VM_PI);
}

/* Newton's method from a guess by the exponent: 4 steps */
float vm_sqrt(float x)
{
  fbits u;
  float r;
  int k;

  if (x <= 0.0f)
    return 0.0f;
  u.f = x;
  u.i = (u.i >> 1) + 0x1FC00000;
  r = u.f;
  for (k = 0; k < 4; k++)
    r = 0.5f * (r + x / r);
  return r;
}

/* x = m 2^e with m in [sqrt(1/2), sqrt(2)); ln m = 2 atanh(t), t = (m - 1) /
   (m + 1), |t| < 0.172: the series to t^9 is under 1e-8 off */
float vm_log2(float x)
{
  fbits u;
  int e;
  float m, t, t2;

  if (x <= 0.0f)
    return -128.0f;             /* a float has nothing smaller */
  u.f = x;
  e = ((u.i >> 23) & 0xFF) - 127;
  u.i = (u.i & 0x007FFFFF) | 0x3F800000;       /* m in [1, 2) */
  m = u.f;
  if (m > 1.41421356f) {
    m *= 0.5f;
    e++;
  }
  t = (m - 1.0f) / (m + 1.0f);
  t2 = t * t;
  return (float)e + (2.0f / LN2) * t * (1.0f + t2 * (1.0f / 3.0f + t2 * (1.0f / 5.0f +
         t2 * (1.0f / 7.0f + t2 * (1.0f / 9.0f)))));   /* constants: folded */
}

float vm_log(float x)
{
  return LN2 * vm_log2(x);
}

float vm_log10(float x)
{
  return 0.301029995663981f * vm_log2(x);
}

/* 2^x = 2^k 2^f, f in [-1/2, 1/2]: e^(f ln 2) by Taylor to the 8th power,
   under 1e-9 off; 2^k into the exponent */
float vm_exp2(float x)
{
  fbits u;
  float k, y, p;

  if (x > 127.0f)
    x = 127.0f;
  if (x < -126.0f)
    return 0.0f;
  k = vm_floor(x + 0.5f);
  y = (x - k) * LN2;
  p = 1.0f + y * (1.0f + y * (1.0f / 2) * (1.0f + y * (1.0f / 3) * (1.0f + y * (1.0f / 4) *
      (1.0f + y * (1.0f / 5) * (1.0f + y * (1.0f / 6) * (1.0f + y * (1.0f / 7) *
      (1.0f + y * (1.0f / 8))))))));
  u.i = ((int)k + 127) << 23;
  return p * u.f;
}

float vm_exp(float x)
{
  return vm_exp2(x * (1.0f / LN2));
}

float vm_pow(float x, float y)
{
  if (x <= 0.0f)
    return 0.0f;                /* the vocoders take powers of levels only */
  return vm_exp2(y * vm_log2(x));
}
