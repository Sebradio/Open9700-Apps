/* The digital voice modes' transmit modulator: see txmod.h. */
#include "txmod.h"
#include "dsp_math.h"

#define PI 3.14159265f

/* sin for any x (filt.h's sin_ wants |x| <= pi) */
static float sin_any(float x)
{
  while (x > PI)
    x -= 2.0f * PI;
  while (x < -PI)
    x += 2.0f * PI;
  return sin_(x);
}

static float cos_any(float x)
{
  return sin_any(x + 0.5f * PI);
}

/* The root-raised cosine at t symbols from its centre, roll-off a */
float txmod_rrc_at(float t, float a)
{
  float x;

  if (t < 0.0f)
    t = -t;
  if (t < 1e-4f)
    return 1.0f - a + 4.0f * a / PI;
  x = 4.0f * a * t;
  if (x > 0.9999f && x < 1.0001f)       /* t = 1 / (4 a) */
    return a / 1.41421356f * ((1.0f + 2.0f / PI) * sin_any(PI / (4.0f * a)) +
                              (1.0f - 2.0f / PI) * cos_any(PI / (4.0f * a)));
  return (sin_any(PI * t * (1.0f - a)) + x * cos_any(PI * t * (1.0f + a))) /
         (PI * t * (1.0f - x * x));
}

void txmod_rrc_taps(int16_t *taps, int n, int sps, float a)
{
  float h[64], sum = 0.0f;
  int i;

  for (i = 0; i < n && i < 64; i++) {
    h[i] = txmod_rrc_at((float)(i - n / 2) / (float)sps, a);
    sum += h[i];
  }
  for (i = 0; i < n && i < 64; i++) {
    float v = h[i] * 4096.0f / sum;

    taps[i] = (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
  }
}

static int gcd(int a, int b)
{
  while (b) {
    int t = a % b;

    a = b;
    b = t;
  }
  return a;
}

/* the root-raised cosine through a one-symbol hold (NXDN's P(f)): its
   mean over t - 1/2 .. t + 1/2, by the midpoint rule */
static float rrc_held(float t, float a)
{
  float sum = 0.0f;
  int i;

  for (i = 0; i < 16; i++)
    sum += txmod_rrc_at(t - 0.5f + ((float)i + 0.5f) / 16.0f, a);
  return sum / 16.0f;
}

/* e^x for the pulse's design (once): (1 + x / 1024)^1024 */
static float exp_(float x)
{
  float y = 1.0f + x / 1024.0f;
  int i;

  if (y <= 0.0f)
    return 0.0f;
  for (i = 0; i < 10; i++)
    y *= y;
  return y;
}

/* GMSK's pulse (BT = bt): a one-symbol rectangle through the Gaussian
   filter, sigma = sqrt(ln 2) / (2 pi bt) symbols, by the midpoint rule */
static float gauss_held(float t, float bt)
{
  float sigma = 0.8325546f / (2.0f * PI * bt), sum = 0.0f;
  int i;

  for (i = 0; i < 32; i++) {
    float u = t - 0.5f + ((float)i + 0.5f) / 32.0f;

    sum += exp_(-u * u / (2.0f * sigma * sigma));
  }
  return sum / 32.0f;
}

enum { PULSE_RRC, PULSE_RRC_HELD, PULSE_GAUSS };

static int init(struct txmod *m, int fs, int rate, float alpha, float hz, int pulse)
{
  int p, j, np;
  float sum = 0.0f;

  m->g = gcd(fs, rate);
  np = fs / m->g;
  if (np > TXMOD_P_MAX)
    return -1;
  m->fs = fs;
  m->rate = rate;
  m->pos = 0;
  m->hz = hz;
  /* at phase p the newest symbol started p / np of a symbol ago, the one
     j back j + p / np; the pulse's centre SPAN / 2 symbols in */
  for (p = 0; p < np; p++)
    for (j = 0; j < TXMOD_SPAN; j++) {
      float t = (float)j + (float)p / (float)np - 0.5f * TXMOD_SPAN;

      m->h[p][j] = pulse == PULSE_GAUSS ? gauss_held(t, alpha)
                 : pulse == PULSE_RRC_HELD ? rrc_held(t, alpha) : txmod_rrc_at(t, alpha);
      sum += m->h[p][j];
    }
  /* a steady +1 gives +1 on average over the phases */
  for (p = 0; p < np; p++)
    for (j = 0; j < TXMOD_SPAN; j++)
      m->h[p][j] *= (float)np / sum;
  for (j = 0; j < TXMOD_SPAN; j++)
    m->sym[j] = 0.0f;
  return 0;
}

int txmod_rrc(struct txmod *m, int fs, int rate, float alpha, float hz)
{
  return init(m, fs, rate, alpha, hz, PULSE_RRC);
}

int txmod_rrc_held(struct txmod *m, int fs, int rate, float alpha, float hz)
{
  return init(m, fs, rate, alpha, hz, PULSE_RRC_HELD);
}

int txmod_gmsk(struct txmod *m, int fs, int rate, float bt, float hz)
{
  return init(m, fs, rate, bt, hz, PULSE_GAUSS);
}

float txmod_sample(struct txmod *m, float (*next)(void))
{
  const float *h;
  float y = 0.0f;
  int j;

  if (m->pos == 0) {
    for (j = TXMOD_SPAN - 1; j > 0; j--)
      m->sym[j] = m->sym[j - 1];
    m->sym[0] = next();
  }
  h = m->h[m->pos / m->g];
  for (j = 0; j < TXMOD_SPAN; j++)
    y += m->sym[j] * h[j];
  /* a sample is rate / fs of a symbol: pos counts in 1 / fs symbols */
  m->pos += m->rate;
  if (m->pos >= m->fs)
    m->pos -= m->fs;
  return y * m->hz;
}
