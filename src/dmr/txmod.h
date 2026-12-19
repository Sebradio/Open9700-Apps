/* The digital voice modes' transmit modulator (txmod.c): symbols to the
   FM transmitter's frequency, at the rate the mode's link runs at (the
   SHARC brings it to 48 kHz: src/dsp/armlink.c).

   A mode's transmitter (m17.c, ...) hands its symbols (+-1, +-3) one at
   a time; each is shaped by the mode's pulse (a root-raised cosine, SPAN
   symbols long) and scaled to Hz. The sample rate need not be a multiple
   of the symbol rate: 8000 / 4800 = 5 / 3, a sample every 3/5 of a
   symbol, so the pulse is sampled at 5 phases (P = fs / gcd(fs, rate)).
   All the digital modes are made this way:
       M17      4800 symbols/s  RRC alpha 0.5   800 Hz a unit (+-2400 Hz)
       DMR      4800            RRC 0.2         648       (+-1944)
       YSF      4800            RRC 0.2         900       (+-2700)
       P25      4800            RRC 0.2         600       (+-1800)
       NXDN96   4800            RRC 0.2, held   800       (+-2400)
       NXDN48   2400            RRC 0.2, held   350       (+-1050)
       D-STAR   4800 bits/s     GMSK BT 0.5     1200      (+-1200)
   (each standard's deviation for its +-3 symbol; D-STAR's for its bits). */
#ifndef TXMOD_H
#define TXMOD_H
#include <stdint.h>

#define TXMOD_SPAN 8            /* the pulse's length, symbols */
#define TXMOD_P_MAX 20          /* phases at most */

struct txmod {
  int fs, rate;                 /* samples, symbols a second */
  int g;                        /* gcd(fs, rate): pos steps of a phase */
  int pos;                      /* where in the newest symbol, 0..fs-1 (fs a symbol) */
  float hz;                     /* Hz a unit (a symbol of +1) */
  float sym[TXMOD_SPAN];        /* the last SPAN symbols, [0] the newest */
  float h[TXMOD_P_MAX][TXMOD_SPAN];     /* the pulse at each phase */
};

/* The modulator for @fs samples and @rate symbols a second, RRC roll-off
   @alpha, @hz a unit; the symbols' history to 0. -1 if fs / gcd is more
   than TXMOD_P_MAX phases. */
int txmod_rrc(struct txmod *m, int fs, int rate, float alpha, float hz);
/* The same with a one-symbol hold after the root-raised cosine (NXDN's
   transmit filter, TS 1-A: H(f) P(f), P(f) the hold's sinc) */
int txmod_rrc_held(struct txmod *m, int fs, int rate, float alpha, float hz);
/* GMSK (D-STAR): the bits (+-1) as rectangles through a Gaussian filter of
   bandwidth-time @bt, @hz a unit (h = 0.5: a quarter of the bit rate) */
int txmod_gmsk(struct txmod *m, int fs, int rate, float bt, float hz);

/* the root-raised cosine at t symbols from its centre, roll-off a (its
   peak 1 - a + 4 a / pi): the receivers' filters too */
float txmod_rrc_at(float t, float a);
/* n taps of the receivers' root raised cosine, sps samples a symbol,
   roll-off a, centred; Q12, their sum 4096 (a symbol's level kept) */
void txmod_rrc_taps(int16_t *taps, int n, int sps, float a);

/* The next sample's frequency, Hz. When a new symbol starts it calls
   next() for it (+-1, +-3; 0 for none). */
float txmod_sample(struct txmod *m, float (*next)(void));

#endif
