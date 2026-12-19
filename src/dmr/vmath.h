/* Float maths for the vocoders (vmath.c), the same on the ARM, the SHARC
   and the PC: the programs here have no libm, and the AMBE+2 encoder's
   quantizer needs sin, log2 and exp2 to about 1e-7. What is measured on
   the PC (PESQ, bit-exact runs) is what the radio does, up to float
   rounding. */
#ifndef VMATH_H
#define VMATH_H

#define VM_PI 3.14159265358979f

float vm_sin(float x);          /* any x; about 1e-7 off */
float vm_cos(float x);
float vm_sqrt(float x);         /* 0 for x <= 0 */
float vm_log2(float x);         /* x > 0; about 1e-7 relative */
float vm_log(float x);
float vm_log10(float x);
float vm_exp2(float x);         /* about 1e-7 relative, |x| < 126 */
float vm_exp(float x);
float vm_pow(float x, float y); /* x > 0, or y a whole number */
float vm_floor(float x);
float vm_fmod(float x, float y);

/* |x|: inline, the encoder takes it some 60 000 times a frame */
static inline float vm_fabs(float x)
{
  return x < 0.0f ? -x : x;
}

#endif
