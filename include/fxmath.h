/* fxmath.h - the only math a module may use (FX SDK, ABI 1).
 *
 * No libm, no double, no <math.h>: the pedal images are freestanding, and a module that pulls in libm cannot be loaded.
 * Every function here is plain C that compiles bit-identically for the host test (-O2 and -O0), Cortex-M7 and SHARC:
 * the pedal side has the same expressions, so a module verified on the host sounds the same on the pedal.
 *
 * All names are fx_* / FX_* on purpose: a module is #included into the engine translation unit, so the SDK must not
 * collide with the engine's own helpers.
 */
#ifndef FXMATH_H
#define FXMATH_H

#include <stdint.h>

#define FX_LOG2E 1.4426950f
#define FX_PI 3.14159265f
#define FX_TINY 1e-20f          /* denormal guard: below this a state becomes 0 (host has no FTZ) */
#define FX_FS 44100.0f          /* every pedal runs a 44.1 kHz DSP */

#if defined(FX_ARCH) && FX_ARCH == 1      /* SHARC: ABS / MIN / MAX are single instructions, no branch */
static inline float fx_abs(float x) { return __builtin_fabsf(x); }
static inline float fx_min(float a, float b) { return sh_min(a, b); }
static inline float fx_max(float a, float b) { return sh_max(a, b); }
static inline float fx_clamp(float x, float lo, float hi) { return sh_min(sh_max(x, lo), hi); }
#else
static inline float fx_abs(float x) { return x < 0.0f ? -x : x; }
static inline float fx_min(float a, float b) { return a < b ? a : b; }
static inline float fx_max(float a, float b) { return a > b ? a : b; }
static inline float fx_clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
#endif
static inline float fx_sign(float x) { return x < 0.0f ? -1.0f : 1.0f; }
static inline int fx_isnan(float x) { return x != x; }

/* ---- NaN / Inf containment (2026-11-12) ---------------------------------------------------------------------
 * fx_clamp(NaN, lo, hi) is NaN on every target (the SHARC's MIN / MAX propagate NaN): fine for audio, fatal for an
 * index. Anything that becomes an array index or a loop count goes through fx_clamp_safe, which sends NaN to lo.
 * fx_finite(x) is x for a finite x and 0 for NaN / +-Inf; fx_guard(x, lim) also bounds it to +-lim.
 * All three are equal to fx_clamp / identity for every finite input, so they never change a module's sound. */
static inline int fx_isfinite(float x) { return (x - x) == 0.0f; }     /* Inf - Inf and NaN - NaN are NaN */
static inline float fx_finite(float x) { return (x - x) == 0.0f ? x : 0.0f; }
static inline float fx_clamp_safe(float x, float lo, float hi) { return x > lo ? (x < hi ? x : hi) : lo; }
static inline float fx_guard(float x, float lim) { return fx_clamp_safe(fx_finite(x), -lim, lim); }

/* a / b. Use it instead of `/` for any float division whose divisor is not a constant power of two: the SHARC has no
 * IEEE divide (shcc lowers `/` to RECIPS + 3 Newton steps), so `/` gives the Stomp a result one or two ulp away from
 * the host build and the bit-exact test fails. On the Mini and the host this is exactly a / b. */
#if defined(FX_ARCH) && FX_ARCH == 1
static inline float fx_div(float a, float b) { return sh_div(a, b); }
#else
static inline float fx_div(float a, float b) { return a / b; }
#endif

/* 2^x, |rel error| < 2e-7 in the audible range; clamps the exponent instead of producing Inf/NaN */
static inline float fx_exp2(float x)
{
    if (!(x >= -126.0f)) return 0.0f;           /* also NaN: (int)NaN is undefined */
    if (x > 126.0f) x = 126.0f;
    int i = (int)x; if ((float)i > x) i--;
    float f = x - (float)i;
    float p = 1.0f + f * (0.6931472f + f * (0.2402265f + f * (0.05550411f
              + f * (0.009618129f + f * (0.001333355f + f * 0.0001540353f)))));
    union { float f; uint32_t u; } b = {.u = (uint32_t)(i + 127) << 23};
    return p * b.f;
}

/* log2(x), x > 0: mantissa LSQ fit, |abs error| < 1e-6. x <= 0 or NaN gives -126 (the bottom of fx_exp2), not garbage */
static inline float fx_log2(float x)
{
    if (!(x >= 1.17549435e-38f)) return -126.0f;
    union { float f; uint32_t u; } b = {.f = x};
    float e = (float)((int)(b.u >> 23) - 127);
    b.u = (b.u & 0x7fffff) | 0x3f800000;
    float m = b.f - 1.0f;
    return e + m * (1.44265926f + m * (-0.720458317f + m * (0.472893375f + m * (-0.324294866f
             + m * (0.192307104f + m * (-0.0783569111f + m * 0.0152510467f))))));
}

/* tanh via Pade, exactly +-1 at |x| >= 3, monotonic. Use on drive stages instead of x/(1+|x|) if you want softer knees */
static inline float fx_tanh(float x)
{
    x = fx_clamp(x, -3.0f, 3.0f);               /* no branch; at +-3 the Pade below is exactly +-1 (108/108) */
    float x2 = x * x;
    return fx_div(x * (27.0f + x2), 27.0f + 9.0f * x2);
}

/* soft clip to +-lim: lim * tanh(x / lim), unity slope at 0, exactly +-lim from |x| >= 3 lim; NaN / Inf -> 0.
 * Put it on what a feedback loop writes back (fx_dly_put(&d, fx_softclip(x + fb * y, 2.0f))): the loop then stays
 * bounded for any feedback value, including >= 100 % from a modulation, instead of running away to Inf. */
static inline float fx_softclip(float x, float lim)
{
    float t = fx_clamp(fx_div(fx_finite(x), lim), -3.0f, 3.0f), t2 = t * t;
    return lim * fx_div(t * (27.0f + t2), 27.0f + 9.0f * t2);
}

/* sin(2 pi ph), ph in [0, 1): parabolic approximation, < 0.1 % error - enough for LFOs, NOT for audio-rate oscillators */
static inline float fx_sin01(float ph)
{
    float t = ph < 0.5f ? ph : ph - 1.0f, y = 8.0f * t * (1.0f - 2.0f * fx_abs(t));
    return 0.225f * (y * fx_abs(y) - y) + y;
}

/* one-pole lowpass coefficient for a corner in Hz at FX_FS: y += LPC(hz) * (x - y) */
static inline float fx_lpc(float hz) { return 1.0f - fx_exp2(-6.2831853f * FX_LOG2E / FX_FS * hz); }
/* one-pole time constant in ms, per sample */
static inline float fx_tc_ms(float ms) { return 1.0f - fx_exp2(fx_div(-FX_LOG2E * 1000.0f, FX_FS * ms)); }

/* ---- stereo pairs (ABI 1 addition, 2026-11-04) ----------------------------------------------------------------
 * fx2 = one (L, R) pair. + - * work on both lanes, and a float on either side is used for both: 2.0f * x, x - 0.5f.
 * On the Stomp a loop in which EVERY value is an fx2 (loads, stores, + - *, fx2_min/max/clamp/abs/div/tanh, ramps
 * kept as fx2 too) runs in SIMD mode: one instruction for both channels, about half the cycles of two scalar loops.
 * One float, compare or branch inside the loop and it runs as plain scalar code again (still correct, just slower).
 * On the Mini and the host every fx2 operation is two float operations, lane by lane equal to the scalar fx_*
 * functions above: a module gives the same samples whichever way it is written. */
#if defined(FX_ARCH) && FX_ARCH == 1
typedef f2 fx2;                                 /* the SHARC's SIMD pair (sharc.h) */
static inline fx2 fx2_min(fx2 a, fx2 b) { return sh_min2(a, b); }
static inline fx2 fx2_max(fx2 a, fx2 b) { return sh_max2(a, b); }
static inline fx2 fx2_div(fx2 a, fx2 b) { return sh_div2(a, b); }
static inline fx2 fx2_abs(fx2 x) { return __builtin_elementwise_abs(x); }
static inline fx2 fx2_kill(fx2 x) { return x; }  /* the SHARC flushes denormals itself */
#else
typedef float fx2 __attribute__((vector_size(8)));
static inline fx2 fx2__2(float l, float r) { fx2 v = {l, r}; return v; }
static inline fx2 fx2_min(fx2 a, fx2 b) { return fx2__2(fx_min(a[0], b[0]), fx_min(a[1], b[1])); }
static inline fx2 fx2_max(fx2 a, fx2 b) { return fx2__2(fx_max(a[0], b[0]), fx_max(a[1], b[1])); }
static inline fx2 fx2_div(fx2 a, fx2 b) { return fx2__2(fx_div(a[0], b[0]), fx_div(a[1], b[1])); }
static inline fx2 fx2_abs(fx2 x) { return fx2__2(fx_abs(x[0]), fx_abs(x[1])); }
/* a recursive filter's state: below FX_TINY it becomes 0 (no denormal slowdown on a CPU without flush-to-zero) */
static inline fx2 fx2_kill(fx2 x) { return fx2__2(fx_abs(x[0]) < FX_TINY ? 0.0f : x[0],
                                                 fx_abs(x[1]) < FX_TINY ? 0.0f : x[1]); }
#endif
static inline fx2 fx2_mk(float l, float r) { fx2 v = {l, r}; return v; }
static inline fx2 fx2_dup(float x) { fx2 v = {x, x}; return v; }
static inline float fx2_l(fx2 v) { return v[0]; }
static inline float fx2_r(fx2 v) { return v[1]; }
#if defined(FX_ARCH) && FX_ARCH == 1
static inline fx2 fx2_clamp(fx2 x, float lo, float hi) { return sh_min2(sh_max2(x, fx2_dup(lo)), fx2_dup(hi)); }
#else
static inline fx2 fx2_clamp(fx2 x, float lo, float hi) { return fx2__2(fx_clamp(x[0], lo, hi), fx_clamp(x[1], lo, hi)); }
#endif
/* = fx_tanh on each lane, bit for bit */
static inline fx2 fx2_tanh(fx2 x)
{
    x = fx2_clamp(x, -3.0f, 3.0f);
    fx2 x2 = x * x;
    return fx2_div(x * (27.0f + x2), 27.0f + 9.0f * x2);
}

#endif
