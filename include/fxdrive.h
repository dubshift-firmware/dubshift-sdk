/* fxdrive.h - building blocks for drive / distortion / fuzz modules (stereo pairs, FXF_PAIRS).
 *
 * 2x oversampling: a polyphase IIR half-band (4 allpass coefficients, ~70 dB image rejection, flat to 13 kHz at
 * 44.1/48 kHz) up into a scratch array of fx2, the nonlinear work there, then down. 4 pair states each way.
 *
 * Anti-aliased waveshapers (first-order ADAA): y = (F(x) - F(xp)) / (x - xp), F' = the shaper. Written without a
 * branch so the SHARC loop stays SIMD: y = ((F - Fp) d + e2 f(mid)) / (d^2 + e2) - the ADAA value for |d| >> e and
 * the plain shaper of the midpoint as d -> 0. One division per sample.
 *
 *   cubic: 1.5 x - 0.5 x^3 on [-1, 1], +-1 outside (soft knee: transistor / diode-in-feedback stages)
 *   hard:  a blend h of the hard clamp and the cubic - h = 0 is the cubic, h = 1 a plain clamp (diodes to ground)
 *
 * Keep one ADAA per loop: two in one loop run out of SHARC registers and the loop drops to scalar.
 */
#ifndef FXDRIVE_H
#define FXDRIVE_H
#include "fx.h"
#include "fxlib.h"

#define FXD_HB_A0 0.07986643f
#define FXD_HB_B0 0.28382934f
#define FXD_HB_A1 0.54532365f
#define FXD_HB_B1 0.83441189f
#define FXD_E2 1e-6f
#define FXD_CH 32                                         /* frames per chunk: the scratch is 2 * FXD_CH pairs */

/* pair state helpers: z[k][lane] arrays in the module state, read / written once per pass */
#define FXD_PAIR(z, k) fx2_mk((z)[k][0], (z)[k][1])
#define FXD_PUT(z, k, v) do { (z)[k][0] = fx2_l(v); (z)[k][1] = fx2_r(v); } while (0)
/* first-order allpass in z^-1, one state: y = a x + s, s = x - a y */
#define FXD_AP(a, s, x, y) do { y = (a) * (x) + s; s = (x) - (a) * y; } while (0)
/* biquad on a pair, direct form II transposed */
#define FXD_BQ(q, s0, s1, x, y)                                                                            \
    do { y = (q).b0 * (x) + s0; s0 = (q).b1 * (x) - (q).a1 * y + s1; s1 = (q).b2 * (x) - (q).a2 * y; } while (0)

typedef struct { fx2 b0, b1, b2, a1, a2; } fxd_bq2;       /* biquad coefficients duplicated on both lanes */
FX_INLINE fxd_bq2 fxd_bq_dup(const fx_bq *q)
{
    fxd_bq2 r = { fx2_dup(q->b0), fx2_dup(q->b1), fx2_dup(q->b2), fx2_dup(q->a1), fx2_dup(q->a2) };
    return r;
}

/* up 2x: frames i0..i1 of the context into os[0 .. 2 (i1 - i0)); u = 4 pair states */
FX_INLINE void fxd_up(fx_ctx *c, fx2 *os, float u[4][2], int i0, int i1)
{
    fx2 u0 = FXD_PAIR(u, 0), u1 = FXD_PAIR(u, 1), u2 = FXD_PAIR(u, 2), u3 = FXD_PAIR(u, 3);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i), e, y;
        FXD_AP(FXD_HB_A0, u0, x, e); FXD_AP(FXD_HB_A1, u1, e, y);
        os[2 * (i - i0)] = y;
        FXD_AP(FXD_HB_B0, u2, x, e); FXD_AP(FXD_HB_B1, u3, e, y);
        os[2 * (i - i0) + 1] = y;
    }
    FXD_PUT(u, 0, u0); FXD_PUT(u, 1, u1); FXD_PUT(u, 2, u2); FXD_PUT(u, 3, u3);
}

/* down 2x: os back into frames i0..i1 of the context; d = 4 pair states */
FX_INLINE void fxd_down(fx_ctx *c, const fx2 *os, float d[4][2], int i0, int i1)
{
    fx2 d0 = FXD_PAIR(d, 0), d1 = FXD_PAIR(d, 1), d2 = FXD_PAIR(d, 2), d3 = FXD_PAIR(d, 3);
    for (int i = i0; i < i1; i++) {
        fx2 e, ya, yb, xe = os[2 * (i - i0)], xo = os[2 * (i - i0) + 1];
        FXD_AP(FXD_HB_A0, d0, xo, e); FXD_AP(FXD_HB_A1, d1, e, ya);
        FXD_AP(FXD_HB_B0, d2, xe, e); FXD_AP(FXD_HB_B1, d3, e, yb);
        fx2_st(c, i, 0.5f * (ya + yb));
    }
    FXD_PUT(d, 0, d0); FXD_PUT(d, 1, d1); FXD_PUT(d, 2, d2); FXD_PUT(d, 3, d3);
}

/* cubic soft clip and its antiderivative (input already clamped to +-4) */
FX_INLINE fx2 fxd_cubic(fx2 x)
{
    x = fx2_clamp(x, -1.0f, 1.0f);
    return x * (1.5f - 0.5f * (x * x));
}
FX_INLINE fx2 fxd_cubic_F(fx2 x)
{
    fx2 a = fx2_clamp(x, -1.0f, 1.0f), a2 = a * a;
    return a2 * (0.75f - 0.125f * a2) + (fx2_abs(x) - fx2_abs(a));
}
/* ADAA cubic: xp / fp = the previous input and F */
FX_INLINE fx2 fxd_cubic_aa(fx2 x, fx2 *xp, fx2 *fp)
{
    x = fx2_clamp(x, -4.0f, 4.0f);
    fx2 F = fxd_cubic_F(x), d = x - *xp;
    fx2 y = fx2_div((F - *fp) * d + FXD_E2 * fxd_cubic(0.5f * (x + *xp)), d * d + FXD_E2);
    *xp = x; *fp = F;
    return y;
}

/* hard-knee clip: h * clamp + (1 - h) * cubic, and its antiderivative */
FX_INLINE fx2 fxd_hard(fx2 x, fx2 h)
{
    fx2 a = fx2_clamp(x, -1.0f, 1.0f);
    return h * a + (1.0f - h) * (a * (1.5f - 0.5f * (a * a)));
}
FX_INLINE fx2 fxd_hard_aa(fx2 x, fx2 h, fx2 *xp, fx2 *fp)
{
    x = fx2_clamp(x, -4.0f, 4.0f);
    fx2 a = fx2_clamp(x, -1.0f, 1.0f), a2 = a * a, out = fx2_abs(x) - fx2_abs(a);
    fx2 F = h * (0.5f * a2 + out) + (1.0f - h) * (a2 * (0.75f - 0.125f * a2) + out);
    fx2 d = x - *xp, y = fx2_div((F - *fp) * d + FXD_E2 * fxd_hard(0.5f * (x + *xp), h), d * d + FXD_E2);
    *xp = x; *fp = F;
    return y;
}

/* gain in dB -> linear (noinline: one copy of the exp code) */
FX_NOINLINE float fxd_db(float db) { return fx_exp2(db * (1.0f / 6.0206f)); }

/* RBJ cookbook into an fx_bq: kind 0 = peak (Q), 1 = low shelf, 2 = high shelf (Q 0.707 = S 1) */
FX_NOINLINE void fxd_rbj(fx_bq *q, int kind, float hz, float Q, float db)
{
    fx_bq t;
    FX_BQ_W(&t, hz, Q);
    float sq = fx_exp2(fx_clamp_safe(db, -48.0f, 48.0f) * (0.25f / 6.0206f)), A = sq * sq;
    if (kind == 0) {
        float ia = fx_div(_al, A);
        fx_bq_norm(&t, 1 + _al * A, -2 * _cw, 1 - _al * A, 1 + ia, -2 * _cw, 1 - ia);
    } else {
        float cc = kind == 1 ? -_cw : _cw, sg = kind == 1 ? -1.0f : 1.0f, sa = 2.0f * sq * _al;
        fx_bq_norm(&t, A * ((A + 1) + (A - 1) * cc + sa), sg * -2 * A * ((A - 1) + (A + 1) * cc),
                   A * ((A + 1) + (A - 1) * cc - sa), (A + 1) - (A - 1) * cc + sa,
                   sg * 2 * ((A - 1) - (A + 1) * cc), (A + 1) - (A - 1) * cc - sa);
    }
    *q = t;
}
#endif
