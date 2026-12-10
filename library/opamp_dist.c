/* opamp_dist.c - library module: an op-amp distortion in the spirit of the classic "rodent" pedals.
 *
 * The circuit idea: a non-inverting op-amp with a 100k Distortion pot over two ground legs (47R + 2.2 uF, 560R +
 * 4.7 uF), so the gain is ~66 dB above 1.5 kHz, ~45 dB above 60 Hz and unity for DC - lows stay tighter than highs.
 * The slow op-amp's gain-bandwidth product (~0.7 MHz) takes the top off as the gain grows (two poles), and at high
 * settings the op-amp itself slams into its rails (~+-4 V) before the signal reaches the two silicon diodes to ground
 * behind 1k (a hard knee at ~0.6 V). Then the passive Filter: one pole from ~19 kHz (0 %) down to ~475 Hz (100 %) -
 * turning the knob up darkens, like the original.
 *
 * DSP: the rails and the diodes run at 2x (polyphase half-band), each an anti-aliased (ADAA) waveshaper; stereo pairs
 * (FXF_PAIRS).
 */
#define FX_FLAGS FXF_PAIRS
#include "fx.h"
#include "fxlib.h"
#include "fxdrive.h"

enum { OD_DIST, OD_FILTER, OD_LEVEL };

#define PARAMS(P)                                                                                   \
    P(OD_DIST,   "Distortion", FX_U_PCT,  0.0f, 100.0f, 55.0f, FX_LIN | FX_RAMP)                    \
    P(OD_FILTER, "Filter",     FX_U_PCT,  0.0f, 100.0f, 35.0f, FX_LIN | FX_RAMP)                    \
    P(OD_LEVEL,  "Level",      FX_U_DB, -30.0f,  12.0f, -6.0f, FX_LIN | FX_RAMP)

enum { Z_HP, Z_H60, Z_H1K5, Z_P1, Z_P2, Z_RX, Z_RF, Z_DX, Z_DF, Z_FL, Z_DCX, Z_DCY, Z_N };

typedef struct {
    fx2 os[2 * FXD_CH];                                   /* 2x scratch (first member: pair-aligned) */
    float pa;                                             /* gain-bandwidth pole at 2x */
    float fa, fa0;                                        /* Filter pole: target, previous block */
    float up[4][2], dn[4][2], z[Z_N][2];
} rd_st;

#define RD_HPA 0.002846f                                  /* fx_lpc(20 Hz): input coupling */
#define RD_A60 0.00851f                                   /* fx_lpc(60 Hz) */
#define RD_A1K5 0.1923f                                   /* fx_lpc(1.5 kHz) */
#define RD_RAIL 4.0f                                      /* op-amp swing, relative to full scale = 1 V */
#define RD_VD 0.6f                                        /* diode knee */
#define RD_HARD 0.55f                                     /* diodes behind 1k: between a cubic and a clamp */

static float rd_r(float dist)                             /* the 100k log pot, Ohm */
{
    dist = fx_clamp_safe(dist, 0.0f, 100.0f) * 0.01f;
    return dist * dist * 100000.0f;
}

static void rdist_init(fx_ctx *c) { (void)c; }

static void rdist_ctl(fx_ctx *c)
{
    rd_st *s = FX_ST(rd_st, c);
    float r = rd_r(FX_P(c, OD_DIST));
    float bw = fx_div(700000.0f, 1.0f + r * (1.0f / 560.0f) + r * (1.0f / 47.0f));
    s->pa = fx_lpc(fx_clamp(bw, 2200.0f, 20000.0f) * 0.5f);   /* the poles run at 2x */
    float filt = fx_clamp_safe(FX_P(c, OD_FILTER), 0.0f, 100.0f) * 0.01f;
    float fc = fx_div(1.0f, 6.2831853f * (1500.0f + filt * 100000.0f) * 3.3e-9f);
    float fa = fx_lpc(fx_clamp(fc, 400.0f, 19000.0f));
    if (c->first) s->fa0 = fa;
    s->fa = fa;
}

/* pass 1 (1x): coupling high-pass, then the frequency-dependent gain (two ground legs) */
FX_INLINE void rd_in(fx_ctx *c, rd_st *s, int i0, int i1, float lo0, float dlo, float hi0, float dhi)
{
    fx2 hp = FXD_PAIR(s->z, Z_HP), h60 = FXD_PAIR(s->z, Z_H60), h1 = FXD_PAIR(s->z, Z_H1K5);
    fx2 glo = fx2_dup(lo0), gdl = fx2_dup(dlo), ghi = fx2_dup(hi0), gdh = fx2_dup(dhi);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i);
        hp += RD_HPA * (x - hp);
        x = x - hp;
        h60 += RD_A60 * (x - h60);
        h1 += RD_A1K5 * (x - h1);
        glo += gdl; ghi += gdh;
        fx2_st(c, i, x + glo * (x - h60) + ghi * (x - h1));
    }
    FXD_PUT(s->z, Z_HP, hp); FXD_PUT(s->z, Z_H60, h60); FXD_PUT(s->z, Z_H1K5, h1);
}

/* pass 2 (2x): the op-amp - gain-bandwidth (two poles), then its rails (ADAA cubic) */
FX_INLINE void rd_opamp(rd_st *s, int m)
{
    fx2 ka = fx2_dup(s->pa), p1 = FXD_PAIR(s->z, Z_P1), p2 = FXD_PAIR(s->z, Z_P2);
    for (int k = 0; k < m; k++) {
        p1 += ka * (s->os[k] - p1);
        p2 += ka * (p1 - p2);
        s->os[k] = p2;
    }
    FXD_PUT(s->z, Z_P1, p1); FXD_PUT(s->z, Z_P2, p2);
    fx2 rx = FXD_PAIR(s->z, Z_RX), rf = FXD_PAIR(s->z, Z_RF);
    for (int k = 0; k < m; k++)
        s->os[k] = RD_RAIL * fxd_cubic_aa(s->os[k] * (1.0f / RD_RAIL), &rx, &rf);
    FXD_PUT(s->z, Z_RX, rx); FXD_PUT(s->z, Z_RF, rf);
}

/* pass 3 (2x): 1k + the diodes to ground (ADAA hard knee) */
FX_INLINE void rd_diodes(rd_st *s, int m)
{
    fx2 h = fx2_dup(RD_HARD), dx = FXD_PAIR(s->z, Z_DX), df = FXD_PAIR(s->z, Z_DF);
    for (int k = 0; k < m; k++)
        s->os[k] = RD_VD * fxd_hard_aa(s->os[k] * (1.0f / RD_VD), h, &dx, &df);
    FXD_PUT(s->z, Z_DX, dx); FXD_PUT(s->z, Z_DF, df);
}

/* pass 4 (1x): Filter, DC blocker, level */
FX_INLINE void rd_out(fx_ctx *c, rd_st *s, int i0, int i1, float f0, float df, float l0, float dl)
{
    fx2 fl = FXD_PAIR(s->z, Z_FL), dcx = FXD_PAIR(s->z, Z_DCX), dcy = FXD_PAIR(s->z, Z_DCY);
    fx2 fa = fx2_dup(f0), fd = fx2_dup(df), lv = fx2_dup(l0), ld = fx2_dup(dl);
    for (int i = i0; i < i1; i++) {
        fa += fd;
        fl += fa * (fx2_ld(c, i) - fl);
        fx2 o = fl - dcx + 0.9995f * dcy;
        dcx = fl; dcy = o;
        lv += ld;
        fx2_st(c, i, o * lv);
    }
    FXD_PUT(s->z, Z_FL, fl); FXD_PUT(s->z, Z_DCX, dcx); FXD_PUT(s->z, Z_DCY, dcy);
}

static void rdist_proc(fx_ctx *c)
{
    rd_st *s = FX_ST(rd_st, c);
    float inv_n = fx_div(1.0f, (float)c->n);
    float r0 = rd_r(FX_P0(c, OD_DIST)), r1 = rd_r(FX_P(c, OD_DIST));
    float lo0 = r0 * (1.0f / 560.0f), lo1 = r1 * (1.0f / 560.0f), hi0 = r0 * (1.0f / 47.0f), hi1 = r1 * (1.0f / 47.0f);
    float l0 = fxd_db(fx_clamp_safe(FX_P0(c, OD_LEVEL), -30.0f, 12.0f)) * 1.2f;
    float l1 = fxd_db(fx_clamp_safe(FX_P(c, OD_LEVEL), -30.0f, 12.0f)) * 1.2f;
    float dlo = (lo1 - lo0) * inv_n, dhi = (hi1 - hi0) * inv_n, dl = (l1 - l0) * inv_n, df = (s->fa - s->fa0) * inv_n;
    for (int i0 = 0; i0 < c->n; i0 += FXD_CH) {
        int i1 = c->n - i0 > FXD_CH ? i0 + FXD_CH : c->n;
        float t = (float)i0;
        rd_in(c, s, i0, i1, lo0 + dlo * t, dlo, hi0 + dhi * t, dhi);
        fxd_up(c, s->os, s->up, i0, i1);
        rd_opamp(s, 2 * (i1 - i0));
        rd_diodes(s, 2 * (i1 - i0));
        fxd_down(c, s->os, s->dn, i0, i1);
        rd_out(c, s, i0, i1, s->fa0 + df * t, df, l0 + dl * t, dl);
    }
    s->fa0 = s->fa;
    for (int k = 0; k < Z_N; k++)                         /* denormals / NaN: flush once per block */
        for (int j = 0; j < 2; j++) s->z[k][j] = fx_abs(s->z[k][j]) < FX_TINY ? 0.0f : fx_finite(s->z[k][j]);
    for (int k = 0; k < 4; k++)
        for (int j = 0; j < 2; j++) {
            s->up[k][j] = fx_abs(s->up[k][j]) < FX_TINY ? 0.0f : fx_finite(s->up[k][j]);
            s->dn[k][j] = fx_abs(s->dn[k][j]) < FX_TINY ? 0.0f : fx_finite(s->dn[k][j]);
        }
}

FX_MODULE_IC(rdist, "OpAmp Dist", "OPD", FX_CAT_DRV, 2, "op-amp distortion, rails + hard diodes, 2x oversampled",
             PARAMS, rd_st, 0)
