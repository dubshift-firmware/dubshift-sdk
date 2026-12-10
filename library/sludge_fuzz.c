/* sludge_fuzz.c - library module: a thick, gated two-transistor fuzz in the spirit of the "woolly" bass fuzzes.
 *
 * The circuit idea: two silicon transistor stages run hot and biased off-centre (asymmetric clipping, both halves of
 * the wave flatten differently - the thick, buzzy, even-harmonic texture), coupled with big caps so the lows go all
 * the way through. Pinch starves the stages: it moves the bias towards cut-off and opens a dead zone between them,
 * so low levels drop out and decays sputter and gate. EQ is a tilt around 500 Hz (+ = fat lows and dark, - = thin
 * and bright), up to +-12 dB at the ends; a fixed lift at 90 Hz keeps the "sludge".
 *
 * Wool: stage-1 gain 10 .. 44 dB. Output: dB.
 * DSP: both stages run at 2x (polyphase half-band) as anti-aliased (ADAA) biased waveshapers; stereo pairs
 * (FXF_PAIRS). The bias is taken off again after each stage, so silence stays silent.
 */
#define FX_FLAGS FXF_PAIRS
#include "fx.h"
#include "fxlib.h"
#include "fxdrive.h"

enum { SF_WOOL, SF_PINCH, SF_EQ, SF_LEVEL };

#define PARAMS(P)                                                                                   \
    P(SF_WOOL,  "Wool",   FX_U_PCT,    0.0f, 100.0f, 65.0f, FX_LIN | FX_RAMP)                       \
    P(SF_PINCH, "Pinch",  FX_U_PCT,    0.0f, 100.0f, 30.0f, FX_LIN)                                 \
    P(SF_EQ,    "EQ",     FX_U_PCT, -100.0f, 100.0f, 20.0f, FX_LIN)                                 \
    P(SF_LEVEL, "Output", FX_U_DB,   -30.0f,  12.0f, -6.0f, FX_LIN | FX_RAMP)

enum { Z_HP, Z_AX, Z_AF, Z_MH, Z_ML, Z_BX, Z_BF, Z_LP, Z_SP, Z_S0, Z_S1, Z_DCX, Z_DCY, Z_N };

typedef struct {
    fx2 os[2 * FXD_CH];                                   /* 2x scratch (first member: pair-aligned) */
    fx_bq shelf;                                          /* the fixed low lift */
    float b1, t1, b2, t2, dz;                             /* stage biases, their shaped value, dead zone */
    float glo, ghi;                                       /* tilt */
    float up[4][2], dn[4][2], z[Z_N][2];
} sl_st;

#define SL_HPA 0.002137f                                  /* fx_lpc(15 Hz): input coupling */
#define SL_MHA 0.0057f                                    /* fx_lpc(80 Hz) at 2x: interstage coupling */
#define SL_MLA 0.3010f                                    /* fx_lpc(5 kHz) at 2x: interstage roll-off */
#define SL_LPA 0.6029f                                    /* fx_lpc(6.5 kHz): output roll-off */
#define SL_SPA 0.0688f                                    /* fx_lpc(500 Hz): tilt split */
#define SL_G2 5.0f                                        /* stage-2 gain */

static float sl_gain(float w)
{
    w = fx_clamp_safe(w, 0.0f, 100.0f) * 0.01f;
    return 3.0f + 155.0f * w * w;
}

static void sludge_init(fx_ctx *c) { (void)c; }

static void sludge_ctl(fx_ctx *c)
{
    sl_st *s = FX_ST(sl_st, c);
    float pinch = fx_clamp_safe(FX_P(c, SF_PINCH), 0.0f, 100.0f) * 0.01f;
    float eq = fx_clamp_safe(FX_P(c, SF_EQ), -100.0f, 100.0f) * 0.01f;
    s->b1 = 0.12f + 0.62f * pinch;
    s->b2 = -0.08f - 0.25f * pinch;
    s->t1 = s->b1 * (1.5f - 0.5f * s->b1 * s->b1);        /* fxd_cubic(bias), |bias| < 1 */
    s->t2 = s->b2 * (1.5f - 0.5f * s->b2 * s->b2);
    s->dz = pinch * pinch * 0.14f;
    s->glo = fx_exp2(eq * 2.0f);
    s->ghi = fx_exp2(-eq * 2.0f);
    fxd_rbj(&s->shelf, 1, 90.0f, 0.707f, 3.0f);
}

/* pass 1 (1x): input coupling */
FX_INLINE void sl_in(fx_ctx *c, sl_st *s, int i0, int i1)
{
    fx2 hp = FXD_PAIR(s->z, Z_HP);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i);
        hp += SL_HPA * (x - hp);
        fx2_st(c, i, x - hp);
    }
    FXD_PUT(s->z, Z_HP, hp);
}

/* pass 2 (2x): stage 1 - gain and the biased ADAA shaper */
FX_INLINE void sl_stage1(sl_st *s, int m, float g0, float dg)
{
    fx2 g = fx2_dup(g0), gd = fx2_dup(dg), b = fx2_dup(s->b1), t = fx2_dup(s->t1);
    fx2 ax = FXD_PAIR(s->z, Z_AX), af = FXD_PAIR(s->z, Z_AF);
    for (int k = 0; k < m; k++) {
        g += gd;
        s->os[k] = fxd_cubic_aa(s->os[k] * g + b, &ax, &af) - t;
    }
    FXD_PUT(s->z, Z_AX, ax); FXD_PUT(s->z, Z_AF, af);
}

/* pass 3 (2x): interstage band (80 Hz .. 5 kHz), Pinch's dead zone, stage 2 */
FX_INLINE void sl_stage2(sl_st *s, int m)
{
    fx2 mh = FXD_PAIR(s->z, Z_MH), ml = FXD_PAIR(s->z, Z_ML), dz = fx2_dup(s->dz);
    for (int k = 0; k < m; k++) {
        fx2 v = s->os[k];
        mh += SL_MHA * (v - mh);
        ml += SL_MLA * (v - mh - ml);
        s->os[k] = ml - fx2_min(fx2_max(ml, -dz), dz);    /* v - clamp(v, -dz, dz) */
    }
    FXD_PUT(s->z, Z_MH, mh); FXD_PUT(s->z, Z_ML, ml);
    fx2 b = fx2_dup(s->b2), t = fx2_dup(s->t2), bx = FXD_PAIR(s->z, Z_BX), bf = FXD_PAIR(s->z, Z_BF);
    for (int k = 0; k < m; k++)
        s->os[k] = fxd_cubic_aa(s->os[k] * SL_G2 + b, &bx, &bf) - t;
    FXD_PUT(s->z, Z_BX, bx); FXD_PUT(s->z, Z_BF, bf);
}

/* pass 4 (1x): roll-off, tilt, low lift, DC blocker, level */
FX_INLINE void sl_out(fx_ctx *c, sl_st *s, int i0, int i1, float l0, float dl)
{
    fxd_bq2 q = fxd_bq_dup(&s->shelf);
    fx2 lp = FXD_PAIR(s->z, Z_LP), sp = FXD_PAIR(s->z, Z_SP), s0 = FXD_PAIR(s->z, Z_S0), s1 = FXD_PAIR(s->z, Z_S1);
    fx2 dcx = FXD_PAIR(s->z, Z_DCX), dcy = FXD_PAIR(s->z, Z_DCY);
    fx2 glo = fx2_dup(s->glo), ghi = fx2_dup(s->ghi), lv = fx2_dup(l0), ld = fx2_dup(dl);
    for (int i = i0; i < i1; i++) {
        fx2 y;
        lp += SL_LPA * (fx2_ld(c, i) - lp);
        sp += SL_SPA * (lp - sp);
        fx2 v = glo * sp + ghi * (lp - sp);
        FXD_BQ(q, s0, s1, v, y);
        fx2 o = y - dcx + 0.9995f * dcy;
        dcx = y; dcy = o;
        lv += ld;
        fx2_st(c, i, o * lv);
    }
    FXD_PUT(s->z, Z_LP, lp); FXD_PUT(s->z, Z_SP, sp); FXD_PUT(s->z, Z_S0, s0); FXD_PUT(s->z, Z_S1, s1);
    FXD_PUT(s->z, Z_DCX, dcx); FXD_PUT(s->z, Z_DCY, dcy);
}

static void sludge_proc(fx_ctx *c)
{
    sl_st *s = FX_ST(sl_st, c);
    float inv_n = fx_div(1.0f, (float)c->n);
    float g0 = sl_gain(FX_P0(c, SF_WOOL)), g1 = sl_gain(FX_P(c, SF_WOOL));
    float l0 = fxd_db(fx_clamp_safe(FX_P0(c, SF_LEVEL), -30.0f, 12.0f)) * 0.7f;
    float l1 = fxd_db(fx_clamp_safe(FX_P(c, SF_LEVEL), -30.0f, 12.0f)) * 0.7f;
    float dg = (g1 - g0) * inv_n, dl = (l1 - l0) * inv_n;
    for (int i0 = 0; i0 < c->n; i0 += FXD_CH) {
        int i1 = c->n - i0 > FXD_CH ? i0 + FXD_CH : c->n;
        sl_in(c, s, i0, i1);
        fxd_up(c, s->os, s->up, i0, i1);
        sl_stage1(s, 2 * (i1 - i0), g0 + dg * (float)i0, 0.5f * dg);
        sl_stage2(s, 2 * (i1 - i0));
        fxd_down(c, s->os, s->dn, i0, i1);
        sl_out(c, s, i0, i1, l0 + dl * (float)i0, dl);
    }
    for (int k = 0; k < Z_N; k++)                         /* denormals / NaN: flush once per block */
        for (int j = 0; j < 2; j++) s->z[k][j] = fx_abs(s->z[k][j]) < FX_TINY ? 0.0f : fx_finite(s->z[k][j]);
    for (int k = 0; k < 4; k++)
        for (int j = 0; j < 2; j++) {
            s->up[k][j] = fx_abs(s->up[k][j]) < FX_TINY ? 0.0f : fx_finite(s->up[k][j]);
            s->dn[k][j] = fx_abs(s->dn[k][j]) < FX_TINY ? 0.0f : fx_finite(s->dn[k][j]);
        }
}

FX_MODULE_IC(sludge, "Sludge Fuzz", "SLF", FX_CAT_DRV, 2, "thick gated fuzz, pinch + tilt EQ, 2x oversampled",
             PARAMS, sl_st, 0)
