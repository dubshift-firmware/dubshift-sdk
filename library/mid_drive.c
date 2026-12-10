/* mid_drive.c - library module: a mid-hump overdrive in the spirit of the classic green screamer-type pedals.
 *
 * The circuit idea: a non-inverting op-amp whose gain network (4.7k + 47 nF) only lets the band above ~720 Hz be
 * amplified; a diode pair in the feedback path soft-clips that amplified band, and the op-amp output is the clean
 * input PLUS the clipped band. That is where the mid hump, the tight lows and the "amp-like" touch come from: the
 * lows never clip. The feedback cap (51 pF) rolls the amplified band off, lower as Drive grows (3 kHz at full).
 * Then the tone circuit: a fixed 723 Hz pole the Tone knob blends against the full band (dark .. bright).
 *
 * Drive: gain of the band 22 .. 47 dB (audio taper). Tone: 0 = dark, 100 = bright. Level: output, dB.
 * DSP: the clipping runs at 2x (polyphase half-band) with an anti-aliased (ADAA) soft clip; stereo pairs (FXF_PAIRS).
 */
#define FX_FLAGS FXF_PAIRS
#include "fx.h"
#include "fxlib.h"
#include "fxdrive.h"

enum { MD_DRIVE, MD_TONE, MD_LEVEL };

#define PARAMS(P)                                                                                   \
    P(MD_DRIVE, "Drive", FX_U_PCT,    0.0f,  100.0f,   50.0f, FX_LIN | FX_RAMP)                     \
    P(MD_TONE,  "Tone",  FX_U_HZ,   700.0f, 6000.0f, 2200.0f, FX_EXP | FX_RAMP)                     \
    P(MD_LEVEL, "Level", FX_U_DB,   -24.0f,   12.0f,    0.0f, FX_LIN | FX_RAMP)

enum { Z_HP, Z_BAND, Z_FB, Z_AX, Z_AF, Z_TN, Z_DCX, Z_DCY, Z_N };

typedef struct {
    fx2 os[2 * FXD_CH];                                   /* 2x scratch (first member: pair-aligned) */
    fx2 cl[FXD_CH];                                       /* the clean input of the chunk */
    float a_fb;                                           /* feedback-cap pole at 2x */
    float tone, tone0;                                    /* tone blend: target, previous block */
    float up[4][2], dn[4][2], z[Z_N][2];
} md_st;

#define MD_HPA 0.002846f                                  /* fx_lpc(20 Hz) at 44.1 k: input coupling */
#define MD_BANDA 0.0975f                                  /* fx_lpc(720 Hz): the gain network's corner */
#define MD_TONEA 0.0979f                                  /* fx_lpc(723 Hz): the tone circuit's fixed pole */
#define MD_VD 0.55f                                       /* diode knee, relative to full scale */

static float md_gain(float d)                             /* band gain 1 + (51k + 950k d^2) / 4.7k */
{
    d = fx_clamp_safe(d, 0.0f, 100.0f) * 0.01f;
    return 1.0f + (51.0f + 950.0f * d * d) * (1.0f / 4.7f);
}

static void mdrive_init(fx_ctx *c) { (void)c; }

static void mdrive_ctl(fx_ctx *c)
{
    md_st *s = FX_ST(md_st, c);
    float d = fx_clamp_safe(FX_P(c, MD_DRIVE), 0.0f, 100.0f) * 0.01f;
    float r = 51.0f + 950.0f * d * d;                     /* kOhm */
    float fc = fx_div(1.0f, 6.2831853f * r * 1e3f * 51e-12f);
    float a = fx_lpc(fx_min(fc, 20000.0f) * 0.5f);         /* the pole runs at 2x */
    /* Tone knob (700 .. 6000 Hz, exp) -> blend 0.08 .. 1.0 of the band above the 723 Hz pole */
    float t = fx_clamp_safe(FX_P(c, MD_TONE), 700.0f, 6000.0f);
    float u = fx_div(fx_log2(fx_div(t, 700.0f)), 3.0995f);    /* log2(6000 / 700) */
    float tb = 0.08f + 0.92f * u * u;
    if (c->first) s->tone0 = tb;                         /* ctl runs only when a knob moved: proc ramps tone0 -> tone */
    s->a_fb = a; s->tone = tb;
}

/* pass 1 (1x): coupling high-pass; keep the clean signal, hand the band above 720 Hz to the oversampler */
FX_INLINE void md_in(fx_ctx *c, md_st *s, int i0, int i1)
{
    fx2 hp = FXD_PAIR(s->z, Z_HP), bd = FXD_PAIR(s->z, Z_BAND);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i);
        hp += MD_HPA * (x - hp);
        x = x - hp;
        bd += MD_BANDA * (x - bd);
        s->cl[i - i0] = x;
        fx2_st(c, i, x - bd);
    }
    FXD_PUT(s->z, Z_HP, hp); FXD_PUT(s->z, Z_BAND, bd);
}

/* pass 2 (2x): gain, feedback-cap pole, then the diodes (ADAA soft clip) */
FX_INLINE void md_clip(md_st *s, int m, float g0, float dg, float a)
{
    fx2 g = fx2_dup(g0), gd = fx2_dup(dg), ka = fx2_dup(a), fb = FXD_PAIR(s->z, Z_FB);
    for (int k = 0; k < m; k++) {
        g += gd;
        fb += ka * (s->os[k] * g - fb);
        s->os[k] = fb;
    }
    FXD_PUT(s->z, Z_FB, fb);
    fx2 ax = FXD_PAIR(s->z, Z_AX), af = FXD_PAIR(s->z, Z_AF);
    for (int k = 0; k < m; k++)
        s->os[k] = MD_VD * fxd_cubic_aa(s->os[k] * (1.0f / MD_VD), &ax, &af);
    FXD_PUT(s->z, Z_AX, ax); FXD_PUT(s->z, Z_AF, af);
}

/* pass 3 (1x): clean + clipped band, tone, DC blocker, level */
FX_INLINE void md_out(fx_ctx *c, md_st *s, int i0, int i1, float t0, float dt, float l0, float dl)
{
    fx2 tn = FXD_PAIR(s->z, Z_TN), dcx = FXD_PAIR(s->z, Z_DCX), dcy = FXD_PAIR(s->z, Z_DCY);
    fx2 tb = fx2_dup(t0), tdb = fx2_dup(dt), lv = fx2_dup(l0), ld = fx2_dup(dl);
    for (int i = i0; i < i1; i++) {
        fx2 y = s->cl[i - i0] + fx2_ld(c, i);
        tn += MD_TONEA * (y - tn);
        tb += tdb;
        y = tn + tb * (y - tn);
        fx2 o = y - dcx + 0.9995f * dcy;
        dcx = y; dcy = o;
        lv += ld;
        fx2_st(c, i, o * lv);
    }
    FXD_PUT(s->z, Z_TN, tn); FXD_PUT(s->z, Z_DCX, dcx); FXD_PUT(s->z, Z_DCY, dcy);
}

static void mdrive_proc(fx_ctx *c)
{
    md_st *s = FX_ST(md_st, c);
    float inv_n = fx_div(1.0f, (float)c->n);
    float g0 = md_gain(FX_P0(c, MD_DRIVE)), g1 = md_gain(FX_P(c, MD_DRIVE));
    float l0 = fxd_db(fx_clamp_safe(FX_P0(c, MD_LEVEL), -24.0f, 12.0f)) * 0.6f;
    float l1 = fxd_db(fx_clamp_safe(FX_P(c, MD_LEVEL), -24.0f, 12.0f)) * 0.6f;
    float dg = (g1 - g0) * inv_n, dl = (l1 - l0) * inv_n, dt = (s->tone - s->tone0) * inv_n;
    for (int i0 = 0; i0 < c->n; i0 += FXD_CH) {
        int i1 = c->n - i0 > FXD_CH ? i0 + FXD_CH : c->n;
        md_in(c, s, i0, i1);
        fxd_up(c, s->os, s->up, i0, i1);
        md_clip(s, 2 * (i1 - i0), g0 + dg * (float)i0, 0.5f * dg, s->a_fb);
        fxd_down(c, s->os, s->dn, i0, i1);
        md_out(c, s, i0, i1, s->tone0 + dt * (float)i0, dt, l0 + dl * (float)i0, dl);
    }
    s->tone0 = s->tone;
    for (int k = 0; k < Z_N; k++)                         /* denormals / NaN: flush once per block */
        for (int j = 0; j < 2; j++) s->z[k][j] = fx_abs(s->z[k][j]) < FX_TINY ? 0.0f : fx_finite(s->z[k][j]);
    for (int k = 0; k < 4; k++)
        for (int j = 0; j < 2; j++) {
            s->up[k][j] = fx_abs(s->up[k][j]) < FX_TINY ? 0.0f : fx_finite(s->up[k][j]);
            s->dn[k][j] = fx_abs(s->dn[k][j]) < FX_TINY ? 0.0f : fx_finite(s->dn[k][j]);
        }
}

FX_MODULE_IC(mdrive, "Mid Drive", "MDR", FX_CAT_DRV, 2, "mid-hump overdrive, soft diodes, 2x oversampled", PARAMS, md_st, 0)
