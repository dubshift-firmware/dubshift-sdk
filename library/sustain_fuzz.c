/* sustain_fuzz.c - library module: a four-stage sustainer fuzz in the spirit of the big "pi" fuzz boxes.
 *
 * The circuit idea: an input booster, then two cascaded transistor clipping stages - each AC-coupled (~100 Hz) and
 * band-limited by its feedback cap (~3.4 kHz, ~2.5 kHz), with diode pairs that clip softly and a touch unevenly -
 * which gives the endless sustain and the smooth, violin-like top. Then the passive tone stack: a lowpass branch
 * (~480 Hz) and a highpass branch (~1.1 kHz) blended by Tone, leaving the famous mid scoop in the middle; Mids pulls
 * the scoop back up (0 = classic scoop, 100 = flat). An output recovery stage makes up the stack's loss.
 *
 * Sustain: gain of the clipping stages (both move, 14 .. 40 dB into stage 1). Volume: dB.
 * DSP: both clipping stages run at 2x (polyphase half-band) as anti-aliased (ADAA) waveshapers; stereo pairs
 * (FXF_PAIRS).
 */
#define FX_FLAGS FXF_PAIRS
#include "fx.h"
#include "fxlib.h"
#include "fxdrive.h"

enum { MF_SUST, MF_TONE, MF_LEVEL, MF_MIDS };

#define PARAMS(P)                                                                                   \
    P(MF_SUST,  "Sustain", FX_U_PCT,   0.0f, 100.0f, 65.0f, FX_LIN | FX_RAMP)                       \
    P(MF_TONE,  "Tone",    FX_U_PCT,   0.0f, 100.0f, 50.0f, FX_LIN | FX_RAMP)                       \
    P(MF_LEVEL, "Volume",  FX_U_DB,  -30.0f,  12.0f, -6.0f, FX_LIN | FX_RAMP)                       \
    P(MF_MIDS,  "Mids",    FX_U_PCT,   0.0f, 100.0f,  0.0f, FX_LIN | FX_RAMP)

enum { Z_HP, Z_H1, Z_AX, Z_AF, Z_L1, Z_H2, Z_BX, Z_BF, Z_L2, Z_TL, Z_TH, Z_DCX, Z_DCY, Z_N };

typedef struct {
    fx2 os[2 * FXD_CH];                                   /* 2x scratch (first member: pair-aligned) */
    float up[4][2], dn[4][2], z[Z_N][2];
} mf_st;

#define MF_HPA 0.004264f                                  /* fx_lpc(30 Hz): input coupling */
#define MF_H 0.00710f                                     /* fx_lpc(100 Hz) at 2x: stage coupling */
#define MF_L1 0.2155f                                     /* fx_lpc(3.4 kHz) at 2x */
#define MF_L2 0.1632f                                     /* fx_lpc(2.5 kHz) at 2x */
#define MF_TL 0.0661f                                     /* fx_lpc(480 Hz): tone stack, low branch */
#define MF_TH 0.1452f                                     /* fx_lpc(1.1 kHz): tone stack, high branch */
#define MF_BIAS 0.06f                                     /* the uneven diodes / transistor */
#define MF_TB (MF_BIAS * (1.5f - 0.5f * MF_BIAS * MF_BIAS))

static float mf_g1(float u) { u = fx_clamp_safe(u, 0.0f, 100.0f) * 0.01f; return 5.0f + 95.0f * u * u; }
static float mf_g2(float u) { u = fx_clamp_safe(u, 0.0f, 100.0f) * 0.01f; return 4.0f + 16.0f * u; }

static void sfuzz_init(fx_ctx *c) { (void)c; }

/* pass 1 (1x): coupling + the input booster (clean, x 3) */
FX_INLINE void mf_in(fx_ctx *c, mf_st *s, int i0, int i1)
{
    fx2 hp = FXD_PAIR(s->z, Z_HP);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i);
        hp += MF_HPA * (x - hp);
        fx2_st(c, i, 3.0f * (x - hp));
    }
    FXD_PUT(s->z, Z_HP, hp);
}

/* pass 2 (2x): clipping stage 1 - coupling, gain, ADAA shaper, feedback-cap roll-off */
FX_INLINE void mf_stage1(mf_st *s, int m, float g0, float dg)
{
    fx2 g = fx2_dup(g0), gd = fx2_dup(dg), b = fx2_dup(MF_BIAS);
    fx2 h1 = FXD_PAIR(s->z, Z_H1), ax = FXD_PAIR(s->z, Z_AX), af = FXD_PAIR(s->z, Z_AF), l1 = FXD_PAIR(s->z, Z_L1);
    for (int k = 0; k < m; k++) {
        fx2 v = s->os[k];
        h1 += MF_H * (v - h1);
        g += gd;
        v = fxd_cubic_aa((v - h1) * g + b, &ax, &af) - MF_TB;
        l1 += MF_L1 * (v - l1);
        s->os[k] = l1;
    }
    FXD_PUT(s->z, Z_H1, h1); FXD_PUT(s->z, Z_AX, ax); FXD_PUT(s->z, Z_AF, af); FXD_PUT(s->z, Z_L1, l1);
}

/* pass 3 (2x): clipping stage 2 */
FX_INLINE void mf_stage2(mf_st *s, int m, float g0, float dg)
{
    fx2 g = fx2_dup(g0), gd = fx2_dup(dg), b = fx2_dup(-MF_BIAS);
    fx2 h2 = FXD_PAIR(s->z, Z_H2), bx = FXD_PAIR(s->z, Z_BX), bf = FXD_PAIR(s->z, Z_BF), l2 = FXD_PAIR(s->z, Z_L2);
    for (int k = 0; k < m; k++) {
        fx2 v = s->os[k];
        h2 += MF_H * (v - h2);
        g += gd;
        v = fxd_cubic_aa((v - h2) * g + b, &bx, &bf) + MF_TB;
        l2 += MF_L2 * (v - l2);
        s->os[k] = l2;
    }
    FXD_PUT(s->z, Z_H2, h2); FXD_PUT(s->z, Z_BX, bx); FXD_PUT(s->z, Z_BF, bf); FXD_PUT(s->z, Z_L2, l2);
}

/* pass 4 (1x): tone stack, Mids, DC blocker, recovery + volume */
FX_INLINE void mf_out(fx_ctx *c, mf_st *s, int i0, int i1, float t0, float dt, float m0, float dm, float l0, float dl)
{
    fx2 tl = FXD_PAIR(s->z, Z_TL), th = FXD_PAIR(s->z, Z_TH), dcx = FXD_PAIR(s->z, Z_DCX), dcy = FXD_PAIR(s->z, Z_DCY);
    fx2 t = fx2_dup(t0), td = fx2_dup(dt), mi = fx2_dup(m0), md = fx2_dup(dm), lv = fx2_dup(l0), ld = fx2_dup(dl);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i);
        tl += MF_TL * (x - tl);
        th += MF_TH * (x - th);
        t += td; mi += md;
        fx2 y = tl + t * ((x - th) - tl);
        y += mi * (x - y);
        fx2 o = y - dcx + 0.9995f * dcy;
        dcx = y; dcy = o;
        lv += ld;
        fx2_st(c, i, o * lv * (1.0f - 0.6f * mi));     /* flat is ~8 dB louder than the scoop */
    }
    FXD_PUT(s->z, Z_TL, tl); FXD_PUT(s->z, Z_TH, th); FXD_PUT(s->z, Z_DCX, dcx); FXD_PUT(s->z, Z_DCY, dcy);
}

static void sfuzz_proc(fx_ctx *c)
{
    mf_st *s = FX_ST(mf_st, c);
    float inv_n = fx_div(1.0f, (float)c->n);
    float a0 = mf_g1(FX_P0(c, MF_SUST)), a1 = mf_g1(FX_P(c, MF_SUST));
    float b0 = mf_g2(FX_P0(c, MF_SUST)), b1 = mf_g2(FX_P(c, MF_SUST));
    float t0 = fx_clamp_safe(FX_P0(c, MF_TONE), 0.0f, 100.0f) * 0.01f, t1 = fx_clamp_safe(FX_P(c, MF_TONE), 0.0f, 100.0f) * 0.01f;
    float m0 = fx_clamp_safe(FX_P0(c, MF_MIDS), 0.0f, 100.0f) * 0.01f, m1 = fx_clamp_safe(FX_P(c, MF_MIDS), 0.0f, 100.0f) * 0.01f;
    /* the stack loses ~6 dB in the middle: the recovery stage makes it up so Volume 0 dB stays near unity at noon */
    float l0 = fxd_db(fx_clamp_safe(FX_P0(c, MF_LEVEL), -30.0f, 12.0f)) * 1.55f;
    float l1 = fxd_db(fx_clamp_safe(FX_P(c, MF_LEVEL), -30.0f, 12.0f)) * 1.55f;
    float da = (a1 - a0) * inv_n, db = (b1 - b0) * inv_n, dt = (t1 - t0) * inv_n, dm = (m1 - m0) * inv_n,
          dl = (l1 - l0) * inv_n;
    for (int i0 = 0; i0 < c->n; i0 += FXD_CH) {
        int i1 = c->n - i0 > FXD_CH ? i0 + FXD_CH : c->n;
        float t = (float)i0;
        mf_in(c, s, i0, i1);
        fxd_up(c, s->os, s->up, i0, i1);
        mf_stage1(s, 2 * (i1 - i0), a0 + da * t, 0.5f * da);
        mf_stage2(s, 2 * (i1 - i0), b0 + db * t, 0.5f * db);
        fxd_down(c, s->os, s->dn, i0, i1);
        mf_out(c, s, i0, i1, t0 + dt * t, dt, m0 + dm * t, dm, l0 + dl * t, dl);
    }
    for (int k = 0; k < Z_N; k++)                         /* denormals / NaN: flush once per block */
        for (int j = 0; j < 2; j++) s->z[k][j] = fx_abs(s->z[k][j]) < FX_TINY ? 0.0f : fx_finite(s->z[k][j]);
    for (int k = 0; k < 4; k++)
        for (int j = 0; j < 2; j++) {
            s->up[k][j] = fx_abs(s->up[k][j]) < FX_TINY ? 0.0f : fx_finite(s->up[k][j]);
            s->dn[k][j] = fx_abs(s->dn[k][j]) < FX_TINY ? 0.0f : fx_finite(s->dn[k][j]);
        }
}

FX_MODULE_INIT(sfuzz, "Sustain Fuzz", "SUF", FX_CAT_DRV, 2, "four-stage sustainer, scooped tone, 2x oversampled",
               PARAMS, mf_st, 0)
