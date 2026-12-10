/* phaser.c - library module: a classic analog phaser, 4 / 6 / 8 allpass stages.
 *
 * A chain of first-order allpasses whose common corner is swept exponentially by a sine LFO around Center (Depth:
 * up to +-2 octaves), optional feedback around the chain (0 = the vintage one-knob sound, more = vocal resonance),
 * mixed 50/50 with the dry signal at the default Mix (= the deepest notches). 4 stages give two notches (the
 * classic small orange box), 8 give four. Stereo track: right LFO half a period behind.
 *
 * The allpass coefficient a = (t - 1) / (t + 1), t = tan(pi fc / fs), is computed at the block ends (t by a 3-term
 * series, accurate to 0.3 % up to 8 kHz) and ramped across the block.
 */
#define FX_FLAGS FXF_STEREO_IN
#include "fx.h"
#include "fxlib.h"

#define PH_MAXS 8

enum { PH_RATE, PH_DEPTH, PH_CENTER, PH_FDBK, PH_STAGES, PH_MIX };

#define PARAMS(P)                                                                                   \
    P(PH_RATE,   "Rate",     FX_U_HZ,    0.03f,    8.0f,   0.5f, FX_EXP)                            \
    P(PH_DEPTH,  "Depth",    FX_U_PCT,   0.0f,   100.0f, 100.0f, FX_LIN)                            \
    P(PH_CENTER, "Center",   FX_U_HZ,  150.0f,  2000.0f, 500.0f, FX_EXP)                            \
    P(PH_FDBK,   "Feedback", FX_U_PCT,   0.0f,    90.0f,   0.0f, FX_LIN | FX_RAMP)                  \
    P(PH_STAGES, "Stages",   FX_U_NONE,  0.0f,     2.0f,   0.0f, FX_ENUM)                           \
    P(PH_MIX,    "Mix",      FX_U_PCT,   0.0f,   100.0f,  50.0f, FX_LIN | FX_RAMP)

typedef struct { float x1[PH_MAXS], y1[PH_MAXS], fbz; } ph_ch;
typedef struct { float ph, a[2]; ph_ch ch[2]; } ph_st;

static float ph_coef(float ph, float dep, float ctr)
{
    float fc = fx_clamp_safe(ctr * fx_exp2(2.0f * dep * fx_sin01(ph)), 30.0f, 8000.0f);
    float w = fc * (FX_PI / FX_FS), w2 = w * w;
    float t = w * (1.0f + w2 * (1.0f / 3.0f + w2 * (2.0f / 15.0f)));
    return fx_div(t - 1.0f, t + 1.0f);
}

/* one channel, NS stages (a literal 4 / 6 / 8 at each call: the chain unrolls and the stage state stays in
 * registers for the whole block instead of memory traffic per stage per sample) */
FX_INLINE void ph_run(float *x, int n, ph_ch *s, const int ns, float a, float da, float fb, float dfb, float m, float dm)
{
    float p[PH_MAXS], q[PH_MAXS], fbz = s->fbz;
    for (int k = 0; k < ns; k++) { p[k] = s->x1[k]; q[k] = s->y1[k]; }
    for (int i = 0; i < n; i++, a += da, fb += dfb, m += dm) {
        float in = x[i], v = in + fb * fbz;
        for (int k = 0; k < ns; k++) {          /* y = a x + x1 - a y1 */
            float y = a * (v - q[k]) + p[k];
            p[k] = v; q[k] = y; v = y;
        }
        fbz = fx_softclip(v, 2.0f);
        x[i] = in + m * (v - in);
    }
    s->fbz = fx_finite(fbz);
    for (int k = 0; k < ns; k++) {
        s->x1[k] = fx_abs(p[k]) < FX_TINY ? 0.0f : fx_finite(p[k]);
        s->y1[k] = fx_abs(q[k]) < FX_TINY ? 0.0f : fx_finite(q[k]);
    }
}

FX_INLINE void ph_any(float *x, int n, ph_ch *s, int ns, float a, float da, float fb, float dfb, float m, float dm)
{
    if (ns == 4) ph_run(x, n, s, 4, a, da, fb, dfb, m, dm);
    else if (ns == 6) ph_run(x, n, s, 6, a, da, fb, dfb, m, dm);
    else ph_run(x, n, s, 8, a, da, fb, dfb, m, dm);
}

static void phaser_init(fx_ctx *c)
{
    ph_st *s = FX_ST(ph_st, c);
    s->ph = 0.0f;
    s->a[0] = s->a[1] = ph_coef(0.0f, 0.0f, FX_P(c, PH_CENTER));
}

static void phaser_proc(fx_ctx *c)
{
    ph_st *s = FX_ST(ph_st, c);
    float n = (float)c->n;
    float ph = s->ph + fx_clamp_safe(FX_P(c, PH_RATE), 0.01f, 20.0f) * n * (1.0f / FX_FS);
    if (ph >= 1.0f) ph -= 1.0f;
    s->ph = ph;
    float dep = fx_clamp(FX_P(c, PH_DEPTH) * 0.01f, 0.0f, 1.0f), ctr = FX_P(c, PH_CENTER);
    int st = (int)(fx_clamp(FX_P(c, PH_STAGES), 0.0f, 2.0f) + 0.5f), ns = 4 + 2 * st;
    float e0 = ph_coef(ph, dep, ctr), e1 = ph_coef(ph < 0.5f ? ph + 0.5f : ph - 0.5f, dep, ctr);
    float fb0 = fx_clamp(FX_P0(c, PH_FDBK) * 0.01f, 0.0f, 0.9f), fb1 = fx_clamp(FX_P(c, PH_FDBK) * 0.01f, 0.0f, 0.9f);
    float m0 = fx_clamp(FX_P0(c, PH_MIX) * 0.01f, 0.0f, 1.0f), m1 = fx_clamp(FX_P(c, PH_MIX) * 0.01f, 0.0f, 1.0f);
    ph_any(c->l, c->n, &s->ch[0], ns, s->a[0], (e0 - s->a[0]) / n, fb0, (fb1 - fb0) / n, m0, (m1 - m0) / n);
    if (c->r) ph_any(c->r, c->n, &s->ch[1], ns, s->a[1], (e1 - s->a[1]) / n, fb0, (fb1 - fb0) / n, m0, (m1 - m0) / n);
    s->a[0] = e0; s->a[1] = e1;
}

FX_MODULE_INIT(phaser, "Phaser", "PHS", FX_CAT_MOD, 1, "analog phaser, 4/6/8 stages", PARAMS, ph_st, 0)
