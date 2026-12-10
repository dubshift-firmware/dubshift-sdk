/* vibe.c - library module: a photocell phase-shifter in the spirit of the late-60s "vibe" units.
 *
 * Four allpass stages with deliberately mismatched corners (x1, x3.3, x0.45, x1.9 of the lamp frequency), so the
 * notches are irregular and soft instead of the even comb of a phaser. The lamp follows a sine LFO through a
 * photocell model: brightness squared (more time in the dark), a fast attack and a slow release (the cell's lag),
 * mapped exponentially from ~70 Hz to ~1.2 kHz by Intensity. Mode Chorus mixes dry and wet 50/50 (the throb),
 * Vibrato is wet only (pitch wobble). Stereo track: one lamp for both sides, as in the original.
 */
#define FX_FLAGS FXF_STEREO_IN
#include "fx.h"
#include "fxlib.h"

enum { VB_SPEED, VB_INT, VB_MODE, VB_LEVEL };

#define PARAMS(P)                                                                                   \
    P(VB_SPEED, "Speed",     FX_U_HZ,    0.5f,  10.0f,  2.5f, FX_EXP)                               \
    P(VB_INT,   "Intensity", FX_U_PCT,   0.0f, 100.0f, 75.0f, FX_LIN)                               \
    P(VB_MODE,  "Mode",      FX_U_NONE,  0.0f,   1.0f,  0.0f, FX_ENUM)                              \
    P(VB_LEVEL, "Level",     FX_U_DB,  -24.0f,  12.0f,  0.0f, FX_LIN | FX_RAMP)

typedef struct { float x1[4], y1[4]; } vb_ch;
typedef struct { float ph, lamp, a[4]; vb_ch ch[2]; } vb_st;

static const float VB_MUL[4] = { 1.0f, 3.3f, 0.45f, 1.9f };

static float vb_a(float fc)
{
    float w = fx_clamp_safe(fc, 20.0f, 9000.0f) * (FX_PI / FX_FS), w2 = w * w;
    float t = w * (1.0f + w2 * (1.0f / 3.0f + w2 * (2.0f / 15.0f)));
    return fx_div(t - 1.0f, t + 1.0f);
}

FX_INLINE void vb_run(float *x, int n, vb_ch *s, const float *a, const float *da, float dry, float wet, float l, float dl)
{
    float a0 = a[0], a1 = a[1], a2 = a[2], a3 = a[3];
    float p0 = s->x1[0], p1 = s->x1[1], p2 = s->x1[2], p3 = s->x1[3];
    float q0 = s->y1[0], q1 = s->y1[1], q2 = s->y1[2], q3 = s->y1[3];
    for (int i = 0; i < n; i++, a0 += da[0], a1 += da[1], a2 += da[2], a3 += da[3], l += dl) {
        float in = x[i], v;
        v = a0 * (in - q0) + p0; p0 = in; q0 = v;
        float u = a1 * (v - q1) + p1; p1 = v; q1 = u;
        v = a2 * (u - q2) + p2; p2 = u; q2 = v;
        u = a3 * (v - q3) + p3; p3 = v; q3 = u;
        x[i] = (dry * in + wet * u) * l;
    }
    s->x1[0] = fx_finite(p0); s->x1[1] = fx_finite(p1); s->x1[2] = fx_finite(p2); s->x1[3] = fx_finite(p3);
    s->y1[0] = fx_abs(q0) < FX_TINY ? 0.0f : fx_finite(q0); s->y1[1] = fx_abs(q1) < FX_TINY ? 0.0f : fx_finite(q1);
    s->y1[2] = fx_abs(q2) < FX_TINY ? 0.0f : fx_finite(q2); s->y1[3] = fx_abs(q3) < FX_TINY ? 0.0f : fx_finite(q3);
}

static void vibe_init(fx_ctx *c)
{
    vb_st *s = FX_ST(vb_st, c);
    s->ph = 0.75f; s->lamp = 0.0f;
    for (int k = 0; k < 4; k++) s->a[k] = vb_a(70.0f * VB_MUL[k]);
}

static void vibe_proc(fx_ctx *c)
{
    vb_st *s = FX_ST(vb_st, c);
    float n = (float)c->n;
    float ph = s->ph + fx_clamp_safe(FX_P(c, VB_SPEED), 0.1f, 20.0f) * n * (1.0f / FX_FS);
    if (ph >= 1.0f) ph -= 1.0f;
    s->ph = ph;
    float b = 0.5f + 0.5f * fx_sin01(ph);
    b *= b;                                     /* more time in the dark */
    /* photocell: ~4 ms attack, ~25 ms release, per block of n frames */
    float k = fx_exp2(-n * (b > s->lamp ? 1.0f / (0.004f * FX_FS) : 1.0f / (0.025f * FX_FS)) * 1.4427f);
    float lamp = b + k * (s->lamp - b);
    s->lamp = fx_clamp_safe(lamp, 0.0f, 1.0f);
    float in = fx_clamp(FX_P(c, VB_INT) * 0.01f, 0.0f, 1.0f);
    float fc = 70.0f * fx_exp2(in * 4.1f * s->lamp), e[4], da[4];
    for (int j = 0; j < 4; j++) { e[j] = vb_a(fc * VB_MUL[j]); da[j] = (e[j] - s->a[j]) / n; }
    int vib = FX_P(c, VB_MODE) > 0.5f;
    float dry = vib ? 0.0f : 0.6f, wet = vib ? 1.0f : 0.6f;
    float l0 = fx_exp2(FX_P0(c, VB_LEVEL) * (1.0f / 6.0206f)), l1 = fx_exp2(FX_P(c, VB_LEVEL) * (1.0f / 6.0206f));
    vb_run(c->l, c->n, &s->ch[0], s->a, da, dry, wet, l0, (l1 - l0) / n);
    if (c->r) vb_run(c->r, c->n, &s->ch[1], s->a, da, dry, wet, l0, (l1 - l0) / n);
    for (int j = 0; j < 4; j++) s->a[j] = e[j];
}

FX_MODULE_INIT(vibe, "Vibe", "VIB", FX_CAT_MOD, 1, "photocell phase vibe, chorus/vibrato", PARAMS, vb_st, 0)
