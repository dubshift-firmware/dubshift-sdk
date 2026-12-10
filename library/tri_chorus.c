/* tri_chorus.c - library module: a three-voice stereo ensemble chorus.
 *
 * The input (L + R on a stereo track) feeds one line; three taps (10 ms +- up to 4 ms) are swept by sine LFOs a third
 * of a period apart, so the sum never stops moving and never sounds like a single wobble. Voice 1 goes left,
 * voice 3 right, voice 2 to both: a wide, lush image. Mono track: all three voices in the one output.
 * As in chorus.c, the LFOs are evaluated per block and the taps ramp across it.
 */
#define FX_FLAGS FXF_STEREO_IN
#include "fx.h"
#include "fxlib.h"

#define TC_N 1024

enum { TC_RATE, TC_DEPTH, TC_MIX, TC_TONE };

#define PARAMS(P)                                                                                   \
    P(TC_RATE,  "Rate",  FX_U_HZ,     0.05f,    3.0f,    0.4f, FX_EXP)                              \
    P(TC_DEPTH, "Depth", FX_U_PCT,    0.0f,   100.0f,   60.0f, FX_LIN | FX_RAMP)                    \
    P(TC_MIX,   "Mix",   FX_U_PCT,    0.0f,   100.0f,   50.0f, FX_LIN | FX_RAMP)                    \
    P(TC_TONE,  "Tone",  FX_U_HZ,  1500.0f, 12000.0f, 7000.0f, FX_EXP)

typedef struct { float ph, d[3], lp[3]; int w; } tc_st;

static float tc_delay(float ph, float depth) { return (10.0f + depth * 4.0f * fx_sin01(ph)) * (FX_FS / 1000.0f); }

static void tchorus_init(fx_ctx *c)
{
    tc_st *s = FX_ST(tc_st, c);
    float *b = (float *)c->ext;
    for (int i = 0; i < TC_N; i++) b[i] = 0.0f;
    s->ph = 0.0f; s->w = 0;
    for (int k = 0; k < 3; k++) { s->d[k] = tc_delay(0.0f, 0.0f); s->lp[k] = 0.0f; }
}

static void tchorus_proc(fx_ctx *c)
{
    tc_st *s = FX_ST(tc_st, c);
    float n = (float)c->n, *L = c->l, *R = c->r;
    float ph = s->ph + fx_clamp_safe(FX_P(c, TC_RATE), 0.01f, 20.0f) * n * (1.0f / FX_FS);
    if (ph >= 1.0f) ph -= 1.0f;
    s->ph = ph;
    float dep = fx_clamp(FX_P(c, TC_DEPTH) * 0.01f, 0.0f, 1.0f), e[3], dd[3];
    for (int k = 0; k < 3; k++) {
        float p = ph + (float)k * (1.0f / 3.0f);
        if (p >= 1.0f) p -= 1.0f;
        e[k] = tc_delay(p, dep);
        dd[k] = (e[k] - s->d[k]) / n;
    }
    float m0 = fx_clamp(FX_P0(c, TC_MIX) * 0.01f, 0.0f, 1.0f), m1 = fx_clamp(FX_P(c, TC_MIX) * 0.01f, 0.0f, 1.0f);
    float dg = 1.0f - 0.5f * m0, ddg = (0.5f * m0 - 0.5f * m1) / n;
    float wg = 0.6f * m0, dwg = 0.6f * (m1 - m0) / n;
    float a = fx_lpc(fx_clamp_safe(FX_P(c, TC_TONE), 500.0f, 16000.0f));
    fx_dly dl = { (float *)c->ext, TC_N, s->w };
    float d0 = s->d[0], d1 = s->d[1], d2 = s->d[2], z0 = s->lp[0], z1 = s->lp[1], z2 = s->lp[2];
    for (int i = 0; i < c->n; i++, d0 += dd[0], d1 += dd[1], d2 += dd[2], dg += ddg, wg += dwg) {
        float l = L[i], r = R ? R[i] : l;
        float y0 = fx_dly_get(&dl, d0), y1 = fx_dly_get(&dl, d1), y2 = fx_dly_get(&dl, d2);
        fx_dly_put(&dl, 0.5f * (l + r));
        z0 += a * (y0 - z0); z1 += a * (y1 - z1); z2 += a * (y2 - z2);
        if (R) { L[i] = dg * l + wg * (z0 + 0.6f * z1); R[i] = dg * r + wg * (z2 + 0.6f * z1); }
        else L[i] = dg * l + wg * 0.6f * (z0 + z1 + z2);
    }
    s->w = dl.w;
    s->d[0] = e[0]; s->d[1] = e[1]; s->d[2] = e[2];
    s->lp[0] = fx_abs(z0) < FX_TINY ? 0.0f : fx_finite(z0);
    s->lp[1] = fx_abs(z1) < FX_TINY ? 0.0f : fx_finite(z1);
    s->lp[2] = fx_abs(z2) < FX_TINY ? 0.0f : fx_finite(z2);
}

FX_MODULE_INIT(tchorus, "Tri Chorus", "TRC", FX_CAT_MOD, 1, "three-voice stereo ensemble", PARAMS, tc_st,
               TC_N * sizeof(float))
