/* chorus.c - library module: a classic one-voice analog chorus (bucket-brigade style).
 *
 * One modulated delay per channel (7.5 ms +- up to 5 ms, sine LFO), darkened like a BBD line by Tone, mixed with the
 * dry signal (Mix 50 % = equal parts, the classic setting). On a stereo track the right LFO runs a quarter period
 * behind the left: a wide image from one knob set. The LFO is evaluated once per block and the delay ramps
 * linearly across the block (an LFO at <= 6 Hz is smooth over 1.5 ms), so the per-sample cost is one
 * interpolated read, one one-pole and the mix.
 */
#define FX_FLAGS FXF_STEREO_IN                  /* one LFO, two phases: never run dual-mono */
#include "fx.h"
#include "fxlib.h"

#define CH_N 1024                               /* frames per channel: 23 ms */

enum { CH_RATE, CH_DEPTH, CH_MIX, CH_TONE };

#define PARAMS(P)                                                                                   \
    P(CH_RATE,  "Rate",  FX_U_HZ,     0.1f,     6.0f,    0.8f, FX_EXP)                              \
    P(CH_DEPTH, "Depth", FX_U_PCT,    0.0f,   100.0f,   50.0f, FX_LIN | FX_RAMP)                    \
    P(CH_MIX,   "Mix",   FX_U_PCT,    0.0f,   100.0f,   50.0f, FX_LIN | FX_RAMP)                    \
    P(CH_TONE,  "Tone",  FX_U_HZ,  1500.0f, 12000.0f, 6000.0f, FX_EXP)

typedef struct {
    float ph;                                   /* LFO phase 0..1 */
    float d[2];                                 /* delay at the end of the last block, frames */
    float lp[2];
    int w;
} ch_st;

FX_INLINE void ch_run(float *x, int n, float *buf, int w, float d, float dd, float *lp, float a, float dg, float ddg,
                      float wg, float dwg)
{
    fx_dly dl = { buf, CH_N, w };
    float z = *lp;
    for (int i = 0; i < n; i++, d += dd, dg += ddg, wg += dwg) {
        float in = x[i], y = fx_dly_get(&dl, d);
        fx_dly_put(&dl, in);
        z += a * (y - z);
        x[i] = dg * in + wg * z;
    }
    *lp = fx_abs(z) < FX_TINY ? 0.0f : fx_finite(z);
}

static float ch_delay(float ph, float depth)
{
    return (7.5f + depth * 5.0f * fx_sin01(ph)) * (FX_FS / 1000.0f);
}

static void chorus_init(fx_ctx *c)
{
    ch_st *s = FX_ST(ch_st, c);
    float *b = (float *)c->ext;
    for (int i = 0; i < 2 * CH_N; i++) b[i] = 0.0f;
    s->ph = 0.0f; s->w = 0; s->lp[0] = s->lp[1] = 0.0f;
    s->d[0] = ch_delay(0.0f, 0.0f); s->d[1] = s->d[0];
}

static void chorus_proc(fx_ctx *c)
{
    ch_st *s = FX_ST(ch_st, c);
    float *b = (float *)c->ext, n = (float)c->n;
    float ph = s->ph + fx_clamp_safe(FX_P(c, CH_RATE), 0.01f, 20.0f) * n * (1.0f / FX_FS);
    if (ph >= 1.0f) ph -= 1.0f;
    s->ph = ph;
    float dep = fx_clamp(FX_P(c, CH_DEPTH) * 0.01f, 0.0f, 1.0f);
    float m0 = fx_clamp(FX_P0(c, CH_MIX) * 0.01f, 0.0f, 1.0f), m1 = fx_clamp(FX_P(c, CH_MIX) * 0.01f, 0.0f, 1.0f);
    float dg0 = 1.0f - 0.5f * m0, dg1 = 1.0f - 0.5f * m1;          /* 50 %: dry 0.75, wet 0.625 */
    float wg0 = m0 * (1.5f - 0.5f * m0), wg1 = m1 * (1.5f - 0.5f * m1);
    float a = fx_lpc(fx_clamp_safe(FX_P(c, CH_TONE), 500.0f, 16000.0f));
    float e0 = ch_delay(ph, dep), e1 = ch_delay(ph < 0.75f ? ph + 0.25f : ph - 0.75f, dep);
    ch_run(c->l, c->n, b, s->w, s->d[0], (e0 - s->d[0]) / n, &s->lp[0], a, dg0, (dg1 - dg0) / n, wg0, (wg1 - wg0) / n);
    if (c->r)
        ch_run(c->r, c->n, b + CH_N, s->w, s->d[1], (e1 - s->d[1]) / n, &s->lp[1], a, dg0, (dg1 - dg0) / n, wg0,
               (wg1 - wg0) / n);
    s->d[0] = e0; s->d[1] = e1;
    s->w += c->n;
    if (s->w >= CH_N) s->w -= CH_N;
}

FX_MODULE_INIT(chorus, "Chorus", "CHO", FX_CAT_MOD, 1, "classic analog chorus, one voice", PARAMS, ch_st,
               2 * CH_N * sizeof(float))
