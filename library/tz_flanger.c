/* tz_flanger.c - library module: a through-zero flanger (the two-tape-machine "jet" sound).
 *
 * Both paths are delayed: the "dry" tape by a fixed 3 ms, the "wet" tape swept around it from ~0 to 6 ms by a sine
 * LFO, so the sweep passes THROUGH zero relative delay. Normal mode sums the two (the comb collapses to a flat boost
 * at zero), Inverted subtracts them (total cancellation at zero: the deep jet whoosh). Feedback runs from the wet
 * tape back into the line through a soft clip. The latency is 3 ms, constant. Stereo track: right LFO half a period
 * behind.
 */
#define FX_FLAGS FXF_STEREO_IN
#include "fx.h"
#include "fxlib.h"

#define TZ_N 512                                /* 11.6 ms */
#define TZ_DI 132                               /* 3 ms in frames */
#define TZ_D0 ((float)TZ_DI)

enum { TZ_RATE, TZ_DEPTH, TZ_FDBK, TZ_MODE };

#define PARAMS(P)                                                                                   \
    P(TZ_RATE,  "Rate",     FX_U_HZ,    0.03f,  3.0f,  0.15f, FX_EXP)                               \
    P(TZ_DEPTH, "Depth",    FX_U_PCT,   0.0f, 100.0f, 90.0f,  FX_LIN | FX_RAMP)                     \
    P(TZ_FDBK,  "Feedback", FX_U_PCT,   0.0f,  90.0f, 30.0f,  FX_LIN | FX_RAMP)                     \
    P(TZ_MODE,  "Mode",     FX_U_NONE,  0.0f,   1.0f,  1.0f,  FX_ENUM)

typedef struct { float ph, d[2], y[2]; int w; } tz_st;

static float tz_delay(float ph, float dep) { return fx_clamp_safe(TZ_D0 * (1.0f + dep * fx_sin01(ph)), 1.0f, 2.0f * TZ_D0 + 4.0f); }

FX_INLINE void tz_run(float *x, int n, float *buf, int w, float d, float dd, float *yp, float fb, float dfb, float sg)
{
    fx_dly dl = { buf, TZ_N, w };
    float y = *yp;
    for (int i = 0; i < n; i++, d += dd, fb += dfb) {
        int j = dl.w - TZ_DI; if (j < 0) j += TZ_N;   /* the fixed tape: an integer tap, no interpolation */
        float in = x[i], dry = buf[j];
        y = fx_dly_get(&dl, d);
        fx_dly_put(&dl, fx_softclip(in + fb * y, 2.0f));
        x[i] = 0.5f * (dry + sg * y) * (1.0f + 0.4f * (1.0f - sg));   /* inverted: x1.8 back for the cancelled lows */
    }
    *yp = fx_finite(y);
}

static void tzfl_init(fx_ctx *c)
{
    tz_st *s = FX_ST(tz_st, c);
    float *b = (float *)c->ext;
    for (int i = 0; i < 2 * TZ_N; i++) b[i] = 0.0f;
    s->ph = 0.25f; s->w = 0; s->y[0] = s->y[1] = 0.0f;
    s->d[0] = s->d[1] = tz_delay(0.25f, 0.0f);
}

static void tzfl_proc(fx_ctx *c)
{
    tz_st *s = FX_ST(tz_st, c);
    float *b = (float *)c->ext, n = (float)c->n;
    float ph = s->ph + fx_clamp_safe(FX_P(c, TZ_RATE), 0.01f, 20.0f) * n * (1.0f / FX_FS);
    if (ph >= 1.0f) ph -= 1.0f;
    s->ph = ph;
    float dep = fx_clamp(FX_P(c, TZ_DEPTH) * 0.01f, 0.0f, 1.0f);
    float e0 = tz_delay(ph, dep), e1 = tz_delay(ph < 0.5f ? ph + 0.5f : ph - 0.5f, dep);
    float fb0 = fx_clamp(FX_P0(c, TZ_FDBK) * 0.01f, 0.0f, 0.9f), fb1 = fx_clamp(FX_P(c, TZ_FDBK) * 0.01f, 0.0f, 0.9f);
    float sg = FX_P(c, TZ_MODE) > 0.5f ? -1.0f : 1.0f, dfb = (fb1 - fb0) / n;
    tz_run(c->l, c->n, b, s->w, s->d[0], (e0 - s->d[0]) / n, &s->y[0], fb0, dfb, sg);
    if (c->r) tz_run(c->r, c->n, b + TZ_N, s->w, s->d[1], (e1 - s->d[1]) / n, &s->y[1], fb0, dfb, sg);
    s->d[0] = e0; s->d[1] = e1;
    s->w += c->n;
    if (s->w >= TZ_N) s->w -= TZ_N;
}

FX_MODULE_INIT(tzfl, "TZ Flanger", "TZF", FX_CAT_MOD, 1, "through-zero tape flanger", PARAMS, tz_st,
               2 * TZ_N * sizeof(float))
