/* flanger.c - library module: a classic flanger with regeneration.
 *
 * A short delay (Manual 0.2..6 ms) swept exponentially by a triangle LFO (Depth: up to +-2 octaves of delay, so the
 * comb moves evenly in pitch), feedback -95..+95 % (negative = the hollow, "inverted" sound) with a soft clip in the
 * loop so no setting can run away, and Mix (50 % = deepest notches). Stereo track: the right LFO runs half a period
 * behind. The sweep is evaluated once per block and ramped across it.
 */
#define FX_FLAGS FXF_STEREO_IN
#include "fx.h"
#include "fxlib.h"

#define FL_N 1024                               /* 23 ms: 6 ms x 4 + room */

enum { FL_RATE, FL_DEPTH, FL_MANUAL, FL_FDBK, FL_MIX };

#define PARAMS(P)                                                                                   \
    P(FL_RATE,   "Rate",     FX_U_HZ,    0.03f,  5.0f,  0.25f, FX_EXP)                              \
    P(FL_DEPTH,  "Depth",    FX_U_PCT,   0.0f, 100.0f, 70.0f,  FX_LIN | FX_RAMP)                    \
    P(FL_MANUAL, "Manual",   FX_U_MS,    0.2f,   6.0f,  1.5f,  FX_EXP | FX_RAMP)                    \
    P(FL_FDBK,   "Feedback", FX_U_PCT, -95.0f,  95.0f, 50.0f,  FX_LIN | FX_RAMP)                    \
    P(FL_MIX,    "Mix",      FX_U_PCT,   0.0f, 100.0f, 50.0f,  FX_LIN | FX_RAMP)

typedef struct { float ph, d[2], y[2]; int w; } fl_st;

static float fl_tri(float ph) { return 1.0f - 4.0f * fx_abs(ph - 0.5f); }   /* -1..1 */
static float fl_delay(float ph, float dep, float man)
{
    return fx_clamp_safe(man * fx_exp2(dep * 2.0f * fl_tri(ph)) * (FX_FS / 1000.0f), 1.0f, (float)(FL_N - 2));
}

FX_INLINE void fl_run(float *x, int n, float *buf, int w, float d, float dd, float *yp, float fb, float dfb,
                      float m, float dm)
{
    fx_dly dl = { buf, FL_N, w };
    float y = *yp;
    for (int i = 0; i < n; i++, d += dd, fb += dfb, m += dm) {
        float in = x[i];
        y = fx_dly_get(&dl, d);
        fx_dly_put(&dl, fx_softclip(in + fb * y, 2.0f));
        x[i] = (in + m * (y - in)) * (1.0f + 0.6f * m);
    }
    *yp = fx_finite(y);
}

static void flanger_init(fx_ctx *c)
{
    fl_st *s = FX_ST(fl_st, c);
    float *b = (float *)c->ext;
    for (int i = 0; i < 2 * FL_N; i++) b[i] = 0.0f;
    s->ph = 0.0f; s->w = 0; s->y[0] = s->y[1] = 0.0f;
    s->d[0] = s->d[1] = fl_delay(0.25f, 0.0f, FX_P(c, FL_MANUAL));
}

static void flanger_proc(fx_ctx *c)
{
    fl_st *s = FX_ST(fl_st, c);
    float *b = (float *)c->ext, n = (float)c->n;
    float ph = s->ph + fx_clamp_safe(FX_P(c, FL_RATE), 0.01f, 20.0f) * n * (1.0f / FX_FS);
    if (ph >= 1.0f) ph -= 1.0f;
    s->ph = ph;
    float dep = fx_clamp(FX_P(c, FL_DEPTH) * 0.01f, 0.0f, 1.0f), man = FX_P(c, FL_MANUAL);
    float e0 = fl_delay(ph, dep, man), e1 = fl_delay(ph < 0.5f ? ph + 0.5f : ph - 0.5f, dep, man);
    float fb0 = fx_clamp(FX_P0(c, FL_FDBK) * 0.01f, -0.95f, 0.95f), fb1 = fx_clamp(FX_P(c, FL_FDBK) * 0.01f, -0.95f, 0.95f);
    float m0 = fx_clamp(FX_P0(c, FL_MIX) * 0.01f, 0.0f, 1.0f), m1 = fx_clamp(FX_P(c, FL_MIX) * 0.01f, 0.0f, 1.0f);
    float dfb = (fb1 - fb0) / n, dm = (m1 - m0) / n;
    fl_run(c->l, c->n, b, s->w, s->d[0], (e0 - s->d[0]) / n, &s->y[0], fb0, dfb, m0, dm);
    if (c->r) fl_run(c->r, c->n, b + FL_N, s->w, s->d[1], (e1 - s->d[1]) / n, &s->y[1], fb0, dfb, m0, dm);
    s->d[0] = e0; s->d[1] = e1;
    s->w += c->n;
    if (s->w >= FL_N) s->w -= FL_N;
}

FX_MODULE_INIT(flanger, "Flanger", "FLG", FX_CAT_MOD, 1, "classic flanger, +- regeneration", PARAMS, fl_st,
               2 * FL_N * sizeof(float))
