/* pingpong.c - library module: a stereo ping-pong delay, up to 450 ms per side.
 *
 * One mono line of 2 x Time: the echo at Time goes left, the one at 2 x Time goes right, and what comes back at
 * 2 x Time is fed in again - so the repeats alternate L, R, L, R at an even spacing from a mono or stereo input.
 * Tone darkens the repeats, a soft clip keeps the loop bounded. Time glides (no clicks). Sync follows the pedal
 * tempo (Beats), clamped to 450 ms per side; no tempo -> Time. Mono track: both taps in the one output.
 */
#define FX_FLAGS (FXF_TEMPO | FXF_TAIL | FXF_STEREO_IN | FXF_STEREO_OUT)
#include "fx.h"
#include "fxlib.h"

#define PP_N 40000                              /* 907 ms mono: 160 000 B of ext */
#define PP_MAX 19900.0f                         /* 451 ms per side: 2 x PP_MAX + glide room < PP_N */

enum { PP_TIME, PP_FDBK, PP_MIX, PP_TONE, PP_SYNC, PP_BEATS };

#define PARAMS(P)                                                                                   \
    P(PP_TIME,  "Time",     FX_U_MS,    40.0f,   450.0f,  300.0f, FX_EXP)                           \
    P(PP_FDBK,  "Feedback", FX_U_PCT,    0.0f,    95.0f,   45.0f, FX_LIN | FX_RAMP)                 \
    P(PP_MIX,   "Mix",      FX_U_PCT,    0.0f,   100.0f,   40.0f, FX_LIN | FX_RAMP)                 \
    P(PP_TONE,  "Tone",     FX_U_HZ,  1000.0f, 12000.0f, 5000.0f, FX_EXP)                           \
    P(PP_SYNC,  "Sync",     FX_U_NONE,   0.0f,     1.0f,    0.0f, FX_BOOL)                          \
    P(PP_BEATS, "Beats",    FX_U_BEATS, 0.125f,    1.0f,   0.5f,  FX_LIN)

typedef struct { float D, lp; int w; } pp_st;

static float pp_target(const fx_ctx *c)
{
    float d = FX_P(c, PP_SYNC) > 0.5f && c->spb > 0.0f ? c->spb * FX_P(c, PP_BEATS)
                                                         : FX_P(c, PP_TIME) * (FX_FS / 1000.0f);
    return fx_clamp_safe(d, 64.0f, PP_MAX);
}

static void pingpong_init(fx_ctx *c)
{
    pp_st *s = FX_ST(pp_st, c);
    float *b = (float *)c->ext;
    for (int i = 0; i < PP_N; i++) b[i] = 0.0f;
    s->w = 0; s->D = pp_target(c); s->lp = 0.0f;
}

static void pingpong_proc(fx_ctx *c)
{
    pp_st *s = FX_ST(pp_st, c);
    float n = (float)c->n, *L = c->l, *R = c->r, tgt = pp_target(c);
    float fb = fx_clamp(FX_P0(c, PP_FDBK) * 0.01f, 0.0f, 0.95f), fb1 = fx_clamp(FX_P(c, PP_FDBK) * 0.01f, 0.0f, 0.95f);
    float m = fx_clamp(FX_P0(c, PP_MIX) * 0.01f, 0.0f, 1.0f), m1 = fx_clamp(FX_P(c, PP_MIX) * 0.01f, 0.0f, 1.0f);
    float dfb = (fb1 - fb) / n, dm = (m1 - m) / n;
    float a = fx_lpc(fx_clamp_safe(FX_P(c, PP_TONE), 300.0f, 16000.0f));
    fx_dly dl = { (float *)c->ext, PP_N, s->w };
    float D = s->D, lp = s->lp;
    for (int i = 0; i < c->n; i++, fb += dfb, m += dm) {
        float l = L[i], r = R ? R[i] : l;
        D = fx_slew(D, tgt, 0.5f);
        float y1 = fx_dly_get(&dl, D), y2 = fx_dly_get(&dl, 2.0f * D);
        lp += a * (y2 - lp);
        fx_dly_put(&dl, fx_softclip(0.5f * (l + r) + fb * lp, 1.5f));
        if (R) { L[i] = l + m * y1; R[i] = r + m * y2; }
        else L[i] = l + m * 0.7f * (y1 + y2);
    }
    s->w = dl.w; s->D = fx_finite(D);
    s->lp = fx_abs(lp) < FX_TINY ? 0.0f : fx_finite(lp);
}

FX_MODULE_INIT(pingpong, "PingPong", "PPD", FX_CAT_DLY, 1, "stereo ping-pong echo, 450 ms/side", PARAMS, pp_st,
               PP_N * sizeof(float))
