/* analog_delay.c - library module: a bucket-brigade style analog delay, up to 900 ms.
 *
 * One mono line (the sum of a stereo input) feeds both outputs, as in the analog boxes. Every repeat goes through a
 * lowpass (Tone) and a 60 Hz highpass and a soft clip, so repeats get darker and warmer and feedback past 100 %
 * (up to 110 %) blooms into a bounded self-oscillation instead of exploding. Mod wobbles the delay (0.6 Hz, up to
 * +-1.5 ms) like a clock-modulated BBD. Time changes glide (the read point moves at most half a frame per frame):
 * turning Time while it plays gives the analog pitch swoop, never a click. Sync follows the pedal tempo (Beats),
 * clamped to the 900 ms line; with no tempo reported it falls back to Time.
 */
#define FX_FLAGS (FXF_TEMPO | FXF_TAIL | FXF_STEREO_IN)
#include "fx.h"
#include "fxlib.h"

#define AD_N 39800                              /* 902 ms mono: 159 200 B of ext (Mini <= 160 KB) */

enum { AD_TIME, AD_FDBK, AD_MIX, AD_TONE, AD_MOD, AD_SYNC, AD_BEATS };

#define PARAMS(P)                                                                                   \
    P(AD_TIME,  "Time",     FX_U_MS,    40.0f,  900.0f,  350.0f, FX_EXP)                            \
    P(AD_FDBK,  "Feedback", FX_U_PCT,    0.0f,  110.0f,   40.0f, FX_LIN | FX_RAMP)                  \
    P(AD_MIX,   "Mix",      FX_U_PCT,    0.0f,  100.0f,   40.0f, FX_LIN | FX_RAMP)                  \
    P(AD_TONE,  "Tone",     FX_U_HZ,   800.0f, 6000.0f, 2500.0f, FX_EXP)                            \
    P(AD_MOD,   "Mod",      FX_U_PCT,    0.0f,  100.0f,   20.0f, FX_LIN)                            \
    P(AD_SYNC,  "Sync",     FX_U_NONE,   0.0f,    1.0f,    0.0f, FX_BOOL)                           \
    P(AD_BEATS, "Beats",    FX_U_BEATS, 0.125f,   2.0f,   0.75f, FX_LIN)

typedef struct { float D, md, ph, lp, hp; int w; } ad_st;

static float ad_target(const fx_ctx *c)
{
    float d = FX_P(c, AD_SYNC) > 0.5f && c->spb > 0.0f ? c->spb * FX_P(c, AD_BEATS)
                                                         : FX_P(c, AD_TIME) * (FX_FS / 1000.0f);
    return fx_clamp_safe(d, 64.0f, (float)(AD_N - 80));
}

static void adelay_init(fx_ctx *c)
{
    ad_st *s = FX_ST(ad_st, c);
    float *b = (float *)c->ext;
    for (int i = 0; i < AD_N; i++) b[i] = 0.0f;
    s->w = 0; s->D = ad_target(c); s->md = 0.0f; s->ph = 0.0f; s->lp = s->hp = 0.0f;
}

static void adelay_proc(fx_ctx *c)
{
    ad_st *s = FX_ST(ad_st, c);
    float n = (float)c->n, *L = c->l, *R = c->r;
    float tgt = ad_target(c);
    s->ph += 0.6f * n * (1.0f / FX_FS);
    if (s->ph >= 1.0f) s->ph -= 1.0f;
    float me = fx_clamp(FX_P(c, AD_MOD) * 0.01f, 0.0f, 1.0f) * 66.0f * fx_sin01(s->ph);   /* +-1.5 ms */
    float md = s->md, dmd = (me - md) / n;
    float fb = fx_clamp(FX_P0(c, AD_FDBK) * 0.01f, 0.0f, 1.1f), fb1 = fx_clamp(FX_P(c, AD_FDBK) * 0.01f, 0.0f, 1.1f);
    float m = fx_clamp(FX_P0(c, AD_MIX) * 0.01f, 0.0f, 1.0f), m1 = fx_clamp(FX_P(c, AD_MIX) * 0.01f, 0.0f, 1.0f);
    float dfb = (fb1 - fb) / n, dm = (m1 - m) / n;
    float a = fx_lpc(fx_clamp_safe(FX_P(c, AD_TONE), 300.0f, 12000.0f));
    fx_dly dl = { (float *)c->ext, AD_N, s->w };
    float D = s->D, lp = s->lp, hp = s->hp;
    for (int i = 0; i < c->n; i++, md += dmd, fb += dfb, m += dm) {
        float l = L[i], r = R ? R[i] : l;
        D = fx_slew(D, tgt, 0.5f);
        float y = fx_dly_get(&dl, D + md);
        lp += a * (y - lp);
        hp += 0.00851f * (lp - hp);             /* fx_lpc(60 Hz) */
        float e = lp - hp;
        fx_dly_put(&dl, fx_softclip(0.5f * (l + r) + fb * e, 1.5f));
        L[i] = l + m * e;
        if (R) R[i] = r + m * e;
    }
    s->w = dl.w; s->D = fx_finite(D); s->md = me;
    s->lp = fx_abs(lp) < FX_TINY ? 0.0f : fx_finite(lp);
    s->hp = fx_abs(hp) < FX_TINY ? 0.0f : fx_finite(hp);
}

FX_MODULE_INIT(adelay, "Analog Delay", "ADL", FX_CAT_DLY, 1, "warm BBD-style echo, 900 ms", PARAMS, ad_st,
               AD_N * sizeof(float))
