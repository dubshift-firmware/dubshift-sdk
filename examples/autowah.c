/* autowah.c - example: an envelope / LFO filter sweep (auto-wah), stereo-linked.
 *
 * Shows: fx_svf (fxlib's state-variable filter) swept every SUB frames without clicks - the one filter in fxlib that
 * stays stable when its cutoff moves fast; a peak envelope follower (fx_tc_ms attack / release); an LFO alternative
 * (FX_ENUM Mode); exponential cutoff mapping between two knobs with fx_exp2; one control path for both channels
 * (FXF_STEREO_IN). Category Filter.
 */
#define FX_FLAGS FXF_STEREO_IN
#include "fx.h"
#include "fxlib.h"

enum { AW_MODE, AW_SENS, AW_RATE, AW_LOW, AW_HIGH, AW_Q, AW_MIX };

#define PARAMS(P)                                                                                   \
    P(AW_MODE, "Mode",  FX_U_NONE,   0.0f,    1.0f,    0.0f, FX_ENUM)                               \
    P(AW_SENS, "Sens",  FX_U_DB,   -24.0f,   24.0f,    0.0f, FX_LIN)                                \
    P(AW_RATE, "Rate",  FX_U_HZ,     0.1f,   10.0f,    1.5f, FX_EXP | FX_RAMP)                      \
    P(AW_LOW,  "Low",   FX_U_HZ,   150.0f, 1500.0f,  350.0f, FX_EXP)                                \
    P(AW_HIGH, "High",  FX_U_HZ,   600.0f, 6000.0f, 2500.0f, FX_EXP)                                \
    P(AW_Q,    "Q",     FX_U_NONE,   0.7f,   12.0f,    4.0f, FX_EXP)                                \
    P(AW_MIX,  "Mix",   FX_U_PCT,    0.0f,  100.0f,  100.0f, FX_LIN | FX_RAMP)

#define SUB 8                                   /* coefficient update every 8 frames: 5.5 kHz control rate */

typedef struct {
    fx_svf fl, fr;
    float env, ph;                              /* envelope 0..~1, LFO phase 0..1 */
    float ka, kr, oct, lo, gain, q;             /* from ctl */
} autowah_st;

static void autowah_ctl(fx_ctx *c)
{
    autowah_st *s = FX_ST(autowah_st, c);
    s->ka = fx_tc_ms(2.0f);
    s->kr = fx_tc_ms(120.0f);
    s->lo = FX_P(c, AW_LOW);
    s->oct = fx_max(0.0f, fx_log2(fx_div(FX_P(c, AW_HIGH), s->lo)));    /* sweep width in octaves */
    s->gain = fx_exp2(FX_P(c, AW_SENS) * (1.0f / 6.0206f)) * 4.0f;    /* a -12 dBFS pick reaches ~full sweep */
    s->q = FX_P(c, AW_Q);
}

static void autowah_init(fx_ctx *c)
{
    autowah_st *s = FX_ST(autowah_st, c);
    fx_svf_reset(&s->fl);
    fx_svf_reset(&s->fr);
    s->env = s->ph = 0.0f;
    autowah_ctl(c);
    fx_svf_set(&s->fl, s->lo, s->q);
    fx_svf_set(&s->fr, s->lo, s->q);           /* not s->fr = s->fl: a struct copy is a memcpy call on the SHARC */
}

static void autowah_proc(fx_ctx *c)
{
    autowah_st *s = FX_ST(autowah_st, c);
    int n = c->n, lfo = FX_P(c, AW_MODE) > 0.5f;
    float rate = FX_P0(c, AW_RATE), drate = (FX_P(c, AW_RATE) - rate) / (float)n;
    float mix = FX_P0(c, AW_MIX) * 0.01f, dmix = (FX_P(c, AW_MIX) * 0.01f - mix) / (float)n;
    float env = s->env, ph = s->ph;
    for (int i = 0; i < n; i++, rate += drate, mix += dmix) {
        float l = c->l[i], r = c->r ? c->r[i] : l;
        float a = fx_max(fx_abs(l), fx_abs(r)) * s->gain;
        env += (a > env ? s->ka : s->kr) * (a - env);
        ph += rate * (1.0f / FX_FS);
        if (ph >= 1.0f) ph -= 1.0f;
        if ((i & (SUB - 1)) == 0) {
            float x = lfo ? 0.5f + 0.5f * fx_sin01(ph) : fx_clamp_safe(env, 0.0f, 1.0f);
            fx_svf_set(&s->fl, s->lo * fx_exp2(x * s->oct), s->q);
            s->fr.a1 = s->fl.a1; s->fr.a2 = s->fl.a2; s->fr.a3 = s->fl.a3; s->fr.k = s->fl.k;
        }
        float yl = fx_svf_bpn(&s->fl, l);
        c->l[i] = l + mix * (yl - l);
        if (c->r) {
            float yr = fx_svf_bpn(&s->fr, r);
            c->r[i] = r + mix * (yr - r);
        }
    }
    s->env = fx_finite(env);
    s->ph = fx_clamp_safe(ph, 0.0f, 1.0f);
    fx_svf_kill(&s->fl);
    fx_svf_kill(&s->fr);
}

FX_MODULE_IC(autowah, "AutoWah", "WAH", FX_CAT_FILT, 1, "envelope or LFO filter sweep", PARAMS, autowah_st, 0)
