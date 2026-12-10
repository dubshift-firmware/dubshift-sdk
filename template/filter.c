/* filter.c - SDK template: a resonant filter (low / band / high pass) with Cutoff and Resonance knobs.
 *
 * `fxsdk.py new myfilter --template filter` copies it. What it shows on top of the gain template:
 *   - FX_MODULE_IC: coefficient maths in ctl (runs only when a knob moved), proc stays a tight loop;
 *   - fx_svf, the filter to use whenever cutoff or Q can move (LFO, EXP, scenes): stable and click-free even when the
 *     coefficients change every block, which a direct-form biquad does not promise;
 *   - an FX_ENUM switch read as a whole number (a pedal may hand a modulated value in between: round it);
 *   - fx_svf_kill at the end of the block: tiny / NaN state goes back to exact 0 (no denormal stalls, no NaN latch).
 * For an LFO or envelope sweep see examples/autowah.c (coefficients every 8 frames).
 */
#define FX_FLAGS FXF_STEREO_IN
#include "fx.h"
#include "fxlib.h"

enum { TPLFLT_MODE, TPLFLT_CUT, TPLFLT_RES, TPLFLT_MIX };

#define PARAMS(P)                                                                                   \
    P(TPLFLT_MODE, "Mode",      FX_U_NONE,  0.0f,     2.0f,    0.0f, FX_ENUM)                       \
    P(TPLFLT_CUT,  "Cutoff",    FX_U_HZ,   40.0f, 12000.0f, 1200.0f, FX_EXP)                        \
    P(TPLFLT_RES,  "Resonance", FX_U_NONE,  0.5f,    10.0f,    0.9f, FX_EXP)                        \
    P(TPLFLT_MIX,  "Mix",       FX_U_PCT,   0.0f,   100.0f,  100.0f, FX_LIN | FX_RAMP)

typedef struct {
    fx_svf fl, fr;
    int mode;                                   /* 0 low pass, 1 band pass, 2 high pass (from ctl) */
} tplflt_st;

static void tplflt_ctl(fx_ctx *c)
{
    tplflt_st *s = FX_ST(tplflt_st, c);
    s->mode = (int)fx_clamp_safe(FX_P(c, TPLFLT_MODE) + 0.5f, 0.0f, 2.0f);   /* round: a modulated enum is not whole */
    fx_svf_set(&s->fl, FX_P(c, TPLFLT_CUT), FX_P(c, TPLFLT_RES));
    fx_svf_set(&s->fr, FX_P(c, TPLFLT_CUT), FX_P(c, TPLFLT_RES));   /* not s->fr = s->fl: a struct copy is a memcpy call
                                                                     * on the SHARC, and it would copy the state too */
}

static void tplflt_init(fx_ctx *c)
{
    tplflt_st *s = FX_ST(tplflt_st, c);
    fx_svf_reset(&s->fl);
    fx_svf_reset(&s->fr);
    tplflt_ctl(c);
}

FX_INLINE float tplflt_one(fx_svf *f, int mode, float x)
{
    return mode == 0 ? fx_svf_lp(f, x) : mode == 1 ? fx_svf_bpn(f, x) : fx_svf_hp(f, x);
}

static void tplflt_proc(fx_ctx *c)
{
    tplflt_st *s = FX_ST(tplflt_st, c);
    int n = c->n, mode = s->mode;
    float mix = FX_P0(c, TPLFLT_MIX) * 0.01f, dmix = (FX_P(c, TPLFLT_MIX) * 0.01f - mix) / (float)n;
    for (int i = 0; i < n; i++, mix += dmix) {
        float x = c->l[i], y = tplflt_one(&s->fl, mode, x);
        c->l[i] = x + mix * (y - x);
        if (c->r) {
            x = c->r[i];
            y = tplflt_one(&s->fr, mode, x);
            c->r[i] = x + mix * (y - x);
        }
    }
    fx_svf_kill(&s->fl);
    fx_svf_kill(&s->fr);
}

FX_MODULE_IC(tplflt, "Filter", "FLT", FX_CAT_FILT, 1, "low / band / high pass", PARAMS, tplflt_st, 0)
