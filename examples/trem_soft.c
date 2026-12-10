/* trem_soft.c - example: sine-to-square tremolo, stereo-linked, 2 params mapped per sample.
 *
 * Shows: FX_MODULE_IC (init/ctl), a per-sample ramp through FX_P0/FX_P, one LFO phase that drives both channels,
 * FXF_STEREO_IN (the module owns the L/R relation, so the engine must not run it dual-mono), state kept in st.
 */
#define FX_FLAGS FXF_STEREO_IN       /* one LFO drives both sides: the engine must not run this dual-mono */
#include "fx.h"

enum { TM_RATE, TM_DEPTH, TM_SHAPE };

#define PARAMS(P)                                                                                   \
    P(TM_RATE,  "Rate",  FX_U_HZ,  0.1f,  20.0f, 4.0f,  FX_EXP | FX_RAMP)                           \
    P(TM_DEPTH, "Depth", FX_U_PCT, 0.0f, 100.0f, 60.0f, FX_LIN | FX_RAMP)                           \
    P(TM_SHAPE, "Shape", FX_U_PCT, 0.0f, 100.0f, 0.0f,  FX_LIN | FX_RAMP)

typedef struct {
    float ph;           /* LFO phase, 0..1 */
    float lfo;          /* last LFO value (smoothing target) */
} trem_st;

static void trem_init(fx_ctx *c)
{
    trem_st *s = FX_ST(trem_st, c);
    s->ph = 0.0f;
    s->lfo = 0.0f;
}

static void trem_proc(fx_ctx *c)
{
    trem_st *s = FX_ST(trem_st, c);
    float r0 = FX_P0(c, TM_RATE), r1 = FX_P(c, TM_RATE);
    float d0 = FX_P0(c, TM_DEPTH) * 0.01f, d1 = FX_P(c, TM_DEPTH) * 0.01f;
    float sh = FX_P(c, TM_SHAPE) * 0.01f;
    float dr = (r1 - r0) / (float)c->n, dd = (d1 - d0) / (float)c->n;
    float rate = r0, depth = d0, ph = s->ph;
    float sharp = 1.0f + 15.0f * sh;            /* 1 = sine, 16 = almost a square after tanh */

    float inv = fx_div(1.0f, fx_tanh(sharp));  /* constant over the block: out of the loop */
    float *L = c->l, *R = c->r;                 /* locals: the loop does not re-read c (cheaper on the SHARC) */

    for (int i = 0; i < c->n; i++) {
        float lfo = fx_tanh(fx_sin01(ph) * sharp) * inv;
        float g = 1.0f - depth * 0.5f * (1.0f - lfo);
        L[i] *= g;
        if (R) R[i] *= g;                       /* mono track: no right channel */
        ph += rate * (1.0f / FX_FS);
        if (ph >= 1.0f) ph -= 1.0f;
        rate += dr;
        depth += dd;
    }
    s->ph = ph;
    s->lfo = fx_sin01(ph);
}

FX_MODULE_INIT(trem, "TremoloSoft", "TRM", FX_CAT_MOD, 1, "sine to square tremolo", PARAMS, trem_st, 0)
