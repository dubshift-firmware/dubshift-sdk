/* trem_pair.c - example: sine-to-square tremolo / auto-pan with stereo pairs (fx2).
 *
 * Shows: the shape that makes a loop cheap on both pedals - everything that is not per sample (the LFO: a sine, a
 * tanh, a division) is worked out once per block, and the loop only glides the gain between block ends (at <= 20 Hz
 * the block is <= 1/30 of an LFO cycle, so the glide is inaudible). The gain is an fx2, so L and R can differ:
 * "Stereo" offsets the right channel's LFO phase (100 % = half a cycle = auto-pan). On the Stomp the loop is SIMD.
 */
#define FX_FLAGS (FXF_STEREO_IN | FXF_PAIRS)
#include "fx.h"

enum { TP_RATE, TP_DEPTH, TP_SHAPE, TP_STEREO };

#define PARAMS(P)                                                                                   \
    P(TP_RATE,   "Rate",   FX_U_HZ,  0.1f,  20.0f, 4.0f,  FX_EXP | FX_RAMP)                         \
    P(TP_DEPTH,  "Depth",  FX_U_PCT, 0.0f, 100.0f, 60.0f, FX_LIN | FX_RAMP)                         \
    P(TP_SHAPE,  "Shape",  FX_U_PCT, 0.0f, 100.0f, 0.0f,  FX_LIN | FX_RAMP)                         \
    P(TP_STEREO, "Stereo", FX_U_PCT, 0.0f, 100.0f, 0.0f,  FX_LIN | FX_RAMP)

typedef struct {
    float ph;           /* LFO phase at the block start, 0..1 */
    float gl, gr;       /* gain at the end of the previous block */
} trem_pair_st;

/* the LFO, 0..1: sine (sharp = 1) to almost square (sharp = 16) */
static float trem_lfo(float ph, float sharp, float inv)
{
    if (ph >= 1.0f) ph -= 1.0f;
    return 0.5f + 0.5f * fx_tanh(fx_sin01(ph) * sharp) * inv;
}

static void trem_pair_init(fx_ctx *c)
{
    trem_pair_st *s = FX_ST(trem_pair_st, c);
    float d = FX_P(c, TP_DEPTH) * 0.01f;
    s->ph = 0.0f;
    s->gl = s->gr = 1.0f - d * 0.5f;        /* = the gain at phase 0 (sin 0 = 0) */
}

static void trem_pair_proc(fx_ctx *c)
{
    trem_pair_st *s = FX_ST(trem_pair_st, c);
    float rate = 0.5f * (FX_P0(c, TP_RATE) + FX_P(c, TP_RATE));          /* mean rate over this block */
    float ph = s->ph + rate * (float)c->n * (1.0f / FX_FS);
    if (ph >= 1.0f) ph -= 1.0f;
    s->ph = ph;

    float sharp = 1.0f + 15.0f * FX_P(c, TP_SHAPE) * 0.01f;
    float inv = fx_div(1.0f, fx_tanh(sharp));
    float depth = FX_P(c, TP_DEPTH) * 0.01f;
    float off = FX_P(c, TP_STEREO) * 0.005f;                              /* 100 % = half a cycle */
    float gl = 1.0f - depth * trem_lfo(ph, sharp, inv);
    float gr = 1.0f - depth * trem_lfo(ph + off, sharp, inv);

    /* the loop: only pairs, so the Stomp runs it in SIMD mode */
    fx2 g = fx2_mk(s->gl, s->gr);
    fx2 dg = (fx2_mk(gl, gr) - g) * (1.0f / (float)c->n);
    for (int i = 0; i < c->n; i++) {
        g += dg;
        fx2_st(c, i, fx2_ld(c, i) * g);
    }
    s->gl = gl;
    s->gr = gr;
}

FX_MODULE_INIT(trem_pair, "TremoloPair", "TRP", FX_CAT_MOD, 1, "tremolo / auto-pan, stereo pairs", PARAMS,
               trem_pair_st, 0)
