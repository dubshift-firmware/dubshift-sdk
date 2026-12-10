/* eq_pair.c - example: eq_peak.c written with stereo pairs (fx2) and fxlib's fx_bq2. Same knobs, same sound: on the
 * Mini and the host it gives exactly eq_peak's samples.
 *
 * Shows: FXF_PAIRS + fx_bq2 (get the filter into a local, run it per pair, put the memory back). On the Stomp the
 * loop runs in SIMD mode, one pass for both channels instead of two scalar loops.
 */
#define FX_FLAGS FXF_PAIRS
#include "fx.h"
#include "fxlib.h"

enum { EQ_FREQ, EQ_GAIN, EQ_Q };

#define PARAMS(P)                                                                                   \
    P(EQ_FREQ, "Freq", FX_U_HZ,   60.0f, 12000.0f, 1000.0f, FX_EXP)                                 \
    P(EQ_GAIN, "Gain", FX_U_DB,  -15.0f,    15.0f,    0.0f, FX_LIN)                                 \
    P(EQ_Q,    "Q",    FX_U_NONE,  0.3f,     8.0f,    1.0f, FX_EXP)

typedef struct {
    fx_bq q[2];                                 /* same coefficients, own memory per channel */
} eq_pair_st;

static void eq_pair_init(fx_ctx *c)
{
    (void)c;                                    /* st is zeroed before init: the filter memory starts silent */
}

static void eq_pair_ctl(fx_ctx *c)                  /* first block and every block where a param moved */
{
    eq_pair_st *s = FX_ST(eq_pair_st, c);
    fx_bq_peak(&s->q[0], FX_P(c, EQ_FREQ), FX_P(c, EQ_Q), FX_P(c, EQ_GAIN));
    s->q[1].b0 = s->q[0].b0; s->q[1].b1 = s->q[0].b1; s->q[1].b2 = s->q[0].b2;
    s->q[1].a1 = s->q[0].a1; s->q[1].a2 = s->q[0].a2;
}

static void eq_pair_proc(fx_ctx *c)
{
    eq_pair_st *s = FX_ST(eq_pair_st, c);
    fx_bq2 f = fx_bq2_get(&s->q[0], &s->q[1]);
    for (int i = 0; i < c->n; i++) fx2_st(c, i, fx_bq2_run(&f, fx2_ld(c, i)));
    fx_bq2_put(&f, &s->q[0], &s->q[1]);
}

FX_MODULE_IC(eq_pair, "PeakEQPair", "PQP", FX_CAT_EQ, 1, "one parametric bell, stereo pairs", PARAMS, eq_pair_st, 0)
