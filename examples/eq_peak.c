/* eq_peak.c - example: one parametric bell (RBJ peak), the classic ctl/proc split.
 *
 * Shows: FX_MODULE_IC (init + ctl), filter coefficients computed in ctl only when a knob moved (ctl costs nothing while
 * the knobs rest), fxlib's biquad, one channel per loop with the filter memory in locals (fast on both pedals), and
 * flushing denormals once per block (fx_bq_kill). Freq/Gain/Q step once per block (no FX_RAMP): a 64-frame step of a
 * filter coefficient is inaudible, and per-sample coefficient ramps would cost far more than they buy.
 */
#include "fx.h"
#include "fxlib.h"

enum { EQ_FREQ, EQ_GAIN, EQ_Q };

#define PARAMS(P)                                                                                   \
    P(EQ_FREQ, "Freq", FX_U_HZ,   60.0f, 12000.0f, 1000.0f, FX_EXP)                                 \
    P(EQ_GAIN, "Gain", FX_U_DB,  -15.0f,    15.0f,    0.0f, FX_LIN)                                 \
    P(EQ_Q,    "Q",    FX_U_NONE,  0.3f,     8.0f,    1.0f, FX_EXP)

typedef struct {
    fx_bq q[2];                                 /* same coefficients, own memory per channel */
} peakeq_st;

static void peakeq_init(fx_ctx *c)
{
    (void)c;                                    /* st is zeroed before init: the filter memory starts silent */
}

static void peakeq_ctl(fx_ctx *c)                   /* first block and every block where a param moved */
{
    peakeq_st *s = FX_ST(peakeq_st, c);
    fx_bq_peak(&s->q[0], FX_P(c, EQ_FREQ), FX_P(c, EQ_Q), FX_P(c, EQ_GAIN));
    s->q[1].b0 = s->q[0].b0; s->q[1].b1 = s->q[0].b1; s->q[1].b2 = s->q[0].b2;
    s->q[1].a1 = s->q[0].a1; s->q[1].a2 = s->q[0].a2;
}

static void eq_ch(fx_bq *q, float *x, int n)
{
    float b0 = q->b0, b1 = q->b1, b2 = q->b2, a1 = q->a1, a2 = q->a2, z1 = q->z1, z2 = q->z2;
    for (int i = 0; i < n; i++) {               /* = fx_bq_run, with everything in registers */
        float in = x[i], y = b0 * in + z1;
        z1 = b1 * in - a1 * y + z2;
        z2 = b2 * in - a2 * y;
        x[i] = y;
    }
    q->z1 = z1; q->z2 = z2;
    fx_bq_kill(q);
}

static void peakeq_proc(fx_ctx *c)
{
    peakeq_st *s = FX_ST(peakeq_st, c);
    eq_ch(&s->q[0], c->l, c->n);
    if (c->r) eq_ch(&s->q[1], c->r, c->n);      /* mono track: no right channel */
}

FX_MODULE_IC(peakeq, "PeakEQ", "PEQ", FX_CAT_EQ, 1, "one parametric bell", PARAMS, peakeq_st, 0)
