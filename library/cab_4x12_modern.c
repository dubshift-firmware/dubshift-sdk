/* cab_4x12_modern.c - library module: a closed-back 4x12 with modern British speakers, close-miked.
 *
 * A parametric speaker cabinet, not an impulse response: seven biquads that draw the curve a miked cabinet has -
 * the closed-back low resonance (a bump, then the roll-off below it), the cone's mid dip, the presence peak of the
 * speaker, and the steep top roll-off where the cone breaks up (two lowpasses = 24 dB/oct). No IR data, no licence
 * question, a few percent of DSP. Knobs:
 *   Mic   - 0 = on the cap (bright, forward), 100 = towards the edge (darker: the roll-off moves down ~1 octave and
 *           the presence peak drops and softens);
 *   Low / High - +-12 dB on the resonance bump / a shelf above 2.5 kHz;
 *   Level - output.
 * Stereo pairs (FXF_PAIRS): both lanes in one pass, SIMD on the Stomp. Coefficients in ctl (only when a knob moves).
 */
#define FX_FLAGS FXF_PAIRS
#include "fx.h"
#include "fxlib.h"

/* the voicing: what makes this cabinet this cabinet (cab_*.c differ only here) */
#define CV_HP 75.0f, 1.10f                      /* low roll-off: corner, Q */
#define CV_RES 105.0f, 1.40f, 4.0f              /* resonance bump: Hz, Q, dB */
#define CV_DIP 480.0f, 1.20f, -3.5f             /* cone mid dip */
#define CV_PRES 2500.0f, 1.40f, 5.0f            /* presence peak */
#define CV_LP 4800.0f, 0.75f, 0.60f             /* top roll-off: corner, Q of the two lowpasses */
#define CV_TRIM 0.5f                            /* dB: Level 0 ~ unity loudness */
#define CV_NAME "4x12 Modern"
#define CV_TAG "C4M"
#define CV_HINT "closed 4x12, modern British speakers"

enum { CB_MIC, CB_LOW, CB_HIGH, CB_LEVEL };

#define PARAMS(P)                                                                                   \
    P(CB_MIC,   "Mic",   FX_U_PCT,   0.0f, 100.0f, 25.0f, FX_LIN)                                   \
    P(CB_LOW,   "Low",   FX_U_DB,  -12.0f,  12.0f,  0.0f, FX_LIN)                                   \
    P(CB_HIGH,  "High",  FX_U_DB,  -12.0f,  12.0f,  0.0f, FX_LIN)                                   \
    P(CB_LEVEL, "Level", FX_U_DB,  -24.0f,  12.0f,  0.0f, FX_LIN | FX_RAMP)

#define CB_NQ 7

typedef struct { fx_bq q[CB_NQ][2]; } cb_st;    /* [filter][lane] */

/* one out-of-line coefficient routine: inlined seven times it overflows the SHARC register allocator */
FX_NOINLINE void cb_set(fx_bq *q, int kind, float hz, float Q, float db)
{
    if (kind == 0) fx_bq_hp(q, hz, Q);
    else if (kind == 1) fx_bq_peak(q, hz, Q, db);
    else if (kind == 2) fx_bq_hishelf(q, hz, Q, db);
    else fx_bq_lp(q, hz, Q);
}

static void cb_hp(fx_bq *q, float hz, float Q) { cb_set(q, 0, hz, Q, 0.0f); }
static void cb_pk(fx_bq *q, float hz, float Q, float db) { cb_set(q, 1, hz, Q, db); }
static void cb_lp2(fx_bq *a, fx_bq *b, float hz, float q1, float q2) { cb_set(a, 3, hz, q1, 0.0f); cb_set(b, 3, hz, q2, 0.0f); }
static void cb_res(fx_bq *q, float hz, float Q, float db, float low) { cb_set(q, 1, hz, Q, db + low); }
static void cb_pres(fx_bq *q, float hz, float Q, float db, float mic)
{
    cb_set(q, 1, hz * fx_exp2(-0.4f * mic), Q * (1.0f - 0.3f * mic), db - 3.0f * mic);
}
static void cb_lpm(fx_bq *a, fx_bq *b, float hz, float q1, float q2, float mic) { cb_lp2(a, b, hz * fx_exp2(-mic), q1, q2); }

static void c4m_init(fx_ctx *c) { (void)c; }    /* the arena arrives zeroed; ctl runs before the first proc */

static void c4m_ctl(fx_ctx *c)
{
    cb_st *s = FX_ST(cb_st, c);
    float mic = fx_clamp_safe(FX_P(c, CB_MIC), 0.0f, 100.0f) * 0.01f;
    float low = fx_clamp_safe(FX_P(c, CB_LOW), -12.0f, 12.0f), high = fx_clamp_safe(FX_P(c, CB_HIGH), -12.0f, 12.0f);
    cb_hp(&s->q[0][0], CV_HP);                  /* coefficients only (fx_bq_norm): the memory stays, no clicks */
    cb_res(&s->q[1][0], CV_RES, low);
    cb_pk(&s->q[2][0], CV_DIP);
    cb_pres(&s->q[3][0], CV_PRES, mic);
    cb_set(&s->q[4][0], 2, 2500.0f, 0.707f, high);
    cb_lpm(&s->q[5][0], &s->q[6][0], CV_LP, mic);
    for (int k = 0; k < CB_NQ; k++) {           /* the right lane: the same curve */
        fx_bq *a = &s->q[k][0], *b = &s->q[k][1];
        b->b0 = a->b0; b->b1 = a->b1; b->b2 = a->b2; b->a1 = a->a1; b->a2 = a->a2;
    }
}

/* one biquad over the block, in place, both lanes. A pass per filter keeps 5 coefficient pairs and 2 state pairs in
 * registers; all seven in one loop spill on the SHARC (16 registers) and cost ~3x. */
FX_INLINE void cb_pass(fx_ctx *c, fx_bq *ql, fx_bq *qr)
{
    fx_bq2 f = fx_bq2_get(ql, qr);
    for (int i = 0; i < c->n; i++) fx2_st(c, i, fx_bq2_run(&f, fx2_ld(c, i)));
    fx_bq2_put(&f, ql, qr);
}

static void c4m_proc(fx_ctx *c)
{
    cb_st *s = FX_ST(cb_st, c);
    float t = fx_exp2(CV_TRIM * (1.0f / 6.0206f));
    float l0 = fx_exp2(fx_clamp_safe(FX_P0(c, CB_LEVEL), -24.0f, 12.0f) * (1.0f / 6.0206f)) * t;
    float l1 = fx_exp2(fx_clamp_safe(FX_P(c, CB_LEVEL), -24.0f, 12.0f) * (1.0f / 6.0206f)) * t;
    for (int k = 0; k < CB_NQ; k++) cb_pass(c, &s->q[k][0], &s->q[k][1]);   /* one filter per pass: fits registers */
    fx2 lv = fx2_dup(l0), dl = fx2_dup(fx_div(l1 - l0, (float)c->n));
    for (int i = 0; i < c->n; i++) { lv += dl; fx2_st(c, i, fx2_ld(c, i) * lv); }
}

FX_MODULE_IC(c4m, CV_NAME, CV_TAG, FX_CAT_CAB, 1, CV_HINT, PARAMS, cb_st, 0)
