/* drive_tanh.c - example: two-knob overdrive with a tone control and a DC blocker.
 *
 * Shows: the fxlib building blocks (one-pole, DC blocker), a cheap map from a 0..100 knob to a gain, keeping the
 * per-channel state in two structs, the "mono track" rule (c->r may be 0), and the loop shape that is fast on both
 * pedals (drive_ch).
 */
#include "fx.h"
#include "fxlib.h"

enum { DV_DRIVE, DV_TONE, DV_LEVEL };

#define PARAMS(P)                                                                                   \
    P(DV_DRIVE, "Drive", FX_U_PCT, 0.0f, 100.0f, 35.0f, FX_LIN | FX_RAMP)                           \
    P(DV_TONE,  "Tone",  FX_U_HZ, 300.0f, 8000.0f, 3200.0f, FX_EXP | FX_RAMP)                       \
    P(DV_LEVEL, "Level", FX_U_DB, -24.0f, 12.0f, 0.0f, FX_LIN | FX_RAMP)

typedef struct {
    fx_op1 tone[2];
    fx_dcb dc[2];
} drive_st;

static void drive_init(fx_ctx *c)
{
    drive_st *s = FX_ST(drive_st, c);
    for (int k = 0; k < 2; k++) {
        s->tone[k].a = 0.5f; s->tone[k].z = 0.0f;
        s->dc[k].x1 = 0.0f; s->dc[k].y1 = 0.0f;
    }
}

/* one channel. Written the way both DSPs like it: state in locals for the whole block (no memory traffic per
 * sample), one channel per loop (few live values, so nothing spills on the SHARC), no branches inside the loop. */
static void drive_ch(float *x, int n, fx_op1 *tone, fx_dcb *dc, float g, float dg, float lvl, float dl,
                     float a, float da)
{
    float z = tone->z, x1 = dc->x1, y1 = dc->y1;
    for (int i = 0; i < n; i++, g += dg, lvl += dl, a += da) {
        float y = fx_tanh(x[i] * g);
        z += a * (y - z);                           /* = fx_op1_lp_run */
        float o = z - x1 + 0.9995f * y1;            /* = fx_dcb_run, r = 0.9995 */
        if (fx_abs(o) < FX_TINY) o = 0.0f;
        x1 = z; y1 = o;
        x[i] = o * lvl;
    }
    tone->z = z; dc->x1 = x1; dc->y1 = y1;
    fx_op1_kill(tone);
}

static void drive_proc(fx_ctx *c)
{
    drive_st *s = FX_ST(drive_st, c);
    float d0 = FX_P0(c, DV_DRIVE) * 0.01f, d1 = FX_P(c, DV_DRIVE) * 0.01f;
    float g0 = 1.0f + d0 * d0 * 99.0f, g1 = 1.0f + d1 * d1 * 99.0f;
    float t0 = FX_P0(c, DV_TONE), t1 = FX_P(c, DV_TONE);
    float l0 = fx_exp2(FX_P0(c, DV_LEVEL) * (1.0f / 6.0206f)), l1 = fx_exp2(FX_P(c, DV_LEVEL) * (1.0f / 6.0206f));
    float dg = (g1 - g0) / (float)c->n, dl = (l1 - l0) / (float)c->n;   /* n is a power of two on every pedal */
    float a0 = fx_lpc(t0), a1 = fx_lpc(t1), da = (a1 - a0) / (float)c->n;

    drive_ch(c->l, c->n, &s->tone[0], &s->dc[0], g0, dg, l0, dl, a0, da);
    if (c->r)                                       /* mono track: no right channel to process */
        drive_ch(c->r, c->n, &s->tone[1], &s->dc[1], g0, dg, l0, dl, a0, da);
}

FX_MODULE_INIT(drive, "DriveTanh", "DRV", FX_CAT_DRV, 1, "tanh overdrive + tone", PARAMS, drive_st, 0)
