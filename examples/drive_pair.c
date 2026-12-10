/* drive_pair.c - example: drive_tanh.c written with stereo pairs (fx2). Same knobs, same sound: on the Mini and the
 * host it gives exactly drive_tanh's samples.
 *
 * Shows: FXF_PAIRS + fx2_ld / fx2_st, both channels' state as one fx2, ramps kept as fx2 so that every value in the
 * loop is a pair. On the Stomp that loop runs in SIMD mode (one instruction for L and R) and the engine's buffer is
 * used in place; on the Mini each fx2 operation is two float operations, as fast as two scalar loops.
 */
#define FX_FLAGS FXF_PAIRS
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

static void drive_pair_init(fx_ctx *c)
{
    drive_st *s = FX_ST(drive_st, c);
    for (int k = 0; k < 2; k++) {
        s->tone[k].a = 0.5f; s->tone[k].z = 0.0f;
        s->dc[k].x1 = 0.0f; s->dc[k].y1 = 0.0f;
    }
}

static void drive_pair_proc(fx_ctx *c)
{
    drive_st *s = FX_ST(drive_st, c);
    float d0 = FX_P0(c, DV_DRIVE) * 0.01f, d1 = FX_P(c, DV_DRIVE) * 0.01f;
    float g0 = 1.0f + d0 * d0 * 99.0f, g1 = 1.0f + d1 * d1 * 99.0f;
    float t0 = FX_P0(c, DV_TONE), t1 = FX_P(c, DV_TONE);
    float l0 = fx_exp2(FX_P0(c, DV_LEVEL) * (1.0f / 6.0206f)), l1 = fx_exp2(FX_P(c, DV_LEVEL) * (1.0f / 6.0206f));
    float a0 = fx_lpc(t0), a1 = fx_lpc(t1);

    /* everything the loop touches is a pair: the ramps too (the same value in both lanes) */
    fx2 g = fx2_dup(g0), dg = fx2_dup((g1 - g0) / (float)c->n);
    fx2 lvl = fx2_dup(l0), dl = fx2_dup((l1 - l0) / (float)c->n);
    fx2 a = fx2_dup(a0), da = fx2_dup((a1 - a0) / (float)c->n);
    fx2 z = fx2_mk(s->tone[0].z, s->tone[1].z);
    fx2 x1 = fx2_mk(s->dc[0].x1, s->dc[1].x1), y1 = fx2_mk(s->dc[0].y1, s->dc[1].y1);

    for (int i = 0; i < c->n; i++) {
        fx2 y = fx2_tanh(fx2_ld(c, i) * g);
        z += a * (y - z);                           /* one-pole tone low-pass */
        fx2 o = fx2_kill(z - x1 + 0.9995f * y1);    /* DC blocker, r = 0.9995 */
        x1 = z; y1 = o;
        fx2_st(c, i, o * lvl);
        g += dg; lvl += dl; a += da;
    }

    s->tone[0].z = fx2_l(z); s->tone[1].z = fx2_r(z);
    s->dc[0].x1 = fx2_l(x1); s->dc[1].x1 = fx2_r(x1);
    s->dc[0].y1 = fx2_l(y1); s->dc[1].y1 = fx2_r(y1);
    fx_op1_kill(&s->tone[0]);
    fx_op1_kill(&s->tone[1]);
}

FX_MODULE_INIT(drive_pair, "DrivePair", "DRP", FX_CAT_DRV, 1, "tanh overdrive + tone, stereo pairs", PARAMS, drive_st, 0)
