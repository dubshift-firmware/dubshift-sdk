/* gain.c - SDK template: one ±24 dB gain knob, ramped so it never zippers.
 *
 * Copy it (`fxsdk.py new myeffect`) and grow it. Every rule the build enforces is visible here:
 *   - state in your own struct, given by the engine (no globals, no file statics);
 *   - params read through the context, never cached across blocks;
 *   - loop c->n, never a hard-coded block size;
 *   - r may be 0 (mono track): check before touching it;
 *   - output finite for any input/param: the gain is clamped by lo/hi and exp2 clamps its exponent.
 */
#include "fx.h"

enum { GAIN };                      /* param ids = positions in PARAMS, append only. In a shared registry TU prefix
                                     * them with the module name (GAIN -> gaintpl_GAIN): every module is #included into
                                     * one engine translation unit. */

#define PARAMS(P)                                                                                   \
    P(GAIN, "Gain", FX_U_DB, -24.0f, 24.0f, 0.0f, FX_LIN | FX_RAMP)

typedef struct { float dummy; } gain_st;    /* zero-size is not portable: keep at least one member */

static void gain_proc(fx_ctx *c)
{
    const float db2lin = 1.0f / 6.0206f;
    float g0 = fx_exp2(FX_P0(c, GAIN) * db2lin);     /* gain at the first frame of the block */
    float g1 = fx_exp2(FX_P(c, GAIN) * db2lin);      /* gain at the end of the block */
    float step = (g1 - g0) / (float)c->n;
    float g = g0;

    for (int i = 0; i < c->n; i++, g += step) {
        c->l[i] *= g;
        if (c->r) c->r[i] *= g;
    }
    (void)c->st;                                     /* the template keeps no state: nothing to save */
}

FX_MODULE(gain, "Gain", "GAN", FX_CAT_VOL, 1, "clean level", PARAMS, gain_st, 0)
