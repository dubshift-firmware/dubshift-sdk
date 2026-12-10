/* targets/host/fx_target.h - the host build (x86-64), used by `fxsdk.py test` and by `pack` for introspection.
 * Nothing pedal-specific: the harness builds the context itself and calls the entry points directly. */
#ifndef FX_TARGET_H
#define FX_TARGET_H

#include "fx.h"

#define FX_ARCH 0                       /* not a pedal: a host build never produces a .sfx */
#define FX_TARGET_NAME "host"
#define FX_BLK 64

static inline void fx_target_ctx(fx_ctx *k, void *st, void *ext, const float *p, const float *dp,
                                 float *l, float *r, int n)
{
    k->l = l; k->r = r; k->n = n;
    k->p = p; k->dp = dp;
    k->st = st; k->ext = ext;
    k->now = 0; k->spb = 0.0f; k->first = 0;
}

#endif
