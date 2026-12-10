/* fx.h - Dubshift FX SDK, the one API an effect module is written against (ABI 1).
 *
 * A module is ONE .c file:
 *   - a PARAMS X-macro (the param table; the pedal UI is generated from it),
 *   - a state struct that lives in the arena the engine gives you (no mutable globals, no file statics, no .data),
 *   - NAME_proc (always), NAME_init / NAME_ctl (only if you need them, then close with FX_MODULE_IC),
 *   - FX_MODULE(...) at the end of the file.
 *
 * Audio: FX_L(c)[i] / FX_R(c)[i] for i < c->n, processed IN PLACE. c->r is 0 on a mono track: never dereference it
 * without a check. The block size differs per pedal (64 on the Mini, 32 on the Stomp): always loop c->n.
 *
 * Params arrive already smoothed: c->p[k] is the block-end value, and for FX_RAMP params c->dp[k] is the per-sample
 * step, so FX_AT(c, k, i) is the exact value at frame i. FX_P0(c, k) is the previous block's end value (where the
 * ramp starts; FX_AT(c, k, 0) is one step past it).
 *
 * The engine contract, identical on every pedal and in the host harness (2026-11-03):
 *   - dp[k] = (p[k] - previous block's p[k]) / n for FX_RAMP params while the value moves, 0 once it stops, and
 *     always 0 for params without FX_RAMP (those step once per block: fine for switches and slow knobs);
 *   - init runs once before the first block (first = 1 on that block);
 *   - ctl runs in the audio block, right before proc, on the first block and on every block in which any param
 *     value changed - so it costs CPU only while a knob or a modulation moves;
 *   - spb = samples per beat of the pedal's tempo (FXF_TEMPO modules), now = sample time of the block start.
 *
 * Rules that the build enforces (a module that breaks them is refused, not fixed):
 *   no double, no libm, no <math.h>, no heap, no mutable static/global data, no calls to anything outside this SDK,
 *   state only through c->st / c->ext, and output finite for any input in +-8 FS and any param value.
 */
#ifndef FX_H
#define FX_H

#include <stdint.h>
#include "fxmath.h"

#define FX_ABI 1
#define FX_MAXP 16                  /* params per module, hard cap (the UI nibble) */

/* file format arch: what a .sfx was built for. The installer refuses a foreign arch. */
#define FX_ARCH_STOMP 1             /* SHARC ADSP-21573 */
#define FX_ARCH_MINI 2              /* Cortex-M7 */

/* param descriptors --------------------------------------------------------
 * FX_INT / FX_ENUM / FX_BOOL values are whole numbers from a knob, but under modulation (LFO, EXP, XY) a pedal may hand
 * a fractional value in lo..hi (current Mini and Stomp firmware round them under LFO; older builds and other sources
 * may not). Read them as (int)(FX_P(c, k) + 0.5f) for lo >= 0, never compare with == and never index a table with an
 * unrounded or unclamped value. */
enum { FX_LIN = 1, FX_EXP = 2, FX_INT = 4, FX_BOOL = 8, FX_ENUM = 16, FX_RAMP = 32, FX_HIDDEN = 64, FX_TEMPO = 128 };
enum { FX_U_NONE, FX_U_HZ, FX_U_MS, FX_U_DB, FX_U_PCT, FX_U_OCT, FX_U_BEATS, FX_U_RATIO };

/* category (byte 14 of the .sfx): the pedal's FX picker groups modules by it. Append only - the number is in every
 * container. SYN = 12 as on the Stomp (synth engine, kind 1). PITCH / FILT / LOFI (2026-11-04) match the Mini's own
 * groups; FREQ stays for older modules (shown with the filters). */
enum { FX_CAT_DRV, FX_CAT_MOD, FX_CAT_DLY, FX_CAT_RVB, FX_CAT_DYN, FX_CAT_EQ, FX_CAT_CAB, FX_CAT_FX,
       FX_CAT_AMP, FX_CAT_FREQ, FX_CAT_VOL, FX_CAT_IR, FX_CAT_SYN, FX_CAT_PITCH, FX_CAT_FILT, FX_CAT_LOFI };

typedef struct {                    /* 32 B == the param record in the .sfx file: do not touch */
    float lo, hi, def;
    uint16_t flags;
    uint8_t unit, nenum;
    char name[16];
} fx_param;

/* module flags ------------------------------------------------------------- */
enum {
    FXF_STEREO_IN = 1,              /* you read c->r and use it (true stereo); else the engine may run you dual-mono */
    FXF_STEREO_OUT = 2,             /* mono in, stereo out (ping-pong, reverb, wide chorus) */
    FXF_TAIL = 4,                   /* requests bypass trails when the target engine supports them */
    FXF_TEMPO = 8,                  /* you use c->spb */
    FXF_PAIRS = 0x8000              /* build-time only, never stored: proc reads and writes audio ONLY through
                                     * fx2_ld / fx2_st (below), so the Stomp hands over its own interleaved buffer:
                                     * no copy in and out (~1.5 % of its DSP). FX_L / FX_R then do not compile. */
};

/* FX_INLINE: for your per-channel loop functions. They are always inlined, which is what both DSPs want for a hot loop,
 * and on the Stomp it is required when the loop uses a delay cursor (fxlib fx_dcur): a cursor lives in the SHARC's
 * circular-buffer registers and must not be alive across a function call. */
#define FX_INLINE static inline __attribute__((always_inline))
#define FX_NOINLINE static __attribute__((noinline))  /* one copy of a big setup helper (keeps code inside the slot window) */

/* FX_FLAGS: the module's FXF_* bits. Define it BEFORE #include "fx.h" (e.g. #define FX_FLAGS (FXF_TEMPO | FXF_TAIL));
 * a module that does not define it has none. */
#ifndef FX_FLAGS
#define FX_FLAGS 0
#endif

/* the context handed to every entry point ---------------------------------- */
typedef struct {
    float *l;                       /* left block, in place */
    float *r;                       /* right block, in place; 0 on a mono track */
    int n;                          /* frames in this block: 64 (Mini) or 32 (Stomp) - never assume */
    const float *p;                 /* param values at the block end, [nparam] */
    const float *dp;                /* per-sample step of FX_RAMP params, else 0 */
    void *st;                       /* state arena, zeroed before init; NULL if st_bytes == 0 */
    void *ext;                      /* big arena (SDRAM / L2), zeroed by YOU in init; NULL if ext_bytes == 0 */
    uint32_t now;                   /* sample time of the block start */
    float spb;                      /* samples per beat at the current tempo (the host harness: 22050 = 120 BPM) */
    uint8_t first;                  /* 1 on the first block after init */
} fx_ctx;

#define FX__NOT_PAIRS sizeof(struct { int FX_L_and_FX_R_cannot_be_used_with_FXF_PAIRS : ((FX_FLAGS) & FXF_PAIRS) ? -1 : 1; })
#define FX_L(c) ((c)->l + 0 * FX__NOT_PAIRS)
#define FX_R(c) ((c)->r + 0 * FX__NOT_PAIRS)
#define FX_P(c, k) ((c)->p[k])
#define FX_P0(c, k) ((c)->p[k] - (c)->dp[k] * (float)(c)->n)
#define FX_AT(c, k, i) ((c)->p[k] - (c)->dp[k] * (float)((c)->n - 1 - (i)))
#define FX_ST(T, c) ((T *)(c)->st)

/* frame i of the block as one stereo pair (fxmath.h fx2); a mono track (c->r == 0) reads (L, L) and stores L only.
 *   for (int i = 0; i < c->n; i++) { fx2 x = fx2_ld(c, i); ...; fx2_st(c, i, y); }
 * On the Stomp with FXF_PAIRS, l and r point into one interleaved buffer (r == l + 1): one access moves both. */
#if defined(FX_ARCH) && FX_ARCH == 1
static inline fx2 fx2_ld(const fx_ctx *c, int i)
{
    return c->r == c->l + 1 ? ((const fx2 *)c->l)[i] : fx2_mk(c->l[i], c->r[i]);
}
static inline void fx2_st(const fx_ctx *c, int i, fx2 v)
{
    if (c->r == c->l + 1) ((fx2 *)c->l)[i] = v;
    else { c->l[i] = fx2_l(v); c->r[i] = fx2_r(v); }
}
#else
/* no branch per sample: the right pointer falls back to the left one (the compiler hoists that choice out of the loop),
 * and the store writes R first, so on a mono track L overwrites it */
static inline fx2 fx2_ld(const fx_ctx *c, int i) { return fx2_mk(c->l[i], (c->r ? c->r : c->l)[i]); }
static inline void fx2_st(const fx_ctx *c, int i, fx2 v) { (c->r ? c->r : c->l)[i] = fx2_r(v); c->l[i] = fx2_l(v); }
#endif

typedef void (*fx_entry)(fx_ctx *c);

typedef struct {
    const char *name;               /* long name, up to 15 chars, shown in the UI */
    const char *tag;                /* 3-char tag (Mini picker) */
    const char *hint;               /* one short line */
    uint8_t cat, ver;               /* FX_CAT_*, module version 0..255 (bump on a sound change) */
    uint16_t nparam, flags;         /* FXF_* */
    const fx_param *par;
    uint32_t st_bytes, ext_bytes;   /* what you ask the engine for */
    fx_entry init, ctl, proc;       /* init / ctl may be 0 */
} fx_mod;

/* ---- the macros that build a module --------------------------------------
 * PARAMS(P):  P(ID, "Name", unit, lo, hi, def, flags)
 *   ID is a C identifier of your own for indexing the param table; keep ids and their ORDER stable forever: presets
 *   store (module id, param index). Append new params at the end, never renumber.
 *   flags: FX_LIN | FX_EXP (curve) and FX_INT / FX_BOOL / FX_ENUM / FX_HIDDEN / FX_TEMPO, add FX_RAMP for audio-rate
 *   smoothed control. Keep the "Name" under 15 characters.
 */
#define FX__ONE(id, nm, u, lo, hi, def, fl) + 1
#define FX__PAR(id, nm, u, lo, hi, def, fl) \
    { (float)(lo), (float)(hi), (float)(def), (uint16_t)(fl), (uint8_t)(u), 0, nm },

#define FX__TABLE(NAME, PARAMS)                                                     \
    static const fx_param NAME##_par[] = { PARAMS(FX__PAR) };                       \
    _Static_assert(sizeof(NAME##_par) / sizeof(NAME##_par[0]) <= FX_MAXP,            \
                   "module has more params than FX_MAXP (16)");                     \
    _Static_assert(sizeof(NAME##_par) / sizeof(NAME##_par[0]) == 0 PARAMS(FX__ONE),  \
                   "PARAMS row count mismatch")

/* a target may replace the section the descriptor goes to, and add its own descriptor after it (the Stomp's
 * NAME_desc, the Stomp adapter). Both default to nothing new: the Mini and host builds are unchanged. */
#ifndef FX_META_DECL
#define FX_META_DECL(NAME) const fx_mod NAME##_mod __attribute__((section(".fxmeta"), used))
#endif
#ifndef FX_TARGET_META
#define FX_TARGET_META(NAME, LONG, CAT, VER, ST, EXT, I, C)
#endif

/* FX__META: the descriptor, shared by the three FX_MODULE flavours (I / C are 0 or the entry symbol). */
#define FX__META(NAME, LONG, TAG, CAT, VER, HINT, PARAMS, ST, EXT, I, C)            \
    FX__TABLE(NAME, PARAMS);                                                        \
    FX_META_DECL(NAME) = {                                                          \
        LONG, TAG, HINT, CAT, VER,                                                  \
        (uint16_t)(sizeof(NAME##_par) / sizeof(NAME##_par[0])), (uint16_t)((FX_FLAGS) & ~FXF_PAIRS),  \
        NAME##_par,                                                                 \
        (uint32_t)sizeof(ST), (uint32_t)(EXT),                                      \
        (fx_entry)(I), (fx_entry)(C), (fx_entry)NAME##_proc };                      \
    FX_TARGET_META(NAME, LONG, CAT, VER, ST, EXT, I, C)

/* FX_MODULE: process only (the common case). */
#define FX_MODULE(NAME, LONG, TAG, CAT, VER, HINT, PARAMS, ST, EXT)                 \
    FX__META(NAME, LONG, TAG, CAT, VER, HINT, PARAMS, ST, EXT, 0, 0)

/* FX_MODULE_INIT: an init only - it runs once before the first block. Keep it bounded: a target may run it on audio. */
#define FX_MODULE_INIT(NAME, LONG, TAG, CAT, VER, HINT, PARAMS, ST, EXT)            \
    FX__META(NAME, LONG, TAG, CAT, VER, HINT, PARAMS, ST, EXT, NAME##_init, 0)

/* FX_MODULE_IC: init and ctl - ctl runs only when a param actually moved, so put coefficient maths there and keep
 * proc tight. */
#define FX_MODULE_IC(NAME, LONG, TAG, CAT, VER, HINT, PARAMS, ST, EXT)              \
    FX__META(NAME, LONG, TAG, CAT, VER, HINT, PARAMS, ST, EXT, NAME##_init, NAME##_ctl)

#endif
