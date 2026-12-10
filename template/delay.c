/* delay.c - SDK template: a modulated echo (chorus-ish wobble on the repeats), click-free under any modulation.
 *
 * `fxsdk.py new myecho --template delay` copies it. What it shows on top of the gain template:
 *   - a big buffer in ext (sized by FX_MODULE_INIT's last argument), cleared by YOU in init - the pedal does not;
 *   - the delay time slewed per frame (fx_slew): a knob jump, an LFO square or a scene change becomes a short tape-style
 *     glide, never a click, and the read stays inside the line (fx_dly_get clamps, NaN-safe);
 *   - feedback written back through fx_softclip: the loop stays bounded even at 100 % feedback;
 *   - an LFO from fx_sin01 with its phase kept in st, wrapped every frame (never drifts, never NaN);
 *   - st holds only small numbers; the write index lives in the fx_dly cursor we rebuild from st every block.
 *
 * Memory: 2 x 16384 frames x 4 B = 128 KB of ext (371 ms per channel) - fits the Mini (160 KB per module) and the
 * Stomp (256 KB). Need longer? Store int16 instead of float (half the bytes) or drop to mono.
 * Cost (emulators, 2026-11-24): Stomp ~22 % of the DSP with the code in L2 (the per-frame interpolated reads and the
 * soft clip's division); a hard clip (fx_clamp) instead of fx_softclip saves ~4.5 points and sounds harsher.
 */
#include "fx.h"
#include "fxlib.h"

#define TPLDLY_N 16384                          /* frames per channel */

enum { TPLDLY_TIME, TPLDLY_FDBK, TPLDLY_MIX, TPLDLY_RATE, TPLDLY_DEPTH };

#define PARAMS(P)                                                                                   \
    P(TPLDLY_TIME,  "Time",     FX_U_MS,   10.0f, 350.0f, 280.0f, FX_EXP)                           \
    P(TPLDLY_FDBK,  "Feedback", FX_U_PCT,   0.0f, 100.0f,  40.0f, FX_LIN | FX_RAMP)                 \
    P(TPLDLY_MIX,   "Mix",      FX_U_PCT,   0.0f, 100.0f,  35.0f, FX_LIN | FX_RAMP)                 \
    P(TPLDLY_RATE,  "Rate",     FX_U_HZ,    0.1f,   5.0f,   0.8f, FX_EXP)                           \
    P(TPLDLY_DEPTH, "Depth",    FX_U_MS,    0.0f,   5.0f,   1.5f, FX_LIN)

typedef struct {
    int w;                                      /* write index, shared by both channels */
    float d;                                    /* the delay actually read (frames), slewed toward the target */
    float ph;                                   /* LFO phase 0..1 */
} tpldly_st;

static void tpldly_init(fx_ctx *c)
{
    tpldly_st *s = FX_ST(tpldly_st, c);
    float *b = (float *)c->ext;
    for (int i = 0; i < 2 * TPLDLY_N; i++) b[i] = 0.0f;   /* ext is NOT zeroed for you on the pedal */
    s->w = 0;
    s->d = FX_P(c, TPLDLY_TIME) * (FX_FS / 1000.0f);
    s->ph = 0.0f;
}

static void tpldly_proc(fx_ctx *c)
{
    tpldly_st *s = FX_ST(tpldly_st, c);
    float *b = (float *)c->ext;
    int n = c->n;
    float base = FX_P(c, TPLDLY_TIME) * (FX_FS / 1000.0f);
    float depth = FX_P(c, TPLDLY_DEPTH) * (FX_FS / 1000.0f), inc = FX_P(c, TPLDLY_RATE) * (1.0f / FX_FS);
    float fb = FX_P0(c, TPLDLY_FDBK) * 0.01f, dfb = (FX_P(c, TPLDLY_FDBK) * 0.01f - fb) / (float)n;
    float mix = FX_P0(c, TPLDLY_MIX) * 0.01f, dmix = (FX_P(c, TPLDLY_MIX) * 0.01f - mix) / (float)n;
    float d = s->d, ph = s->ph;
    fx_dly dl = { b, TPLDLY_N, s->w }, dr = { b + TPLDLY_N, TPLDLY_N, s->w };
    for (int i = 0; i < n; i++, fb += dfb, mix += dmix) {
        ph += inc;                              /* control path once per frame, shared by L and R */
        if (ph >= 1.0f) ph -= 1.0f;
        d = fx_slew(d, base + depth * fx_sin01(ph), 0.25f);   /* <= 1/4 frame per frame: a glide, not a click */
        float in = c->l[i], y = fx_dly_get(&dl, d);
        fx_dly_put(&dl, fx_softclip(in + fb * y, 2.0f));      /* bounded loop, whatever the feedback */
        c->l[i] = in + mix * (y - in);
        if (c->r) {
            in = c->r[i];
            y = fx_dly_get(&dr, d);
            fx_dly_put(&dr, fx_softclip(in + fb * y, 2.0f));
            c->r[i] = in + mix * (y - in);
        }
    }
    s->d = fx_clamp_safe(d, 1.0f, (float)(TPLDLY_N - 1));
    s->ph = fx_clamp_safe(ph, 0.0f, 1.0f);
    s->w = dl.w;                                /* fx_dly_put wrapped it (no %: integer division is a call on the SHARC) */
}

FX_MODULE_INIT(tpldly, "ModEcho", "ECH", FX_CAT_DLY, 1, "modulated echo", PARAMS, tpldly_st,
               2 * TPLDLY_N * sizeof(float))
