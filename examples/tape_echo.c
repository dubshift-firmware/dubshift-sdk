/* tape_echo.c - example: a modulated echo (tape style) that never clicks and never runs away.
 *
 * Shows: fx_dly_get with a FRACTIONAL tap moved every frame (wow LFO) - the read stays inside the line for any param
 * value; fx_slew on the delay time, so a Time jump (knob, LFO square, scene) glides like tape instead of clicking;
 * fx_softclip in the feedback path, so even Feedback 110 % saturates instead of blowing up; a one-pole lowpass in the
 * loop (each repeat darker); the ext arena for the line (cleared in init). Delay category.
 *
 * Memory: 2 x 22050 frames x 4 B = 172 KB of ext (Stomp: fine, 256 KB max; Mini 2.2: no ext pool for loaded modules
 * yet, the SDK says so at build time).
 */
#define FX_FLAGS FXF_TAIL
#include "fx.h"
#include "fxlib.h"

#define TE_N 22050                              /* frames per channel: 500 ms at 44.1 kHz */

enum { TE_TIME, TE_FDBK, TE_TONE, TE_WOW, TE_MIX };

#define PARAMS(P)                                                                                   \
    P(TE_TIME, "Time",     FX_U_MS,   30.0f,  480.0f, 300.0f, FX_EXP)                               \
    P(TE_FDBK, "Feedback", FX_U_PCT,   0.0f,  110.0f,  45.0f, FX_LIN | FX_RAMP)                     \
    P(TE_TONE, "Tone",     FX_U_HZ, 800.0f, 12000.0f, 3500.0f, FX_EXP)                              \
    P(TE_WOW,  "Wow",      FX_U_PCT,   0.0f,  100.0f,  25.0f, FX_LIN | FX_RAMP)                     \
    P(TE_MIX,  "Mix",      FX_U_PCT,   0.0f,  100.0f,  35.0f, FX_LIN | FX_RAMP)

typedef struct {
    int w;                                      /* write index, both channels */
    float d;                                    /* current (slewed) delay in frames */
    float ph;                                   /* wow LFO phase */
    fx_op1 tl, tr;                              /* tone in the loop */
} tapeecho_st;

static void tapeecho_ctl(fx_ctx *c)
{
    tapeecho_st *s = FX_ST(tapeecho_st, c);
    fx_op1_lp(&s->tl, FX_P(c, TE_TONE));
    s->tr.a = s->tl.a;
}

static void tapeecho_init(fx_ctx *c)
{
    tapeecho_st *s = FX_ST(tapeecho_st, c);
    float *b = (float *)c->ext;
    for (int i = 0; i < 2 * TE_N; i++) b[i] = 0.0f;
    s->w = 0;
    s->d = FX_P(c, TE_TIME) * (FX_FS / 1000.0f);
    s->ph = 0.0f;
    s->tl.z = s->tr.z = 0.0f;
    tapeecho_ctl(c);
}

static void tapeecho_proc(fx_ctx *c)
{
    tapeecho_st *s = FX_ST(tapeecho_st, c);
    float *b = (float *)c->ext;
    int n = c->n;
    fx_dly dl = {b, TE_N, s->w}, dr = {b + TE_N, TE_N, s->w};
    float target = FX_P(c, TE_TIME) * (FX_FS / 1000.0f);
    float fb = FX_P0(c, TE_FDBK) * 0.01f, dfb = (FX_P(c, TE_FDBK) * 0.01f - fb) / (float)n;
    float wow = FX_P0(c, TE_WOW) * 0.01f, dwow = (FX_P(c, TE_WOW) * 0.01f - wow) / (float)n;
    float mix = FX_P0(c, TE_MIX) * 0.01f, dmix = (FX_P(c, TE_MIX) * 0.01f - mix) / (float)n;
    float d = s->d, ph = s->ph;
    for (int i = 0; i < n; i++, fb += dfb, wow += dwow, mix += dmix) {
        d = fx_slew(d, target, 0.5f);           /* at most half a frame per frame: a glide, a pitch bend, no click */
        ph += 0.7f * (1.0f / FX_FS);            /* 0.7 Hz wow */
        if (ph >= 1.0f) ph -= 1.0f;
        float D = d + wow * 30.0f * fx_sin01(ph);   /* +-30 frames (0.7 ms) at full Wow */
        float l = c->l[i], yl = fx_dly_get(&dl, D);
        fx_dly_put(&dl, fx_softclip(l + fb * fx_op1_lp_run(&s->tl, yl), 2.0f));
        c->l[i] = l + mix * (yl - l);
        if (c->r) {
            float r = c->r[i], yr = fx_dly_get(&dr, D);
            fx_dly_put(&dr, fx_softclip(r + fb * fx_op1_lp_run(&s->tr, yr), 2.0f));
            c->r[i] = r + mix * (yr - r);
        }
    }
    s->w = dl.w;
    s->d = d;
    s->ph = ph;
    fx_op1_kill(&s->tl);
    fx_op1_kill(&s->tr);
}

FX_MODULE_IC(tapeecho, "TapeEcho", "TAPE", FX_CAT_DLY, 1, "modulated echo, tape-style time glide", PARAMS, tapeecho_st,
             2 * TE_N * sizeof(float))
