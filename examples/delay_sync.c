/* delay_sync.c - example: a stereo echo with feedback that can follow the pedal's tempo.
 *
 * Shows: the ext arena for a big buffer (cleared by YOU in init), keeping only the write index in st and opening a delay
 * cursor on c->ext every block (fxlib fx_dcur: the SHARC's circular-buffer hardware on the Stomp), FX_FLAGS (FXF_TEMPO:
 * uses c->spb, FXF_TAIL: echoes ring on after the input stops), a time change done as a short crossfade from the old
 * tap to the new one (no clicks, no pitch bend, and no per-frame interpolation cost), a switch (FX_BOOL) and a fallback
 * when the pedal reports no tempo (spb == 0).
 *
 * Memory: 2 x 15440 frames x 4 B = 123.5 KB of ext. A loaded module may use up to 160 KB on the Mini 2.2 (its slot's
 * own SDRAM window) and 256 KB on the Stomp.
 */
#define FX_FLAGS (FXF_TEMPO | FXF_TAIL)
#include "fx.h"
#include "fxlib.h"

#define DL_N 15440                              /* frames per channel: 350 ms at 44.1 kHz, plus a little room */

enum { DL_TIME, DL_FDBK, DL_MIX, DL_SYNC, DL_BEATS };

#define PARAMS(P)                                                                                   \
    P(DL_TIME,  "Time",     FX_U_MS,    20.0f, 350.0f, 250.0f, FX_EXP | FX_RAMP)                    \
    P(DL_FDBK,  "Feedback", FX_U_PCT,    0.0f,  95.0f,  35.0f, FX_LIN | FX_RAMP)                    \
    P(DL_MIX,   "Mix",      FX_U_PCT,    0.0f, 100.0f,  35.0f, FX_LIN | FX_RAMP)                    \
    P(DL_SYNC,  "Sync",     FX_U_NONE,   0.0f,   1.0f,   0.0f, FX_BOOL)                             \
    P(DL_BEATS, "Beats",    FX_U_BEATS, 0.125f,  1.0f,  0.5f,  FX_LIN)

#define DL_XF 512                               /* crossfade length in frames (11.6 ms), the same on every block size */

typedef struct {
    int w;                                      /* write index, shared by both channels */
    int cur, nxt;                               /* the tap playing, the tap fading in (frames) */
    float xf;                                   /* crossfade progress 0..1; 0 = none running */
} dl_st;

/* the tap this block asks for, in whole frames, within the line */
static int dl_target(const fx_ctx *c)
{
    float d = FX_P(c, DL_SYNC) > 0.5f && c->spb > 0.0f
                  ? c->spb * FX_P(c, DL_BEATS)  /* 0.5 beat at 120 BPM = 11025 frames = 250 ms */
                  : FX_P(c, DL_TIME) * (FX_FS / 1000.0f);
    return (int)fx_clamp(d + 0.5f, 1.0f, (float)(DL_N - 1));
}

static void dlsync_init(fx_ctx *c)
{
    dl_st *s = FX_ST(dl_st, c);
    float *b = (float *)c->ext;
    for (int i = 0; i < 2 * DL_N; i++) b[i] = 0.0f;
    s->w = 0;
    s->cur = s->nxt = dl_target(c);
    s->xf = 0.0f;
}

/* one channel, no crossfade: one tap */
FX_INLINE void dl_ch(float *x, int n, float *buf, int w, int d, float fb, float dfb, float mix, float dmix)
{
    fx_dcur cl;
    fx_dcur_open(&cl, buf, DL_N, w);
    for (int i = 0; i < n; i++, fb += dfb, mix += dmix) {
        float in = x[i], y = fx_dcur_read(&cl, d);
        fx_dcur_write(&cl, in + fb * y);
        x[i] = in + mix * (y - in);
    }
}

/* one channel while the time changes: old tap -> new tap */
FX_INLINE void dl_ch_xf(float *x, int n, float *buf, int w, int d0, int d1, float g, float dg, float fb, float dfb,
                     float mix, float dmix)
{
    fx_dcur cl;
    fx_dcur_open(&cl, buf, DL_N, w);
    for (int i = 0; i < n; i++, g += dg, fb += dfb, mix += dmix) {
        float in = x[i], y0 = fx_dcur_read(&cl, d0), y = y0 + g * (fx_dcur_read(&cl, d1) - y0);
        fx_dcur_write(&cl, in + fb * y);
        x[i] = in + mix * (y - in);
    }
}

static void dlsync_proc(fx_ctx *c)
{
    dl_st *s = FX_ST(dl_st, c);
    float *b = (float *)c->ext;
    int n = c->n, d = dl_target(c);
    /* feedback and mix ramp from the block start value to the block end value */
    float fb = FX_P0(c, DL_FDBK) * 0.01f, dfb = (FX_P(c, DL_FDBK) * 0.01f - fb) / (float)n;
    float mix = FX_P0(c, DL_MIX) * 0.01f, dmix = (FX_P(c, DL_MIX) * 0.01f - mix) / (float)n;
    if (s->xf == 0.0f && d != s->cur) { s->nxt = d; s->xf = 1e-30f; }   /* start a crossfade */
    if (s->xf == 0.0f) {
        dl_ch(c->l, n, b, s->w, s->cur, fb, dfb, mix, dmix);
        if (c->r) dl_ch(c->r, n, b + DL_N, s->w, s->cur, fb, dfb, mix, dmix);
    } else {
        float g = s->xf, dg = 1.0f / (float)DL_XF;
        dl_ch_xf(c->l, n, b, s->w, s->cur, s->nxt, g, dg, fb, dfb, mix, dmix);
        if (c->r) dl_ch_xf(c->r, n, b + DL_N, s->w, s->cur, s->nxt, g, dg, fb, dfb, mix, dmix);
        s->xf = g + dg * (float)n;
        if (s->xf >= 1.0f) { s->cur = s->nxt; s->xf = 0.0f; }   /* done: the new tap plays alone */
    }
    s->w += n;                                  /* no %: integer division is a library call on the SHARC */
    if (s->w >= DL_N) s->w -= DL_N;
}

FX_MODULE_INIT(dlsync, "SyncDelay", "DLY", FX_CAT_DLY, 1, "echo, free or on the beat", PARAMS, dl_st,
               2 * DL_N * sizeof(float))
