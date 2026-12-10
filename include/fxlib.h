/* fxlib.h - building blocks a module may copy its state into (FX SDK, ABI 1).
 *
 * Everything here is header-only and state-in-your-arena: no globals, no allocation. State structs are a few floats;
 * buffers are yours - declare them in your state struct if small (a chorus ring of a few KB), or ask the engine for
 * an ext arena (c->ext, EXT in FX_MODULE) and place a float[] there.
 *
 * Nothing here is magic: if a building block does not fit your sound, write your own loop.
 */
#ifndef FXLIB_H
#define FXLIB_H

#include "fx.h"

/* cosine without libm: fx_sin01 shifted a quarter period (declare it before the biquads use it) */
static inline float fx_cos01(float ph) { return fx_sin01(ph < 0.75f ? ph + 0.25f : ph - 0.75f); }

/* ---- one-pole ------------------------------------------------------------ */
typedef struct { float a, z; } fx_op1;

static inline void fx_op1_lp(fx_op1 *o, float hz)      /* lowpass corner */
{
    o->a = fx_lpc(fx_clamp(hz, 1.0f, FX_FS * 0.49f));
}
static inline float fx_op1_lp_run(fx_op1 *o, float x) { return o->z += o->a * (x - o->z); }
static inline float fx_op1_hp_run(fx_op1 *o, float x) { o->z += o->a * (x - o->z); return x - o->z; }
static inline void fx_op1_kill(fx_op1 *o) { if (!(fx_abs(o->z) >= FX_TINY)) o->z = 0.0f; }   /* NaN -> 0 too */

/* ---- biquad (RBJ cookbook), transposed direct form II -------------------- */
typedef struct { float b0, b1, b2, a1, a2, z1, z2; } fx_bq;

static inline float fx_bq_run(fx_bq *q, float x)
{
    float y = q->b0 * x + q->z1;
    q->z1 = q->b1 * x - q->a1 * y + q->z2;
    q->z2 = q->b2 * x - q->a2 * y;
    return y;
}
static inline void fx_bq_kill(fx_bq *q)
{
    if (!(fx_abs(q->z1) >= FX_TINY)) q->z1 = 0.0f;   /* written so that a NaN state is reset too */
    if (!(fx_abs(q->z2) >= FX_TINY)) q->z2 = 0.0f;
}
static inline void fx_bq_norm(fx_bq *q, float b0, float b1, float b2, float a0, float a1, float a2)
{
    float i = fx_div(1.0f, a0);
    q->b0 = b0 * i; q->b1 = b1 * i; q->b2 = b2 * i; q->a1 = a1 * i; q->a2 = a2 * i;
}
/* w in radians, al = sin(w) / (2 Q). hz and Q are clamped NaN-safe (10 Hz .. 0.49 FS, Q 0.05 .. 50): Q = 0 used to
 * give Inf coefficients, a NaN param an all-NaN filter. Within those ranges the coefficients are unchanged. */
#define FX_BQ_W(q, hz, Q)                                                  \
    float _hz = fx_clamp_safe(hz, 10.0f, FX_FS * 0.49f);                   \
    float _q = fx_clamp_safe(Q, 0.05f, 50.0f);                             \
    float _ph = fx_div(_hz, FX_FS), _cw = fx_cos01(_ph), _al = fx_div(fx_sin01(_ph), 2.0f * _q)

static inline void fx_bq_lp(fx_bq *q, float hz, float Q)
{
    FX_BQ_W(q, hz, Q);
    fx_bq_norm(q, (1 - _cw) * 0.5f, 1 - _cw, (1 - _cw) * 0.5f, 1 + _al, -2 * _cw, 1 - _al);
}
static inline void fx_bq_hp(fx_bq *q, float hz, float Q)
{
    FX_BQ_W(q, hz, Q);
    fx_bq_norm(q, (1 + _cw) * 0.5f, -(1 + _cw), (1 + _cw) * 0.5f, 1 + _al, -2 * _cw, 1 - _al);
}
static inline void fx_bq_bp(fx_bq *q, float hz, float Q)      /* 0 dB peak */
{
    FX_BQ_W(q, hz, Q);
    fx_bq_norm(q, _al, 0.0f, -_al, 1 + _al, -2 * _cw, 1 - _al);
}
static inline void fx_bq_peak(fx_bq *q, float hz, float Q, float db)     /* bell */
{
    FX_BQ_W(q, hz, Q);
    db = fx_clamp_safe(db, -48.0f, 48.0f);
    float A = fx_exp2(db * 0.5f * (1.0f / 6.0206f));
    fx_bq_norm(q, 1 + _al * A, -2 * _cw, 1 - _al * A, 1 + fx_div(_al, A), -2 * _cw, 1 - fx_div(_al, A));
}
static inline void fx_bq_hishelf(fx_bq *q, float hz, float Q, float db)
{
    FX_BQ_W(q, hz, Q);
    db = fx_clamp_safe(db, -48.0f, 48.0f);
    float A = fx_exp2(db * 0.5f * (1.0f / 6.0206f)), sq = fx_exp2(db * 0.25f * (1.0f / 6.0206f));
    float s = 2.0f * sq * _al;
    fx_bq_norm(q, A * ((A + 1) + (A - 1) * _cw + s), -2 * A * ((A - 1) + (A + 1) * _cw),
               A * ((A + 1) + (A - 1) * _cw - s), (A + 1) - (A - 1) * _cw + s,
               2 * ((A - 1) - (A + 1) * _cw), (A + 1) - (A - 1) * _cw - s);
}

/* ---- stereo biquad (fx2): L runs ql, R runs qr, both in one pass -------------
 * A local copy for the loop, so that every value in it is a pair (SIMD on the Stomp, see fxmath.h fx2):
 *   fx_bq2 f = fx_bq2_get(&s->q[0], &s->q[1]);
 *   for (int i = 0; i < c->n; i++) fx2_st(c, i, fx_bq2_run(&f, fx2_ld(c, i)));
 *   fx_bq2_put(&f, &s->q[0], &s->q[1]);           (stores the memory back and flushes denormals)
 * ql and qr may hold different coefficients. On the Mini and the host each lane equals fx_bq_run. */
typedef struct { fx2 b0, b1, b2, a1, a2, z1, z2; } fx_bq2;

static inline fx_bq2 fx_bq2_get(const fx_bq *ql, const fx_bq *qr)
{
    fx_bq2 f;
    f.b0 = fx2_mk(ql->b0, qr->b0); f.b1 = fx2_mk(ql->b1, qr->b1); f.b2 = fx2_mk(ql->b2, qr->b2);
    f.a1 = fx2_mk(ql->a1, qr->a1); f.a2 = fx2_mk(ql->a2, qr->a2);
    f.z1 = fx2_mk(ql->z1, qr->z1); f.z2 = fx2_mk(ql->z2, qr->z2);
    return f;
}
static inline fx2 fx_bq2_run(fx_bq2 *f, fx2 x)
{
    fx2 y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}
static inline void fx_bq2_put(const fx_bq2 *f, fx_bq *ql, fx_bq *qr)
{
    ql->z1 = fx2_l(f->z1); qr->z1 = fx2_r(f->z1);
    ql->z2 = fx2_l(f->z2); qr->z2 = fx2_r(f->z2);
    fx_bq_kill(ql);
    fx_bq_kill(qr);
}

/* ---- DC blocker ---------------------------------------------------------- */
typedef struct { float x1, y1; } fx_dcb;
static inline float fx_dcb_run(fx_dcb *d, float x, float r)      /* r ~ 0.9995 at 44.1 kHz */
{
    float y = x - d->x1 + r * d->y1;
    if (fx_abs(y) < FX_TINY) y = 0.0f;
    d->x1 = x; d->y1 = y;
    return y;
}

/* ---- delay line: you own the buffer -------------------------------------
 * The buffer comes from the ext arena (big, you clear it in init) or, if it is tiny, from your state struct. Keep
 * only the write index in your state and rebuild the fx_dly from c->ext every block: never store pointers in state.
 *   fx_dly d = { (float *)c->ext, N, s->w };
 *   for each frame:  y = fx_dly_get(&d, D);  fx_dly_put(&d, x + fb * y);  ...
 *   s->w = d.w;
 * fx_dly_get(d, D) before fx_dly_put returns the input of D frames ago, 1 <= D <= N - 1 (clamped: any param value is
 * safe), linearly interpolated, so D may move smoothly. Feedback is yours: put x + fb * y, as above.
 */
typedef struct { float *buf; int n, w; } fx_dly;

static inline void fx_dly_clear(fx_dly *d) { for (int i = 0; i < d->n; i++) d->buf[i] = 0.0f; d->w = 0; }
static inline void fx_dly_put(fx_dly *d, float x)
{
    d->buf[d->w] = x;
    if (++d->w >= d->n) d->w = 0;
}
/* The index is integer arithmetic on the clamped tap (2026-11-12). The old float form, w - D + n, rounded to exactly n
 * when D was a hair above w (w = 5, D = 5.0002, n = 15440) and read one float PAST the buffer once per lap - with an
 * LFO on the time, regularly. A NaN D read at index INT_MIN. Now: D is clamped NaN-safe, both taps are inside. */
static inline float fx_dly_get(const fx_dly *d, float dl)
{
    float D = fx_clamp_safe(dl, 1.0f, (float)(d->n - 1));
    int di = (int)D;                            /* 1 .. n - 1 */
    float f = D - (float)di;
    int i0 = d->w - di, i1;                     /* di and di + 1 frames ago */
    if (i0 < 0) i0 += d->n;
    i1 = i0 - 1;
    if (i1 < 0) i1 += d->n;
    return d->buf[i0] + f * (d->buf[i1] - d->buf[i0]);
}

/* ---- modulation-safe control: smoothers and slew -------------------------------------------------------------
 * The pedal smooths knobs (~10 ms on the Mini, ~2 ms on the Stomp) and ramps FX_RAMP params across the block, but an
 * LFO square / S&H, a scene change or an expression jump still arrives as a step at block rate. Anything that must
 * not step - a delay time (a step is a click), a filter cutoff swept fast - runs through one of these per sample.
 *   fx_smooth sm;  fx_smooth_ms(&sm, 20.0f) once (init / ctl);  per frame: v = fx_smooth_run(&sm, target);
 *   delay time:   s->D = fx_slew(s->D, target, 0.25f);  y = fx_dly_get(&d, s->D);   (at most 1/4 frame per frame:
 *                 a jump becomes a short tape-style glide, never a click, never a read outside the line)
 * Both are NaN-safe: a NaN target leaves the value where it was. */
typedef struct { float y, a; } fx_smooth;
static inline void fx_smooth_ms(fx_smooth *s, float ms) { s->a = fx_tc_ms(fx_clamp_safe(ms, 0.01f, 60000.0f)); }
static inline void fx_smooth_reset(fx_smooth *s, float v) { s->y = fx_finite(v); }
static inline float fx_smooth_run(fx_smooth *s, float target) { return s->y += s->a * fx_finite(target - s->y); }
static inline float fx_slew(float y, float target, float maxstep)
{
    return y + fx_clamp(fx_finite(target - y), -maxstep, maxstep);
}

/* ---- state-variable filter (TPT / Zavalishin-Simper) ------------------------------------------------------------
 * Use it instead of a biquad when the cutoff or Q is modulated (LFO, envelope, expression): it stays stable and
 * click-free when the coefficients change every sample, at any speed, which a direct-form biquad does not promise.
 *   fx_svf f;  fx_svf_set(&s->f, hz, Q)  (in ctl, or per frame for audio-rate sweeps; NaN-safe, 10 Hz .. 0.49 FS)
 *   per frame: y = fx_svf_lp(&s->f, x)  /  fx_svf_bp  /  fx_svf_hp  /  fx_svf_notch     (one call = one sample)
 * Q 0.05 .. 50 (0.707 = Butterworth). fx_svf_bp peaks at gain Q; fx_svf_bpn is the same band normalised to 0 dB. */
typedef struct { float a1, a2, a3, k, ic1, ic2; } fx_svf;
static inline void fx_svf_set(fx_svf *f, float hz, float Q)
{
    float h = fx_clamp_safe(hz, 10.0f, FX_FS * 0.49f), q = fx_clamp_safe(Q, 0.05f, 50.0f);
    float ph = h * (0.5f / FX_FS);              /* g = tan(pi hz / FS) = sin / cos of 2 pi ph */
    float g = fx_div(fx_sin01(ph), fx_cos01(ph)), k = fx_div(1.0f, q);
    f->k = k;
    f->a1 = fx_div(1.0f, 1.0f + g * (g + k));
    f->a2 = g * f->a1;
    f->a3 = g * f->a2;
}
static inline void fx_svf_reset(fx_svf *f) { f->ic1 = f->ic2 = 0.0f; }
/* one sample: v1 = band, v2 = low; the integrator states flush to 0 below FX_TINY and recover from NaN */
#define FX_SVF_TICK(f, x)                                                       \
    float v3 = (x) - (f)->ic2;                                                  \
    float v1 = (f)->a1 * (f)->ic1 + (f)->a2 * v3;                               \
    float v2 = (f)->ic2 + (f)->a2 * (f)->ic1 + (f)->a3 * v3;                    \
    (f)->ic1 = 2.0f * v1 - (f)->ic1;                                            \
    (f)->ic2 = 2.0f * v2 - (f)->ic2
static inline float fx_svf_lp(fx_svf *f, float x) { FX_SVF_TICK(f, x); (void)v1; return v2; }
static inline float fx_svf_bp(fx_svf *f, float x) { FX_SVF_TICK(f, x); (void)v2; return v1; }
static inline float fx_svf_bpn(fx_svf *f, float x) { FX_SVF_TICK(f, x); (void)v2; return f->k * v1; }
static inline float fx_svf_hp(fx_svf *f, float x) { FX_SVF_TICK(f, x); return x - f->k * v1 - v2; }
static inline float fx_svf_notch(fx_svf *f, float x) { FX_SVF_TICK(f, x); return x - f->k * v1; }
/* once per block, after the loop: denormal flush, and a NaN state (from a NaN input) back to silence */
static inline void fx_svf_kill(fx_svf *f)
{
    if (!(fx_abs(f->ic1) >= FX_TINY)) f->ic1 = 0.0f;
    if (!(fx_abs(f->ic2) >= FX_TINY)) f->ic2 = 0.0f;
}

/* ---- delay cursor: integer taps, the fast way to run an echo ----------------
 * Open it once per block on the buffer and your saved write index, then per frame: read taps, write one sample.
 *   fx_dcur cl;  fx_dcur_open(&cl, buf, N, s->w);
 *   for each frame:  y = fx_dcur_read(&cl, D);  fx_dcur_write(&cl, x + fb * y);
 *   s->w += n; if (s->w >= N) s->w -= N;          (the cursor is not saved: keep only s->w)
 * fx_dcur_read(c, D) before the write returns the input of D frames ago: 1 <= D <= N - 1, YOUR job (clamp D once per
 * block). No interpolation: change D with a crossfade between the old and the new tap (examples/delay_sync.c), and use
 * fx_dly_get for modulated delays (chorus, flanger). On the Stomp the cursor is the SHARC's circular-buffer hardware
 * (the wrap costs nothing); on the Mini and the host it is the plain C below. Same output on all of them. */
#if defined(FX_ARCH) && FX_ARCH == 1
typedef sh_cbuf fx_dcur;
static inline void fx_dcur_open(fx_dcur *c, float *buf, int n, int w) { sh_cb_init(c, buf, (uint32_t)n); sh_cb_advance(c, w); }
static inline float fx_dcur_read(const fx_dcur *c, int d) { return sh_cb_read(c, -d); }
static inline void fx_dcur_write(fx_dcur *c, float x) { sh_cb_write(c, x); }
#else
typedef struct { float *buf; int n, w; } fx_dcur;
static inline void fx_dcur_open(fx_dcur *c, float *buf, int n, int w) { c->buf = buf; c->n = n; c->w = w; }
static inline float fx_dcur_read(const fx_dcur *c, int d) { int i = c->w - d; if (i < 0) i += c->n; return c->buf[i]; }
static inline void fx_dcur_write(fx_dcur *c, float x) { c->buf[c->w] = x; if (++c->w >= c->n) c->w = 0; }
#endif

#endif
