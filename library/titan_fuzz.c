/* titan_fuzz.c - library module: a three-mode fuzz in the spirit of the 90s "hyper fuzz" stompboxes.
 *
 * Modes (Mode knob):
 *   0 Boost   - a clean-to-crunchy boost, one soft stage, full lows;
 *   1 Fuzz I  - vintage fuzz: mid-forward pre-emphasis, one biased (asymmetric) stage, darker top, thinner lows;
 *   2 Fuzz II - the "hyper" voice: two biased stages with a high-pass between them (tight, saturated, endless sustain),
 *               fat lows and a scooped midrange after the clipping.
 * Bass / Treble are shelves after the fuzz (+-15 dB at 120 Hz / 3 kHz), Level is compensated per mode so switching
 * modes does not jump in loudness by tens of dB. Gate is a noise gate detected at the input, applied at the output
 * (0 = off).
 *
 * DSP: the clipping runs at 2x the sample rate (polyphase IIR half-band, 4 allpass coefficients, 70 dB image
 * rejection, flat to 13 kHz), which keeps the high-gain modes from folding fizz back into the audible band.
 * Stereo pairs throughout (FXF_PAIRS): the Stomp runs both lanes in SIMD; a mono track reads (L, L).
 */
#define FX_FLAGS FXF_PAIRS
#include "fx.h"
#include "fxlib.h"

enum { TF_GAIN, TF_BASS, TF_TREBLE, TF_LEVEL, TF_MODE, TF_GATE };

#define PARAMS(P)                                                                                   \
    P(TF_GAIN,   "Gain",   FX_U_PCT,   0.0f, 100.0f, 60.0f, FX_LIN | FX_RAMP)                       \
    P(TF_BASS,   "Bass",   FX_U_DB,  -15.0f,  15.0f,  0.0f, FX_LIN)                                 \
    P(TF_TREBLE, "Treble", FX_U_DB,  -15.0f,  15.0f,  0.0f, FX_LIN)                                 \
    P(TF_LEVEL,  "Level",  FX_U_DB,  -30.0f,  12.0f,  0.0f, FX_LIN | FX_RAMP)                       \
    P(TF_MODE,   "Mode",   FX_U_NONE,  0.0f,   2.0f,  2.0f, FX_ENUM)                                \
    P(TF_GATE,   "Gate",   FX_U_PCT,   0.0f, 100.0f,  0.0f, FX_LIN)

/* polyphase half-band (hiir-style designer, 4 coefficients, transition 0.1: flat to 13.2 kHz, 70 dB image
 * rejection): path A = even coefficients, path B = odd */
#define HB_A0 0.07986643f
#define HB_B0 0.28382934f
#define HB_A1 0.54532365f
#define HB_B1 0.83441189f

typedef struct { float b0, b1, b2, a1, a2; } tf_co;      /* one coefficient set, both lanes */

/* pair state: z[k][lane], flushed in one loop at the block end */
enum { Z_HP, Z_MID, Z_LP, Z_P0, Z_P1, Z_M0, Z_M1, Z_B0, Z_B1, Z_T0, Z_T1, Z_UP, Z_DN = Z_UP + 4, Z_DCX = Z_DN + 4, Z_DCY,
       Z_ENV, Z_GS, Z_AX, Z_AF, Z_BX, Z_BF, Z_IL, Z_N };                    /* Z_AX / Z_AF: the ADAA stage's last input and F */

#define TF_CH 32                                          /* frames per pass (the scratch size) */

typedef struct {
    fx2 os[2 * TF_CH];                                    /* scratch: one chunk at 2x (first member: the arena is
                                                           * pair-aligned on every pedal, as for cab512) */
    /* coefficients (ctl) */
    tf_co pre, mid, bass, treb;
    float hp_in, hp_mid, lp_mid, lp_out;                  /* one-pole coefficients */
    float g_lo, g_span;                                   /* stage-1 gain in dB: g_lo + g_span * Gain */
    float b1, t1, g2, b2, t2, k2;                         /* stage biases, tanh(bias), stage-2 gain, mix */
    float trim;                                           /* per-mode output compensation */
    float gk, gc, rd, rr;                                 /* gate: slope, offset, detector / release decay */
    float z[Z_N][2];
} tf_st;

/* RBJ cookbook: kind 0 = peak (Q), 1 = low shelf, 2 = high shelf (S = 1 via Q 0.707). One function for all three
 * keeps the trig / exp code once (6 B per SHARC instruction). */
FX_NOINLINE void tf_rbj(tf_co *q, int kind, float hz, float Q, float db)
{
    fx_bq t;
    FX_BQ_W(&t, hz, Q);
    float sq = fx_exp2(fx_clamp_safe(db, -48.0f, 48.0f) * (0.25f / 6.0206f)), A = sq * sq;
    if (kind == 0) {
        float ia = fx_div(_al, A);
        fx_bq_norm(&t, 1 + _al * A, -2 * _cw, 1 - _al * A, 1 + ia, -2 * _cw, 1 - ia);
    } else {
        float cc = kind == 1 ? -_cw : _cw, sg = kind == 1 ? -1.0f : 1.0f, sa = 2.0f * sq * _al;
        fx_bq_norm(&t, A * ((A + 1) + (A - 1) * cc + sa), sg * -2 * A * ((A - 1) + (A + 1) * cc),
                   A * ((A + 1) + (A - 1) * cc - sa), (A + 1) - (A - 1) * cc + sa,
                   sg * 2 * ((A - 1) - (A + 1) * cc), (A + 1) - (A - 1) * cc - sa);
    }
    q->b0 = t.b0; q->b1 = t.b1; q->b2 = t.b2; q->a1 = t.a1; q->a2 = t.a2;
}

static void titan_fuzz_init(fx_ctx *c)
{
    (void)c;                                              /* the state arena arrives zeroed; ctl runs before proc */
}

static void titan_fuzz_ctl(fx_ctx *c)
{
    tf_st *s = FX_ST(tf_st, c);
    int mode = (int)(fx_clamp_safe(FX_P(c, TF_MODE), 0.0f, 2.0f) + 0.5f);
    float fs2 = 0.5f;                                     /* one-pole corners at 2x: hz scaled by 1/2 */

    if (mode == 0) {                                      /* Boost */
        s->hp_in = fx_lpc(25.0f);
        tf_rbj(&s->pre, 0, 1000.0f, 0.7f, 0.0f);
        s->g_lo = 0.0f; s->g_span = 30.0f;
        s->b1 = 0.0f; s->g2 = 1.0f; s->b2 = 0.0f; s->k2 = 0.0f;
        s->hp_mid = fx_lpc(100.0f * fs2);
        tf_rbj(&s->mid, 0, 700.0f, 0.8f, 0.0f);
        s->lp_out = fx_lpc(14000.0f);
        s->trim = 0.6f;
    } else if (mode == 1) {                               /* Fuzz I */
        s->hp_in = fx_lpc(110.0f);
        tf_rbj(&s->pre, 0, 750.0f, 0.6f, 6.0f);
        s->g_lo = 14.0f; s->g_span = 34.0f;
        s->b1 = 0.35f; s->g2 = 1.0f; s->b2 = 0.0f; s->k2 = 0.0f;
        s->hp_mid = fx_lpc(100.0f * fs2);
        tf_rbj(&s->mid, 0, 1800.0f, 0.9f, -3.0f);
        s->lp_out = fx_lpc(4200.0f);
        s->trim = 0.42f;
    } else {                                              /* Fuzz II */
        s->hp_in = fx_lpc(40.0f);
        tf_rbj(&s->pre, 0, 1400.0f, 0.7f, 4.0f);
        s->g_lo = 16.0f; s->g_span = 30.0f;
        s->b1 = 0.22f; s->g2 = 9.0f; s->b2 = -0.12f; s->k2 = 1.0f;
        s->hp_mid = fx_lpc(140.0f * fs2);
        s->lp_mid = fx_lpc(4500.0f * fs2);               /* interstage roll-off: stage 2 re-squares a rounded edge */
        tf_rbj(&s->mid, 0, 650.0f, 0.75f, -9.0f);
        s->lp_out = fx_lpc(6500.0f);
        s->trim = 0.5f;
    }
    s->t1 = s->b1 * (1.5f - 0.5f * s->b1 * s->b1);     /* tf_clip(bias): |bias| < 1 */
    s->t2 = s->b2 * (1.5f - 0.5f * s->b2 * s->b2);
    tf_rbj(&s->bass, 1, 120.0f, 0.707f, FX_P(c, TF_BASS) + (mode == 2 ? 4.0f : 0.0f));
    tf_rbj(&s->treb, 2, 3000.0f, 0.707f, FX_P(c, TF_TREBLE));

    /* gate (peak detector): closed below thr / 2, open at thr; thr -78 .. -24 dBFS over the knob, 0 = off */
    float gt = fx_clamp_safe(FX_P(c, TF_GATE), 0.0f, 100.0f) * 0.01f;
    if (gt > 0.0f) {
        float thr = fx_exp2((-78.0f + 54.0f * gt) * (1.0f / 6.0206f));
        s->gk = fx_div(2.0f, thr); s->gc = 1.0f;
    } else {
        s->gk = 0.0f; s->gc = -1.0f;                      /* gate value clamps to 1: always open */
    }
    s->rd = 1.0f - fx_tc_ms(40.0f);
    s->rr = 1.0f - fx_tc_ms(120.0f);
}

FX_NOINLINE float tf_db2lin(float db) { return fx_exp2(db * (1.0f / 6.0206f)); }

/* cubic soft clip: 1.5 x - 0.5 x^3 on [-1, 1], +-1 outside. No division (cheap on both DSPs), C1 knee, and as a
 * polynomial it makes only the 3rd harmonic below the knee - with the 2x oversampling, less aliasing than tanh. */
FX_INLINE fx2 tf_clip(fx2 x)
{
    x = fx2_clamp(x, -1.0f, 1.0f);
    return x * (1.5f - 0.5f * (x * x));
}

/* the same clip with first-order antiderivative anti-aliasing (ADAA): y = (F(x) - F(xp)) / (x - xp), F' = tf_clip.
 * Written without a branch so the SHARC loop stays SIMD: y = ((F - Fp) d + e2 clip(mid)) / (d^2 + e2), which is the
 * ADAA value for |d| >> e and the plain clip of the midpoint as d -> 0. The input is clamped to +-4 first (F is linear
 * there, so nothing changes) to keep F - Fp free of cancellation. Costs one division; buys ~10-15 dB less aliasing
 * on a square-like fuzz edge. */
#define TF_E2 1e-6f
FX_INLINE fx2 tf_clip_aa(fx2 x, fx2 *xp, fx2 *fp)
{
    x = fx2_clamp(x, -4.0f, 4.0f);
    fx2 a = fx2_clamp(x, -1.0f, 1.0f), a2 = a * a;
    fx2 F = a2 * (0.75f - 0.125f * a2) + (fx2_abs(x) - fx2_abs(a));
    fx2 d = x - *xp, y = fx2_div((F - *fp) * d + TF_E2 * tf_clip(0.5f * (x + *xp)), d * d + TF_E2);
    *xp = x; *fp = F;
    return y;
}

/* biquad on a pair: y = b0 x + z0, z0 = b1 x - a1 y + z1, z1 = b2 x - a2 y */
#define TF_BQ(P, z0, z1, x, y)                                                                  \
    do { y = (P).b0 * (x) + z0; z0 = (P).b1 * (x) - (P).a1 * y + z1; z1 = (P).b2 * (x) - (P).a2 * y; } while (0)
/* first-order allpass in z^-1, one state: y = a x + z, z = x - a y */
#define TF_AP(a, z, x, y) do { y = (a) * (x) + z; z = (x) - (a) * y; } while (0)
#define TF_PAIR(k) fx2_mk(s->z[k][0], s->z[k][1])
#define TF_PUT(k, v) do { s->z[k][0] = fx2_l(v); s->z[k][1] = fx2_r(v); } while (0)
typedef struct { fx2 b0, b1, b2, a1, a2; } tf_c2;   /* one biquad's coefficients, both channels */
#define TF_CO(P, q) tf_c2 P = { fx2_dup((q).b0), fx2_dup((q).b1), fx2_dup((q).b2), fx2_dup((q).a1), fx2_dup((q).a2) }

/* The work is split into short passes over a chunk, each with few states: the SHARC compiler keeps a short loop in
 * registers and in SIMD mode, where one long loop with ~30 pair states spilled and ran scalar (81 % of the DSP). */

/* pass 1: gate (on the input: a gated fuzz input gives exact silence) + coupling high-pass + pre-emphasis */
FX_INLINE void tf_pass_in(fx_ctx *c, tf_st *s, int i0, int i1)
{
    TF_CO(p, s->pre);
    fx2 khi = fx2_dup(s->hp_in), gk = fx2_dup(s->gk), gc = fx2_dup(s->gc), rd = fx2_dup(s->rd), rr = fx2_dup(s->rr);
    fx2 env = TF_PAIR(Z_ENV), gs = TF_PAIR(Z_GS), zhp = TF_PAIR(Z_HP), p0 = TF_PAIR(Z_P0), p1 = TF_PAIR(Z_P1);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i), y;
        env = fx2_max(fx2_abs(x), env * rd);
        gs = fx2_max(fx2_clamp(env * gk - gc, 0.0f, 1.0f), gs * rr);
        zhp += khi * (x - zhp);
        x = (x - zhp) * gs;
        TF_BQ(p, p0, p1, x, y);
        fx2_st(c, i, y);
    }
    TF_PUT(Z_ENV, env); TF_PUT(Z_GS, gs); TF_PUT(Z_HP, zhp); TF_PUT(Z_P0, p0); TF_PUT(Z_P1, p1);
}

/* pass 2: up 2x into the scratch - path A gives the even sample, path B the odd one */
FX_INLINE void tf_pass_up(fx_ctx *c, tf_st *s, int i0, int i1)
{
    fx2 u0 = TF_PAIR(Z_UP), u1 = TF_PAIR(Z_UP + 1), u2 = TF_PAIR(Z_UP + 2), u3 = TF_PAIR(Z_UP + 3);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i), e, y;
        TF_AP(HB_A0, u0, x, e); TF_AP(HB_A1, u1, e, y);
        s->os[2 * (i - i0)] = y;
        TF_AP(HB_B0, u2, x, e); TF_AP(HB_B1, u3, e, y);
        s->os[2 * (i - i0) + 1] = y;
    }
    TF_PUT(Z_UP, u0); TF_PUT(Z_UP + 1, u1); TF_PUT(Z_UP + 2, u2); TF_PUT(Z_UP + 3, u3);
}

/* pass 3: the clipping at 2x on the scratch (k = 0 .. m - 1), anti-aliased - stage 1 (biased); Fuzz II adds an
 * interstage band-pass and stage 2. gs0 / dgs: gain at the chunk start and its step per 2x sample */
FX_INLINE void tf_pass_clip(tf_st *s, int m, float gs0, float dgs)
{
    fx2 g = fx2_dup(gs0), dg = fx2_dup(dgs), b1 = fx2_dup(s->b1), t1 = fx2_dup(s->t1);
    fx2 ax = TF_PAIR(Z_AX), af = TF_PAIR(Z_AF);
    if (s->k2 > 0.5f) {
        /* two loops, one ADAA each: both in one loop run out of SHARC registers and the whole proc drops to scalar */
        fx2 khm = fx2_dup(s->hp_mid), klm = fx2_dup(s->lp_mid);
        fx2 zmid = TF_PAIR(Z_MID), bx = TF_PAIR(Z_BX), bf = TF_PAIR(Z_BF), zil = TF_PAIR(Z_IL);
        for (int k = 0; k < m; k++) {
            g += dg;
            fx2 v = tf_clip_aa(s->os[k] * g + b1, &bx, &bf) - t1;
            zmid += khm * (v - zmid);
            zil += klm * (v - zmid - zil);
            s->os[k] = zil;
        }
        TF_PUT(Z_MID, zmid); TF_PUT(Z_BX, bx); TF_PUT(Z_BF, bf); TF_PUT(Z_IL, zil);
        fx2 g2 = fx2_dup(s->g2), b2 = fx2_dup(s->b2), t2 = fx2_dup(s->t2);
        for (int k = 0; k < m; k++)
            s->os[k] = tf_clip_aa(s->os[k] * g2 + b2, &ax, &af) - t2;
    } else {
        for (int k = 0; k < m; k++) {
            g += dg;
            s->os[k] = tf_clip_aa(s->os[k] * g + b1, &ax, &af) - t1;
        }
    }
    TF_PUT(Z_AX, ax); TF_PUT(Z_AF, af);
}

/* pass 4: down 2x - A runs the odd input, B the even one */
FX_INLINE void tf_pass_down(fx_ctx *c, tf_st *s, int i0, int i1)
{
    fx2 d0 = TF_PAIR(Z_DN), d1 = TF_PAIR(Z_DN + 1), d2 = TF_PAIR(Z_DN + 2), d3 = TF_PAIR(Z_DN + 3);
    for (int i = i0; i < i1; i++) {
        fx2 e, ya, yb;
        fx2 xe = s->os[2 * (i - i0)], xo = s->os[2 * (i - i0) + 1];
        TF_AP(HB_A0, d0, xo, e); TF_AP(HB_A1, d1, e, ya);
        TF_AP(HB_B0, d2, xe, e); TF_AP(HB_B1, d3, e, yb);
        fx2_st(c, i, 0.5f * (ya + yb));
    }
    TF_PUT(Z_DN, d0); TF_PUT(Z_DN + 1, d1); TF_PUT(Z_DN + 2, d2); TF_PUT(Z_DN + 3, d3);
}

/* pass 5: mode voicing + top roll-off + DC blocker */
FX_INLINE void tf_pass_voice(fx_ctx *c, tf_st *s, int i0, int i1)
{
    TF_CO(m, s->mid);
    fx2 klo = fx2_dup(s->lp_out), m0 = TF_PAIR(Z_M0), m1 = TF_PAIR(Z_M1), zlp = TF_PAIR(Z_LP);
    fx2 dcx = TF_PAIR(Z_DCX), dcy = TF_PAIR(Z_DCY);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i), y;
        TF_BQ(m, m0, m1, x, y);
        zlp += klo * (y - zlp);
        y = zlp - dcx + 0.9995f * dcy;
        dcx = zlp; dcy = y;
        fx2_st(c, i, y);
    }
    TF_PUT(Z_M0, m0); TF_PUT(Z_M1, m1); TF_PUT(Z_LP, zlp); TF_PUT(Z_DCX, dcx); TF_PUT(Z_DCY, dcy);
}

/* pass 6: bass / treble shelves + level */
FX_INLINE void tf_pass_tone(fx_ctx *c, tf_st *s, int i0, int i1, float lv0, float dlv)
{
    TF_CO(b, s->bass);
    TF_CO(t, s->treb);
    fx2 lv = fx2_dup(lv0), dl = fx2_dup(dlv);
    fx2 q0 = TF_PAIR(Z_B0), q1 = TF_PAIR(Z_B1), r0 = TF_PAIR(Z_T0), r1 = TF_PAIR(Z_T1);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i), y, o;
        TF_BQ(b, q0, q1, x, y);
        TF_BQ(t, r0, r1, y, o);
        lv += dl;
        fx2_st(c, i, o * lv);
    }
    TF_PUT(Z_B0, q0); TF_PUT(Z_B1, q1); TF_PUT(Z_T0, r0); TF_PUT(Z_T1, r1);
}

static void titan_fuzz_proc(fx_ctx *c)
{
    tf_st *s = FX_ST(tf_st, c);
    float inv_n = fx_div(1.0f, (float)c->n);
    float g0 = tf_db2lin(s->g_lo + s->g_span * 0.01f * fx_clamp_safe(FX_P0(c, TF_GAIN), 0.0f, 100.0f));
    float g1 = tf_db2lin(s->g_lo + s->g_span * 0.01f * fx_clamp_safe(FX_P(c, TF_GAIN), 0.0f, 100.0f));
    float l0 = tf_db2lin(fx_clamp_safe(FX_P0(c, TF_LEVEL), -30.0f, 12.0f)) * s->trim;
    float l1 = tf_db2lin(fx_clamp_safe(FX_P(c, TF_LEVEL), -30.0f, 12.0f)) * s->trim;
    float dg = (g1 - g0) * inv_n, dl = (l1 - l0) * inv_n;

    for (int i0 = 0; i0 < c->n; i0 += TF_CH) {
        int i1 = c->n - i0 > TF_CH ? i0 + TF_CH : c->n;
        tf_pass_in(c, s, i0, i1);
        tf_pass_up(c, s, i0, i1);
        tf_pass_clip(s, 2 * (i1 - i0), g0 + dg * (float)i0, 0.5f * dg);
        tf_pass_down(c, s, i0, i1);
        tf_pass_voice(c, s, i0, i1);
        tf_pass_tone(c, s, i0, i1, l0 + dl * (float)i0, dl);
    }

    /* denormals and NaN (from a NaN input) back to 0 */
    float *f = &s->z[0][0];
    for (int k = 0; k < 2 * Z_N; k++)
        if (!(fx_abs(f[k]) >= FX_TINY)) f[k] = 0.0f;
}

FX_MODULE_IC(titan_fuzz, "Titan Fuzz", "TFZ", FX_CAT_DRV, 1, "3-mode fuzz: Boost / Fuzz I / Fuzz II, 2x oversampled",
             PARAMS, tf_st, 0)
