/* teatime_800.c - library module: a British crunch head in the spirit of the 80s single-channel master-volume amps.
 * Working name (owner approves names): "Teatime 800" - a nod to the 800 series, no trademark.
 *
 * Signal path (one model, eight knobs):
 *   input coupling HP + bright cap (a treble lift that fades as Gain goes up, as a bright cap on the gain pot does)
 *   -> 2x oversampling (polyphase IIR half-band, as in Titan Fuzz)
 *      -> V1: fixed-gain triode stage, biased (asymmetric) soft clip, anti-aliased (ADAA)
 *      -> interstage high-pass (the small cathode cap: tight lows) + Gain
 *      -> V2: hot biased stage, ADAA, then the Miller roll-off
 *   -> back to 1x -> the passive tone stack (Treble / Middle / Bass): the classic three-knob network, solved from
 *      its component values (220k / 1M / 25k pots, 33k slope, 470p / 22n / 22n) into a 3rd-order filter in ctl
 *   -> power amp: Presence (top shelf) + Resonance (low bump) before the output stage, Master = how hard the
 *      output stage is pushed (symmetric soft clip), Volume = the module's output level.
 * No cabinet: put a cab module after it.
 *
 * Stereo pairs throughout (FXF_PAIRS). The work is split into short passes over a 32-frame chunk (the SHARC compiler
 * keeps short loops in registers and SIMD; see Titan Fuzz).
 */
#define FX_FLAGS FXF_PAIRS
#include "fx.h"
#include "fxlib.h"

enum { T8_GAIN, T8_BASS, T8_MID, T8_TREBLE, T8_PRES, T8_RES, T8_MASTER, T8_VOL };

#define PARAMS(P)                                                                                   \
    P(T8_GAIN,   "Gain",      FX_U_PCT,   0.0f, 100.0f, 55.0f, FX_LIN | FX_RAMP)                    \
    P(T8_BASS,   "Bass",      FX_U_PCT,   0.0f, 100.0f, 50.0f, FX_LIN)                              \
    P(T8_MID,    "Middle",    FX_U_PCT,   0.0f, 100.0f, 60.0f, FX_LIN)                              \
    P(T8_TREBLE, "Treble",    FX_U_PCT,   0.0f, 100.0f, 55.0f, FX_LIN)                              \
    P(T8_PRES,   "Presence",  FX_U_PCT,   0.0f, 100.0f, 40.0f, FX_LIN)                              \
    P(T8_RES,    "Resonance", FX_U_PCT,   0.0f, 100.0f, 30.0f, FX_LIN)                              \
    P(T8_MASTER, "Master",    FX_U_PCT,   0.0f, 100.0f, 35.0f, FX_LIN | FX_RAMP)                    \
    P(T8_VOL,    "Volume",    FX_U_DB,  -30.0f,  12.0f,  0.0f, FX_LIN | FX_RAMP)

/* polyphase half-band, the same as Titan Fuzz: path A = even coefficients, path B = odd */
#define HB_A0 0.07986643f
#define HB_B0 0.28382934f
#define HB_A1 0.54532365f
#define HB_B1 0.83441189f

typedef struct { float b0, b1, b2, a1, a2; } t8_co;
typedef struct { float n0, n1, n2, n3, d1, d2, d3; } t8_ts;      /* tone stack, 3rd order, normalised (d0 = 1) */

enum { Z_HP, Z_P0, Z_P1, Z_UP, Z_DN = Z_UP + 4, Z_AX = Z_DN + 4, Z_AF, Z_BX, Z_BF, Z_IHP, Z_MIL,
       Z_S0, Z_S1, Z_S2, Z_Q0, Z_Q1, Z_R0, Z_R1, Z_DCX, Z_DCY, Z_N };

#define T8_CH 32

typedef struct {
    fx2 os[2 * T8_CH];                                    /* scratch at 2x (first member: pair-aligned arena) */
    t8_co bright, pres, res;
    t8_ts ts;
    float hp_in, ihp, mil;                                /* one-pole coefficients (ihp / mil at 2x) */
    float g1, bias1, tb1, bias2, tb2;                     /* V1 gain; stage biases and their clip values */
    float trim;                                           /* output-stage compensation */
    float z[Z_N][2];
} t8_st;

/* RBJ: kind 0 = peak, 1 = low shelf, 2 = high shelf (one function: the trig / exp code once) */
FX_NOINLINE void t8_rbj(t8_co *q, int kind, float hz, float Q, float db)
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

/* The tone stack: Vin -> C1 -> treble pot (wiper = out) -> bass pot -> mid pot -> ground; Vin -> R4 -> C2 to the
 * treble pot's bottom, C3 to the mid pot's top. Nodal analysis, solved symbolically (2026-11-23, checked against a
 * numeric nodal solve and the float32 filter to 0.05 dB): H(s) = (b1 s + b2 s^2 + b3 s^3) / (1 + a1 s + a2 s^2 + a3 s^3).
 * Units kOhm and nF, so every RC is in microseconds and float keeps its precision; then the bilinear transform. */
FX_NOINLINE void t8_stack(t8_ts *o, float t, float l, float m)
{
    const float R1 = 220.0f, R2 = 1000.0f, R3 = 25.0f, R4 = 33.0f, C1 = 0.47f, C2 = 22.0f, C3 = 22.0f;
    float b1 = C1 * R1 * t + (C1 + C2) * R2 * l + (C1 + C2 + C3) * R3 * m;
    float b2 = C1 * C2 * R1 * R2 * l + C1 * C2 * R1 * R3 * m + (C1 * C2 + C1 * C3) * R1 * R4 * t + C1 * C2 * R2 * R4 * l
             + C1 * C2 * R3 * R4 * m + C1 * C3 * R1 * R3 * m + (C1 + C2) * C3 * R2 * R3 * l * m + C1 * C3 * R2 * R4 * l
             + C1 * C3 * R3 * R4 * m;
    float b3 = C1 * C2 * C3 * R2 * l * (R1 * R3 * m + R1 * R4 * t + R3 * R4 * m);
    float a1 = C1 * R1 + (C1 + C2) * R2 * l + (C1 + C2 + C3) * R3 * m + (C2 + C3) * R4;
    float a2 = C1 * C2 * R1 * R2 * l + C1 * C2 * R1 * R3 * m + C1 * C2 * R1 * R4 + C1 * C2 * R2 * R4 * l
             + C1 * C2 * R3 * R4 * m + C1 * C3 * R1 * R3 * m + C1 * C3 * R1 * R4 + (C1 + C2) * C3 * R2 * R3 * l * m
             + C1 * C3 * R2 * R4 * l + C1 * C3 * R3 * R4 * m + C2 * C3 * R2 * R4 * l;
    float a3 = C1 * C2 * C3 * R2 * l * (R1 * R3 * m + R1 * R4 + R3 * R4 * m);
    const float c = 2.0f * FX_FS * 1e-6f;                 /* s = c (1 - z^-1) / (1 + z^-1), per microsecond */
    float x1 = b1 * c, x2 = b2 * c * c, x3 = b3 * c * c * c, y1 = a1 * c, y2 = a2 * c * c, y3 = a3 * c * c * c;
    float i = fx_div(1.0f, 1.0f + y1 + y2 + y3);
    o->n0 = (x1 + x2 + x3) * i;
    o->n1 = (x1 - x2 - 3.0f * x3) * i;
    o->n2 = (-x1 - x2 + 3.0f * x3) * i;
    o->n3 = (-x1 + x2 - x3) * i;
    o->d1 = (3.0f + y1 - y2 - 3.0f * y3) * i;
    o->d2 = (3.0f - y1 - y2 + 3.0f * y3) * i;
    o->d3 = (1.0f - y1 + y2 - y3) * i;
}

FX_NOINLINE float t8_db2lin(float db) { return fx_exp2(db * (1.0f / 6.0206f)); }

static void teatime_800_init(fx_ctx *c)
{
    (void)c;                                              /* the arena arrives zeroed; ctl runs before proc */
}

static float t8_knob(fx_ctx *c, int k) { return fx_clamp_safe(FX_P(c, k), 0.0f, 100.0f) * 0.01f; }

static void teatime_800_ctl(fx_ctx *c)
{
    t8_st *s = FX_ST(t8_st, c);
    float g = t8_knob(c, T8_GAIN);
    s->hp_in = fx_lpc(30.0f);
    t8_rbj(&s->bright, 2, 2200.0f, 0.707f, 7.0f * (1.0f - g));   /* the bright cap: most audible at low gain */
    s->g1 = 2.0f;                                         /* V1: about 6 dB into the first clip */
    s->bias1 = 0.18f; s->bias2 = 0.30f;
    s->tb1 = s->bias1 * (1.5f - 0.5f * s->bias1 * s->bias1);
    s->tb2 = s->bias2 * (1.5f - 0.5f * s->bias2 * s->bias2);
    s->ihp = fx_lpc(170.0f * 0.5f);                       /* corners at 2x: Hz scaled by 1/2 */
    s->mil = fx_lpc(6500.0f * 0.5f);

    /* pots: treble and middle linear, bass audio taper (square); never fully 0 (a real stack at 0/0/0 is silent) */
    float t = 0.02f + 0.98f * t8_knob(c, T8_TREBLE), m = 0.02f + 0.98f * t8_knob(c, T8_MID), b = t8_knob(c, T8_BASS);
    t8_stack(&s->ts, t, 0.002f + 0.998f * b * b, m);

    t8_rbj(&s->pres, 2, 3500.0f, 0.707f, 10.0f * t8_knob(c, T8_PRES));
    t8_rbj(&s->res, 0, 95.0f, 0.9f, 9.0f * t8_knob(c, T8_RES));
    s->trim = 0.6f;
}

/* cubic soft clip and its ADAA form, as in Titan Fuzz */
FX_INLINE fx2 t8_clip(fx2 x)
{
    x = fx2_clamp(x, -1.0f, 1.0f);
    return x * (1.5f - 0.5f * (x * x));
}
#define T8_E2 1e-6f
FX_INLINE fx2 t8_clip_aa(fx2 x, fx2 *xp, fx2 *fp)
{
    x = fx2_clamp(x, -4.0f, 4.0f);
    fx2 a = fx2_clamp(x, -1.0f, 1.0f), a2 = a * a;
    fx2 F = a2 * (0.75f - 0.125f * a2) + (fx2_abs(x) - fx2_abs(a));
    fx2 d = x - *xp, y = fx2_div((F - *fp) * d + T8_E2 * t8_clip(0.5f * (x + *xp)), d * d + T8_E2);
    *xp = x; *fp = F;
    return y;
}

#define T8_BQ(P, z0, z1, x, y)                                                                  \
    do { y = (P).b0 * (x) + z0; z0 = (P).b1 * (x) - (P).a1 * y + z1; z1 = (P).b2 * (x) - (P).a2 * y; } while (0)
#define T8_AP(a, z, x, y) do { y = (a) * (x) + z; z = (x) - (a) * y; } while (0)
#define T8_PAIR(k) fx2_mk(s->z[k][0], s->z[k][1])
#define T8_PUT(k, v) do { s->z[k][0] = fx2_l(v); s->z[k][1] = fx2_r(v); } while (0)
typedef struct { fx2 b0, b1, b2, a1, a2; } t8_c2;   /* one biquad's coefficients, both channels */
#define T8_CO(P, q) t8_c2 P = { fx2_dup((q).b0), fx2_dup((q).b1), fx2_dup((q).b2), fx2_dup((q).a1), fx2_dup((q).a2) }

/* pass 1: coupling high-pass + bright cap */
FX_INLINE void t8_pass_in(fx_ctx *c, t8_st *s, int i0, int i1)
{
    T8_CO(p, s->bright);
    fx2 khi = fx2_dup(s->hp_in), zhp = T8_PAIR(Z_HP), p0 = T8_PAIR(Z_P0), p1 = T8_PAIR(Z_P1);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i), y;
        zhp += khi * (x - zhp);
        x = x - zhp;
        T8_BQ(p, p0, p1, x, y);
        fx2_st(c, i, y);
    }
    T8_PUT(Z_HP, zhp); T8_PUT(Z_P0, p0); T8_PUT(Z_P1, p1);
}

/* pass 2: up 2x into the scratch */
FX_INLINE void t8_pass_up(fx_ctx *c, t8_st *s, int i0, int i1)
{
    fx2 u0 = T8_PAIR(Z_UP), u1 = T8_PAIR(Z_UP + 1), u2 = T8_PAIR(Z_UP + 2), u3 = T8_PAIR(Z_UP + 3);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i), e, y;
        T8_AP(HB_A0, u0, x, e); T8_AP(HB_A1, u1, e, y);
        s->os[2 * (i - i0)] = y;
        T8_AP(HB_B0, u2, x, e); T8_AP(HB_B1, u3, e, y);
        s->os[2 * (i - i0) + 1] = y;
    }
    T8_PUT(Z_UP, u0); T8_PUT(Z_UP + 1, u1); T8_PUT(Z_UP + 2, u2); T8_PUT(Z_UP + 3, u3);
}

/* pass 3: the preamp at 2x, two loops with one ADAA each (both in one loop drop the SHARC proc to scalar).
 * g / dg: the Gain knob as a linear gain at the chunk start and its step per 2x sample */
FX_INLINE void t8_pass_pre(t8_st *s, int m, float gs0, float dgs)
{
    fx2 g1 = fx2_dup(s->g1), b1 = fx2_dup(s->bias1), t1 = fx2_dup(s->tb1), khp = fx2_dup(s->ihp);
    fx2 ax = T8_PAIR(Z_AX), af = T8_PAIR(Z_AF), zhp = T8_PAIR(Z_IHP);
    for (int k = 0; k < m; k++) {                          /* V1 + interstage high-pass */
        fx2 v = t8_clip_aa(s->os[k] * g1 + b1, &ax, &af) - t1;
        zhp += khp * (v - zhp);
        s->os[k] = v - zhp;
    }
    T8_PUT(Z_AX, ax); T8_PUT(Z_AF, af); T8_PUT(Z_IHP, zhp);
    fx2 g = fx2_dup(gs0), dg = fx2_dup(dgs), b2 = fx2_dup(s->bias2), t2 = fx2_dup(s->tb2), kml = fx2_dup(s->mil);
    fx2 bx = T8_PAIR(Z_BX), bf = T8_PAIR(Z_BF), zml = T8_PAIR(Z_MIL);
    for (int k = 0; k < m; k++) {                          /* Gain + V2 + Miller roll-off */
        g += dg;
        fx2 v = t8_clip_aa(s->os[k] * g + b2, &bx, &bf) - t2;
        zml += kml * (v - zml);
        s->os[k] = zml;
    }
    T8_PUT(Z_BX, bx); T8_PUT(Z_BF, bf); T8_PUT(Z_MIL, zml);
}

/* pass 4: down 2x */
FX_INLINE void t8_pass_down(fx_ctx *c, t8_st *s, int i0, int i1)
{
    fx2 d0 = T8_PAIR(Z_DN), d1 = T8_PAIR(Z_DN + 1), d2 = T8_PAIR(Z_DN + 2), d3 = T8_PAIR(Z_DN + 3);
    for (int i = i0; i < i1; i++) {
        fx2 e, ya, yb;
        fx2 xe = s->os[2 * (i - i0)], xo = s->os[2 * (i - i0) + 1];
        T8_AP(HB_A0, d0, xo, e); T8_AP(HB_A1, d1, e, ya);
        T8_AP(HB_B0, d2, xe, e); T8_AP(HB_B1, d3, e, yb);
        fx2_st(c, i, 0.5f * (ya + yb));
    }
    T8_PUT(Z_DN, d0); T8_PUT(Z_DN + 1, d1); T8_PUT(Z_DN + 2, d2); T8_PUT(Z_DN + 3, d3);
}

/* pass 5: tone stack (transposed direct form, 3 states) + DC blocker (the biased stages leave a little DC) */
FX_INLINE void t8_pass_stack(fx_ctx *c, t8_st *s, int i0, int i1)
{
    fx2 n0 = fx2_dup(s->ts.n0), n1 = fx2_dup(s->ts.n1), n2 = fx2_dup(s->ts.n2), n3 = fx2_dup(s->ts.n3);
    fx2 d1 = fx2_dup(s->ts.d1), d2 = fx2_dup(s->ts.d2), d3 = fx2_dup(s->ts.d3);
    fx2 s0 = T8_PAIR(Z_S0), s1 = T8_PAIR(Z_S1), s2 = T8_PAIR(Z_S2), dcx = T8_PAIR(Z_DCX), dcy = T8_PAIR(Z_DCY);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i);
        fx2 y = n0 * x + s0;
        s0 = n1 * x - d1 * y + s1;
        s1 = n2 * x - d2 * y + s2;
        s2 = n3 * x - d3 * y;
        fx2 o = y - dcx + 0.9995f * dcy;
        dcx = y; dcy = o;
        fx2_st(c, i, o);
    }
    T8_PUT(Z_S0, s0); T8_PUT(Z_S1, s1); T8_PUT(Z_S2, s2); T8_PUT(Z_DCX, dcx); T8_PUT(Z_DCY, dcy);
}

/* pass 6: power amp - Presence + Resonance, Master drive into the output stage, Volume */
FX_INLINE void t8_pass_power(fx_ctx *c, t8_st *s, int i0, int i1, float md0, float dmd, float lv0, float dlv)
{
    T8_CO(p, s->pres);
    T8_CO(r, s->res);
    fx2 md = fx2_dup(md0), dm = fx2_dup(dmd), lv = fx2_dup(lv0), dl = fx2_dup(dlv);
    fx2 q0 = T8_PAIR(Z_Q0), q1 = T8_PAIR(Z_Q1), r0 = T8_PAIR(Z_R0), r1 = T8_PAIR(Z_R1);
    for (int i = i0; i < i1; i++) {
        fx2 x = fx2_ld(c, i), y, o;
        T8_BQ(p, q0, q1, x, y);
        T8_BQ(r, r0, r1, y, o);
        md += dm; lv += dl;
        fx2_st(c, i, t8_clip(o * md) * lv);
    }
    T8_PUT(Z_Q0, q0); T8_PUT(Z_Q1, q1); T8_PUT(Z_R0, r0); T8_PUT(Z_R1, r1);
}

/* Gain: -14 .. +30 dB into V2. Master: 0.35 .. 2.8 into the output stage (+18 dB); low Master is just quieter,
 * past noon it adds output-stage squash at about the same loudness (t8_mcomp) */
static float t8_gain(float k) { return t8_db2lin(-14.0f + 44.0f * k); }
static float t8_mdrive(float k) { return 0.35f + 2.45f * k * k; }
/* what the level is divided by: 0.7 up to the knee, then a quarter of the extra drive (the clipped stage is already
 * near full scale, so dividing by the whole drive made Master louder = quieter) */
static float t8_mcomp(float m) { return m > 0.7f ? 0.7f + 0.25f * (m - 0.7f) : 0.7f; }

static void teatime_800_proc(fx_ctx *c)
{
    t8_st *s = FX_ST(t8_st, c);
    float inv_n = fx_div(1.0f, (float)c->n);
    float g0 = t8_gain(fx_clamp_safe(FX_P0(c, T8_GAIN), 0.0f, 100.0f) * 0.01f);
    float g1 = t8_gain(fx_clamp_safe(FX_P(c, T8_GAIN), 0.0f, 100.0f) * 0.01f);
    float m0 = t8_mdrive(fx_clamp_safe(FX_P0(c, T8_MASTER), 0.0f, 100.0f) * 0.01f);
    float m1 = t8_mdrive(fx_clamp_safe(FX_P(c, T8_MASTER), 0.0f, 100.0f) * 0.01f);
    float v0 = t8_db2lin(fx_clamp_safe(FX_P0(c, T8_VOL), -30.0f, 12.0f)) * s->trim;
    float v1 = t8_db2lin(fx_clamp_safe(FX_P(c, T8_VOL), -30.0f, 12.0f)) * s->trim;
    float l0 = fx_div(v0, t8_mcomp(m0)), l1 = fx_div(v1, t8_mcomp(m1));
    float dg = (g1 - g0) * inv_n, dm = (m1 - m0) * inv_n, dl = (l1 - l0) * inv_n;

    for (int i0 = 0; i0 < c->n; i0 += T8_CH) {
        int i1 = c->n - i0 > T8_CH ? i0 + T8_CH : c->n;
        t8_pass_in(c, s, i0, i1);
        t8_pass_up(c, s, i0, i1);
        t8_pass_pre(s, 2 * (i1 - i0), g0 + dg * (float)i0, 0.5f * dg);
        t8_pass_down(c, s, i0, i1);
        t8_pass_stack(c, s, i0, i1);
        t8_pass_power(c, s, i0, i1, m0 + dm * (float)i0, dm, l0 + dl * (float)i0, dl);
    }

    float *f = &s->z[0][0];                               /* denormals and NaN back to 0 */
    for (int k = 0; k < 2 * Z_N; k++)
        if (!(fx_abs(f[k]) >= FX_TINY)) f[k] = 0.0f;
}

FX_MODULE_IC(teatime_800, "Teatime 800", "T800", FX_CAT_AMP, 1,
             "British crunch head; put a cab after it", PARAMS, t8_st, 0)
