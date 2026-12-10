/* fxsdk.py test - the STRESS harness for one module (2026-11-15). Not hashed into a golden: it does not judge the
 * sound, only that the module survives what a pedal really does to it. Built twice by fxsdk.py: at -O2, and with
 * -fsanitize=address,undefined where st / ext are malloc'ed to EXACTLY st_bytes / ext_bytes, so a read or write
 * one byte past the declared arena stops the run with a report.
 *
 * @@MOD@@ / @@NAME@@ are substituted by the tool. Cases (each starts from a fresh init unless it says otherwise):
 *   ext_dirty   ext is filled with NaN bytes before init, as the pedal's SDRAM / L2 window holds whatever the last
 *               module left there: init must clear what it reads (fx.h: "ext ... zeroed by YOU in init").
 *   lfo.P.F     param P swept by a sine LFO at F Hz over its whole range, mapped exactly as the pedal maps a knob
 *               (FX_EXP log curve, FX_INT / FX_ENUM rounded): the pedal's LFO / EXP / XY modulation.
 *   sq.P.K      param P jumps lo <-> hi every K blocks (square / sample & hold modulation).
 *   jumps       every param random every block, block size random 1..128, tempo changes (spb 0 / 8820 / 22050 /
 *               132300): a preset switch storm. Every other block an FX_INT / FX_ENUM / FX_BOOL value is NOT rounded:
 *               the Stomp's modulation path hands fractional values today (fx.h: round them yourself).
 *   reinit      init again every 37 blocks with a NaN-dirty ext, mid-signal (a reinstall / swap under a live block).
 *   hot_in      +-8 full scale square and DC at all-max params: fx.h promises finite output for any input in +-8 FS.
 *   bypass      proc not called for a while (bypass, the block skipped), then `now` jumps forward.
 *   tail        defaults, then 10 s of silence: the output must die out (peak < 1e-4) - a WARN if it does not,
 *               since a deliberate drone/self-oscillation is possible; denormals in the tail are a WARN too.
 *   nan_in      a NaN / Inf sample in the input: NOT required by the contract (the firmware now resets a block that
 *               emits NaN), reported as INFO only: "latches" = the module stays NaN until the firmware resets it.
 * Any non-finite or > 1e4 output in the required cases is BAD; the run prints RESULT ok / RESULT fail.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

#include "@@MOD@@"

#define MOD @@NAME@@_mod
#define MAXBLK 128
#define FSR 44100.0f

static void *ST, *EXT;
static float par[FX_MAXP], dpar[FX_MAXP], prev[FX_MAXP];
static int ctl_due, fails;
static uint32_t now_s;
static float spb = 22050.0f;
static uint32_t rs = 777u;
static float rnd(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return (float)(rs >> 8) / 16777216.0f; }

static void *arena(uint32_t n)                 /* exact size: ASan sees one byte past it */
{
    return n ? malloc(n) : 0;
}
static void fill_nan(void *p, uint32_t n) { if (p) memset(p, 0xff, n); }   /* 0xffffffff = a quiet NaN */

/* the pedal's knob -> value map (the Mini's fx_mod_map and the Stomp's mod_apply): t in 0..1 */
static float map(const fx_param *p, float t)
{
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    float v;
    if ((p->flags & FX_EXP) && p->lo > 0.0f) v = p->lo * powf(p->hi / p->lo, t);
    else v = p->lo + (p->hi - p->lo) * t;
    if (p->flags & (FX_INT | FX_ENUM | FX_BOOL)) v = (float)(int)(v < 0.0f ? v - 0.5f : v + 0.5f);
    return v;
}

static void do_init(int dirty_ext)
{
    if (ST) memset(ST, 0, MOD.st_bytes);       /* st: zeroed by the engine on both pedals */
    if (dirty_ext) fill_nan(EXT, MOD.ext_bytes); else if (EXT) memset(EXT, 0, MOD.ext_bytes);
    for (unsigned k = 0; k < MOD.nparam; k++) { par[k] = prev[k] = MOD.par[k].def; dpar[k] = 0; }
    ctl_due = 1;
    if (MOD.init) {
        fx_ctx c = {0, 0, 64, par, dpar, ST, EXT, now_s, spb, 1};
        MOD.init(&c);
    }
}

/* one block through the module with the engine contract of fx.h; returns the block's peak, -1 = non-finite */
static float block(float *l, float *r, int n, int first)
{
    int moved = 0;
    for (unsigned k = 0; k < MOD.nparam; k++) {
        float d = par[k] - prev[k];
        if (d != 0.0f) moved = 1;
        dpar[k] = (MOD.par[k].flags & FX_RAMP) ? d / (float)n : 0.0f;
    }
    fx_ctx c = {l, r, n, par, dpar, ST, EXT, now_s, spb, (uint8_t)first};
    if (MOD.ctl && (moved || ctl_due)) MOD.ctl(&c);
    ctl_due = 0;
    MOD.proc(&c);
    for (unsigned k = 0; k < MOD.nparam; k++) prev[k] = par[k];
    now_s += (uint32_t)n;
    float pk = 0;
    for (int i = 0; i < n; i++) {
        float a = l[i], b = r ? r[i] : 0;
        if (!isfinite(a) || !isfinite(b)) return -1;
        a = fabsf(a); b = fabsf(b);
        if (a > pk) pk = a;
        if (b > pk) pk = b;
    }
    return pk;
}

static int src_t;
static void guitar(float *l, float *r, int n, float gain)   /* plucked-ish test signal: decaying saw bursts */
{
    for (int i = 0; i < n; i++, src_t++) {
        int ph = src_t % 11025;
        float env = 1.0f - (float)ph / 11025.0f;
        float saw = (float)(src_t % 100) / 50.0f - 1.0f;
        l[i] = gain * env * env * saw;
        if (r) r[i] = 0.8f * l[i];
    }
}

static const char *cur;
static int bad_here;
static void judge(float pk, int b)
{
    if (bad_here) return;
    if (pk < 0) { printf("BAD %s: non-finite output at block %d\n", cur, b); bad_here = 1; fails = 1; }
    else if (pk > 1e4f) { printf("BAD %s: runaway output %.3g at block %d\n", cur, (double)pk, b); bad_here = 1; fails = 1; }
}
static void begin(const char *what) { cur = what; bad_here = 0; src_t = 0; now_s = 0; spb = 22050.0f; }

int main(void)
{
    static float l[MAXBLK], r[MAXBLK];
    char nm[64];
    if (MOD.nparam == 0 || MOD.nparam > FX_MAXP) { printf("BAD nparam %u\n", MOD.nparam); return 2; }
    ST = arena(MOD.st_bytes);
    EXT = arena(MOD.ext_bytes);
    if ((MOD.st_bytes && !ST) || (MOD.ext_bytes && !EXT)) { printf("BAD cannot allocate the arenas\n"); return 2; }

    begin("ext_dirty");                                         /* 2 s, defaults, ext full of NaN before init */
    do_init(1);
    for (int b = 0; b < 1400; b++) { guitar(l, r, 64, 0.5f); judge(block(l, r, 64, b == 0), b); }
    if (bad_here) printf("  hint: init must clear every ext byte the module reads (fx.h: ext is zeroed by YOU)\n");

    static const float LF[3] = {0.3f, 3.0f, 15.0f};
    for (unsigned k = 0; k < MOD.nparam; k++) {
        for (int f = 0; f < 3; f++) {
            snprintf(nm, sizeof nm, "lfo.%s.%gHz", MOD.par[k].name, (double)LF[f]);
            begin(nm);
            do_init(0);
            float ph = 0;
            for (int b = 0; b < 700; b++) {
                ph += LF[f] * 64.0f / FSR;
                if (ph >= 1) ph -= 1;
                par[k] = map(&MOD.par[k], 0.5f + 0.5f * sinf(6.2831853f * ph));
                guitar(l, r, 64, 0.5f);
                judge(block(l, r, 64, b == 0), b);
            }
        }
        static const int SQ[2] = {1, 7};
        for (int s = 0; s < 2; s++) {
            snprintf(nm, sizeof nm, "sq.%s.%d", MOD.par[k].name, SQ[s]);
            begin(nm);
            do_init(0);
            for (int b = 0; b < 700; b++) {
                par[k] = (b / SQ[s]) & 1 ? MOD.par[k].hi : MOD.par[k].lo;
                guitar(l, r, 64, 0.5f);
                judge(block(l, r, 64, b == 0), b);
            }
        }
    }

    begin("jumps");                                             /* every param random every block, random n, tempo */
    do_init(0);
    static const float SPB[4] = {0.0f, 8820.0f, 22050.0f, 132300.0f};
    for (int b = 0; b < 3000; b++) {
        int n = 1 + (int)(rnd() * MAXBLK);
        if (n > MAXBLK) n = MAXBLK;
        for (unsigned k = 0; k < MOD.nparam; k++)                /* odd blocks: unrounded, as the Stomp's LFO hands */
            par[k] = b & 1 ? MOD.par[k].lo + rnd() * (MOD.par[k].hi - MOD.par[k].lo) : map(&MOD.par[k], rnd());   /* INT/ENUM */
        if (b % 200 == 0) spb = SPB[(b / 200) & 3];
        guitar(l, r, n, 0.7f);
        judge(block(l, r, n, b == 0), b);
    }

    begin("reinit");                                            /* init again mid-signal over a NaN-dirty ext */
    do_init(1);
    for (int b = 0; b < 1400; b++) {
        int first = 0;
        if (b && b % 37 == 0) { do_init(1); first = 1; }
        for (unsigned k = 0; k < MOD.nparam; k++) par[k] = map(&MOD.par[k], (float)((b / 37) % 5) / 4.0f);
        guitar(l, r, 64, 0.5f);
        judge(block(l, r, 64, b == 0 || first), b);
    }

    begin("hot_in");                                            /* +-8 FS square, then DC 8, all params at max */
    do_init(0);
    for (unsigned k = 0; k < MOD.nparam; k++) par[k] = MOD.par[k].hi;
    for (int b = 0; b < 1400; b++) {
        for (int i = 0; i < 64; i++) {
            float v = b < 700 ? (((b * 64 + i) / 50) & 1 ? 8.0f : -8.0f) : 8.0f;
            l[i] = v; r[i] = -v;
        }
        judge(block(l, r, 64, b == 0), b);
    }

    begin("bypass");                                            /* skipped blocks, then `now` far ahead */
    do_init(0);
    for (int b = 0; b < 1400; b++) {
        if (b >= 300 && b < 600) { now_s += 64; continue; }
        if (b == 900) now_s += 44100u * 3600u;
        guitar(l, r, 64, 0.5f);
        judge(block(l, r, 64, b == 0), b);
    }

    begin("tail");                                              /* defaults, a riff, then 10 s of silence */
    do_init(0);
    float tail = 0;
    int denorm = 0;
    for (int b = 0; b < 700 + 6900; b++) {
        if (b < 700) guitar(l, r, 64, 0.5f); else { memset(l, 0, sizeof l); memset(r, 0, sizeof r); }
        float pk = block(l, r, 64, b == 0);
        judge(pk, b);
        if (b >= 700 + 6200) {                                  /* the last second */
            if (pk > tail) tail = pk;
            for (int i = 0; i < 64; i++) if ((l[i] != 0 && fabsf(l[i]) < 1.17549435e-38f) || (r[i] != 0 && fabsf(r[i]) < 1.17549435e-38f)) denorm = 1;
        }
    }
    if (!bad_here && tail >= 1e-4f) printf("WARN tail: still %.3g after 10 s of silence at the defaults (a drone? else a "
                                           "feedback path that never decays)\n", (double)tail);
    if (!bad_here && denorm) printf("WARN tail: denormals in the output after 10 s of silence (add fx_kill / FX_DENORM)\n");

    begin("nan_in");                                            /* not required by the contract: INFO only */
    do_init(0);
    int latched = 0, recovered = -1;
    for (int b = 0; b < 1400; b++) {
        guitar(l, r, 64, 0.5f);
        if (b == 100) { l[10] = NAN; r[20] = INFINITY; }
        float pk = block(l, r, 64, b == 0);
        if (b > 100 && pk < 0) latched = b;
        else if (b > 100 && latched && recovered < 0) recovered = b;
    }
    if (latched == 1399) printf("INFO nan_in: one NaN input sample latches the module (the firmware resets it; the SDK "
                                "does not require more)\n");
    else if (latched) printf("INFO nan_in: NaN for %d blocks after a NaN input, then finite again\n", latched - 100);
    else printf("INFO nan_in: a NaN input sample did not reach the output\n");

    free(ST); free(EXT);
    printf(fails ? "RESULT fail\n" : "RESULT ok\n");
    return fails ? 1 : 0;
}
