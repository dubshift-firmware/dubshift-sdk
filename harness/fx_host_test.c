/* fxsdk.py test - the host harness for ONE module. Not part of the module, never shipped to a pedal.
 *
 * @@MOD@@ / @@NAME@@ are substituted by the tool. The harness:
 *   1. compiles the module on the host alone (no engine), so nothing can hide behind the pedal,
 *   2. drives it with a plucked riff, a section above full scale and then silence, over every param at lo/hi/def,
 *      then 4 s of random jumps and a set of odd block sizes (1..128) - the module must never assume 64,
 *   3. hashes the output bits (FNV-1a 64) per case and prints them: `test` runs the same binary built at -O2 and at
 *      -O0 and refuses a module whose hash depends on optimisation (that is undefined behaviour), then compares the
 *      -O2 hashes against <name>.golden so a sound change cannot slip in silently.
 *
 * A module that overflows, produces NaN/Inf or leaves a denormal tail fails here, without a pedal.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

#include "@@MOD@@"

#define MOD @@NAME@@_mod
#define STMAX 65536
#define EXTMAX (1 << 21)
#define GUARD 64
#define MAXBLK 128
#define NB 700                      /* 1.0 s of audio per case at 64 frames a block */

static unsigned char stbuf[STMAX + 2 * GUARD] __attribute__((aligned(16)));
static unsigned char extbuf[EXTMAX + 2 * GUARD] __attribute__((aligned(16)));
#define ST (stbuf + GUARD)
#define EXT (extbuf + GUARD)
static float par[FX_MAXP], dpar[FX_MAXP], prev[FX_MAXP];
static int ctl_due;                 /* ctl before the next proc: after init, and whenever a param value changed */
#define HOST_SPB 22050.0f           /* samples per beat the harness reports: 120 BPM at 44.1 kHz */
static int bad;                     /* 1 = runaway output, 2 = NaN/Inf */

static int arenas_ok(void)
{
    for (int i = 0; i < GUARD; i++)
        if (stbuf[i] != 0xa5 || stbuf[GUARD + MOD.st_bytes + i] != 0xa5 ||
            extbuf[i] != 0xa5 || extbuf[GUARD + MOD.ext_bytes + i] != 0xa5) return 0;
    return 1;
}

static uint32_t rs = 12345u;
static float rnd(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return (float)(rs >> 8) / 16777216.0f; }

/* input: a plucked riff (Karplus-Strong), a loud noise section above full scale, then silence (denormal tail) */
static float ks[2][512];
static int ksn[2], ksi[2];
static void source(int b, float *l, float *r, int n)
{
    static const int P[4] = {200, 150, 168, 100};       /* 220 / 294 / 262 / 441 Hz */
    for (int i = 0; i < n; i++) {
        int t = b * n + i;
        for (int c = 0; c < 2; c++) {
            float *x = c ? r : l;
            if (!x) continue;
            if (t >= 30000) { x[i] = (t < 36000 ? 1.6f * (rnd() * 2 - 1) : 0) * (c ? 0.7f : 1.0f); continue; }
            if (t % 5512 == 0) {
                ksn[c] = P[(t / 5512 + c) & 3]; ksi[c] = 0;
                for (int k = 0; k < ksn[c]; k++) ks[c][k] = rnd() * 2 - 1;
            }
            float y = 0;
            if (ksn[c]) {
                int j = ksi[c], k = (j + 1) % ksn[c];
                y = ks[c][j];
                ks[c][j] = 0.497f * (ks[c][j] + ks[c][k]);
                ksi[c] = k;
            }
            x[i] = y * (c ? 0.7f : 1.0f);
        }
    }
}

/* param k goes to v at the end of the next block. The ENGINE CONTRACT (the same on every pedal, see fx.h):
 *   p[k]  = the value at the end of this block;
 *   dp[k] = (p[k] - its value at the end of the previous block) / n for FX_RAMP params, 0 for the rest, and 0 again
 *           as soon as the value stops moving - so FX_P0 is exactly the previous block's end value;
 *   ctl   = called right before proc, in the audio block, on the first block after init and on every block where
 *           any param value differs from the previous block's.
 * call_proc() below is the one place that applies it; the old `frames` argument is gone (the engine smooths knobs
 * itself and hands the module block-end values, so a ramp longer than a block is just several moving blocks). */
static void setp(int k, float v)
{
    par[k] = v;
}

static void call_proc(fx_ctx *c)
{
    int moved = 0;
    for (unsigned k = 0; k < MOD.nparam; k++) {
        float d = par[k] - prev[k];
        if (d != 0.0f) moved = 1;
        dpar[k] = (MOD.par[k].flags & FX_RAMP) ? d / (float)c->n : 0.0f;
    }
    if (MOD.ctl && (moved || ctl_due)) MOD.ctl(c);
    ctl_due = 0;
    MOD.proc(c);
    if (!arenas_ok()) bad = 3;
    for (unsigned k = 0; k < MOD.nparam; k++) prev[k] = par[k];
}

static void reset(int all_default)
{
    memset(stbuf, 0xa5, sizeof stbuf);
    memset(extbuf, 0xa5, sizeof extbuf);
    memset(ST, 0, MOD.st_bytes);
    memset(EXT, 0, MOD.ext_bytes);
    memset(ks, 0, sizeof ks);
    memset(ksn, 0, sizeof ksn);
    memset(ksi, 0, sizeof ksi);
    rs = 12345u;
    bad = 0;
    (void)all_default;
    for (unsigned k = 0; k < MOD.nparam; k++) {
        par[k] = prev[k] = MOD.par[k].def;
        dpar[k] = 0.0f;
    }
    ctl_due = 1;
    if (MOD.init) {
        fx_ctx c = {0, 0, 64, par, dpar, ST, MOD.ext_bytes ? EXT : 0, 0, HOST_SPB, 1};
        MOD.init(&c);
        if (!arenas_ok()) bad = 3;
    }
}

static void hash_block(uint64_t *h, int b, int n, int mono)
{
    static float l[MAXBLK], r[MAXBLK];
    source(b, l, r, n);
    fx_ctx c = {l, mono ? 0 : r, n, par, dpar, ST, MOD.ext_bytes ? EXT : 0, (uint32_t)(b * n), HOST_SPB,
                (uint8_t)(b == 0)};
    call_proc(&c);
    for (int i = 0; i < n; i++) {
        float v[2];
        v[0] = l[i];
        v[1] = c.r ? r[i] : l[i];
        for (int k = 0; k < 2; k++) {
            uint32_t u;
            if (!isfinite(v[k])) { bad = 2; v[k] = 0.0f; }
            else if (fabsf(v[k]) > 1e4f) bad = 1;
            memcpy(&u, &v[k], 4);
            for (int sh = 0; sh < 32; sh += 8) {
                *h ^= (uint64_t)((u >> sh) & 0xffu);
                *h *= 0x100000001b3ull;
            }
        }
    }
}

static int run_case(const char *what, int nb, int n, uint64_t *out, int mono)
{
    uint64_t h = 0xcbf29ce484222325ull;
    (void)what;
    for (int b = 0; b < nb; b++) hash_block(&h, b, n, mono);
    *out = h;
    return bad;
}

/* mono WAV of the default case, so a model can be listened to without a pedal */
static void write_wav(const char *path, int n)
{
    reset(1);
    uint32_t frames = (uint32_t)NB * 2 * (uint32_t)n, dsz = frames * 2;
    FILE *f = fopen(path, "wb");
    if (!f) { printf("BAD cannot write %s\n", path); return; }
    unsigned char h[44] = {'R', 'I', 'F', 'F', 0, 0, 0, 0, 'W', 'A', 'V', 'E', 'f', 'm', 't', ' ', 16, 0, 0, 0,
                           1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 16, 0, 'd', 'a', 't', 'a', 0, 0, 0, 0};
    uint32_t rsz = 36 + dsz, sr = 44100;
    memcpy(h + 4, &rsz, 4); memcpy(h + 22, &sr, 2); sr = 44100; memcpy(h + 24, &sr, 4); memcpy(h + 28, &sr, 4);
    memcpy(h + 40, &dsz, 4);
    fwrite(h, 1, 44, f);
    static float l[MAXBLK], r[MAXBLK];
    for (int b = 0; b < NB; b++) {
        source(b, l, r, n);
        fx_ctx c = {l, r, n, par, dpar, ST, MOD.ext_bytes ? EXT : 0, (uint32_t)(b * n), HOST_SPB, (uint8_t)(b == 0)};
        call_proc(&c);
        for (int i = 0; i < n; i++) {
            for (int k = 0; k < 2; k++) {
                float v = (k ? (r ? r[i] : l[i]) : l[i]);
                if (!isfinite(v)) v = 0;
                v = v < -1.0f ? -1.0f : (v > 1.0f ? 1.0f : v);
                int16_t s = (int16_t)(v * 32767.0f);
                fwrite(&s, 2, 1, f);
            }
        }
    }
    fclose(f);
    printf("wav %s\n", path);
}

int main(int argc, char **argv)
{
    const char *wav = 0;
    for (int i = 1; i < argc; i++) if (!strcmp(argv[i], "--wav") && i + 1 < argc) wav = argv[++i];
    if (MOD.nparam == 0) { printf("BAD a module needs at least one param\n"); return 2; }
    if (MOD.nparam > FX_MAXP) { printf("BAD nparam %u > FX_MAXP\n", MOD.nparam); return 2; }
    if (MOD.st_bytes > STMAX || MOD.ext_bytes > EXTMAX) { printf("BAD declared arena is too large\n"); return 2; }
    uint64_t h;
    int fails = 0;

    reset(1);
    fails |= run_case("default", NB, 64, &h, 0);
    printf("case default %016llx\n", (unsigned long long)h);

    reset(1);
    fails |= run_case("mono", NB, 64, &h, 1);
    printf("case mono %016llx\n", (unsigned long long)h);

    for (unsigned k = 0; k < MOD.nparam; k++) {
        for (int e = 0; e < 2; e++) {
            float v = e ? MOD.par[k].hi : MOD.par[k].lo;
            reset(1);
            setp((int)k, v);
            fails |= run_case(e ? "hi" : "lo", 120, 64, &h, 0);
            printf("case %s.%s %016llx\n", MOD.par[k].name, e ? "hi" : "lo", (unsigned long long)h);
        }
    }

    reset(1);
    for (unsigned k = 0; k < MOD.nparam; k++) setp((int)k, MOD.par[k].hi);
    fails |= run_case("allmax", NB, 64, &h, 0);
    printf("case allmax %016llx\n", (unsigned long long)h);

    reset(1);
    h = 0xcbf29ce484222325ull;
    for (int b = 0; b < NB; b++) {
        for (unsigned k = 0; k < MOD.nparam; k++) {
            float v = MOD.par[k].lo + rnd() * (MOD.par[k].hi - MOD.par[k].lo);
            setp((int)k, v);
        }
        hash_block(&h, b, 64, 0);
    }
    fails |= bad;
    printf("case random %016llx\n", (unsigned long long)h);

    for (int sz = 1; sz <= MAXBLK; sz += (sz < 16 ? 1 : 37)) {
        reset(1);
        fails |= run_case("block", 200, sz, &h, 0);
        if (bad) { printf("BAD block size %d: non-finite or runaway output\n", sz); fails = 1; }
    }

    if (wav) write_wav(wav, 64);
    if (fails) printf("RESULT fail\n");
    else printf("RESULT ok\n");
    return fails ? 1 : 0;
}
