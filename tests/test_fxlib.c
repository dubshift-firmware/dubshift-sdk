/* tests/test_fxlib.c - host regressions for fxmath.h / fxlib.h edge cases (2026-11-12). Host C only, not a pedal.
 *   clang -O2 -fsanitize=address,undefined -fno-sanitize-recover=all -Iinclude -Itargets/host tests/test_fxlib.c -o /tmp/t && /tmp/t
 * The delay buffer is malloc'd at its exact size: ASan reports any read past it. */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "fxlib.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL " __VA_ARGS__); printf("\n"); fails++; } } while (0)

int main(void)
{
    enum { N = 15440 };
    float *buf = malloc(N * sizeof *buf);
    for (int i = 0; i < N; i++) buf[i] = 0.25f;
    /* 1. the wrap read: w = 5, D = 5.0002 used to read buf[N] (w - D + N rounds to N) */
    fx_dly d = {buf, N, 5};
    CHECK(fx_dly_get(&d, 5.0002f) == 0.25f, "fx_dly_get at the wrap");
    /* 2. every write index x fractional taps around it: never outside (ASan), always the buffer's value */
    for (int w = 0; w < N; w += 7)
        for (float e = -0.001f; e <= 0.001f; e += 0.00025f) {
            d.w = w;
            float y = fx_dly_get(&d, (float)w + e);
            CHECK(y == 0.25f, "fx_dly_get w=%d D=%g -> %g", w, (double)((float)w + e), (double)y);
        }
    /* 3. NaN / Inf / out-of-range delay times are clamped, not used as an index */
    CHECK(fx_dly_get(&d, NAN) == 0.25f, "NaN delay");
    CHECK(fx_dly_get(&d, INFINITY) == 0.25f, "+Inf delay");
    CHECK(fx_dly_get(&d, -INFINITY) == 0.25f, "-Inf delay");
    CHECK(fx_dly_get(&d, 1e9f) == 0.25f, "huge delay");
    /* 4. integer taps read exactly the sample D frames ago */
    for (int i = 0; i < N; i++) buf[i] = (float)i;
    d.w = 100;
    CHECK(fx_dly_get(&d, 1.0f) == 99.0f && fx_dly_get(&d, 100.0f) == 0.0f && fx_dly_get(&d, 101.0f) == (float)(N - 1),
          "integer taps");
    CHECK(fabsf(fx_dly_get(&d, 1.5f) - 98.5f) < 1e-3f, "fractional tap");
    /* 5. NaN containment helpers */
    CHECK(fx_finite(NAN) == 0.0f && fx_finite(INFINITY) == 0.0f && fx_finite(-2.0f) == -2.0f, "fx_finite");
    CHECK(fx_clamp_safe(NAN, 1.0f, 2.0f) == 1.0f && fx_clamp_safe(5.0f, 1.0f, 2.0f) == 2.0f, "fx_clamp_safe");
    CHECK(fx_exp2(NAN) == 0.0f && fx_log2(0.0f) == -126.0f && fx_log2(-1.0f) == -126.0f, "exp2/log2 domain");
    CHECK(fx_softclip(NAN, 2.0f) == 0.0f && fabsf(fx_softclip(100.0f, 2.0f) - 2.0f) < 1e-6f, "fx_softclip");
    /* 6. biquads: Q = 0 / NaN params give finite coefficients; NaN state is flushed by kill */
    fx_bq q = {0};
    fx_bq_lp(&q, 1000.0f, 0.0f);
    CHECK(isfinite(q.b0) && isfinite(q.a1) && isfinite(q.a2), "bq Q=0");
    fx_bq_peak(&q, NAN, NAN, NAN);
    CHECK(isfinite(q.b0) && isfinite(q.a1) && isfinite(q.a2), "bq NaN params");
    q.z1 = NAN; fx_bq_kill(&q);
    CHECK(q.z1 == 0.0f, "bq_kill NaN");
    /* 7. SVF: cutoff swept every sample from 20 Hz to 20 kHz and back, Q 0.05..50: bounded, and decays to 0 */
    fx_svf f = {0};
    float pk = 0.0f;
    for (int i = 0; i < 441000; i++) {
        float t = (float)(i % 4410) / 4410.0f, hz = 20.0f * fx_exp2(t * 10.0f), Q = (i / 4410) % 2 ? 50.0f : 0.05f;
        fx_svf_set(&f, hz, Q);
        float x = i < 400000 ? ((i / 50) % 2 ? 1.0f : -1.0f) : 0.0f, y = fx_svf_lp(&f, x);
        if (!(fabsf(y) < 1e3f)) { CHECK(0, "svf unbounded at %d: %g", i, (double)y); break; }
        if (fabsf(y) > pk) pk = fabsf(y);
        if ((i & 63) == 63) fx_svf_kill(&f);
    }
    CHECK(f.ic1 == 0.0f && f.ic2 == 0.0f, "svf did not decay to exact 0 (ic1 %g ic2 %g)", (double)f.ic1, (double)f.ic2);
    f.ic1 = NAN; fx_svf_kill(&f);
    CHECK(f.ic1 == 0.0f, "svf_kill NaN");
    /* 8. smoother / slew: NaN target holds the value */
    fx_smooth sm; fx_smooth_ms(&sm, 10.0f); fx_smooth_reset(&sm, 1.0f);
    CHECK(fx_smooth_run(&sm, NAN) == 1.0f, "smooth NaN");
    CHECK(fx_slew(1.0f, NAN, 0.25f) == 1.0f && fx_slew(1.0f, 100.0f, 0.25f) == 1.25f, "slew");
    free(buf);
    printf("test_fxlib: %s (svf peak %.3f)\n", fails ? "FAIL" : "ok", (double)pk);
    return fails != 0;
}
