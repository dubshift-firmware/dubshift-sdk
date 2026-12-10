#!/usr/bin/env python3
"""tests/test_stress.py - the stress harness (harness/fx_stress.c, 2026-11-15) catches what the golden test cannot.

Each case is the template with its proc replaced by a known-bad one; `fxsdk.py test` must fail and say why. The
template itself must still pass.   usage: python3 tests/test_stress.py
"""
import os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SDK = os.path.dirname(HERE)
SRC = open(os.path.join(SDK, 'template', 'gain.c')).read()
PROC = re.search(r'static void gain_proc\(fx_ctx \*c\)\n\{.*?\n\}\n', SRC, re.S).group(0)
TAIL = 'FX_MODULE(gain, "Gain", "GAN", FX_CAT_VOL, 1, "clean level", PARAMS, gain_st, 0)'
assert TAIL in SRC

CASES = {
    # an echo that never clears ext in init: the host golden zeroes ext, the pedal's SDRAM / L2 window does not
    'ext not cleared': ('''static void gain_proc(fx_ctx *c)
{
    float *b = (float *)c->ext;
    for (int i = 0; i < c->n; i++) {
        uint32_t w = (c->now + (uint32_t)i) & 1023u;
        float y = c->l[i] + 0.5f * b[w];
        b[w] = y;
        c->l[i] = y;
        if (c->r) c->r[i] = y;
    }
}
''', TAIL.replace('gain_st, 0)', 'gain_st, 4096)'), 'BAD ext_dirty'),
    # reads one float past the declared state: invisible to the guard bytes (they check writes), ASan sees it
    'st read past end': ('''static void gain_proc(fx_ctx *c)
{
    const float *s = (const float *)c->st;
    float k = s[1] * 0.0f + 1.0f;
    for (int i = 0; i < c->n; i++) { c->l[i] *= k; if (c->r) c->r[i] *= k; }
}
''', TAIL, 'BAD stress asan'),
    # a coefficient glide that only goes wrong under SLOW, steady modulation (an LFO / expression pedal): stable at
    # every fixed value and under the golden's random jumps, unbounded after ~50 blocks of small steps
    'unstable when modulated': ('''static void gain_proc(fx_ctx *c)
{
    float *s = (float *)c->st;                      /* s[0] = output state, s[1] = blocks of slow motion */
    float d = FX_P(c, GAIN) - FX_P0(c, GAIN);
    if (d < 0) d = -d;
    s[1] = d > 0 && d < 0.5f ? s[1] + 1.0f : 0.0f;
    float k = s[1] > 50.0f ? 1.01f : 0.5f;
    for (int i = 0; i < c->n; i++) { s[0] = c->l[i] + k * s[0]; c->l[i] = s[0]; if (c->r) c->r[i] = s[0]; }
}
''', TAIL, 'BAD lfo.Gain'),
}


def test(src, tmp, name):
    path = os.path.join(tmp, name + '.c')
    open(path, 'w').write(src)
    return subprocess.run([sys.executable, os.path.join(SDK, 'fxsdk.py'), 'test', path, '--out', os.path.join(tmp, 'out')],
                          capture_output=True, text=True, cwd=tmp)


with tempfile.TemporaryDirectory() as tmp:
    r = test(SRC, tmp, 'gain')
    assert r.returncode == 0 and 'stress (' in r.stdout, r.stdout + r.stderr
    for i, (what, (proc, tail, msg)) in enumerate(CASES.items()):
        src = SRC.replace(PROC, proc).replace(TAIL, tail)
        if 'slow motion' in proc:                 # this one keeps two floats of state
            src = src.replace('{ float dummy; }', '{ float y, n; }')
        r = test(src, tmp, 'bad%d' % i)
        out = r.stdout + r.stderr
        assert r.returncode != 0 and msg in out, (what, r.returncode, out[-900:])
        print('ok caught: %-24s -> %s' % (what, msg))
print('test_stress: ok (%d bad modules caught, template passes)' % len(CASES))
