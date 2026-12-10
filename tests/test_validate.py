#!/usr/bin/env python3
"""tests/test_validate.py - fxsdk.py refuses bad descriptors at build time (validate_info, 2026-11-14).

Each case is the template with one PARAMS / FX_MODULE line changed; `fxsdk.py test` must fail and name the problem.
The template itself must still pass.   usage: python3 tests/test_validate.py
"""
import os, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SDK = os.path.dirname(HERE)
SRC = open(os.path.join(SDK, 'template', 'gain.c')).read()
GOOD = 'P(GAIN, "Gain", FX_U_DB, -24.0f, 24.0f, 0.0f, FX_LIN | FX_RAMP)'
assert GOOD in SRC
CASES = {
    'name > 15': ('P(GAIN, "Gain of the amplifier", FX_U_DB, -24.0f, 24.0f, 0.0f, FX_LIN)', 'name must be 1..15'),
    'lo >= hi': ('P(GAIN, "Gain", FX_U_DB, 24.0f, -24.0f, 0.0f, FX_LIN)', 'must be below hi'),
    'def outside': ('P(GAIN, "Gain", FX_U_DB, -24.0f, 24.0f, 30.0f, FX_LIN)', 'default 30 is outside'),
    'exp from 0': ('P(GAIN, "Gain", FX_U_DB, 0.0f, 24.0f, 1.0f, FX_EXP)', 'FX_EXP needs lo > 0'),
    'bool range': ('P(GAIN, "Gain", FX_U_NONE, 0.0f, 2.0f, 0.0f, FX_BOOL)', 'FX_BOOL must be 0 .. 1'),
    'int frac': ('P(GAIN, "Gain", FX_U_NONE, 0.0f, 4.5f, 1.0f, FX_INT)', 'need whole lo / hi / def'),
    'unit': ('P(GAIN, "Gain", 9, -24.0f, 24.0f, 0.0f, FX_LIN)', 'is not an FX_U_* value'),
    'nan': ('P(GAIN, "Gain", FX_U_DB, -24.0f, 24.0f, __builtin_nanf(""), FX_LIN)', 'must be finite'),
    'cat SYN': ('P(GAIN, "Gain", FX_U_DB, -24.0f, 24.0f, 0.0f, FX_LIN)', 'FX_CAT_SYN is the synth-engine'),
    'lin+exp': ('P(GAIN, "Gain", FX_U_DB, 1.0f, 24.0f, 2.0f, FX_LIN | FX_EXP)', 'FX_LIN and FX_EXP together'),
}


def test(src, tmp, name):
    path = os.path.join(tmp, name + '.c')
    open(path, 'w').write(src)
    return subprocess.run([sys.executable, os.path.join(SDK, 'fxsdk.py'), 'test', path], capture_output=True,
                          text=True, cwd=tmp)


with tempfile.TemporaryDirectory() as tmp:
    r = test(SRC, tmp, 'gain')
    assert r.returncode == 0, r.stdout + r.stderr
    for i, (what, (line, msg)) in enumerate(CASES.items()):
        src = SRC.replace(GOOD, line)
        if what == 'cat SYN':
            src = src.replace('FX_CAT_VOL', 'FX_CAT_SYN')
        r = test(src, tmp, 'bad%d' % i)
        out = r.stdout + r.stderr
        assert r.returncode != 0 and msg in out, (what, r.returncode, out[-600:])
        print('ok refused: %-11s -> %s' % (what, msg))
print('test_validate: ok (%d bad descriptors refused, template passes)' % len(CASES))
