#!/usr/bin/env python3
"""tests/test_limits.py - `fxsdk.py new --template` makes modules that pass, `pack` refuses what a pedal cannot load,
and a const table packs for the Mini (2026-11-24). Each refusal case is the gain template grown past one limit of
fxsdk.py LIMITS: pack must exit non-zero, name the limit and leave no container behind. The templates must pass `test`
once renamed by `new`. The table case also runs the container in the M7 emulator at two bases (skipped without unicorn).
  usage: /usr/bin/python3 tests/test_limits.py          (~1 min)
"""
import copy, os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SDK = os.path.dirname(HERE)
FXSDK = os.path.join(SDK, 'fxsdk.py')
sys.path.insert(0, SDK)
import fxsdk  # noqa: E402  (LIMITS, the same numbers pack checks)

GAIN = open(os.path.join(SDK, 'template', 'gain.c')).read()
TAIL = 'FX_MODULE(gain, "Gain", "GAN", FX_CAT_VOL, 1, "clean level", PARAMS, gain_st, 0)'
assert TAIL in GAIN
MINI = fxsdk.LIMITS['mini']


def variant(st=None, ext=None, table=0):
    """the gain template with a bigger state struct / ext arena / a rodata table the proc reads"""
    t = GAIN
    if st:
        t = t.replace('typedef struct { float dummy; } gain_st;', 'typedef struct { float dummy[%d]; } gain_st;' % (st // 4))
    if ext:
        t = t.replace(TAIL, TAIL.replace('gain_st, 0)', 'gain_st, %d)' % ext))
    if table:
        t = t.replace('static void gain_proc', 'static const float big[%d] = { %s };\nstatic void gain_proc'
                      % (table, ', '.join('%d.0f' % (k % 97) for k in range(table))))
        t = t.replace('c->l[i] *= g;', 'c->l[i] *= g * big[i & %d];' % (table - 1) if table & (table - 1) == 0
                      else 'c->l[i] *= g * big[i];')
    return t


CASES = {   # name: (source, target, words the refusal must contain)
    'mini state': (variant(st=MINI['state'] + 64), 'mini', 'state'),
    'mini ext': (variant(ext=MINI['ext'] + 4096), 'mini', 'ext'),
    'mini container': (variant(table=8192), 'mini', 'does not fit the Mini'),
    'stomp state': (variant(st=fxsdk.LIMITS['stomp']['state'] + 64), 'stomp', 'state'),
    'stomp ext': (variant(ext=fxsdk.LIMITS['stomp']['ext'] + 4096), 'stomp', 'ext'),
}


TABLE = r"""
#include "fx.h"
enum { LVL };
#define PARAMS(P) P(LVL, "Level", FX_U_NONE, 0.0f, 1.0f, 1.0f, FX_LIN)
static const float tbl_t[16] = { 1.5f, -2.25f, 3.125f, 0.5f, 7.0f, -0.75f, 0.0625f, 9.5f,
                                 -4.0f, 2.0f, 0.25f, -8.5f, 6.75f, 1.0f, -0.125f, 5.5f };
static const double tbl_pad = 1.0;            /* an 8-aligned constant next to the table */
typedef struct { float dummy; } tbl_st;
static void tbl_proc(fx_ctx *c)
{
    for (int i = 0; i < c->n; i++) {
        c->l[i] = tbl_t[i & 15] * (float)tbl_pad * FX_P(c, LVL);
        if (c->r) c->r[i] = c->l[i];
    }
}
FX_MODULE(tbl, "Tbl", "TBL", FX_CAT_VOL, 1, "table read test", PARAMS, tbl_st, 0)
"""
M7_CHECK = r"""
import struct, sys
sys.path.insert(0, sys.argv[1])
import m7_sim as m
f, code, ro = m.load(sys.argv[2])
a, _ = m.run(f, code, ro, 0x60000000)
b, _ = m.run(f, code, ro, 0x60100000)
x = struct.unpack('<16f', a[:64])
want = (1.5, -2.25, 3.125, 0.5, 7.0, -0.75, 0.0625, 9.5, -4.0, 2.0, 0.25, -8.5, 6.75, 1.0, -0.125, 5.5)
sys.exit(0 if a == b and x == want else 'table read %s, bases equal %s' % (x, a == b))
"""


def run(args):
    p = subprocess.run([sys.executable, FXSDK] + args, capture_output=True, text=True)
    return p.returncode, p.stdout + p.stderr


def main():
    bad = 0
    with tempfile.TemporaryDirectory() as tmp:
        for tpl in sorted(fxsdk.TEMPLATES):
            name = 'tl_' + tpl
            rc, out = run(['new', name, '--template', tpl, '--dir', tmp])
            rc2, out2 = run(['test', os.path.join(tmp, name + '.c'), '--out', os.path.join(tmp, 'o_' + tpl)])
            ok = rc == 0 and rc2 == 0 and 'PASS' in out2 and not re.search(r'\btpl(dly|flt)\b', open(os.path.join(tmp, name + '.c')).read())
            print('%-4s new --template %-7s -> test %s' % ('ok' if ok else 'FAIL', tpl, 'PASS' if ok else (out + out2)[-600:]))
            bad += not ok
        for case, (src, target, words) in CASES.items():
            d = os.path.join(tmp, re.sub(r'\W', '_', case))
            os.makedirs(d)
            f = os.path.join(d, 'gain.c')
            open(f, 'w').write(src)
            rc, out = run(['pack', f, '--target', target, '--out', d])
            sfx = [x for x in os.listdir(d) if x.endswith('.sfx')]
            ok = rc != 0 and words in out and not sfx
            print('%-4s pack refuses %-15s %s' % ('ok' if ok else 'FAIL', case,
                  '' if ok else '(rc %d, .sfx %s)\n%s' % (rc, sfx, out[-800:])))
            bad += not ok
        # A pinned API refusal must happen before writing a new or replacement container.
        for target in ('mini', 'stomp'):
            d = os.path.join(tmp, 'api_' + target)
            os.makedirs(d)
            f = os.path.join(d, 'gain.c')
            open(f, 'w').write(GAIN)
            rc, out = run(['api', f, '--out', d])
            assert rc == 0, out
            path = os.path.join(d, 'custom.sfx')
            args = ['pack', f, '--target', target, '--out', d, '-o', path, '--no-cost']
            rc, out = run(args)
            assert rc == 0, out
            original = open(path, 'rb').read()
            open(f, 'w').write(GAIN.replace('-24.0f, 24.0f', '-12.0f, 12.0f'))
            for existing in (True, False):
                if not existing:
                    os.remove(path)
                rc, out = run(args)
                preserved = (open(path, 'rb').read() == original if existing
                             else not os.path.exists(path))
                ok = rc != 0 and 'breaks the pinned contract' in out and preserved
                print('%-4s %s API refusal preserves %s' % (
                    'ok' if ok else 'FAIL', target, 'previous container' if existing else 'absent output'))
                bad += not ok
        # The pinned API is permanent for shipped params: a version bump allows appending, never a new range/curve.
        d = os.path.join(tmp, 'api_rules')
        os.makedirs(d)
        f = os.path.join(d, 'gain.c')
        open(f, 'w').write(GAIN)
        rc, out = run(['api', f, '--out', d])
        assert rc == 0, out
        info, _ = fxsdk.introspect(f, os.path.join(d, 'meta'))

        def variant(bump, edit):
            v = copy.deepcopy(info)
            v['ver'] += bump
            edit(v['params'])
            return fxsdk.manifest_diff(f, v)

        def widen(p):
            p[0]['hi'] *= 2

        def add(p):
            p.append(dict(p[0], name='Added'))

        def drop(p):
            p.pop()

        def curve(p):
            p[0]['flags'] ^= 1

        for name, errs, want in (('range change, no bump', variant(0, widen), True),
                                 ('range change + bump', variant(1, widen), True),
                                 ('curve change + bump', variant(1, curve), True),
                                 ('append, no bump', variant(0, add), True),
                                 ('append + bump', variant(1, add), False),
                                 ('remove + bump', variant(1, drop), True)):
            ok = bool(errs) == want
            print('%-4s API %-22s %s' % ('ok' if ok else 'FAIL', name,
                                          ('refused' if errs else 'allowed') + ('' if ok else ' %r' % errs)))
            bad += not ok
        # a const table (PC-relative MOVW/MOVT into .rodata) packs for the Mini and reads right at any load address
        d = os.path.join(tmp, 'table')
        os.makedirs(d)
        f = os.path.join(d, 'tbl.c')
        open(f, 'w').write(TABLE)
        rc, out = run(['pack', f, '--target', 'mini', '--out', d])
        ok = rc == 0 and os.path.exists(os.path.join(d, 'tbl.sfx'))
        if ok:
            py = fxsdk.unicorn_python()
            r = subprocess.run([py, '-c', M7_CHECK, os.path.join(SDK, 'harness'), os.path.join(d, 'tbl.sfx')],
                               capture_output=True, text=True) if py else None
            ok = r is None or r.returncode == 0
            out += r.stdout + r.stderr if r else '(no unicorn: emulator part skipped)'
        print('%-4s pack + M7 at 2 bases: const table %s' % ('ok' if ok else 'FAIL', '' if ok else out[-800:]))
        bad += not ok
    print('test_limits: %s' % ('all ok' if not bad else '%d FAILED' % bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
