#!/usr/bin/env python3
"""fxsdk.py - Dubshift FX SDK toolchain (ABI 1). One module source, one tool, per-pedal targets.

    fxsdk.py new NAME [--dir D] [--template gain|delay|filter]   drop a template module into D/NAME.c
    fxsdk.py build MOD.c --target mini|host     compile, run the module rules, report sizes
    fxsdk.py test  MOD.c [--target host]        host harness: -O2 vs -O0 bit-exact + goldens + WAVs
    fxsdk.py pack  MOD.c --target mini [-o F]   build + wrap into a .sfx container
    fxsdk.py submit MOD.c [--out D]             the Dubshift build service: checks + a .sfx for each pedal
    fxsdk.py info  FILE.sfx                     header, params, entries
    fxsdk.py check FILE.sfx                     validate a .sfx (magic/abi/arch/crc/sizes/params)

Targets: `host` is the test target and all a module author needs locally. The .sfx for the pedals comes from the
build service (`submit`). `mini` / `stomp` build and pack locally only in the developers' tree (targets/mini,
stomp.py + the SHARC toolchain in `STOMP_SHARC`), which is not part of the public SDK.

Exit code: 0 = ok, 1 = the module (or the file) is refused, 2 = the tool/toolchain is missing.
"""
import argparse
import glob
import hashlib
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
INC = os.path.join(HERE, 'include')
TARGETS = os.path.join(HERE, 'targets')
TEMPLATE = os.path.join(HERE, 'template', 'gain.c')
CATALOG = os.path.join(HERE, 'catalog.json')

FX_ABI = 1
FX_MAXP = 16
SFX_MAGIC = 0x31584653          # 'SFX1' little-endian
# .sfx v1 header: 64 B, all little-endian (design_2026-10-27_fx_sdk.md §6.1 + the arch/kind bytes)
SFX_FIELDS = ('I', 'H', 'B', 'B', 'I', 'H', 'B', 'B', 'H', 'H', 'I', 'I', 'I', 'I', 'I', 'I', 'I', 'I', 'I', '8s')
SFX_HDR_FMT = '<' + ''.join(SFX_FIELDS)
HDR = struct.calcsize(SFX_HDR_FMT)
assert HDR == 64, HDR
def sfx_crc(blob):
    """CRC32 over a whole .sfx except its own four CRC bytes (52..56): header and body both covered."""
    return zlib.crc32(blob[:52] + blob[56:]) & 0xffffffff


SFX_FIELD_NAMES = ('magic abi arch kind id ver cat flags nparam nreloc code_bytes rodata_bytes st_bytes '
                   'ext_bytes cost entry_init entry_ctl entry_proc crc tag').split()
ARCH = {'stomp': 1, 'mini': 2}
# what the pedals' firmware accepts for a LOADED module today (checked by build/pack; the pedal checks again):
#   mini  = Mini 2.2 firmware (engine fxmod.c + UI modlib.c), stomp = Stomp 2.x own firmware (chain_models.h + modlib.h)
LIMITS = {
    'mini':  dict(container=16368, code=16384, state=4096 - 80, ext=0x30000, knobs=8),   # Mini 2.2: 8 named knobs; ext 192 KB from fx3
    'stomp': dict(container=16368, code=0x4000 - 0x300, state=16384, ext=262144, knobs=16),   # Stomp 2.x (16 KB module slots)
}
ARCH_ANY = {0: 'host build', 1: 'SHARC ADSP-21573', 2: 'Cortex-M7'}
CAT_NAME = {0: 'DRV', 1: 'MOD', 2: 'DLY', 3: 'RVB', 4: 'DYN', 5: 'EQ', 6: 'CAB', 7: 'FX',
            8: 'AMP', 9: 'FREQ', 10: 'VOL', 11: 'IR', 12: 'SYN', 13: 'PITCH', 14: 'FILT', 15: 'LOFI'}
UNIT_NAME = {0: '', 1: 'Hz', 2: 'ms', 3: 'dB', 4: '%', 5: 'oct', 6: 'beats', 7: 'ratio'}
# Mini (engine.h) category names, mapped from the SDK's FX_CAT_*
# the Mini 2.1 registry already owns these identifiers/enum names (fx/basic.c + fx_list.h): a new module may not reuse them
MINI_TAKEN_ID = {'drive', 'comp', 'eq', 'chorus', 'trem', 'basic'}
MINI_TAKEN_ENUM = {'DRIVE', 'COMP', 'EQ', 'CHORUS', 'TREM'}
MINI_CAT = {0: 'CAT_DRV', 1: 'CAT_MOD', 2: 'CAT_DLY', 3: 'CAT_RVB', 4: 'CAT_DYN', 5: 'CAT_EQ', 6: 'CAT_CAB',
            7: 'CAT_UTIL', 8: 'CAT_AMP', 9: 'CAT_FILT', 10: 'CAT_UTIL', 11: 'CAT_CAB', 12: 'CAT_UTIL',
            13: 'CAT_PITCH', 14: 'CAT_FILT', 15: 'CAT_LOFI'}


class Fail(SystemExit):
    def __init__(self, msg, code=1):
        print('ERROR: ' + msg, file=sys.stderr)
        SystemExit.__init__(self, code)


SERVICE = os.environ.get('FXSDK_SERVICE', 'https://dubshift.dev/api/fxbuild')
SERVICE_MSG = ('the .sfx for the pedals comes from the Dubshift build service, not from this SDK: test here with '
               '`fxsdk.py test MOD.c`, then `fxsdk.py submit MOD.c` (or the form at https://dubshift.dev/developers) '
               'builds it for the Mini and the Stomp and runs the same checks on each pedal\'s processor')


def need_target(target):
    """local mini / stomp builds exist only in the developers' tree"""
    if target == 'mini' and not os.path.isfile(os.path.join(TARGETS, 'mini', 'fx_target.h')):
        raise Fail(SERVICE_MSG)
    if target == 'stomp' and not os.path.isfile(os.path.join(HERE, 'stomp.py')):
        raise Fail(SERVICE_MSG)


# ---------------------------------------------------------------------------------------------- toolchain
def find_tool(base):
    p = shutil.which(base)
    if p:
        return p
    for c in sorted(glob.glob('/usr/bin/%s-*' % base)) + sorted(glob.glob('/usr/lib/llvm-*/bin/%s' % base)):
        if re.search(r'-(\d+)$', c) or '/bin/' in c:
            return c
    raise Fail('cannot find %s (install LLVM/clang)' % base, 2)


CLANG = os.environ.get('FXSDK_CLANG') or find_tool('clang')
NM = os.environ.get('FXSDK_NM') or find_tool('llvm-nm')
OBJCOPY = os.environ.get('FXSDK_OBJCOPY') or find_tool('llvm-objcopy')
READELF = os.environ.get('FXSDK_READELF') or find_tool('llvm-readelf')

WARN = ['-Wall', '-Wextra', '-Wno-unused-parameter', '-Wshadow', '-Wconversion', '-Wno-sign-conversion']
HOST_CFLAGS = ['-O2', '-ffp-contract=off', '-fno-fast-math', '-I' + INC]
MINI_CFLAGS = ['--target=thumbv7em-none-eabihf', '-mcpu=cortex-m7', '-mfloat-abi=hard', '-mfpu=fpv5-sp-d16',
               '-O2', '-ffreestanding', '-fno-builtin', '-fno-math-errno', '-fno-common', '-fropi', '-frwpi',
               '-fno-asynchronous-unwind-tables', '-fno-unwind-tables', '-fomit-frame-pointer',
               '-ffp-contract=off', '-I' + INC]


def run(cmd, what=None, quiet=True):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        msg = (what or 'command failed') + ': ' + ' '.join(cmd)
        if r.stdout.strip():
            msg += '\n' + r.stdout.strip()
        if r.stderr.strip():
            msg += '\n' + r.stderr.strip()
        raise Fail(msg)
    if not quiet and (r.stderr.strip() or r.stdout.strip()):
        print((r.stderr or r.stdout).strip())
    return r.stdout


def compile_to(mod, target, outdir, extra=()):
    """Compile the module for a target. Returns (obj_path, warnings_text)."""
    os.makedirs(outdir, exist_ok=True)
    base = os.path.splitext(os.path.basename(mod))[0]
    if target == 'mini':
        flags = MINI_CFLAGS + ['-I' + os.path.join(TARGETS, 'mini')]
        obj = os.path.join(outdir, base + '.mini.o')
    elif target == 'host':
        flags = HOST_CFLAGS + ['-I' + os.path.join(TARGETS, 'host')]
        obj = os.path.join(outdir, base + '.host.o')
    elif target == 'stomp':
        raise Fail("internal: --target stomp goes through stomp.py, not compile_to")
    else:
        raise Fail('unknown target %r' % target)
    r = subprocess.run([CLANG] + flags + list(WARN) + list(extra) + ['-c', mod, '-o', obj],
                       capture_output=True, text=True)
    if r.returncode != 0:
        err = (r.stderr or r.stdout).strip()
        hint = ''
        if 'math.h' in err or 'stdlib.h' in err or 'string.h' in err or 'stdio.h' in err:
            hint = ('\nhint: a module is freestanding - there is no libc on the pedal and none in this build. '
                    'Use fxmath.h / fxlib.h only.')
        elif 'undefined' in err or 'undeclared' in err:
            hint = '\nhint: a module may call nothing outside this SDK; check the name.'
        raise Fail('compile failed for --target %s\n%s%s' % (target, err, hint))
    return obj, (r.stderr or '').strip()


def symbols(obj):
    out = run([NM, obj])
    syms = []
    for line in out.splitlines():
        p = line.split()
        if len(p) == 3:
            syms.append((p[2], p[1], int(p[0], 16)))
        elif len(p) == 2 and p[0].isalpha() or (len(p) == 2 and len(p[0]) == 1):
            syms.append((p[1], p[0], 0))
    return syms


def sections(obj):
    out = run([READELF, '-S', '-W', obj])
    secs = {}
    for line in out.splitlines():
        m = re.match(r'\s*\[\s*\d+\]\s+(\S+)\s+(\S+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)', line)
        if m:
            secs[m.group(1)] = {'addr': int(m.group(3), 16), 'off': int(m.group(4), 16), 'size': int(m.group(5), 16)}
    return secs


def section_table(obj):
    """[(index, name, align)] of the object's sections (readelf -S)"""
    out = run([READELF, '-S', '-W', obj])
    secs = []
    for line in out.splitlines():
        m = re.match(r'\s*\[\s*(\d+)\]\s+(\S+)\s+\S+\s+[0-9a-fA-F]+\s+[0-9a-fA-F]+\s+[0-9a-fA-F]+\s+'
                     r'[0-9a-fA-F]+\s+\S*\s+\d+\s+\d+\s+(\d+)\s*$', line)
        if m:
            secs.append((int(m.group(1)), m.group(2), int(m.group(3))))
    return secs


# Mini: the only relocations a .text may carry are PC-relative MOVW/MOVT pairs (clang -fropi: code reading a const
# table or a constant it put in .rodata). Their distance is fixed by the container layout (code, then rodata), so
# pack resolves them and the blob stays position independent (2026-11-24; before, any const table was refused).
PREL_OK = ('R_ARM_THM_MOVW_PREL_NC', 'R_ARM_THM_MOVT_PREL')


def text_relocs(obj):
    """.rel.text of a Mini object -> [(offset, type, symbol section name, symbol value)]"""
    idx = {i: n for i, n, _ in section_table(obj)}
    syms = {}
    for line in run([READELF, '-s', '-W', obj]).splitlines():
        p = line.split()
        if len(p) >= 8 and p[0].endswith(':') and p[6].isdigit():
            syms[int(p[0][:-1])] = (idx.get(int(p[6]), '?'), int(p[1], 16))
    rel, cur = [], None
    for line in run([READELF, '-r', '-W', obj]).splitlines():
        m = re.match(r"Relocation section '(\S+)'", line)
        if m:
            cur = m.group(1)
            continue
        p = line.split()
        if cur in ('.rel.text', '.rela.text') and len(p) >= 3 and re.match(r'^[0-9a-fA-F]{8}$', p[0]):
            s = syms.get(int(p[1], 16) >> 8, ('?', 0))
            rel.append((int(p[0], 16), p[2], s[0], s[1]))
    return rel


def text_relocs_ok(obj):
    """'' if every .text relocation is one pack resolves (PREL_OK against .text / .rodata*), else why not"""
    bad = sorted({'%s -> %s' % (ty, sec) for _, ty, sec, _ in text_relocs(obj)
                  if ty not in PREL_OK or not (sec == '.text' or sec.startswith('.rodata'))})
    return ', '.join(bad)


def thm_movw_imm(code, off):
    hw1, hw2 = struct.unpack_from('<HH', code, off)
    v = ((hw1 & 0xF) << 12) | (((hw1 >> 10) & 1) << 11) | (((hw2 >> 12) & 7) << 8) | (hw2 & 0xFF)
    return v - 0x10000 if v & 0x8000 else v        # REL: the addend is the signed 16-bit immediate


def thm_movw_put(code, off, v):
    v &= 0xFFFF
    hw1, hw2 = struct.unpack_from('<HH', code, off)
    hw1 = (hw1 & ~0x040F) | (v >> 12) | (((v >> 11) & 1) << 10)
    hw2 = (hw2 & ~0x70FF) | (((v >> 8) & 7) << 12) | (v & 0xFF)
    struct.pack_into('<HH', code, off, hw1, hw2)


def reloc_sections(obj):
    """Set of sections that carry relocations ('.text'/'rodata' entries are what a PIC module must not have)."""
    out = run([READELF, '-r', '-W', obj])
    return set(re.findall(r"Relocation section '\.rela?([^']+)'", out))


def mod_name(obj):
    names = [s[0] for s in symbols(obj) if s[0].endswith('_mod')]
    if len(names) != 1:
        raise Fail('%s: expected exactly one FX_MODULE descriptor (*_mod) in the object, found %d: %s'
                   % (obj, len(names), ', '.join(names) or 'none'))
    return names[0][:-4]


def check_rules(obj, target, mod):
    """The module rules the SDK enforces on the produced object."""
    problems = []
    if target in ('mini', 'host', 'stomp'):       # stomp: checked on the M7 object (portable rules; SHARC ones: stomp.py)
        und = [l.split()[-1] for l in run([NM, '-u', obj]).splitlines() if l.strip()]
        if und:
            problems.append('calls out of the module: undefined symbols %s (only this SDK\'s inline helpers may be '
                            'used; that also means no big struct copies/zeroing - do it by hand)'
                            % ', '.join(sorted(set(und))))
        bad = [(n, t) for n, t, _ in symbols(obj) if t in 'bBdDgGCc']
        bad = [(n, t) for n, t in bad if not n.startswith('.')]
        if bad:
            problems.append('mutable or common data: %s (state belongs in c->st / c->ext)'
                            % ', '.join('%s (%s)' % (n, t) for n, t in bad))
        rel = set() if target == 'stomp' else {s for s in reloc_sections(obj)
                                               if s in ('.text', '.text.unlikely') or s.startswith('.rodata')}
        if target == 'mini' and rel == {'.text'} and not text_relocs_ok(obj):
            rel = set()                                # only PC-relative pairs to its own tables: pack resolves them
        elif target == 'mini' and '.text' in rel:
            problems.append('.text relocations pack cannot resolve: %s' % text_relocs_ok(obj))
        if rel:
            problems.append('section %s needs relocations at load time; a loadable module is position independent '
                            '(no absolute addresses, no pointer constants in .rodata)' % ', '.join(sorted(rel)))
    if problems:
        raise Fail('%s is refused:\n  - %s' % (mod, '\n  - '.join(problems)))


# ---------------------------------------------------------------------------------------------- introspection
def introspect(mod, outdir):
    """Build the module on the host and read its descriptor: name, params, arena sizes, flags."""
    obj, warn = compile_to(mod, 'host', outdir)
    name = mod_name(obj)
    src = os.path.join(outdir, 'introspect_%s.c' % name)
    with open(src, 'w') as f:
        f.write('''#include <stdio.h>
#include "fx.h"
extern const fx_mod %s_mod;
static void js(const char *s)
{
    putchar('"');
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\\\') { putchar('\\\\'); putchar(c); }
        else if (c == '\\n') fputs("\\\\n", stdout);
        else if (c == '\\r') fputs("\\\\r", stdout);
        else if (c == '\\t') fputs("\\\\t", stdout);
        else if (c >= 0x20) putchar(c);
        else printf("\\\\u%%04x", c);
    }
    putchar('"');
}
int main(void)
{
    const fx_mod *m = &%s_mod;
    fputs("{\\"name\\":", stdout); js(m->name); fputs(",\\"tag\\":", stdout); js(m->tag);
    fputs(",\\"hint\\":", stdout); js(m->hint);
    printf(",\\"cat\\":%%u,\\"ver\\":%%u,\\"flags\\":%%u,\\"st_bytes\\":%%u,\\"ext_bytes\\":%%u,\\"has_init\\":%%d,\\"has_ctl\\":%%d,\\"params\\":[",
           (unsigned)m->cat, (unsigned)m->ver, (unsigned)m->flags,
           (unsigned)m->st_bytes, (unsigned)m->ext_bytes, m->init != 0, m->ctl != 0);
    for (unsigned k = 0; k < m->nparam; k++) {
        const fx_param *p = &m->par[k];
        printf("%%s{\\"name\\":", k ? "," : ""); js(p->name);
        printf(",\\"unit\\":%%u,\\"lo\\":%%.9g,\\"hi\\":%%.9g,\\"def\\":%%.9g,\\"flags\\":%%u}",
               (unsigned)p->unit, p->lo, p->hi, p->def, (unsigned)p->flags);
    }
    printf("]}\\n");
    return 0;
}
''' % (name, name))
    exe = os.path.join(outdir, 'introspect_%s' % name)
    r = subprocess.run([CLANG] + HOST_CFLAGS + [src, obj, '-lm', '-o', exe], capture_output=True, text=True)
    if r.returncode != 0:
        raise Fail('%s: the module does not link on its own - it calls something outside the SDK (that is exactly '
                   'what a pedal would refuse too):\n%s' % (mod, (r.stderr or r.stdout).strip()))
    txt = re.sub(r'(?<=:)-?(nan|inf)\b', lambda m: ('-Infinity' if m.group(0) == '-inf' else      # printf %g: not JSON
                 'Infinity' if m.group(1) == 'inf' else 'NaN'), run([exe]))
    info = json.loads(txt)
    info['name_c'] = name
    info['warn'] = warn
    validate_info(info, mod)
    return info, obj


FX_KNOWN_FLAGS = 0xFF                                   # fx.h FX_LIN .. FX_TEMPO
FX_UNIT_MAX = 7                                         # fx.h FX_U_RATIO


def validate_info(info, mod):
    """what the container format and the pedals' UIs assume about a descriptor, refused at build time instead of
    silently truncated / misdrawn on a pedal (SDK audit, 2026-11-14)"""
    errs = []
    printable = lambda t: all(0x20 <= ord(ch) < 0x7F for ch in t)
    if not info['name'] or not printable(info['name']):
        errs.append('module name must be non-empty printable ASCII: %r' % info['name'])
    if len(info['tag']) > 7 or not printable(info['tag']):
        errs.append('tag %r: at most 7 printable ASCII characters (the container field is 8 bytes)' % info['tag'])
    if not printable(info['hint']):
        errs.append('hint must be printable ASCII')
    if info['cat'] == 12:                               # FX_CAT_SYN (2026-11-15)
        errs.append('category FX_CAT_SYN is the synth-engine category (kind 1, not in this SDK): an effect shown '
                    'there would be listed with the synths on the Stomp; pick FX_CAT_FX or another effect category')
    elif not 0 <= info['cat'] <= 15:
        errs.append('category %d is not an FX_CAT_* value' % info['cat'])
    for k, p in enumerate(info['params']):
        what = 'param %d %r' % (k, p['name'])
        lo, hi, df, fl = p['lo'], p['hi'], p['def'], p['flags']
        if not p['name'] or len(p['name']) > 15 or not printable(p['name']):
            errs.append('%s: name must be 1..15 printable ASCII characters (the container field is 16 bytes)' % what)
        if p['unit'] > FX_UNIT_MAX:
            errs.append('%s: unit %d is not an FX_U_* value' % (what, p['unit']))
        if fl & ~FX_KNOWN_FLAGS:
            errs.append('%s: unknown flag bits %#x' % (what, fl & ~FX_KNOWN_FLAGS))
        if not all(math.isfinite(v) for v in (lo, hi, df)):
            errs.append('%s: lo / hi / def must be finite (%g, %g, %g)' % (what, lo, hi, df))
            continue
        if not lo < hi:
            errs.append('%s: lo %g must be below hi %g' % (what, lo, hi))
        elif not lo <= df <= hi:
            errs.append('%s: default %g is outside %g .. %g' % (what, df, lo, hi))
        if fl & 2 and lo <= 0:                          # FX_EXP
            errs.append('%s: FX_EXP needs lo > 0 (got %g): an exponential curve has no zero' % (what, lo))
        if fl & 1 and fl & 2:
            errs.append('%s: FX_LIN and FX_EXP together' % what)
        if fl & 8 and (lo, hi) != (0.0, 1.0):           # FX_BOOL
            errs.append('%s: FX_BOOL must be 0 .. 1 (got %g .. %g)' % (what, lo, hi))
        if fl & (4 | 16) and not all(float(v).is_integer() for v in (lo, hi, df)):   # FX_INT / FX_ENUM
            errs.append('%s: FX_INT / FX_ENUM need whole lo / hi / def (%g, %g, %g)' % (what, lo, hi, df))
    if errs:
        raise Fail('%s: descriptor problems:\n  ' % mod + '\n  '.join(errs))


# ---------------------------------------------------------------------------------------------- host test


def host_test(mod, outdir, bless=False, golden=None):
    info, obj = introspect(mod, outdir)
    name = info['name_c']
    src = os.path.join(outdir, 'test_%s.c' % name)
    tpl = open(os.path.join(HERE, 'harness', 'fx_host_test.c')).read()
    with open(src, 'w') as f:
        f.write(tpl.replace('@@MOD@@', os.path.abspath(mod)).replace('@@NAME@@', name))
    exes = {}
    for opt in ('-O2', '-O0'):
        exe = os.path.join(outdir, 'test_%s%s' % (name, opt.replace('-', '_')))
        run([CLANG] + [f for f in HOST_CFLAGS if f != '-O2'] + [opt, src, '-lm', '-o', exe], 'test build ' + opt)
        exes[opt] = exe
    res = {}
    for opt, exe in exes.items():
        out = run([exe], 'test run ' + opt)
        lines = [l for l in out.splitlines() if l.startswith(('case ', 'BAD', 'RESULT', 'OK', 'FAIL'))]
        res[opt] = (out, exe)
    o2, o0 = res['-O2'][0], res['-O0'][0]
    ok = True
    if 'RESULT ok' not in o2:
        print(o2.strip())
        print('FAIL: the module produced non-finite or runaway output (see BAD lines above)')
        ok = False
    o2c = [l for l in o2.splitlines() if l.startswith('case ')]
    o0c = [l for l in o0.splitlines() if l.startswith('case ')]
    if o2c != o0c:
        ok = False
        print('FAIL: -O2 and -O0 disagree - the module depends on undefined behaviour:')
        for a, b in zip(o2c, o0c):
            if a != b:
                print('   -O2: %s\n   -O0: %s' % (a, b))
    gold = golden or os.path.splitext(os.path.abspath(mod))[0] + '.golden'
    if bless:
        with open(gold, 'w') as f:
            f.write('# %s golden: fxsdk.py test --bless\n' % name)
            f.write('\n'.join(o2c) + '\n')
        print('blessed %s' % gold)
    elif os.path.exists(gold):
        want = [l for l in open(gold).read().splitlines() if l.startswith('case ')]
        if want != o2c:
            ok = False
            print('FAIL: sound changed against %s (expected a bit-exact match).' % gold)
            for a, b in zip(want, o2c):
                if a != b:
                    print('   golden: %s\n   now:    %s' % (a, b))
            if len(want) != len(o2c):
                print('   case count differs: golden %d, now %d' % (len(want), len(o2c)))
            print('   If the change is intended, run: fxsdk.py test %s --bless' % mod)
    else:
        print('(no golden yet: %s - run with --bless to record it)' % gold)
    print('\n'.join(o2c))
    print('bin-exact -O2 == -O0: %s' % ('yes' if o2c == o0c else 'NO'))
    return ok, o2c, info


def stress_test(mod, outdir, info=None, asan=True):
    """harness/fx_stress.c: modulation, NaN-dirty ext, re-init, hot input, bypass, tail (not hashed, no golden).
    Built at -O2 and, when the compiler has the runtime, with ASan+UBSan over arenas of exactly the declared size."""
    if info is None:
        info, _ = introspect(mod, outdir)
    name = info['name_c']
    src = os.path.join(outdir, 'stress_%s.c' % name)
    tpl = open(os.path.join(HERE, 'harness', 'fx_stress.c')).read()
    with open(src, 'w') as f:
        f.write(tpl.replace('@@MOD@@', os.path.abspath(mod)).replace('@@NAME@@', name))
    builds = [('-O2', [])]
    if asan:
        builds.append(('asan', ['-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                                '-fno-omit-frame-pointer']))
    ok, report = True, []
    for tag, extra in builds:
        exe = os.path.join(outdir, 'stress_%s_%s' % (name, tag.replace('-', '')))
        r = subprocess.run([CLANG] + HOST_CFLAGS + extra + [src, '-lm', '-o', exe], capture_output=True, text=True)
        if r.returncode != 0:
            if tag == 'asan':
                report.append('stress asan: not built here (no sanitizer runtime?) - the -O2 run still counts')
                continue
            raise Fail('stress build: ' + (r.stderr or r.stdout).strip())
        env = dict(os.environ, ASAN_OPTIONS='detect_leaks=0:abort_on_error=0', UBSAN_OPTIONS='print_stacktrace=1')
        r = subprocess.run([exe], capture_output=True, text=True, env=env, timeout=600)
        lines = [l for l in r.stdout.splitlines() if l.startswith(('BAD', 'WARN', 'INFO', '  hint'))]
        if tag == '-O2':
            report += lines
        else:
            report += [l for l in lines if l.startswith(('BAD', '  hint'))]
        if r.returncode != 0 or 'RESULT ok' not in r.stdout:
            ok = False
            if tag == 'asan' and r.stderr.strip():
                err = [l for l in r.stderr.splitlines() if 'ERROR' in l or 'runtime error' in l or 'SUMMARY' in l
                       or l.strip().startswith('#')][:12]
                report.append('BAD stress asan: memory / UB error (st %d B, ext %d B exactly as declared):'
                              % (info['st_bytes'], info['ext_bytes']))
                report += ['   ' + l for l in err]
    seen = []
    for l in report:
        if l not in seen:
            seen.append(l)
    for l in seen:
        print(l)
    print('stress (LFO / jumps / dirty ext / re-init / +-8 FS / bypass / tail%s): %s'
          % (', ASan+UBSan' if asan else '', 'ok' if ok else 'FAIL'))
    return ok


# ---------------------------------------------------------------------------------------------- .sfx container
def unicorn_python():
    """an interpreter that has unicorn (the system one on the build host; the SDK's own may not)"""
    for cand in ('/usr/bin/python3', sys.executable):
        if subprocess.run([cand, '-c', 'import unicorn'], capture_output=True).returncode == 0:
            return cand
    return None


def mini_cost(path):
    """the module's CPU per Mini block, measured in the M7 emulator (harness/m7_sim.py measure_cost) -> dict"""
    py = unicorn_python()
    if not py:
        raise Fail('the Mini cost is measured in the Unicorn M7 emulator, and no python here has unicorn: install it '
                   'or pack with --no-cost (cost 0 = the pedal budgets the generic module figure)', code=2)
    r = subprocess.run([py, os.path.join(HERE, 'harness', 'm7_sim.py'), path, '--cost', '--json'],
                       capture_output=True, text=True)
    if r.returncode:
        raise Fail('cost measurement in the M7 emulator failed:\n' + (r.stdout + r.stderr).strip()[-800:])
    return json.loads(r.stdout.strip().splitlines()[-1])


def pack_sfx(mod, outdir, out=None, arch_name='mini', cost=True):
    """Build for the target and wrap code+rodata into a .sfx v1 container (arch in the header). cost: measure the CPU
    per block in the M7 emulator and store it (the Mini UI budgets the chain with it; 0 = its generic figure)."""
    if arch_name != 'mini':
        raise Fail('only --target mini can be packed in this SDK build: arch 1 needs the SHARC reloc packer, and a '
                   'host container is not a thing (an x86 object is not position independent)')
    obj, warn = compile_to(mod, 'mini', outdir)
    check_rules(obj, 'mini', mod)
    info, _ = introspect(mod, outdir)
    refuse_early(mod, info, 'mini')
    name = info['name_c']
    secs = sections(obj)
    if '.text' not in secs:
        raise Fail('%s: no .text in the target object' % mod)

    def extract(sec, path):
        if sec not in secs:
            open(path, 'wb').close()
            return b''
        run([OBJCOPY, '-O', 'binary', '--only-section=' + sec, obj, path])
        return open(path, 'rb').read()

    code = extract('.text', os.path.join(outdir, name + '.text.bin'))
    code += b'\0' * (-len(code) % 4)
    rodata, at = b'', {'.text': 0}                  # section -> its offset from the code start in the blob
    align = {n: a for _, n, a in section_table(obj)}
    for sec in sorted(secs):
        if sec.startswith('.rodata'):
            rodata += b'\0' * (-len(rodata) % max(1, align.get(sec, 1)))   # cst8 / tables keep their alignment
            at[sec] = len(code) + len(rodata)
            rodata += extract(sec, os.path.join(outdir, name + sec + '.bin'))
    code = bytearray(code)
    for off, ty, sec, val in text_relocs(obj):      # check_rules let only PREL_OK pairs through
        s = at[sec] + val
        v = s + thm_movw_imm(code, off) - off
        thm_movw_put(code, off, v if ty == 'R_ARM_THM_MOVW_PREL_NC' else v >> 16)
    code = bytes(code)
    tbase = secs['.text']['addr']
    sym = {n: a for n, t, a in symbols(obj)}
    entries = []
    for e in ('init', 'ctl', 'proc'):
        a = sym.get('%s_%s' % (name, e))
        entries.append((a - tbase) if a is not None and tbase <= a < tbase + len(code) else 0xFFFFFFFF)
    if entries[2] == 0xFFFFFFFF:
        raise Fail('%s: process entry not found in .text' % mod)

    params = b''
    for p in info['params']:
        nm = p['name'].encode('ascii', 'replace')[:15]
        params += struct.pack('<fffHBB16s', p['lo'], p['hi'], p['def'], p['flags'], p['unit'], 0, nm)
    strings = info['name'].encode('ascii', 'replace') + b'\0'
    strings += info['tag'].encode('ascii', 'replace') + b'\0'
    strings += info['hint'].encode('ascii', 'replace') + b'\0'
    strings += b'\0' * (-len(strings) % 4)
    # the container promises 4-byte multiples (a loader in the field must not have to think about it); .rodata.str1.1
    # in particular is 1-byte aligned, so its length is arbitrary
    code += b'\0' * (-len(code) % 4)
    rodata += b'\0' * (-len(rodata) % 4)
    body = params + strings + code + rodata                 # nreloc = 0 for a PIC Mini blob
    mid = zlib.crc32(name.encode()) & 0xffffffff      # canonical id = crc32(module identifier)
    hdr = struct.pack(SFX_HDR_FMT,
                      SFX_MAGIC, FX_ABI, ARCH[arch_name], 0,               # magic, abi, arch, kind
                      mid, info['ver'], info['cat'], info['flags'] & 0xFF,  # id, ver, cat, flags (FXF_*)
                      len(info['params']), 0,                              # nparam, nreloc
                      len(code), len(rodata), info['st_bytes'], info['ext_bytes'],
                      0,                                                   # cost: filled in below
                      entries[0], entries[1], entries[2],
                      0,                                     # CRC is filled in below (it covers the header too)
                      info['tag'].encode('ascii', 'replace')[:7])
    hdr = hdr[:52] + struct.pack('<I', 0) + hdr[56:]
    blob = hdr + body
    blob = blob[:52] + struct.pack('<I', sfx_crc(blob)) + blob[56:]
    if len(blob) > 65536:
        raise Fail('%s: %d bytes > the 64 KB format limit' % (mod, len(blob)))
    lim = LIMITS['mini']
    if len(blob) > lim['container'] or len(code) > lim['code']:
        raise Fail('%s does not fit the Mini: container %d B (max %d), code %d B (max %d)'
                   % (mod, len(blob), lim['container'], len(code), lim['code']))
    out = out or os.path.join(outdir, name + '.sfx')
    with open(out, 'wb') as f:
        f.write(blob)
    info['cost_run'] = None
    if cost:                                                # measured on the finished container, then stored in it
        c = mini_cost(out)
        blob = blob[:36] + struct.pack('<I', c['cost']) + blob[40:52] + struct.pack('<I', 0) + blob[56:]
        blob = blob[:52] + struct.pack('<I', sfx_crc(blob)) + blob[56:]
        with open(out, 'wb') as f:
            f.write(blob)
        info['cost_run'] = c
    return out, info, obj, len(code), len(rodata)


def parse_sfx(path):
    d = open(path, 'rb').read()
    if len(d) < HDR:
        raise Fail('%s: shorter than a header' % path)
    f = dict(zip(SFX_FIELD_NAMES, struct.unpack(SFX_HDR_FMT, d[:HDR])))
    magic, abi, arch, kind, mid, ver, cat, flags, nparam, nreloc = (f['magic'], f['abi'], f['arch'], f['kind'],
                                                                   f['id'], f['ver'], f['cat'], f['flags'],
                                                                   f['nparam'], f['nreloc'])
    code_b, rod_b, st_b, ext_b, cost = f['code_bytes'], f['rodata_bytes'], f['st_bytes'], f['ext_bytes'], f['cost']
    e_init, e_ctl, e_proc, crc, tag = f['entry_init'], f['entry_ctl'], f['entry_proc'], f['crc'], f['tag']
    if magic != SFX_MAGIC:
        raise Fail('%s: bad magic %08x (not a .sfx)' % (path, magic))
    if nparam > FX_MAXP or nparam * 32 > len(d) - HDR:
        raise Fail('%s: invalid or truncated parameter table' % path)
    params = []
    off = HDR
    for _ in range(nparam):
        lo, hi, df, pfl, unit, nenum, nm = struct.unpack('<fffHBB16s', d[off:off + 32])
        params.append({'name': nm.split(b'\0')[0].decode('ascii', 'replace'), 'unit': unit,
                       'lo': lo, 'hi': hi, 'def': df, 'flags': pfl})
        off += 32
    body = d[HDR:]
    served = sfx_crc(d)
    return {'path': path, 'size': len(d), 'abi': abi, 'arch': arch, 'kind': kind, 'id': mid, 'ver': ver,
            'cat': cat, 'flags': flags, 'nparam': nparam, 'nreloc': nreloc, 'code_bytes': code_b,
            'rodata_bytes': rod_b, 'st_bytes': st_b, 'ext_bytes': ext_b, 'cost': cost,
            'entries': (e_init, e_ctl, e_proc), 'crc': crc, 'crc_ok': crc == served, 'tag': tag.split(b'\0')[0].decode('ascii', 'replace'),
            'params': params}


def check_sfx(path):
    spec = parse_sfx(path)
    errs = []
    if spec['abi'] != FX_ABI:
        errs.append('abi %d, this SDK writes %d' % (spec['abi'], FX_ABI))
    if spec['ver'] > 255:
        errs.append('module version %d exceeds the ABI 1 range 0..255' % spec['ver'])
    if spec['arch'] not in ARCH.values():
        errs.append('unknown arch %d' % spec['arch'])
    if not spec['crc_ok']:
        errs.append('CRC32 mismatch (file corrupt or truncated)')
    if spec['nparam'] > FX_MAXP:
        errs.append('%d params > FX_MAXP' % spec['nparam'])
    for p in spec['params']:
        if not all(math.isfinite(p[k]) for k in ('lo', 'def', 'hi')):
            errs.append('param "%s": lo/default/hi must be finite (%g, %g, %g)' % (p['name'], p['lo'], p['def'], p['hi']))
            continue
        if not p['lo'] <= p['def'] <= p['hi']:
            errs.append('param "%s": default %g outside [%g, %g]' % (p['name'], p['def'], p['lo'], p['hi']))
        if not p['lo'] < p['hi']:
            errs.append('param "%s": lo >= hi' % p['name'])
    if spec['arch'] == 1:       # Stomp body (sfx_pack.py / fx_loader.c): params, 8 B tag, code, data, 13 B refs, relocs
        d = open(path, 'rb').read()
        roff = HDR + spec['nparam'] * 32 + 8 + spec['code_bytes'] + spec['rodata_bytes']
        ckind = d[roff + 12] if roff + 13 <= len(d) else -1     # refs: code_ref, data_ref, desc_off (u32), code kind (u8)
        if ckind == 2:          # compressed VISA (16/32/48-bit parcels): the Stomp 2.0.0 installer refuses it (its size check assumes 6-byte words); needs the next Stomp release; --l1 packs it
            if spec['code_bytes'] == 0 or spec['code_bytes'] % 2:
                errs.append('code_bytes %d is not a positive multiple of 2 (compressed SHARC code)' % spec['code_bytes'])
        elif ckind in (0, 1):
            if spec['code_bytes'] == 0 or spec['code_bytes'] % 6:
                errs.append('code_bytes %d is not a positive multiple of 6 (SHARC words)' % spec['code_bytes'])
        else:
            errs.append('unknown code kind %d' % ckind)
        want = HDR + spec['nparam'] * 32 + 8 + spec['code_bytes'] + spec['rodata_bytes'] + 13 + spec['nreloc'] * 6
        if want != spec['size']:
            errs.append('size %d B, the header describes %d B' % (spec['size'], want))
    elif spec['arch'] == 2:
        if spec['code_bytes'] == 0 or spec['code_bytes'] % 4 or spec['rodata_bytes'] % 4:
            errs.append('Mini code must be nonempty; code and rodata must be multiples of 4')
        if spec['nreloc']:
            errs.append('Mini code must be position independent (no relocations)')
        if (spec['size'] > 65536 or
                HDR + spec['nparam'] * 32 + spec['code_bytes'] + spec['rodata_bytes'] > spec['size']):
            errs.append('section sizes exceed the Mini container bounds')
    for i, e in enumerate(spec['entries']):
        if e == 0xFFFFFFFF:
            if i == 2:
                errs.append('process entry is required')
        elif e >= spec['code_bytes'] or e & 1:
            errs.append('entry %d (%#x) outside the code block or unaligned' % (i, e))
    if spec['kind'] != 0:
        errs.append('kind %d: this SDK writes effects only (kind 0)' % spec['kind'])
    return spec, errs


def print_info(spec):
    print('%s  %d bytes' % (spec['path'], spec['size']))
    print('  abi %d  arch %d (%s)  kind %d  id %08x  ver %d  cat %s  tag %s'
          % (spec['abi'], spec['arch'], {1: 'SHARC ADSP-21573', 2: 'Cortex-M7'}.get(spec['arch'], '?'),
             spec['kind'], spec['id'], spec['ver'], CAT_NAME.get(spec['cat'], '?'), spec['tag']))
    print('  code %d B  %s %d B  state %d B  ext %d B  cost %s  relocs %d  crc %s'
          % (spec['code_bytes'], 'data' if spec['arch'] == 1 else 'rodata', spec['rodata_bytes'], spec['st_bytes'],
             spec['ext_bytes'], ('%d %s/block' % (spec['cost'], 'instr' if spec['arch'] == 2 else 'cycles')) if spec['cost'] else 'not measured',
             spec['nreloc'], 'ok' if spec['crc_ok'] else 'BAD'))
    print('  entries: init %s  ctl %s  proc %s'
          % tuple(['-' if e == 0xFFFFFFFF else '%#x' % e for e in spec['entries']]))
    print('  params:')
    for i, p in enumerate(spec['params']):
        fl = []
        if p['flags'] & 32: fl.append('ramp')
        if p['flags'] & 8: fl.append('bool')
        if p['flags'] & 16: fl.append('enum')
        if p['flags'] & 64: fl.append('hidden')
        if p['flags'] & 128: fl.append('tempo')
        curved = 'log' if p['flags'] & 2 else 'lin'
        print('    %2d %-15s %-5s %10g .. %-10g def %-10g %s %s'
              % (i, p['name'], UNIT_NAME.get(p['unit'], '?'), p['lo'], p['hi'], p['def'], curved, ' '.join(fl)))


# ---------------------------------------------------------------------------------------------- registry glue
def registry_glue(info, mod):
    """The two edits a module needs to become part of the Mini 2.1 static registry."""
    import math
    name = info['name_c']
    up = name.upper()
    params = info['params']
    enum = up if up not in MINI_TAKEN_ENUM else up + '_FX'
    out = ['/* ---- generated by `fxsdk.py build %s --target mini --emit-registry` ---- */' % os.path.basename(mod)]
    if name in MINI_TAKEN_ID:
        out.append('/* WARNING: the identifier "%s" is already used by the Mini registry (fx/basic.c) and it is the C '
                   'symbol prefix of a module: rename yours (mydrive.c -> my_drive_proc ...) before adding it. */' % name)
    out.append('/* 1. copy the source to  tool/custom/engine/fx/%s.c */' % name)
    out.append('/* 2. fx_list.h: one row, id = the next free one (then bump M_COUNT in engine.h) */')
    out.append('FX( 28, %s, %s, "%s", "%s", %s, 0x7cc46a, %s_P, %d, %d, 0, "%s")'
               % (enum, name, info['name'], info['tag'], MINI_CAT.get(info['cat'], 'CAT_UTIL'), up,
                  info['st_bytes'] if info['st_bytes'] > 48 else 0, info['ext_bytes'],
                  info['hint'].replace('"', "'")))
    out.append('/*    enum %s: M_%s becomes the wire id (the names in use: %s) */'
               % (enum, enum, ', '.join('M_' + e for e in sorted(MINI_TAKEN_ENUM))))
    out.append('/* 3. engine.h: the param table; "def" is the normalised 0..1 position the UI stores */')
    out.append('enum { %s };' % ', '.join('P_%s_%s' % (up, re.sub(r'\W', '_', p['name']).upper()) for p in params))
    rows = []
    for p in params:
        curve = 'C_ENUM' if p['flags'] & 16 else ('C_LOG' if p['flags'] & 2 else 'C_LIN')
        lo, hi, df = p['lo'], p['hi'], p['def']
        if curve == 'C_LOG' and lo > 0 and hi > lo and df > 0:
            pos = math.log(df / lo) / math.log(hi / lo)
        elif hi > lo:
            pos = (df - lo) / (hi - lo)
        else:
            pos = 0.0
        fl = (1 if p['flags'] & 32 else 0) | (2 if p['flags'] & 128 else 0) | (8 if p['flags'] & 64 else 0)
        rows.append('    {"%s", "%s", %g, %g, %.6ff, %s, 0, %d},'
                    % (p['name'], UNIT_NAME.get(p['unit'], ''), lo, hi, pos, curve, fl))
    out.append('static const param_desc_t %s_P[] = {' % up)
    out += rows
    out.append('};')
    out.append('/* 4. gates: tool/custom/engine/build.py, then  clang -O2 tool/custom/engine/test_fx.c -lm && ./a.out  '
               '(test_fx.c prints the hash of a new model: add it to fx/golden.txt with --bless) */')
    return '\n'.join(out)


# fxsdk.py new --template: file, C prefix to rename, long name, 3-letter tag. delay / filter use a prefix no comment
# word collides with (tpldly / tplflt); gain renames the word "gain" (its comments read naturally either way).
TEMPLATES = {
    'gain': (TEMPLATE, 'gain', 'Gain', 'GAN'),
    'delay': (os.path.join(HERE, 'template', 'delay.c'), 'tpldly', 'ModEcho', 'ECH'),
    'filter': (os.path.join(HERE, 'template', 'filter.c'), 'tplflt', 'Filter', 'FLT'),
}


def cmd_new(a):
    d = a.dir or os.getcwd()
    os.makedirs(d, exist_ok=True)
    src = os.path.basename(a.name if a.name.endswith('.c') else a.name + '.c')
    ident = re.sub(r'\W', '_', os.path.splitext(src)[0])
    if not re.match(r'^[A-Za-z_]\w*$', ident):
        raise Fail('%r is not a usable C identifier' % a.name)
    tfile, tid, tlong, ttag = TEMPLATES[a.template]
    text = open(tfile).read()
    text = re.sub(r'\b%s(?=_)' % tid, ident, text)
    text = re.sub(r'\b%s\b' % tid, ident, text)
    text = re.sub(r'\b%s_' % tid.upper(), ident.upper() + '_', text)
    text = text.replace('"%s"' % tlong, '"%s"' % ident.capitalize()).replace('"%s"' % ttag, '"%s"' % ident[:3].upper())
    path = os.path.join(d, src)
    if os.path.exists(path):
        raise Fail('%s already exists' % path)
    open(path, 'w').write(text)
    print('created %s' % path)
    print('next: fxsdk.py build %s --target mini' % os.path.relpath(path))


def stomp_mod():
    try:
        import stomp
    except ImportError as e:
        raise Fail('stomp.py is missing from this SDK: %s' % e)
    stomp.CLANG = CLANG
    return stomp


def stomp_call(fn, *args, **kw):
    st = stomp_mod()
    try:
        return fn(st)(*args, **kw)
    except st.Fail as e:
        raise Fail(str(e))


def refuse_early(mod, info, target):
    """what the pedal would refuse (state / ext over its limit) stops pack BEFORE a container is written: a refused
    .sfx left in out/ next to a non-zero exit could still be installed by hand (test_limits.py, 2026-11-24)"""
    hard = [w for w in target_warnings(info, target) if w.startswith('REFUSED')]
    if hard:
        raise Fail('%s:\n  - %s' % (mod, '\n  - '.join(hard)))


def drop_refused(path, errs):
    """a container that failed its own check is removed, not left to be installed"""
    if errs:
        try:
            os.remove(path)
        except OSError:
            pass
        raise Fail('the container failed its own check (removed %s):\n  - %s' % (path, '\n  - '.join(errs)))


def stomp_pack(mod, outdir, out=None, cost=False):
    """host rules + introspection first (the same gate as the Mini), then the Stomp container"""
    obj, _ = compile_to(mod, 'mini', outdir)
    check_rules(obj, 'stomp', mod)
    info, _ = introspect(mod, outdir)
    refuse_early(mod, info, 'stomp')
    c = 0
    if cost:
        c = stomp_call(lambda st: st.emu_test, mod, info, outdir)['cost']
    path, blob, d = stomp_call(lambda st: st.pack, mod, info, outdir, out=out, cost=c)
    hard = [w for w in target_warnings(info, 'stomp') if w.startswith('REFUSED')]
    if hard:
        raise Fail('%s:\n  - %s' % (mod, '\n  - '.join(hard)))
    return path, blob, d, info


def cmd_loadtest(a):
    need_target(a.target)
    if a.target == 'stomp':
        outdir = a.out or os.path.join(os.getcwd(), 'out')
        path, blob, d, info = stomp_pack(a.mod, outdir)
        print('container: %s (%d bytes, code %d, data %d, %d relocations)' % (path, len(blob), d['code'], d['data'],
                                                                             d['relocs']), flush=True)
        ok, lines = stomp_call(lambda st: st.loadtest, path, d['tu'])
        print('\n'.join('  ' + l for l in lines))
        print('RESULT %s' % ('ok' if ok else 'FAIL'))
        return 0 if ok else 1
    """Mini: pack, then run loader/fx_loader.c on the target ISA under Unicorn: it validates the container, places its
    code, executes it, and the output must equal the statically compiled module's. Stomp: above."""
    outdir = a.out or os.path.join(os.getcwd(), 'out')
    sfx, info, obj, code, rod = pack_sfx(a.mod, outdir)
    print('container: %s (%d bytes, code %d, rodata %d)' % (sfx, os.path.getsize(sfx), code, rod), flush=True)
    py = a.python
    if not py:
        for cand in ('/usr/bin/python3', sys.executable):
            r = subprocess.run([cand, '-c', 'import unicorn'], capture_output=True)
            if r.returncode == 0:
                py = cand
                break
    if not py:
        raise Fail('loadtest needs the Unicorn emulator: pip install unicorn (and a python that can import it)')
    cmd = [py, os.path.join(HERE, 'harness', 'm7_load.py'), '--mod', os.path.abspath(a.mod), '--sfx', sfx]
    r = subprocess.run(cmd)
    return 0 if r.returncode == 0 else 1


def cmd_build(a):
    need_target(a.target)
    outdir = a.out or os.path.join(os.getcwd(), 'out')
    if a.target == 'stomp':
        path, blob, d, info = stomp_pack(a.mod, outdir)
        print('%s  (%s, target stomp)' % (info['name'], a.mod))
        print('  state %d B (+%d B channel scratch = %d B arena)  ext %d B  params %d  cat %s'
              % (info['st_bytes'], d['l1'] - info['st_bytes'] if d['l1'] > info['st_bytes'] else 0, d['l1'],
                 info['ext_bytes'], len(info['params']), CAT_NAME.get(info['cat'], '?')))
        print('  code %d B  data %d B  %d relocations  container %d of %d B'
              % (d['code'], d['data'], d['relocs'], len(blob), stomp_mod().MAX_CONTAINER))
        if len(blob) > stomp_mod().OLD_CONTAINER:
            print('  note: over %d B - needs Stomp 2.x firmware with 16 KB module slots' % stomp_mod().OLD_CONTAINER)
        for w in target_warnings(info, 'stomp'):
            print('  ' + w)
        print(manifest_note(a.mod, info, False))
        print('  cost: `fxsdk.py test --target stomp` measures it on the SHARC emulator')
        return 0
    obj, warn = compile_to(a.mod, a.target, outdir)
    check_rules(obj, a.target, a.mod)
    info, _ = introspect(a.mod, outdir)
    if warn:
        print(warn)
    secs = sections(obj)
    print('%s  (%s, target %s)' % (info['name'], a.mod, a.target))
    print('  state %d B%s  ext %d B  params %d  cat %s'
          % (info['st_bytes'], '',
             info['ext_bytes'], len(info['params']), CAT_NAME.get(info['cat'], '?')))
    if a.target == 'mini':
        roi = [s for s in secs if s.startswith('.rodata')]
        code = secs.get('.text', {}).get('size', 0)
        rod = sum(secs[s]['size'] for s in roi)
        print('  code %d B  rodata %d B  object %s' % (code, rod, obj))
    for w in target_warnings(info, a.target):
        print('  ' + w)
    print(manifest_note(a.mod, info, False))
    print('  cost: measured by `fxsdk.py pack --target mini` (M7 emulator) and stored in the container')
    if a.emit_registry:
        print()
        print(registry_glue(info, a.mod))


def target_warnings(info, target):
    """what a pedal will refuse or limit, said at build time instead of at install"""
    lim, out = LIMITS.get(target), []
    if not lim:
        return out
    pedal = {'mini': 'the Mini 2.2', 'stomp': 'the Stomp'}[target]
    if info['st_bytes'] > lim['state']:
        out.append('REFUSED on %s: state %d B > %d B a loaded module may use' % (pedal, info['st_bytes'], lim['state']))
    if info['ext_bytes'] > lim['ext']:
        out.append('REFUSED on %s: ext %d B > %d B%s' % (pedal, info['ext_bytes'], lim['ext'],
                   ''))
    if len(info['params']) > lim['knobs']:
        out.append('note: %s reaches only the first %d params from its knobs; the rest stay at their defaults'
                   % (pedal, lim['knobs']))
    return out


def cmd_test(a):
    if a.target != 'host':
        need_target(a.target)
    outdir = a.out or os.path.join(os.getcwd(), 'out')
    ok, cases, info = host_test(a.mod, outdir, bless=a.bless, golden=a.golden)
    if not a.no_stress:
        ok = stress_test(a.mod, outdir, info) and ok
    print(manifest_note(a.mod, info, False))
    if a.target == 'stomp':
        print('stomp: the Stomp model -O2 / -O0%s ...' % (' / SHARC emulator' if stomp_mod().have_toolchain() else ''), flush=True)
        r = stomp_call(lambda st: st.emu_test, a.mod, info, outdir)
        st_ok = r['same_o0'] and r['same_emu'] is not False and r['finite']
        emu = {None: 'not here (needs the Stomp toolchain; the build service checks it)', True: 'yes', False: 'NO'}
        print('stomp model: bit-exact -O2 == -O0: %s, finite: %s, peak %.3f'
              % ('yes' if r['same_o0'] else 'NO', 'yes' if r['finite'] else 'NO', r['peak']))
        print('stomp: SHARC emulator == the model: %s' % emu[r['same_emu']])
        if r['cost'] is not None:
            print('stomp: cost %d cycles/block = %.1f %% of the DSP (code in %s)'
                  % (r['cost'], 100.0 * r['cost'] / stomp_mod().BLOCK_CYCLES,
                     'L1, as a Stomp 2.1 module runs' if os.environ.get('FXSDK_STOMP_L1') else 'L2, a Stomp 2.0.x slot'))
        if r['same_emu'] is False:
            print('  the SHARC differs from the model: a float `/` somewhere? use fx_div(a, b) (README, rules)')
        ok = ok and st_ok
    print()
    print('%s: %s (%d cases)' % (info['name'], 'PASS' if ok else 'FAIL', len(cases)))
    return 0 if ok else 1


def cmd_pack(a):
    need_target(a.target)
    outdir = a.out or os.path.join(os.getcwd(), 'out')
    # Gate the pinned API before either packer can overwrite the last usable container.
    info, _ = introspect(a.mod, outdir)
    manifest_note(a.mod, info, True)
    if a.target == 'stomp':
        path, blob, d, info = stomp_pack(a.mod, outdir, out=a.o, cost=not a.no_cost)
        cost = struct.unpack_from('<I', blob, 36)[0]
        print('packed %s  (%d bytes: code %d, data %d, %d relocations, %d params, arena %d B, cost %s)'
              % (path, len(blob), d['code'], d['data'], d['relocs'], len(info['params']), d['l1'],
                 '%.1f %%' % (100.0 * cost / stomp_mod().BLOCK_CYCLES) if cost else 'not measured'))
        if d.get('rt'):
            print('note: integer / or %% in this module (%s, built into it): the SHARC has no divide instruction, '
                  'each one costs ~1 %% of the DSP - fine once per block, ~30 %% inside a per-sample loop. Keep them '
                  'out of the sample loop (count with a wrapping counter, or use float math).' % ', '.join(d['rt']))
        spec, errs = check_sfx(path)
        drop_refused(path, errs)
        print('check: ok')
        return 0
    path, info, obj, code, rod = pack_sfx(a.mod, outdir, out=a.o, arch_name=a.target, cost=not a.no_cost)
    c = info.get('cost_run')
    if c:
        print('mini cost: worst block %d instr (+13 x div) + engine %d, x 1.15 -> %d = %.2f %% of the block; init block '
              '%d (M7 emulator, not a pedal measurement)' % (c['run'], c['wrap'], c['cost'], c['pct'], c['first']))
    hard = [w for w in target_warnings(info, a.target) if w.startswith('REFUSED')]
    if hard:
        raise Fail('%s:\n  - %s' % (a.mod, '\n  - '.join(hard)))
    spec, errs = check_sfx(path)
    print('packed %s  (%d bytes: code %d, rodata %d, %d params, state %d B)'
          % (path, spec['size'], code, rod, spec['nparam'], spec['st_bytes']))
    drop_refused(path, errs)
    print('check: ok %s' % catalog_note(spec))


def catalog_note(spec):
    if not os.path.exists(CATALOG):
        return ''
    ids = {m.get('id') for m in json.load(open(CATALOG)).get('modules', [])}
    return '' if '%08x' % spec['id'] in ids else '(note: not in catalog.json - run `fxsdk.py catalog <mod.c>`)'


def cmd_info(a):
    print_info(parse_sfx(a.file))
    return 0


def cmd_check(a):
    spec, errs = check_sfx(a.file)
    if errs:
        print_info(spec)
        raise Fail('%s is refused:\n  - %s' % (a.file, '\n  - '.join(errs)))
    print('%s: ok (abi %d, arch %d, %d params, code %d B, crc ok)'
          % (a.file, spec['abi'], spec['arch'], spec['nparam'], spec['code_bytes']))
    return 0


# ---------------------------------------------------------------------------------------------- API manifest
# The manifest pins what a preset / host relies on: the module id, the parameter count and order, each param's name,
# flags and range. A build that changes any of those without bumping `ver` is refused. Append-only, as fx_list.h says.


def manifest_path(mod):
    return os.path.splitext(mod)[0] + '.api.json'


def module_id(info):
    return '0x%08x' % (zlib.crc32(info['name_c'].encode()) & 0xffffffff)   # same as pack_sfx's `mid`


def manifest_of(info):
    return {'id': module_id(info), 'name': info['name'], 'ver': info['ver'], 'nparam': len(info['params']),
            'params': [{'name': p['name'], 'unit': p['unit'], 'flags': p['flags'],
                        'lo': round(p['lo'], 6), 'hi': round(p['hi'], 6)} for p in info['params']]}


def manifest_diff(mod, info):
    """Contract breaks against MOD.api.json. None = no manifest (nothing pinned yet)."""
    path = manifest_path(mod)
    if not os.path.exists(path):
        return None
    old = json.load(open(path))
    new = manifest_of(info)
    errs = []
    if old.get('id') != new['id']:
        errs.append('id %s -> %s: the module name changed (the id is crc32 of the name)' % (old.get('id'), new['id']))
    bumped = new['ver'] > old.get('ver', 0)
    oldn, newn = old.get('nparam', len(old.get('params', []))), new['nparam']
    if newn < oldn:
        errs.append('param count %s -> %s: a shipped param cannot be removed (append only)' % (oldn, newn))
    elif newn > oldn and not bumped:
        errs.append('param count %s -> %s: appending params needs a version bump' % (oldn, newn))
    if old.get('ver', 0) > new['ver']:
        errs.append('version %d -> %d: a version cannot go backwards' % (old.get('ver', 0), new['ver']))
    # Presets store module id + param index + value: a shipped param keeps its index, range, curve and unit
    # forever, whatever the version. A version bump only allows new params at the end (and renames).
    for k, (a, b) in enumerate(zip(old.get('params', []), new['params'])):
        if a['name'] != b['name'] and not bumped:
            errs.append('param %d renamed %r -> %r: bump the version' % (k, a['name'], b['name']))
        if a['flags'] != b['flags']:
            errs.append('param %d flags %#x -> %#x: saved presets would be read with another curve/type; '
                        'add a new param at the end instead' % (k, a['flags'], b['flags']))
        if a['unit'] != b['unit']:
            errs.append('param %d unit %d -> %d: add a new param at the end instead' % (k, a['unit'], b['unit']))
        if abs(a['lo'] - b['lo']) > 1e-6 or abs(a['hi'] - b['hi']) > 1e-6:
            errs.append('param %d range %g..%g -> %g..%g: saved presets would mean other values; '
                        'add a new param at the end instead' % (k, a['lo'], a['hi'], b['lo'], b['hi']))
    return errs


def manifest_note(mod, info, hard):
    """Warn in build/test; refuse in pack. A module without a manifest is not gated (it can be added later)."""
    errs = manifest_diff(mod, info)
    if errs is None:
        return '  API: no %s yet - run `fxsdk.py api %s` to pin it' % (os.path.basename(manifest_path(mod)), mod)
    old = json.load(open(manifest_path(mod)))
    if not errs and old.get('ver') != info['ver']:
        return '  API: %s is stale (ver %s -> %d); run `fxsdk.py api %s` to pin the new version' % (
            os.path.basename(manifest_path(mod)), old.get('ver'), info['ver'], mod)
    if not errs:
        return '  API: %s matches %s' % (os.path.basename(manifest_path(mod)), mod)
    msg = '  API: %s breaks the pinned contract (%s):\n    - %s' % (mod, os.path.basename(manifest_path(mod)),
                                                                   '\n    - '.join(errs))
    if hard:
        raise Fail(msg.strip())
    return msg


def cmd_api(a):
    outdir = a.out or os.path.join(os.getcwd(), 'out')
    info, _ = introspect(a.mod, outdir)
    m = manifest_of(info)
    if a.o == '-':
        print(json.dumps(m, indent=2, sort_keys=True))
        return 0
    path = a.o or manifest_path(a.mod)
    with open(path, 'w') as f:
        json.dump(m, f, indent=2, sort_keys=True)
        f.write('\n')
    print('wrote %s (id %s, ver %d, %d params)' % (path, m['id'], m['ver'], m['nparam']))
    return 0


def catalog_entry(info, src):
    """one source module; per-pedal cost and containers come from the build service (its report), not from here"""
    name = info['name_c']
    return {'id': '%08x' % (zlib.crc32(name.encode()) & 0xffffffff), 'module': name, 'name': info['name'],
            'tag': info['tag'], 'hint': info['hint'], 'cat': CAT_NAME.get(info['cat'], '?'), 'ver': info['ver'],
            'abi': FX_ABI, 'arch': [1, 2], 'params': len(info['params']), 'state_bytes': info['st_bytes'],
            'ext_bytes': info['ext_bytes'], 'src': src}


def cmd_catalog(a):
    outdir = a.out or os.path.join(os.getcwd(), 'out')
    cat = {'sdk': {'abi': FX_ABI, 'licence': 'MIT', 'arch': {'1': 'SHARC ADSP-21573', '2': 'Cortex-M7'}},
           'modules': []}
    if os.path.exists(CATALOG):
        cat = json.load(open(CATALOG))
        cat.setdefault('sdk', {'abi': FX_ABI, 'licence': 'MIT', 'arch': {'1': 'SHARC ADSP-21573', '2': 'Cortex-M7'}})
        cat.setdefault('modules', [])
    by_mod = {m['module']: m for m in cat['modules'] if 'module' in m}
    for mod in a.mod:
        info, _ = introspect(mod, outdir)
        e = catalog_entry(info, os.path.relpath(os.path.abspath(mod), HERE).replace(os.sep, '/'))
        by_mod[e['module']] = e
        print('catalog: %s -> %s (%s)' % (e['module'], e['id'], e['name']))
    cat['modules'] = sorted(by_mod.values(), key=lambda m: m['module'])
    with open(CATALOG, 'w') as f:
        json.dump(cat, f, indent=2, sort_keys=True)
        f.write('\n')
    print('wrote %s (%d modules)' % (CATALOG, len(cat['modules'])))


def cmd_submit(a):
    """send the source to the build service, wait for the report, fetch the containers that passed"""
    import urllib.request, urllib.error, time
    src = open(a.mod, encoding='utf-8').read()

    def call(url, data=None):
        req = urllib.request.Request(url, data=data, headers={'Content-Type': 'text/plain; charset=utf-8',
                                                              'User-Agent': 'fxsdk/%d' % FX_ABI})
        for attempt in range(4):                       # a restarting service: retry (the same source = the same job)
            try:
                with urllib.request.urlopen(req, timeout=60) as r:
                    return r.status, r.read()
            except urllib.error.HTTPError as e:
                return e.code, e.read()
            except (urllib.error.URLError, OSError) as e:
                if attempt == 3:
                    raise Fail('cannot reach the build service %s: %s' % (SERVICE, e), 2)
                time.sleep(2 + 3 * attempt)
    code, body = call(SERVICE, src.encode('utf-8'))
    try:
        j = json.loads(body)
    except ValueError:
        raise Fail('the build service answered %d without JSON' % code, 2)
    if code == 400:
        raise Fail('the service refuses this source before compiling:\n  - ' + '\n  - '.join(j.get('problems', [])))
    if code not in (200, 202):
        raise Fail('the build service: %s' % j.get('error', code), 2)
    jid = j['id']
    print('build %s: %s%s' % (jid, j['status'], ' (the same source was built before)' if j.get('same_source') else ''),
          flush=True)
    t0, last = time.time(), None
    while j.get('status') != 'done':
        if time.time() - t0 > a.wait:
            raise Fail('still %s after %d s: look again later with the id %s' % (j.get('status'), a.wait, jid), 2)
        time.sleep(3)
        code, body = call('%s/%s' % (SERVICE, jid))
        j = json.loads(body)
        now = j.get('status') + (' #%d' % j['position'] if j.get('position') else '')
        if now != last:
            print('  ' + now, flush=True)
            last = now
    rep = j['report']
    for st in rep.get('steps', []):
        mark = {True: 'ok', False: 'FAIL', None: '-'}[st.get('ok')]
        print('  %-4s %-15s %5.1f s' % (mark, st['step'], st.get('sec', 0)))
        if st.get('ok') is False:
            print('\n'.join('       ' + l for l in st.get('log', '').strip().splitlines()[-25:]))
    outdir = a.out or os.path.join(os.getcwd(), 'out')
    os.makedirs(outdir, exist_ok=True)
    name = re.sub(r'[^A-Za-z0-9_-]', '', os.path.splitext(os.path.basename(a.mod))[0]) or 'module'
    for tgt, t in sorted(rep.get('targets', {}).items()):
        if not t.get('ok'):
            print('%s: not built - %s' % (tgt, t.get('why', '')))
            continue
        code, blob = call('%s/%s/%s.sfx' % (SERVICE, jid, tgt))
        path = os.path.join(outdir, '%s.%s.sfx' % (name, tgt))
        if code != 200 or hashlib.sha256(blob).hexdigest() != t.get('sha256'):
            raise Fail('%s.sfx: the download does not match the report' % tgt, 2)
        with open(path, 'wb') as f:
            f.write(blob)
        spec, errs = check_sfx(path)
        print('%s: %s (%d bytes%s)%s' % (tgt, path, len(blob),
              ', %.1f %% of the DSP' % rep['stomp_cost']['percent'] if tgt == 'stomp' and rep.get('stomp_cost') else '',
              '' if not errs else ' - but it fails the local check: ' + '; '.join(errs)))
    print(rep.get('verdict', ''))
    return 0 if rep.get('ok') else 1


def main(argv):
    ap = argparse.ArgumentParser(prog='fxsdk.py', description='Dubshift FX SDK toolchain (ABI %d)' % FX_ABI)
    sub = ap.add_subparsers(dest='cmd', required=True)

    p = sub.add_parser('new', help='create a module from a template')
    p.add_argument('name')
    p.add_argument('--dir')
    p.add_argument('--template', default='gain', choices=sorted(TEMPLATES),
                   help='gain (default: the smallest module), delay (modulated echo, ext buffer), filter (resonant SVF)')
    p.set_defaults(f=cmd_new)

    for nm, fn, hlp in (('build', cmd_build, 'compile + module rules + sizes'),
                        ('test', cmd_test, 'host harness (bit-exact -O2 vs -O0, goldens)'),
                        ('pack', cmd_pack, 'pack a .sfx container')):
        p = sub.add_parser(nm, help=hlp)
        p.add_argument('mod')
        p.add_argument('--target', default='host' if nm == 'test' else 'mini',
                       choices=['host', 'mini', 'stomp'])
        p.add_argument('--out', help='output directory (default ./out)')
        p.add_argument('--l1', action='store_true',
                       help='stomp: fast L1 container (the default since Stomp 2.1: every Module slot; on 2.0.x Module 1 only)')
        p.add_argument('--l2', action='store_true',
                       help='stomp: L2 container for Stomp 2.0.x Module 1..4 (3-6x more DSP; on 2.1: Module 1..4 only)')
        if nm == 'build':
            p.add_argument('--emit-registry', action='store_true',
                           help='print the Mini fx_list.h / engine.h rows for this module')
        if nm == 'test':
            p.add_argument('--bless', action='store_true', help='rewrite the golden file')
            p.add_argument('--golden')
            p.add_argument('--no-stress', action='store_true', help='skip the stress harness (fx_stress.c)')
        if nm == 'pack':
            p.add_argument('-o', help='output .sfx path')
            p.add_argument('--no-cost', action='store_true',
                           help='skip the emulator cost measurement (cost 0 = the pedal budgets a generic figure)')
        p.set_defaults(f=fn)

    p = sub.add_parser('loadtest', help='pack a container and test the pedal\'s .sfx loader against it')
    p.add_argument('mod')
    p.add_argument('--target', default='mini', choices=['mini', 'stomp'])
    p.add_argument('--out')
    p.add_argument('--python', help='interpreter that can import unicorn (default: autodetect)')
    p.add_argument('--l1', action='store_true', help='stomp: the L1 container (default)')
    p.add_argument('--l2', action='store_true', help='stomp: the L2 container (Stomp 2.0.x)')
    p.set_defaults(f=cmd_loadtest)

    p = sub.add_parser('api', help='pin the module API (id, params, flags, ranges) into MOD.api.json')
    p.add_argument('mod')
    p.add_argument('-o', help='manifest path (default MOD.api.json next to the source; "-" = stdout)')
    p.add_argument('--out', help='build directory for the introspection object (default ./out)')
    p.set_defaults(f=cmd_api)

    p = sub.add_parser('catalog', help='add/refresh modules in catalog.json')
    p.add_argument('mod', nargs='+')
    p.add_argument('--out')
    p.set_defaults(f=cmd_catalog)

    p = sub.add_parser('submit', help='build on the Dubshift build service: checks + a .sfx for each pedal')
    p.add_argument('mod')
    p.add_argument('--out', help='where the .sfx files go (default ./out)')
    p.add_argument('--wait', type=int, default=900, help='seconds to wait for the report')
    p.set_defaults(f=cmd_submit)

    p = sub.add_parser('info', help='print a .sfx header and params')
    p.add_argument('file')
    p.set_defaults(f=cmd_info)
    p = sub.add_parser('check', help='validate a .sfx')
    p.add_argument('file')
    p.set_defaults(f=cmd_check)

    a = ap.parse_args(argv)
    if getattr(a, 'l1', False) and getattr(a, 'l2', False):
        raise SystemExit('fxsdk: --l1 and --l2 together')
    # read by stomp.py (l1()) at build, measure and pack time. Stomp 2.1: L1 by default (all 7 Module slots have an L1
    # window, one container fits each); --l2 for the 2.0.x L2 slots
    if getattr(a, 'l2', False):
        os.environ['FXSDK_STOMP_L1'] = ''
    elif getattr(a, 'l1', False) or 'FXSDK_STOMP_L1' not in os.environ:
        os.environ['FXSDK_STOMP_L1'] = '1'
    return a.f(a) or 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
