# Dubshift FX SDK (ABI 1)

Write an effect as one C file, test it on your computer without a pedal, and get a module for the **Ampero Mini**
and the **Ampero II Stomp** running Dubshift firmware. MIT licensed. Effects only.

For local tests, install Python 3 and `clang` with `llvm-nm` (any recent LLVM). You can test without a pedal.

Modules run on **Dubshift Stomp 2.1** or newer (7 fast Module slots; Stomp 2.0.x takes the `--l2` build) and on
**Dubshift Mini Groovebox 2.2** or newer.

```sh
./fxsdk.py new mydrive                  # copy the template into ./mydrive.c
./fxsdk.py new myecho --template delay  # or: a modulated echo (ext buffer, slewed time), --template filter
$EDITOR mydrive.c
./fxsdk.py test mydrive.c --bless       # first run: check it and record its sound (mydrive.golden)
./fxsdk.py test mydrive.c               # every run after: same checks, and the sound must not change by a bit
./fxsdk.py submit mydrive.c             # the build service: -> out/mydrive.mini.sfx, out/mydrive.stomp.sfx
```

Use the file for your pedal. The same C source builds for both targets, but their `.sfx` files are different.

## Install on Ampero Mini

1. Run [Dubshift Groovebox 2.2.0](https://dubshift.dev/groovebox#install) on your Mini. The release
   identifies itself as `2.2.0-ux3` on the pedal. Stock Hotone firmware and Dubshift Patch 1.x cannot load these effects.
2. Start the pedal normally, close the Hotone editor and connect over USB. In desktop Chrome or Edge,
   open the [effects library](https://dubshift.dev/library), connect the Mini, drop in `out/mydrive.mini.sfx` and click **Install**.
3. On the pedal, open **EXT → Chain**, tap **+** in an empty slot and choose your effect.
   Tap its body to edit it, tap its switch to bypass it or drag the top to move it among the nine slots.

For projects from 2.1, install **Mini Basics** from the library to restore Drive, Compressor, EQ, Chorus
and Tremolo. Keep a separate 2.1 copy before saving in 2.2. The [browser editor](https://dubshift.dev/editor/)
can also edit your chain over USB.

## What `test` checks (on your computer)

- **bit-exact `-O2` vs `-O0`**: the module does not depend on undefined behaviour;
- **always safe**: finite output for any input in ±8 FS and any param value - noise at 1.6 FS, all params at both
  extremes, 4 s of random jumps, mono tracks, block sizes 1..128, and the silence after (where denormals show up);
- **as a pedal runs it** (stress, no golden): every param under an LFO and a square wave, random block sizes and
  tempo, re-init mid-signal, `ext` full of NaN before `init` (the pedal does not clear it: you must), ±8 FS / DC,
  bypass, a 10 s tail - once at -O2 and once under ASan+UBSan with arenas of exactly the size you declared;
- **the golden**: after `--bless`, every later run must sound the same to the bit (`--bless` again after an intended
  change);
- the descriptor: names, ranges, units, flags, category.

`fxsdk.py api mydrive.c` pins the module's public face (id, params, ranges) into `mydrive.api.json`; after that
`test` warns when a change would break presets that use the module. `pack` refuses such a change before
writing the container, preserving any previous `.sfx` at the output path.

## The build service (`submit`)

The pedals' compilers are not part of this SDK; the Dubshift build service builds your source for both pedals and
runs the checks on each pedal's own processor:

1. the source alone: one file, only `fx.h` / `fxlib.h` / `fxmath.h` / `fxdrive.h`, no asm, pragmas, attributes or token pasting
   (`FX_INLINE` / `FX_NOINLINE` from `fx.h` cover what a module needs);
2. the module rules (below) on the compiled code: it calls nothing, keeps no global state, needs no load-time fixups;
3. everything `test` does, plus the Stomp: the SHARC build must equal the C model bit for bit, and its DSP cost is
   measured into the container;
4. per pedal: pack the `.sfx`, then load it with that pedal's own loader on an emulated processor (at two addresses:
   the output must be identical) - a pedal that refuses the module says why (e.g. too much memory for the Mini).

`submit` prints each step, the reason when one fails, and saves the `.sfx` files that passed, each checked against
the report's SHA-256. The same form is on https://dubshift.dev/developers. The service keeps your source and the
report for 90 days so a failed build can be looked into; it does not publish them.

## A module

```c
#include "fx.h"
#include "fxlib.h"                    /* optional building blocks */

enum { MY_GAIN, MY_MIX };             /* param ids = positions in PARAMS: append only, never renumber */

#define PARAMS(P) \
    P(MY_GAIN, "Gain", FX_U_DB,  -24.0f, 24.0f, 0.0f,  FX_LIN | FX_RAMP) \
    P(MY_MIX,  "Mix",  FX_U_PCT,   0.0f, 100.0f, 100.0f, FX_LIN | FX_RAMP)

typedef struct { float z; } my_st;     /* your state: lives in the arena the engine hands you */

static void my_proc(fx_ctx *c)
{
    my_st *s = FX_ST(my_st, c);
    (void)s;                                          /* the template keeps no state */
    for (int i = 0; i < c->n; i++) {                  /* c->n is 64 on the Mini, 32 on the Stomp */
        float gain = fx_exp2(FX_AT(c, MY_GAIN, i) * 0.16609640f);   /* dB -> linear, at frame i of the ramp */
        c->l[i] = fx_tanh(c->l[i] * gain);
        if (c->r) c->r[i] = fx_tanh(c->r[i] * gain);
    }
}

FX_MODULE(mydrive, "MyDrive", "MYD", FX_CAT_DRV, 1, "one knob drive", PARAMS, my_st, 0)
```

`FX_MODULE` (process only), `FX_MODULE_INIT` (+ `my_init`), `FX_MODULE_IC` (+ `my_init`, `my_ctl`).
`init` runs once before the first block and must be bounded (a pedal may call it on the audio path); `ctl` runs
only when a param moved (coefficient maths belongs there); `proc` runs per block and is the only one that must exist.
`examples/` has a tremolo, drives, EQs, an auto-wah, a tempo-synced delay and a tape echo, each with its golden.
`library/` has the effects we ship (amp heads, cabinets, drives, modulation, delays): read them as larger examples,
copy and change them freely (MIT).

### The rules

* **parameters** - at most 16 (`FX_MAXP`). `c->p[k]` is the value at the **end** of the block; `c->dp[k]` is the
  per-sample step for `FX_RAMP` params, so `FX_AT(c, k, i)` is the exact value at frame `i` and `FX_P0(c, k)` at
  frame 0. Ids are positions: a shipped param keeps its index, its min/max and its curve forever (presets store
  `module id + param index`). New params go at the end.
* **whole-number params** - `FX_INT` / `FX_ENUM` / `FX_BOOL` arrive whole from current firmware even under an LFO,
  but read them as `(int)(FX_P(c, k) + 0.5f)` (or `> 0.5f` for a switch) anyway, never compare with `==`.
* **audio in place** - `c->l` always exists, `c->r` may be `0` (mono track): check it. Loop `c->n`; never assume a
  block size.
* **state in the arenas** - no mutable globals, no file statics. `st` is zeroed before `init`; `ext` is a bigger
  arena (buffers of a few KB and up) that **you** clear in `init`.
* **freestanding** - no libm, no libc, no heap, no `double`, no calls to anything outside this SDK. `fxmath.h` has
  `fx_exp2`, `fx_log2`, `fx_tanh`, `fx_sin01`, `fx_lpc`, `fx_tc_ms`; `fxlib.h` has one-pole, biquad (RBJ), state
  variable filter, DC blocker and delay lines.
* **no struct copies** - `s->b = s->a;` for a filter struct becomes a `memcpy` call on the Stomp, and a module calls
  nothing: set or reset each one with its fxlib function, or copy field by field.
* **divide with `fx_div(a, b)`** - not `/`, unless the divisor is a constant power of two: the Stomp has no IEEE
  divide, so `/` gives it a slightly different result and its bit-exact check fails.
* **integer `/` and `%` work, but cost** - the SHARC has no divide instruction, so each one is a ~3000-cycle
  routine (built into your module automatically): ~1 % of the DSP once per block, ~30 % in a per-sample loop. Keep
  them out of the sample loop; a power-of-two divisor on an `unsigned` is a free shift/mask.
* **delays: use the cursor** - `fx_dcur` (fxlib) for echo taps, opened once per block on `c->ext`; on the Stomp it is
  the DSP's circular-buffer hardware (the delay example went 13 % -> 6 % of the DSP with it). Put each loop that uses
  one in an `FX_INLINE` function; change the tap with a crossfade (`examples/delay_sync.c`), keep `fx_dly_get`
  (interpolated) for chorus/flanger-style modulated reads.
* **big setup helpers: `FX_NOINLINE`** - a filter-design or dB function called from several places is one copy
  instead of one per call; keeps the code inside the slot window (the amp heads use it).
* **position independent** - no absolute addresses, no pointer constants in tables. `static const` tables of
  numbers are fine on both pedals (the Mini: `pack` resolves the code's PC-relative reads of them, since 2026-11-24).

### Limits worth knowing

| | Mini | Stomp |
|---|---|---|
| block | 64 frames | 32 frames |
| tempo (`c->spb`) | yes (0 if the pedal has no tempo: have a fallback) | yes |
| container | 16368 B including metadata | 16368 B (SHARC code: 2 / 4 / 6 B per instruction in L1) |
| loaded module memory | state <= 4016 B, ext <= 192 KB | state <= 16 KB, ext <= 256 KB |
| knobs reachable | first 8 params, with the module's own names, units and ranges | all 16 |
| cost | measured by the pedal | measured by the build service, in % of the DSP: SHARC emulator cycles x1.15 (L1: matched the pedal on the bench, Titan Fuzz 6 %; an L2 figure is scaled to the pedal, 23 %) |
| code runs from | tightly coupled RAM | L1, one cycle per instruction (Stomp 2.1: every Module slot; `--l2` packs for the L2 slots of 2.0.x, ~13 cycles per instruction) |

## Optional EXT graphs on Mini

Mini 2.2 draws a schematic curve from knob positions for effects with **one to five parameters**.
Effects with more parameters use the available space for controls. The first eight parameters are
accessible on the pedal. A custom effect without graph metadata still works.

For the delay template from the quick start, build the module and attach a graph before installing it.

```sh
./fxsdk.py submit myecho.c
python3 fxviz.py out/myecho.mini.sfx delay 2 1 0 -o out/myecho-viz.mini.sfx
./fxsdk.py check out/myecho-viz.mini.sfx
```

Install `myecho-viz.mini.sfx`. Indices start at zero and follow the order in your parameter table.
Here the delay graph reads Mix (2), Feedback (1) and Time (0). Run `python3 fxviz.py --help` for
the parameter order of each template. Choose a new output path each time. The tool preserves
the module ID and DSP bytes, checks the size limit and recalculates the CRC.

The optional eight-byte record sits after the three NUL-terminated strings and their four-byte
alignment padding, before the Mini PIC code. It contains ASCII `VIZ1`, one template byte
(0 compressor, 1 drive, 2 EQ, 3 chorus, 4 tremolo, 5 delay, 6 reverb) and three parameter
indices in role order. Unused indices are 255. Stomp modules do not use this record.

## `.sfx` v1 container

64-byte header, then param table, string block, reloc table, code, data. Little-endian. `fxsdk.py info F.sfx` prints
it; `fxsdk.py check F.sfx` validates it (magic, ABI, arch, CRC32, sizes, entries, param ranges) as a pedal would
before installing.

| off | type | field |
|---|---|---|
| 0 | u32 | magic `'SFX1'` |
| 4 | u16 | `abi` = 1 |
| 6 | u8 | `arch` (1 = Stomp, 2 = Mini, 0 = host build) |
| 7 | u8 | `kind` (0 = effect; other values are reserved) |
| 8 | u32 | module id = `crc32(module identifier)` - the identity presets use, the same on both pedals |
| 12 | u16 | module version 0..255; the high byte is reserved and must be zero in ABI 1 |
| 14 | u8 | category `FX_CAT_*` (`fx.h`) |
| 15 | u8 | flags |
| 16 | u16 | nparam |
| 18 | u16 | nreloc |
| 20 | u32 | code bytes |
| 24 | u32 | data bytes |
| 28 | u32 | state arena bytes |
| 32 | u32 | ext arena bytes |
| 36 | u32 | cost per block, emulator-measured by `pack` (Mini: instructions, Stomp: cycles; 0 = not measured) |
| 40/44/48 | u32 | entry `init` / `ctl` / `proc` (byte offsets in code, `0xFFFFFFFF` = absent) |
| 52 | u32 | CRC32 of the whole file except these four bytes |
| 56 | char[8] | short tag |

Param record (32 B): `f32 lo, f32 hi, f32 def, u16 flags, u8 unit, u8 reserved, char name[16]`. In ABI 1,
`FX_ENUM` uses the integer values in `lo..hi`; labels are not carried by the container. No signing: a `.sfx` from
anywhere either validates on the pedal or installs nothing.

## Layout

```
include/fx.h        the module API: ctx, params, flags, FX_MODULE
include/fxmath.h    the only math allowed (no libm)
include/fxlib.h     one-pole, biquad, SVF, DC blocker, delay lines
include/fxdrive.h   drive building blocks: 2x oversampling, ADAA shapers, clipping stages
template/gain.c     the skeleton `new` copies (default)
template/delay.c    `new --template delay`: modulated echo - ext buffer cleared in init, fx_slew on the time, fx_softclip in the loop
template/filter.c   `new --template filter`: LP / BP / HP on fx_svf, coefficients in ctl
examples/           small modules that show one technique each, with .golden and pinned .api.json
library/            the effects published on dubshift.dev/library: drives, fuzzes, amp heads, cabinets,
                    chorus / flanger / phaser / vibe, delays - full sources, each with .golden and .api.json
harness/            fx_host_test.c (the `test` harness), fx_stress.c (the stress pass)
targets/host/       the host build
tests/              the SDK's own tests
fxsdk.py            new | test | api | submit | info | check | catalog
catalog.json        the library: id, name, category, version, source file (`fxsdk.py catalog library/*.c`)
```

## Licence

MIT (see `LICENSE`). Modules you write are yours: put your own licence in your own file.
