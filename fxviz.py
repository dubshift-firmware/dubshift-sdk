"""Attach an optional schematic graph to an SDK-packed Mini effect."""
import argparse
from pathlib import Path
import struct

import fxsdk

# Stable wire IDs. Each template consumes normalized knob positions in role order.
TEMPLATES = {
    'compressor': (0, 'amount'),
    'drive': (1, 'gain'),
    'eq': (2, 'low mid high'),
    'chorus': (3, 'depth rate mix'),
    'tremolo': (4, 'depth rate square'),
    'delay': (5, 'mix feedback time'),
    'reverb': (6, 'mix decay'),
}


def attach(path, template, indices):
    spec, errors = fxsdk.check_sfx(path)
    if errors:
        raise ValueError(', '.join(errors))
    if spec['arch'] != 2 or spec['nreloc']:
        raise ValueError('requires a Mini PIC effect')
    kind, roles = TEMPLATES[template]
    if len(indices) != len(roles.split()):
        raise ValueError(f'{template} expects indices for {roles}')
    if any(i < 0 or i >= min(spec['nparam'], 8) for i in indices):
        raise ValueError('choose existing parameters in the first eight slots')
    data = Path(path).read_bytes()
    end = len(data) - spec['code_bytes'] - spec['rodata_bytes']
    pos = 64 + 32 * spec['nparam']
    for _ in range(3):
        pos = data.index(b'\0', pos, end) + 1
    start = (pos + 3) & ~3
    if start > end or any(data[pos:start]) or (end != start and
            (end - start != 8 or data[start:start+4] != b'VIZ1')):
        raise ValueError('unrecognized string extension')
    record = b'VIZ1' + bytes([kind, *indices]).ljust(4, b'\xff')
    blob = bytearray(data[:start] + record + data[end:])
    if len(blob) > fxsdk.LIMITS['mini']['container']:
        raise ValueError('graph would exceed the Mini container limit')
    struct.pack_into('<I', blob, 52, fxsdk.sfx_crc(blob))
    return blob


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__, epilog=' / '.join(
        f'{name} {roles}' for name, (_, roles) in TEMPLATES.items()))
    cli.add_argument('source', type=Path)
    cli.add_argument('template', choices=TEMPLATES)
    cli.add_argument('indices', type=int, nargs='+', help='zero-based parameter indices')
    cli.add_argument('-o', required=True, type=Path, help='new .sfx file')
    args = cli.parse_args()
    try:
        result = attach(args.source, args.template, args.indices)
        with args.o.open('xb') as out:
            out.write(result)
    except (ValueError, OSError, fxsdk.Fail) as exc:
        cli.error(str(exc))
