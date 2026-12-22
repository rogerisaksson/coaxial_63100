#!/usr/bin/env python3
"""The wire's map kept a protocol MINOR, and held: a MINOR only appends, a break moves the MAJOR.

    python -X utf8 tools/dev/wire_map.py --check        # 1 where the wire broke a kept map, or moved unnumbered
    python -X utf8 tools/dev/wire_map.py --write        # this tree's map kept as its MINOR's, and since.py laid
    python -X utf8 tools/dev/wire_map.py --of TREE      # another tree's map kept as its MINOR's (a commit's files)
    python -X utf8 tools/dev/wire_map.py --diff 2.19 2.36
    wire_map.staged_hits()                              # the pre-commit's rule

A map is what a host and a board must agree on, read off the C: every function code and device number of cmd.h,
every op by device and number with its name, the widths its handler reads and the widths it writes, and the
calibration record's parameters in the order of their ids. The rule (docs/PROTOCOL_VERSIONS.md): within a MAJOR
every code, device, op and parameter an older MINOR had keeps its number, name and widths; a newer MINOR appends
ops, parameters and fields at the end of a reply or a request. `since.py` says which MINOR each op came with.
"""
import argparse
import ast
import contextlib
import json
import os
import re
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST, REPO

#: The kept maps, a file a MINOR, and the table laid of them.
KEPT = os.path.join(HOST, 'tools', 'dev', 'wire_maps')
SINCE = os.path.join(HOST, 'coaxial', 'comm', 'since.py')
NOTICE = "Which protocol MINOR each op came with: written by host/tools/dev/wire_map.py, not by hand."
#: The paths whose change can move the wire: the rule runs on a commit that stages one.
WIRE = ('comms/', 'boot/', 'host/tools/dev/wire_maps/', 'host/tools/dev/wire_map.py', 'host/coaxial/comm/since.py',
        'host/coaxial/comm/protocol.py')
CODE = re.compile(r'^#define\s+CMD_([A-Z_]+)\s+0x([0-9A-Fa-f]{2})U', re.M)
DEVICE = re.compile(r'^#define\s+DEVICE_([A-Z_]+)\s+(\d+)U', re.M)
OP = re.compile(r'^#define\s+([A-Z]+)_OP_([A-Z0-9_]+)\s+(\d+)U', re.M)
PROTO = re.compile(r'^#define\s+CMD_PROTO_(MAJOR|MINOR)\s+(\d+)U', re.M)
FIRMWARE = re.compile(r'^#define\s+FW_VERSION_STRING\s+"([\d.]+)"', re.M)
RECORD = re.compile(r'^#define\s+CAL_VERSION\s+(\d+)U', re.M)
#: Where the calibration record's version is defined, where the protocol's number is, and the host's mirror of the
#: record's parameters.
RECORD_IN = 'board/src/board_cal.c'
NUMBERED_IN = 'comms/inc/cmd.h'
MIRROR = 'host/coaxial/comm/protocol.py'
#: A kept map's file, by its protocol.
MAP_NAME = '%d.%d.json'
#: From this protocol on a new MINOR's firmware version is newer than the MINOR's before: earlier MINORs shared one.
FIRMWARE_MOVES_FROM = [2, 36]


@contextlib.contextmanager
def _kit(root):
    """The suites' reader of the C (tests/structure_kit.py) reading `root`'s tree."""
    tests = os.path.join(HOST, 'tests')
    if tests not in sys.path:
        sys.path.insert(0, tests)
    import structure_kit as kit
    was, kit.REPO = kit.REPO, root
    try:
        yield kit
    finally:
        kit.REPO = was


def _headers(root):
    texts = []
    for folder in ('comms/inc', 'boot/inc'):
        path = os.path.join(root, *folder.split('/'))
        for name in sorted(os.listdir(path)) if os.path.isdir(path) else ():
            if name.endswith('.h'):
                with open(os.path.join(path, name), encoding='utf-8') as handle:
                    texts.append(handle.read())
    return '\n'.join(texts)


def _flat(shape):
    """A shape of the reader's as JSON holds it: lists all the way down."""
    return [_flat(part) if isinstance(part, (tuple, list)) else part for part in shape]


def _ops(root, names):
    """{'DEVICE.number': {'name', 'shapes': [[reads, writes], ...]}} off `root`'s dispatch tables."""
    found = {}
    with _kit(root) as kit:
        for rel in kit.command_files():
            with open(os.path.join(root, *rel.split('/')), encoding='utf-8') as handle:
                own = re.sub(r'/\*.*?\*/', ' ', handle.read(), flags=re.S)
            text = kit.c_source(rel)
            defines = kit.c_defines(text)
            for prefix, op, handler, first in kit.DISPATCH.findall(own):
                number = names.get((prefix, op))
                if number is None:
                    continue
                reads = kit.c_reads(text, handler, defines) if first == 'in' else []
                body = kit.c_function(text, handler)
                writes = kit.c_writes_in(text, body, defines) if body is not None else []
                both = None if body is not None else re.search(
                    r'^static\s+\w+\s+%s\s*\(\s*rd_t\s*\*\s*in\s*,\s*wr_t\s*\*\s*out' % re.escape(handler), text, re.M)
                if both is not None:         # a handler that reads and writes: its writes off the `in, out` form
                    writes = kit.c_writes_in(text, text[text.index('{', both.end()):], defines)
                row = found.setdefault('%s.%d' % (prefix, number), {'name': op, 'shapes': []})
                shape = [_flat(reads), _flat(writes)]
                if shape not in row['shapes']:
                    row['shapes'].append(shape)
    return found


def _cal(root):
    """The record's parameters in the order of their ids, off `root`'s host mirror (protocol.CAL_PARAMS)."""
    path = os.path.join(root, *MIRROR.split('/'))
    if not os.path.exists(path):
        return []
    with open(path, encoding='utf-8') as handle:
        tree = ast.parse(handle.read())
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'CAL_PARAMS':
            return list(ast.literal_eval(node.value))
    return []


def _record(root):
    """The calibration record's version `root` defines, 0 where its file is not there."""
    path = os.path.join(root, *RECORD_IN.split('/'))
    if not os.path.exists(path):
        return 0
    with open(path, encoding='utf-8') as handle:
        return int((RECORD.findall(handle.read()) or ['0'])[0])


def laid(root=REPO) -> dict[str, Any]:
    """`root`'s map (the module's words), with the firmware's version and the calibration record's."""
    text = _headers(root)
    proto = dict(PROTO.findall(text))
    names = {(prefix, op): int(number) for prefix, op, number in OP.findall(text)}
    return {'proto': [int(proto['MAJOR']), int(proto['MINOR'])],
            'firmware': (FIRMWARE.findall(text) or ['0.0.0'])[0], 'record': _record(root),
            'codes': {name: int(code, 16) for name, code in CODE.findall(text) if not name.startswith('PROTO')},
            'devices': {name: int(number) for name, number in DEVICE.findall(text)},
            'ops': _ops(root, names), 'cal': _cal(root)}


def outputs():
    """Every file this tool writes: since.py and the kept maps."""
    return [SINCE] + [os.path.join(KEPT, name) for name in sorted(os.listdir(KEPT)) if name.endswith('.json')]


def path_of(proto):
    return os.path.join(KEPT, MAP_NAME % tuple(proto))


def kept() -> list[dict[str, Any]]:
    """Every kept map, oldest first."""
    found = []
    for name in os.listdir(KEPT) if os.path.isdir(KEPT) else ():
        if name.endswith('.json'):
            with open(os.path.join(KEPT, name), encoding='utf-8') as handle:
                found.append(_whole(json.load(handle)))
    return sorted(found, key=lambda held: held['proto'])


def text_of(held):
    """A map as its file holds it: a line an op, sorted."""
    ops = ',\n'.join('  %s: %s' % (json.dumps(key), json.dumps(held['ops'][key], sort_keys=True))
                     for key in sorted(held['ops'], key=lambda k: (k.split('.')[0], int(k.split('.')[1]))))
    head = {key: held[key] for key in ('proto', 'firmware', 'record', 'codes', 'devices', 'cal')}
    return ('{"written": "by host/tools/dev/wire_map.py, not by hand",\n "head": %s,\n "ops": {\n%s\n }}\n'
            % (json.dumps(head, sort_keys=True), ops))


def _whole(held):
    """A kept file's map in `laid`'s form."""
    return dict(held['head'], ops=held['ops']) if 'head' in held else held


def _prefix(old, new):
    """Whether `new` begins as `old`, field for field as the reader of the C tells them."""
    return list(new[:len(old)]) == list(old)


def _version(text):
    return [int(part) for part in text.split('.')]


def _moved(what, old, new):
    """What of `old`'s numbering `new` does not keep: a name gone, or a name on another number."""
    return ['%s %s was %s and is %s' % (what, name, number, new.get(name, 'gone'))
            for name, number in sorted(old.items()) if new.get(name) != number]


def _numbered(old, new):
    """The numbers `new` does not keep of `old`: a function code's, a device's, a record parameter's id."""
    found = _moved('function code', old['codes'], new['codes']) + _moved('device', old['devices'], new['devices'])
    if not _prefix(old['cal'], new['cal']):
        at = next((i for i, name in enumerate(old['cal']) if new['cal'][i:i + 1] != [name]), len(new['cal']))
        found.append('calibration parameter id %d was %s and is %s'
                     % (at, old['cal'][at], (new['cal'][at:at + 1] or ['gone'])[0]))
    return found


def _versioned(old, new):
    """The versions that did not move with what `new` appends to `old`: the record's, the firmware's."""
    found = []
    if new['cal'] != old['cal'] and new['record'] <= old['record']:
        found.append('the calibration record\'s parameters changed and CAL_VERSION (%d) did not move' % new['record'])
    if (new['proto'] > old['proto'] >= FIRMWARE_MOVES_FROM
            and _version(new['firmware']) <= _version(old['firmware'])):
        found.append('the protocol moved and the firmware\'s version (%s, version.h) did not' % new['firmware'])
    return found


def _shaped(old, new):
    """The ops of `old` that `new` renamed, dropped, or whose request or reply no longer begins as it did."""
    found = []
    for key, was in sorted(old['ops'].items()):
        now = new['ops'].get(key)
        if now is None or now['name'] != was['name']:
            found.append('op %s was %s and is %s' % (key, was['name'], now['name'] if now else 'gone'))
        elif not all(any(_prefix(reads, r) and _prefix(writes, w) for r, w in now['shapes'])
                     for reads, writes in was['shapes']):
            found.append('op %s %s: its request or reply no longer begins as it did (%s -> %s)'
                         % (key, was['name'], json.dumps(was['shapes']), json.dumps(now['shapes'])))
    return found


def breaks(old, new):
    """What `new` breaks of `old`, a line each; none where `new` only appends."""
    return _numbered(old, new) + _versioned(old, new) + _shaped(old, new)


def since(maps):
    """{(device number, op number): the first MINOR of `maps` holding the op}, the oldest map's ops at its own."""
    found = {}
    for held in maps:
        devices = {name.replace('_', ''): number for name, number in held['devices'].items()}
        for key in held['ops']:
            prefix, number = key.split('.')
            device = devices.get(prefix)
            if device is not None:
                found.setdefault((device, int(number)), held['proto'][1])
    return found


def since_text(maps):
    """since.py as `--write` lays it."""
    table = since(maps)
    rows = ''.join('    (%d, %d): %d,\n' % (device, op, table[device, op]) for device, op in sorted(table))
    return ('"""%s"""\n\n#: The oldest MINOR the kept maps reach: an op of it or older reads as that MINOR\'s.\n'
            'FLOOR = %d\n#: {(device, op): the protocol MINOR the op came with}.\nSINCE = {\n%s}\n'
            % (NOTICE, min(held['proto'][1] for held in maps), rows))


def faults(root=REPO):
    """What stands between `root`'s wire and the kept maps, a line each."""
    now, maps = laid(root), kept()
    own = [held for held in maps if held['proto'] == now['proto']]
    found = []
    if not own:
        found.append('no map is kept for protocol %d.%d: python -X utf8 host/tools/dev/wire_map.py --write'
                     % tuple(now['proto']))
    elif text_of(own[0]) != text_of(now):
        found.append('the wire is not what protocol %d.%d\'s kept map holds, and CMD_PROTO_MINOR did not move: '
                     'move it (cmd.h, protocol.PROTO, docs/PROTOCOL_VERSIONS.md) and lay the map, --write'
                     % tuple(now['proto']))
    for held in maps:
        if held['proto'][0] == now['proto'][0] and held['proto'] < now['proto']:
            found += ['%d.%d -> %d.%d breaks: %s - a break moves CMD_PROTO_MAJOR'
                      % (tuple(held['proto']) + tuple(now['proto']) + (line,)) for line in breaks(held, now)]
    with open(SINCE, encoding='utf-8') if os.path.exists(SINCE) else contextlib.nullcontext() as handle:
        if handle is None or handle.read() != since_text(maps or [now]):
            found.append('host/coaxial/comm/since.py is not what the kept maps lay: --write')
    return found


def staged_hits(paths=None):
    """The pre-commit's rule: `faults` as hits where a staged path of `paths` can move the wire."""
    if paths is not None and not any(path.startswith(WIRE) for path in paths):
        return []
    return [{'rule': 'WIRE', 'path': NUMBERED_IN, 'line': 1, 'detail': line} for line in faults()]


def write(root=REPO):
    """`root`'s map kept as its MINOR's, and since.py laid of every kept map."""
    now = laid(root)
    os.makedirs(KEPT, exist_ok=True)
    with open(path_of(now['proto']), 'w', encoding='utf-8', newline='\n') as handle:
        handle.write(text_of(now))
    with open(SINCE, 'w', encoding='utf-8', newline='\n') as handle:
        handle.write(since_text(kept()))
    return now


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--write', action='store_true')
    parser.add_argument('--of', metavar='TREE', help='keep the map of this tree, a commit\'s files')
    parser.add_argument('--diff', nargs=2, metavar=('OLD', 'NEW'), help='what NEW breaks of OLD, two kept maps')
    args = parser.parse_args(argv)
    if args.write or args.of:
        now = write(os.path.abspath(args.of) if args.of else REPO)
        print('wire_map: protocol %d.%d kept, %d ops' % (tuple(now['proto']) + (len(now['ops']),)))
    if args.diff:
        maps = {'%d.%d' % tuple(held['proto']): held for held in kept()}
        lines = breaks(maps[args.diff[0]], maps[args.diff[1]])
        print('\n'.join(lines) or 'wire_map: %s only appends to %s' % (args.diff[1], args.diff[0]))
        return int(bool(lines))
    lines = faults() if args.check or not (args.write or args.of) else []
    for line in lines:
        print('wire_map: ' + line)
    if not lines and args.check:
        print('wire_map: the wire is its kept map\'s, and appends to every older one')
    return int(bool(lines))


if __name__ == '__main__':
    sys.exit(main())
