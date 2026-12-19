"""The firmware's deepest stack as the compiler lays its frames: each image's bound, held to its row.

    python host/tools/dev/stacked.py            # each image's bound, its deepest chains
    python host/tools/dev/stacked.py --check    # 1 where an image's bound is past its row or past the stack
    python host/tools/dev/stacked.py --write    # lay tools/dev/stacked_rows.py anew

Each source of an image - the tree's own and the vendor's drivers - is compiled as the image compiles it with the
compiler's frame sizes and call graph asked (`-fstack-usage`, `-fcallgraph-info`). A function's depth is its frame
and its deepest callee's; MISRA 17.2 leaves no cycle, and one found is a fault. An image's bound is its `main`'s
depth and every handler's beside it, each handler nested once on the frame the processor pushes entering it (ENTRY):
the stack the image can never run past whatever priorities its interrupts take. What the graph cannot follow is told and counted, never guessed: a call through a
pointer, and a callee no source here defines (the C library's, the compiler's). The bound is held to the linker
script's stack (`_Min_Stack_Size`) and to its row, which only falls (docs/MISRA.md).
"""
import argparse
import collections
import os
import pprint
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

from tools import REPO  # noqa: E402
from tools.dev import misra_builds  # noqa: E402

#: The table `--write` lays, and its path in the repository.
PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'stacked_rows.py')
REL = 'host/tools/dev/stacked_rows.py'
#: What of the tree the firmware's images are built of, by a path's ending.
FIRMWARE = ('.c', '.h', '.s', '.ld', 'CMakeLists.txt', '.cmake')
#: The compiler's frame sizes and call graph, a source's.
ASKED = ['-fstack-usage', '-fcallgraph-info=su']
#: A node and an edge of the compiler's call graph (VCG): a function with its frame's bytes and kind, a call.
NODE = re.compile(r'node: \{ title: "([^"]+)" label: "([^"\\]+)(?:\\n[^"]*?\\n(\d+) bytes \(([\w,]+)\))?')
EDGE = re.compile(r'edge: \{ sourcename: "([^"]+)" targetname: "([^"]+)"')
#: A call through a pointer, the graph's placeholder.
INDIRECT = '__indirect_call'
#: An image's linker script and the stack the script asks.
SCRIPTS = {'app': 'STM32H753xx_FLASH.ld', 'boot': 'boot/STM32H753xx_BOOT.ld'}
ROOM = re.compile(r'_Min_Stack_Size\s*=\s*(0x[0-9a-fA-F]+|\d+)')
#: The vendor's sources an image compiles beside the tree's own, as its CMakeLists name them.
VENDOR = re.compile(r'[\w${}./-]+\.c\b')
#: The frame the processor itself pushes entering a handler, bytes: eight words, the floating point's eighteen
#: reserved beside them (lazy stacking), a word to align the stack to eight.
ENTRY = 4 * (8 + 18 + 1)
#: An image's startup file, and a word of its vector table: a handler is a function the table names.
STARTUPS = {'app': 'startup_stm32h753xx.s', 'boot': 'boot/startup_boot.s'}
VECTOR = re.compile(r'^\s*\.word\s+([A-Za-z_]\w*)', re.M)

Graph = collections.namedtuple('Graph', 'frames calls dynamic')


def sources(b):
    """Every C source image `b` compiles: the tree's own (`misra_builds`) and the vendor's its CMakeLists name."""
    out = set(b.sources)
    for path in ([misra_builds.APP, misra_builds.MX] if b.name == 'app' else [misra_builds.BOOT]):
        with open(os.path.join(REPO, path), encoding='utf-8') as f:
            text = re.sub(r'#[^\n]*', '', f.read())
        for word in VENDOR.findall(text):
            at = os.path.normpath(os.path.join(os.path.dirname(path), re.sub(r'\$\{[^}]*\}/?', '', word)))
            at = at.replace(os.sep, '/')
            if os.path.isfile(os.path.join(REPO, at)):
                out.add(at)
    return sorted(out)


def _compiled(b, source, top):
    """The call graph's text of `source` compiled as image `b` compiles it, '' where the compiler refuses it."""
    out = os.path.join(top, '%s_%s' % (b.name, re.sub(r'\W', '_', source)))
    first = [x for d in b.defines if d.startswith('--include=') for x in ('-include', os.path.join(REPO, d[10:]))]
    told = ['-D' + d for d in b.defines if not d.startswith('--')]
    incs = [x for i in b.includes for x in ('-I', i if os.path.isabs(i) else os.path.join(REPO, i))]
    done = subprocess.run([b.cc, '-c', '-o', out + '.o'] + ASKED + list(b.flags) + (b.options or {}).get(source, [])
                          + first + told + incs + [os.path.join(REPO, source)], capture_output=True, text=True,
                          errors='replace')
    if done.returncode or not os.path.isfile(out + '.ci'):
        return ''
    with open(out + '.ci', encoding='utf-8', errors='replace') as f:
        return f.read()


def graphed(texts):
    """The call graph of an image's sources' graphs `texts`: each function's frame, its callees, and the functions
    whose frame the compiler could not bound."""
    frames, calls, dynamic = {}, collections.defaultdict(set), set()
    for text in texts:
        for title, _name, size, kind in NODE.findall(text):
            if size:
                frames[title] = max(frames.get(title, 0), int(size))
                if kind.split(',')[0] not in ('static', 'bounded'):
                    dynamic.add(title)
        for source, target in EDGE.findall(text):
            calls[source].add(target)
    return Graph(frames, dict(calls), dynamic)


def depths(graph):
    """{function: (its deepest stack in bytes, the chain that reaches it)} over `graph`, and the functions that
    call themselves through a chain: a callee with no frame here is none of the depth."""
    told, cycled = {}, set()

    def deep(node, held):
        if node in told:
            return told[node]
        if node in held:
            cycled.add(node)
            return 0, ()
        best = (0, ())
        for callee in sorted(graph.calls.get(node, ())):
            if callee != INDIRECT and callee in graph.frames:
                best = max(best, deep(callee, held | {node}))
        told[node] = (graph.frames.get(node, 0) + best[0], (node,) + best[1])
        return told[node]

    for node in sorted(graph.frames):
        deep(node, frozenset())
    return told, cycled


def _short(title):
    return title.rsplit(':', 1)[-1]


def vectors(name):
    """The names image `name`'s vector table holds: its handlers' among them."""
    with open(os.path.join(REPO, STARTUPS[name]), encoding='utf-8') as f:
        return frozenset(VECTOR.findall(f.read()))


def bound(graph, table):
    """An image's row: its bound in bytes - `main`'s depth and beside it that of every handler its vector table
    `table` names -, the parts, and what the graph could not follow."""
    told, cycled = depths(graph)
    by_name = collections.defaultdict(list)
    for title, (deep, chain) in told.items():
        by_name[_short(title)].append((deep, chain))
    main = max(by_name.get('main', [(0, ())]))
    handlers = sorted(((max(v)[0], name) for name, v in by_name.items() if name in table), reverse=True)
    pointed = sorted(_short(n) for n, callees in graph.calls.items() if INDIRECT in callees)
    unmeasured = sorted({_short(c) for callees in graph.calls.values() for c in callees
                         if c != INDIRECT and c not in graph.frames})
    nested = sum(d + ENTRY for d, _n in handlers)
    return {'bound': main[0] + nested, 'main': main[0],
            'main_chain': [_short(n) for n in main[1]], 'handlers': nested,
            'deepest_handler': list(handlers[0][::-1]) if handlers else [], 'handlers_found': len(handlers),
            'functions': len(graph.frames),
            'through_pointers': len(pointed), 'unmeasured_callees': len(unmeasured),
            'unbounded_frames': sorted(_short(n) for n in graph.dynamic), 'cycles': sorted(_short(n) for n in cycled)}


def room(name):
    """The stack image `name`'s linker script asks, in bytes."""
    with open(os.path.join(REPO, SCRIPTS[name]), encoding='utf-8') as f:
        asked = ROOM.findall(f.read())
    if not asked:
        raise ValueError('%s asks no _Min_Stack_Size' % SCRIPTS[name])
    return int(asked[0], 0)


def measured(jobs=None):
    """{image: its row} of the firmware's images, or None where the compiler is not here."""
    builds = misra_builds.firmware()
    if not builds or not builds[0].cc or not os.path.isfile(builds[0].cc):
        return None
    out = {}
    with tempfile.TemporaryDirectory(prefix='stacked_') as top, \
            ThreadPoolExecutor(jobs or max(1, (os.cpu_count() or 2) // 2)) as pool:
        for b in builds:
            texts = list(pool.map(lambda s, b=b: _compiled(b, s, top), sources(b)))
            row = bound(graphed(texts), vectors(b.name))
            row.update(room=room(b.name), sources=len(texts), refused=texts.count(''))
            out[b.name] = row
    return out


def past(rows, laid):
    """The faults of measured `rows` against the table `laid`: a bound past its row or its stack, a frame the
    compiler could not bound, a cycle, a source the compiler refused."""
    out = []
    for name, row in sorted(rows.items()):
        was = laid.get(name, {})
        if row['bound'] > row['room']:
            out.append('%s: bound %d bytes past the stack of %d (%s)' % (name, row['bound'], row['room'], SCRIPTS[name]))
        if was and row['bound'] > was['bound']:
            out.append('%s: bound %d bytes past its row of %d' % (name, row['bound'], was['bound']))
        out += ['%s: %s of %s' % (name, what, ', '.join(row[key])) for key, what in (
            ('unbounded_frames', 'a frame the compiler cannot bound'), ('cycles', 'a call cycle')) if row[key]]
        if row['refused']:
            out.append('%s: %d sources the compiler refused' % (name, row['refused']))
    return out


def text(rows):
    """The table's text for measured `rows`."""
    return ('"""The firmware images\' stack bounds: written by host/tools/dev/stacked.py, not by hand."""\n'
            '# each image: its bound in bytes, the parts, and what the call graph could not follow.\n'
            'ROWS = ' + pprint.pformat(rows, width=118, sort_dicts=True) + '\n')


def laid():
    """The table's rows as laid, {} where none is."""
    if not os.path.isfile(PATH):
        return {}
    scope = {}
    with open(PATH, encoding='utf-8') as f:
        exec(compile(f.read(), PATH, 'exec'), scope)   # the tree's own generated table
    return scope['ROWS']


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n')[0])
    parser.add_argument('--write', action='store_true', help='lay tools/dev/stacked_rows.py anew')
    parser.add_argument('--check', action='store_true', help='1 where a bound is past its row or its stack')
    parser.add_argument('--jobs', type=int, help='sources compiled at once (half the processors)')
    args = parser.parse_args(argv)
    rows = measured(args.jobs)
    if rows is None:
        print('stacked: no arm-none-eabi-gcc here, not measured')
        return 0
    for name, row in sorted(rows.items()):
        print('stacked: %s bound %d of %d bytes: main %d (%s), handlers %d (deepest %s); %d functions, %d call through '
              'pointers, %d callees unmeasured' % (name, row['bound'], row['room'], row['main'],
                                                   ' > '.join(row['main_chain'][:6]), row['handlers'],
                                                   ' '.join(map(str, row['deepest_handler'])), row['functions'],
                                                   row['through_pointers'], row['unmeasured_callees']))
    faults = past(rows, {} if args.write else laid())
    for fault in faults:
        print('stacked: ' + fault)
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(rows))
    return 1 if (args.check and faults) else 0


if __name__ == '__main__':
    sys.exit(main())
