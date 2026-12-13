#!/usr/bin/env python3
"""The tree's own C under MISRA C:2012 as each build reads it, every file held to its row.

    python -X utf8 tools/dev/misra.py                  # findings by rule and by folder, the deviated apart
    python -X utf8 tools/dev/misra.py --show 12.1      # ... each line of a rule (--path P: of one source)
    python -X utf8 tools/dev/misra.py --write          # every file's row laid into tools/dev/misra_rows.py
    python -X utf8 tools/dev/misra.py --check          # 1 where a file holds more of a rule than its row
    misra.staged(changes, table, head)                 # the pre-commit's: (faults, the table laid anew or None)

What the vendor ships is not held (misra_builds.VENDOR): ST's HAL and CMSIS, CubeMX's core. Every other source is
read as each build compiles it (misra_builds.builds(): the firmware's two by arm-none-eabi-gcc, the host's by its
gcc, each its own sources, folders and defines; Python's, numpy's and MuJoCo's headers read). cppcheck knows no
compiler: the macros each predefines are laid in a header cppcheck reads first; without them numpy's npy_cpu.h
stops at its #error and its includers read empty. A source is dumped in its own process, the addon run on the
dump - `cppcheck --addon=misra` ran nothing, silently, here. A line's count of a rule is the most any read told
(a header is read by each source that includes it). A source cppcheck could not read whole is named, never
counted clean: --write refuses it, the hook stops on it. A file's findings only fall: a commit raising one stops,
one lowering one lays its row anew, a table laid again raises none; a deviated rule (DEVIATED, docs/MISRA.md) is
told, never held; one HELD elsewhere is not counted. A table another cppcheck, compiler or header laid is not held.
"""
import argparse
import ast
import collections
import concurrent.futures
import fnmatch
import hashlib
import os
import re
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev.misra_builds import builds, listed, own, reads, rel

#: What gcc answers itself and -dM never lists: its feature tests, read as gcc reads them - MuJoCo's mjplugin.h
#: meets its #error without them.
TESTS = '#define __has_attribute(x) 1\n#define __has_builtin(x) 1\n'
#: cppcheck's word for a source it could not read whole, by its start.
UNREAD = ('syntax', 'internal', 'preprocessorError', 'unknownMacro', 'cppcheckError', 'noValidConfiguration')
#: The table, where git has it, and its first line.
PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'misra_rows.py')
REL = 'host/tools/dev/misra_rows.py'
NOTICE = "MISRA C:2012's findings in the tree's own C: written by host/tools/dev/misra.py, not by hand."
#: A finding as the addon tells it, and as cppcheck does (`--template`): its file, its line, its rule.
FOUND = re.compile(r'^\[(.+?):(\d+)\] \(\w+\) .*\[misra-c2012-([\d.]+)\]$')
TOLD = re.compile(r'^(.+):(\d+):(\w+)$')
#: The rules the tree deviates from: rule -> (the paths it is deviated on, why) - docs/MISRA.md tells each.
DEVIATED = {
    '8.14': ('*', "restrict: the cores' loops vectorise on it, test_vectorized holds them so"),
    '21.3': ('*/test/*', "a test harness's heap: built for the host, laid once a test, never in a pass"),
}
#: The rules held by other than the addon: rule -> (the lines it reaches, all where None; by what) - docs/MISRA.md.
HELD = {
    '17.3': (None, 'every build refuses an implicit declaration (-Werror=implicit-function-declaration: '
                   "build.FLAGS, CMakeLists.txt); cppcheck reads no system header and no compiler's builtins"),
    '1.4': (re.compile(r'\b_Alignas\b'), 'MISRA C:2023 admits _Alignas under Rules 8.15-8.17: the addon reads '
                                         "Amendment 2's list of emergent features"),
    '7.3': (re.compile(r'^(?!.*(?<![\w.])(?:0[xX][0-9a-fA-F]+|(?:\d+\.?\d*|\.\d+)(?:[eEpP][+-]?\d+)?)[uU]*l+[uU]*\b)'),
            "the addon's pattern takes a name of hex letters ending in l (accel, fall) for a literal: a line holding "
            'no literal of a lowercase l holds no finding'),
}
Read = collections.namedtuple('Read', 'lines held unread version sources')


def tool():
    """(cppcheck, its MISRA addon, cppcheck's version), each None where it is not here."""
    exe = shutil.which('cppcheck')
    if exe is None:
        return None, None, None
    top = os.path.dirname(os.path.realpath(exe))
    found = [p for p in (os.path.join(top, '..', 'share', 'cppcheck', 'addons', 'misra.py'),
                         os.path.join(top, 'addons', 'misra.py'), '/usr/share/cppcheck/addons/misra.py')
             if os.path.isfile(p)]
    said = subprocess.run([exe, '--version'], capture_output=True, text=True).stdout.strip()
    return exe, (os.path.normpath(found[0]) if found else None), said or None


def deviated(path, rule):
    """Whether rule `rule` is deviated from on `path` (DEVIATED)."""
    scope = DEVIATED.get(rule)
    return scope is not None and fnmatch.fnmatch(path, scope[0])


def _args(b, top):
    """(cppcheck's arguments for build `b` in the tree laid at `top`, their digest): its compiler's own macros laid
    as a header cppcheck reads first, the headers it includes first, its defines and folders."""
    said = subprocess.run([b.cc, '-dM', '-E', '-x', 'c'] + list(b.flags) + ['-'], input='', capture_output=True,
                          text=True, check=True).stdout + TESTS
    with open(os.path.join(top, '.predefined.h'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(said)
    forced = [os.path.join(top, d[len('--include='):]) for d in b.defines if d.startswith('--include=')]
    defines = [d for d in b.defines if not d.startswith('--')]
    args = (['--std=c11', '--platform=' + b.platform, '--include=' + os.path.join(top, '.predefined.h')]
            + ['--include=' + p for p in forced] + ['-D' + d for d in defines]
            + [x for i in b.includes if os.path.isdir(os.path.join(top, i)) for x in ('-I', i)])
    said += repr((b.defines, [i for i in b.includes if not os.path.isabs(i)], b.platform, sys.version_info[:2]))
    return args, '%s %s' % (b.name, hashlib.sha256(said.encode()).hexdigest()[:12])


def _laid(top, paths, index):
    """`paths` laid under `top`: as staged where `index`, else as the working tree holds them."""
    if index:
        subprocess.run(['git', 'checkout-index', '-z', '--stdin', '--prefix=%s/' % top.replace(os.sep, '/')],
                       cwd=REPO, input='\0'.join(paths).encode(), capture_output=True, check=True)
        return
    for path in paths:
        os.makedirs(os.path.dirname(os.path.join(top, path)), exist_ok=True)
        shutil.copyfile(os.path.join(REPO, path), os.path.join(top, path))


INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]', re.M)


def includers(top, paths, headers):
    """The own sources of `paths` whose includes reach any of `headers`, told by name: a name two headers share is
    both's."""
    users = collections.defaultdict(set)
    for path in paths:
        if own(path):
            with open(os.path.join(top, path), encoding='utf-8', errors='replace') as f:
                for name in INCLUDE.findall(f.read()):
                    users[os.path.basename(name)].add(path)
    seen, todo = set(), [os.path.basename(h) for h in headers]
    while todo:
        for path in users.get(todo.pop(), ()):
            if path not in seen:
                seen.add(path)
                todo.append(os.path.basename(path))
    return sorted(p for p in seen if p.endswith('.c'))


def _one(exe, addon, b, top, source, args):
    """(source, faults of a read not whole, {(path, line, rule): n} counted, ... held - HELD) of `source` read
    under build `b`."""
    told = subprocess.run([exe, '--dump', '--quiet', '--template={file}:{line}:{id}'] + args + [source], cwd=top,
                          capture_output=True, text=True, encoding='utf-8', errors='replace')
    said = subprocess.run([sys.executable, '-X', 'utf8', addon, os.path.join(top, source + '.dump')],
                          capture_output=True, text=True, encoding='utf-8', errors='replace')
    lines, held, unread, texts = collections.Counter(), collections.Counter(), [], {}
    for line in (told.stdout + told.stderr).splitlines():
        m = TOLD.match(line.strip())
        if m and m.group(3).startswith(UNREAD):
            unread.append('%s (%s): %s at %s:%s' % (source, b.name, m.group(3), rel(m.group(1), top), m.group(2)))
        elif m and own(rel(m.group(1), top)):
            lines[(rel(m.group(1), top), int(m.group(2)), m.group(3))] += 1
    for line in (said.stdout + said.stderr).splitlines():
        m = FOUND.match(line.strip())
        if m:
            key = (rel(m.group(1), top), int(m.group(2)), m.group(3))
            (held if _held(key, texts, top) else lines)[key] += 1
    return source, unread, lines, held


def _held(key, texts, top):
    """Whether finding `key` (path, line, rule) is of a rule HELD by other than the addon, on its line; `texts`
    {path: its lines} read once."""
    scope = HELD.get(key[2])
    if scope is None or scope[0] is None:
        return scope is not None
    if key[0] not in texts:
        path = os.path.join(top, key[0])
        with open(path, encoding='utf-8', errors='replace') if os.path.isfile(path) else open(os.devnull) as f:
            texts[key[0]] = [''] + f.read().split('\n')
    return key[1] < len(texts[key[0]]) and bool(scope[0].search(texts[key[0]][key[1]]))


def findings(sources=None, headers=(), index=False, jobs=None):
    """The tree's own C read (`Read`): `sources` and every includer of `headers` (every own source where none
    is told), as staged where `index`; None where cppcheck or its addon is not here."""
    exe, addon, version = tool()
    if exe is None or addon is None:
        return None
    paths = listed(index)
    mine = {p for p in paths if own(p)}
    work, keys, asked = [], [version], mine
    with tempfile.TemporaryDirectory(prefix='misra_') as top:
        for b, built in reads(builds(), mine):
            root = os.path.join(top, b.name)
            _laid(root, paths, index)
            args, key = _args(b, root)
            keys.append(key)
            if (sources or headers) and asked is mine:
                asked = set(sources or ()) | set(includers(root, paths, headers))
            work += [(exe, addon, b, root, p, args) for p in sorted(asked & built)]
        work.sort(key=lambda w: 'quick' not in w[4])        # the cores' glue reads CPython's and numpy's whole
        with concurrent.futures.ThreadPoolExecutor(jobs or max(1, (os.cpu_count() or 2) // 2)) as pool:
            done = list(pool.map(lambda w: _one(*w), work))
    most, held = {}, {}
    for _source, _unread, lines, kept in done:
        for into, told in ((most, lines), (held, kept)):
            for key, n in told.items():
                if key[0] in mine and n > into.get(key, 0):
                    into[key] = n
    return Read(most, held, sorted(u for r in done for u in r[1]), tuple(keys), frozenset(r[0] for r in done))


def counted(lines):
    """{(path, rule): count} of a read's lines."""
    out = collections.Counter()
    for (path, _line, rule), n in lines.items():
        out[(path, rule)] += n
    return out


def rows(found):
    """{path: {rule: count}} of `found`, in order."""
    out = collections.defaultdict(dict)
    for (path, rule), n in sorted(found.items()):
        out[path][rule] = n
    return dict(sorted(out.items()))


def laid(text=None):
    """(what the table was laid by, its rows) of its text `text` (the file's where None); (None, {}) where there
    is none."""
    if text is None and os.path.isfile(PATH):
        with open(PATH, encoding='utf-8') as f:
            text = f.read()
    found = {t.id: ast.literal_eval(n.value) for n in ast.parse(text or '').body if isinstance(n, ast.Assign)
             for t in n.targets if isinstance(t, ast.Name)}
    return (tuple(found['VERSION']), found['ROWS']) if 'VERSION' in found else (None, {})


def raised(before, after):
    """Lines of each row table text `after` holds above `before`'s, both laid by one reader: a row is lowered by
    the code, never raised by laying the table anew."""
    (was, old), (now, new) = laid(before), laid(after)
    if was is None or was != now:
        return []
    return ['%s: %s %d above its row %d' % (p, r, n, old.get(p, {}).get(r, 0)) for p, c in sorted(new.items())
            for r, n in sorted(c.items(), key=_rule) if n > old.get(p, {}).get(r, 0) and not deviated(p, r)]


def _rule(item):
    return tuple(int(x) for x in item[0].split('.')) if item[0][0].isdigit() else (99, item[0])


def text(version, table):
    """The table's text: what laid it, then every file's row."""
    lines = ['"""%s"""' % NOTICE, "# cppcheck and each build's digest that laid it; each own C file: its findings.",
             'VERSION = %r' % (tuple(version),), 'ROWS = {']
    lines += ['    %r: {%s},' % (p, ', '.join('%r: %d' % rn for rn in sorted(c.items(), key=_rule)))
              for p, c in sorted(table.items())]
    return '\n'.join(lines + ['}', ''])


def past(found, table, paths):
    """Lines of each of `paths` holding more of a rule not deviated than its row: path, rule, now, its row."""
    out = []
    for path in sorted(paths):
        now = {r: n for (p, r), n in found.items() if p == path}
        out += ['%s: %s %d past its row %d' % (path, r, n, table.get(path, {}).get(r, 0))
                for r, n in sorted(now.items(), key=_rule)
                if n > table.get(path, {}).get(r, 0) and not deviated(path, r)]
    return out


def staged(changes, table, head=''):
    """(faults: a file past its row, a source not read whole, a row raised; the table laid anew where a row fell or
    a file went, else None) of the staged `changes` (`git diff --cached --name-status -M` lines), the table's text
    `table` as staged, `head` as HEAD holds it; ([], None) where they touch no own C, cppcheck is not here or the
    table was laid by another reader."""
    gone, touched = set(), set()
    for change in changes:
        parts = change.split('\t')
        gone |= {parts[1]} if parts[0][:1] in 'RD' else set()
        touched |= {parts[-1]} if parts[0][:1] != 'D' else set()
    up = raised(head, table) if REL in touched else []
    gone, touched = {p for p in gone if own(p)}, {p for p in touched if own(p)}
    version, rows_now = laid(table)
    if not gone | touched or version is None:
        return up, None
    headers = sorted(p for p in touched if p.endswith('.h'))
    read = findings(sorted(p for p in touched if p.endswith('.c')), headers, index=True)
    if read is None or read.version != tuple(version):
        return up, None
    found, whole = counted(read.lines), read.sources | set(headers)
    faults = up + read.unread + past(found, rows_now, whole)
    lowered = {p: r for p, r in rows_now.items() if p not in gone and p not in whole}
    lowered.update(rows({k: n for k, n in found.items() if k[0] in whole}))
    return faults, (text(version, lowered) if lowered != rows_now and not faults else None)


def summary(read):
    """A read's lines: by rule, then by folder, the deviated apart; each source not read whole."""
    by_rule, by_dir, dev = collections.Counter(), collections.Counter(), 0
    for (path, rule), n in counted(read.lines).items():
        if deviated(path, rule):
            dev += n
            continue
        by_rule[rule] += n
        by_dir['/'.join(path.split('/')[:3 if path.startswith('host/') else 2])] += n
    out = ['misra: %d findings in %d rules, %d deviated, %d held elsewhere (HELD), %d sources read, %d not whole'
           % (sum(by_rule.values()), len(by_rule), dev, sum(read.held.values()), len(read.sources), len(read.unread))]
    out += ['  rule %-24s %6d' % rn for rn in sorted(by_rule.items(), key=lambda kv: -kv[1])]
    out += ['  %-29s %6d' % dn for dn in by_dir.most_common()]
    return out + ['  not whole: ' + u for u in read.unread]


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--write', action='store_true', help='lay tools/dev/misra_rows.py anew, every file')
    p.add_argument('--check', action='store_true', help='1 where a file holds more of a rule than its row')
    p.add_argument('--show', metavar='RULE', help="each line of a rule's findings")
    p.add_argument('--path', action='append', help='read only these sources (with --show)')
    p.add_argument('--jobs', type=int, help='sources read at once (half the processors)')
    args = p.parse_args(argv)
    read = findings(args.path, jobs=args.jobs)
    if read is None:
        print('misra: no cppcheck with its MISRA addon here')
        return 0
    if args.show:
        print('\n'.join('%s:%d %s' % k for k in sorted(read.lines) if k[2] == args.show) or 'misra: none')
        return 0
    if args.write and read.unread:
        print('misra: not laid - sources not read whole:\n  ' + '\n  '.join(read.unread))
        return 1
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(read.version, rows(counted(read.lines))))
    if args.check:
        version, table = laid()
        over = read.unread + (past(counted(read.lines), table, {k[0] for k in read.lines})
                              if tuple(version or ()) == read.version else ['misra: the table was laid by another'])
        print('\n'.join(over) or 'misra: no file past its row')
        return 1 if over else 0
    print('\n'.join(summary(read)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
