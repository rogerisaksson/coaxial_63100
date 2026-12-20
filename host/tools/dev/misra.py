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
one lowering one lays its row anew, a table laid again raises none; a deviated rule (misra_register.DEVIATED,
docs/MISRA.md) is told, never held; one HELD elsewhere is not counted. A table another cppcheck, compiler or header laid is not held.
"""
import argparse
import ast
import collections
import concurrent.futures
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import power10
from tools.dev.misra_register import deviated, held as held_elsewhere, marked
from tools.dev.misra_builds import builds, listed, own, reads, rel

#: The compiler's macros, laid in each tree read; cppcheck's addon under its folder.
PREDEFINED, ADDON = '.predefined.h', ('addons', 'misra.py')

#: What gcc answers or knows itself and -dM never lists: its feature tests, read as gcc reads them - MuJoCo's
#: mjplugin.h meets its #error without them -, and ACLE's SME keywords, read as the attributes they are -
#: `__arm_locally_streaming` was a syntax to cppcheck, and se3's sums read short of their end.
TESTS = ('#define __has_attribute(x) 1\n#define __has_builtin(x) 1\n'
         '#define __arm_streaming\n#define __arm_locally_streaming\n#define __arm_streaming_compatible\n'
         '#define __arm_new(...)\n#define __arm_in(...)\n#define __arm_out(...)\n#define __arm_inout(...)\n'
         '#define __arm_preserves(...)\n')
#: cppcheck's word for a source it could not read whole, by its start: a quoted include not found among them - a
#: header git does not hold read a source near empty, its findings gone.
UNREAD = ('syntax', 'internal', 'preprocessorError', 'unknownMacro', 'cppcheckError', 'noValidConfiguration')
MISSING, SYSTEM = 'missingInclude', 'missingIncludeSystem'     # a quoted include not found; a system one, never read
#: The table, where git has it, and its first line.
PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'misra_rows.py')
REL = 'host/tools/dev/misra_rows.py'
NOTICE = "MISRA C:2012's findings in the tree's own C: written by host/tools/dev/misra.py, not by hand."
#: A finding as the addon tells it, and as cppcheck does (`--template`): its file, its line, its rule.
FOUND = re.compile(r'^\[(.+?):(\d+)\] \(\w+\) .*\[misra-c2012-([\d.]+)\]$')
TOLD = re.compile(r'^(.+):(\d+):(\w+)$')
Read = collections.namedtuple('Read', 'lines held unread version sources')
#: Where each source's read is kept by what it was read of - this tool, the build's digest, the source and every
#: file its includes can reach, told by name: read again only where one of them changed; a read not whole never kept.
CACHE = os.path.join(REPO, '.cache', 'misra')


def _digest(*names):
    """The digest of the tool's files `names`: a read kept by another tool or register is read again."""
    told = hashlib.sha256()
    for name in names:
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), name), 'rb') as f:
            told.update(f.read())
    return told.hexdigest()


SELF = _digest('misra.py', 'misra_register.py')


def tool():
    """(cppcheck, its MISRA addon, cppcheck's version), each None where it is not here."""
    exe = shutil.which('cppcheck')
    if exe is None:
        return None, None, None
    top = os.path.dirname(os.path.realpath(exe))
    found = [p for p in (os.path.join(top, '..', 'share', 'cppcheck', *ADDON), os.path.join(top, *ADDON),
                         os.path.join('/usr', 'share', 'cppcheck', *ADDON))
             if os.path.isfile(p)]
    said = subprocess.run([exe, '--version'], capture_output=True, text=True).stdout.strip()
    return exe, (os.path.normpath(found[0]) if found else None), said or None


def _macros(b):
    """(build `b`'s compiler's own macros, cppcheck's header of them, the build's digest: they, its defines and
    folders, this python)."""
    said = (b.predefined if b.predefined is not None else subprocess.run(
        [b.cc, '-dM', '-E', '-x', 'c'] + list(b.flags) + ['-'], input='', capture_output=True, text=True,
        check=True).stdout) + TESTS
    told = said + repr((b.defines, [i for i in b.includes if not os.path.isabs(i)], b.platform, sys.version_info[:2]))
    return said, '%s %s' % (b.name, hashlib.sha256(told.encode()).hexdigest()[:12])


def _args(b, top, said):
    """cppcheck's arguments for build `b` in the tree laid at `top`: its compiler's macros `said` laid as a header
    cppcheck reads first, the headers it includes first, its defines and folders."""
    with open(os.path.join(top, PREDEFINED), 'w', encoding='utf-8', newline='\n') as f:
        f.write(said)
    forced = [os.path.join(top, d[len('--include='):]) for d in b.defines if d.startswith('--include=')]
    defines = [d for d in b.defines if not d.startswith('--')]
    return (['--std=c11', '--platform=' + b.platform, '--include=' + os.path.join(top, PREDEFINED)]
            + ['--include=' + p for p in forced] + ['-D' + d for d in defines]
            + [x for i in b.includes if os.path.isdir(os.path.join(top, i)) for x in ('-I', i)])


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
#: An include of Python's or numpy's headers: a source reaching them is read on this desk's platform alone, their
#: configuration headers (pyconfig.h, _numpyconfig.h) its own; Linux's macros over Windows' pyconfig.h is no build.
PYTHONIC = re.compile(r'^\s*#\s*include\s*[<"](Python\.h|numpy/)', re.M)


def pythonic(top, paths):
    """The own sources of `paths` laid at `top` whose includes reach Python's or numpy's headers."""
    direct = []
    for path in paths:
        if own(path):
            with open(os.path.join(top, path), encoding='utf-8', errors='replace') as f:
                direct += [path] if PYTHONIC.search(f.read()) else []
    return set(p for p in direct if p.endswith('.c')) | set(includers(top, paths, [p for p in direct
                                                                                   if p.endswith('.h')]))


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
    told = subprocess.run([exe, '--dump', '--quiet', '--enable=missingInclude', '--template={file}:{line}:{id}'] + args
                          + [source], cwd=top,
                          capture_output=True, text=True, encoding='utf-8', errors='replace')
    said = subprocess.run([sys.executable, '-X', 'utf8', addon, os.path.join(top, source + '.dump')],
                          capture_output=True, text=True, encoding='utf-8', errors='replace')
    lines, held, unread, texts = collections.Counter(), collections.Counter(), [], {}
    for line in (told.stdout + told.stderr).splitlines():
        m = TOLD.match(line.strip())
        if m and m.group(3) == SYSTEM:
            continue
        if m and (m.group(3).startswith(UNREAD) or m.group(3) == MISSING):
            unread.append('%s (%s): %s at %s:%s' % (source, b.name, m.group(3), rel(m.group(1), top), m.group(2)))
        elif m and own(rel(m.group(1), top)):
            lines[(rel(m.group(1), top), int(m.group(2)), m.group(3))] += 1
    for line in (said.stdout + said.stderr).splitlines():
        m = FOUND.match(line.strip())
        if m:
            key = (rel(m.group(1), top), int(m.group(2)), m.group(3))
            if held_elsewhere(key, texts, top):
                held[key] += 1
            else:
                lines[marked(key, texts, top)] += 1
    return source, unread, lines, held


def _reached(top, paths):
    """{own source: a digest of it and of every file of `paths` laid at `top` its includes can reach by name}."""
    texts, names = {}, collections.defaultdict(list)
    for path in paths:
        with open(os.path.join(top, path), 'rb') as f:
            texts[path] = f.read()
        names[os.path.basename(path)].append(path)
    told = {p: INCLUDE.findall(t.decode('utf-8', 'replace')) for p, t in texts.items()}
    out = {}
    for source in (p for p in paths if own(p) and p.endswith('.c')):
        seen, todo = {source}, [source]
        while todo:
            for hit in (h for n in told[todo.pop()] for h in names.get(os.path.basename(n), ())):
                if hit not in seen:
                    seen.add(hit)
                    todo.append(hit)
        out[source] = hashlib.sha256(b''.join(p.encode() + b'\0' + texts[p] for p in sorted(seen))).hexdigest()
    return out


def _kept(key):
    """The read kept under `key`, as _one gives it; None where none is."""
    path = os.path.join(CACHE, key + '.json')
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as f:
        laid = json.load(f)
    return (laid['source'], [], collections.Counter({(r[0], r[1], r[2]): r[3] for r in laid['lines']}),
            collections.Counter({(r[0], r[1], r[2]): r[3] for r in laid['held']}))


def _keep(key, read):
    """`read` kept under `key` where it is whole (atomically: a reader meets the old or the new); `read`."""
    source, unread, lines, held = read
    if not unread:
        os.makedirs(CACHE, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=CACHE, suffix='.tmp')
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            json.dump({'source': source, 'lines': [list(k) + [n] for k, n in lines.items()],
                       'held': [list(k) + [n] for k, n in held.items()]}, f)
        os.replace(tmp, os.path.join(CACHE, key + '.json'))
    return read


def _powered(tree, mine):
    """{(path, line, 'p10.4' or 'p10.cc'): n} of the functions of the sources `mine` laid at `tree` past Power of 10's
    page and paths."""
    out = {}
    for path in mine:
        with open(os.path.join(tree, path), encoding='utf-8', errors='replace') as f:
            text = f.read()
        out.update(((path, line, 'p10.4'), n) for (_name, line), n in power10.pages(text).items())
        out.update(((path, line, 'p10.cc'), n) for (_name, line), n in power10.knots(text).items())
    return out


def _known(sources, sums, *by):
    """(the reads kept of `sources`, [(what to keep another's under, the source)]): told by their digests `sums` and what
    reads them, `by`."""
    done, todo = [], []
    for p in sorted(sources):
        kept = hashlib.sha256('\0'.join((*by, sums[p])).encode()).hexdigest()
        hit = _kept(kept)
        done += [hit] if hit else []
        todo += [] if hit else [(kept, p)]
    return done, todo


def _work(b, top, sources, sums, reader):
    """(the key of the build `b`, the reads kept of its `sources`, [(what to keep another's under, `_one`'s arguments)]):
    the tree at `top` linked as the build's own where any is to be read; `reader` cppcheck, its addon, its version."""
    (exe, addon, version), root, (said, key) = reader, os.path.join(top, b.name), _macros(b)
    done, todo = _known(sources, sums, str(version), SELF, key)
    if not todo:
        return key, done, []
    shutil.copytree(os.path.join(top, 'tree'), root, copy_function=os.link)
    args = _args(b, root, said)
    return key, done, [(kept, (exe, addon, b, root, p, args)) for kept, p in todo]


def _most(done, mine, most):
    """(`most` raised to the most any of the reads `done` told of a line of `mine`, the same of what they held)."""
    held = {}
    for _source, _unread, lines, kept in done:
        for into, told in ((most, lines), (held, kept)):
            for key, n in told.items():
                if key[0] in mine and n > into.get(key, 0):
                    into[key] = n
    return most, held


def findings(sources=None, headers=(), index=False, jobs=None):
    """The tree's own C read (`Read`): `sources` and every includer of `headers` (every own source where none
    is told), as staged where `index`; None where cppcheck or its addon is not here."""
    reader = tool()
    if None in reader[:2]:
        return None
    paths = listed(index)
    mine = set(filter(own, paths))
    work, done, keys, asked = [], [], [reader[2], 'power10 page %d knots %d' % (power10.PAGE, power10.KNOTS)], mine
    with tempfile.TemporaryDirectory(prefix='misra_') as top:
        tree = os.path.join(top, 'tree')
        _laid(tree, paths, index)
        native, sums, pages = mine - pythonic(tree, paths), _reached(tree, paths), _powered(tree, mine)
        if sources or headers:
            asked = set(sources or ()) | set(includers(tree, paths, headers))
        for b, built in reads(builds(), mine):
            key, kept, todo = _work(b, top, asked & (built if b.predefined is None else built & native), sums, reader)
            keys.append(key)
            done, work = done + kept, work + todo
        work.sort(key=lambda w: 'quick' not in w[1][4])     # the cores' glue reads CPython's and numpy's whole
        with concurrent.futures.ThreadPoolExecutor(jobs or max(1, (os.cpu_count() or 2) // 2)) as pool:
            done += list(pool.map(lambda w: _keep(w[0], _one(*w[1])), work))
    most, held = _most(done, mine, pages)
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


#: Where a rule that is no MISRA number is laid in a row: past MISRA's last chapter, Power of 10's after all of them.
OTHERS = 99


def _rule(item):
    return tuple(int(x) for x in item[0].split('.')) if item[0][0].isdigit() else (OTHERS, item[0])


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


def _moved(changes):
    """(the paths gone, the paths touched) of `git diff --cached --name-status -M` lines."""
    gone, touched = set(), set()
    for change in changes:
        parts = change.split('\t')
        gone |= {parts[1]} if parts[0][:1] in 'RD' else set()
        touched |= {parts[-1]} if parts[0][:1] != 'D' else set()
    return gone, touched


def _relaid(rows_now, found, gone, whole):
    """The rows `rows_now` as a commit leaves them: those of the files `gone` dropped, those of `whole`, the files read
    whole, as `found`."""
    out = {p: r for p, r in rows_now.items() if p not in gone and p not in whole}
    out.update(rows({k: n for k, n in found.items() if k[0] in whole}))
    return out


def staged(changes, table, head=''):
    """(faults: a file past its row, a source not read whole, a row raised; the table laid anew where a row fell or
    a file went, else None) of the staged `changes` (`git diff --cached --name-status -M` lines), the table's text
    `table` as staged, `head` as HEAD holds it; ([], None) where they touch no own C, cppcheck is not here or the
    table was laid by another reader."""
    gone, touched = _moved(changes)
    up = raised(head, table) if REL in touched else []
    gone, touched = set(filter(own, gone)), set(filter(own, touched))
    version, rows_now = laid(table)
    if not gone | touched or version is None:
        return up, None
    headers = sorted(p for p in touched if p.endswith('.h'))
    read = findings(sorted(p for p in touched if p.endswith('.c')), headers, index=True)
    if read is None or read.version != tuple(version):
        return up, None
    found, whole = counted(read.lines), read.sources | set(headers)
    faults, lowered = up + read.unread + past(found, rows_now, whole), _relaid(rows_now, found, gone, whole)
    return faults, (text(version, lowered) if lowered != rows_now and not faults else None)


def summary(read):
    """A read's lines: by rule, then by folder, the deviated apart, Power of 10's page apart; each source not read
    whole."""
    by_rule, by_dir, dev = collections.Counter(), collections.Counter(), 0
    for (path, rule), n in counted(read.lines).items():
        if deviated(path, rule) or rule.startswith('p10'):
            dev += n if deviated(path, rule) else 0
            continue
        by_rule[rule] += n
        by_dir['/'.join(path.split('/')[:3 if path.startswith('host/') else 2])] += n
    paged = [n for k, n in read.lines.items() if k[2] == 'p10.4']
    knotted = [n for k, n in read.lines.items() if k[2] == 'p10.cc']
    out = ['misra: %d findings in %d rules, %d deviated, %d held elsewhere (HELD), %d sources read, %d not whole'
           % (sum(by_rule.values()), len(by_rule), dev, sum(read.held.values()), len(read.sources), len(read.unread)),
           'power10: %d functions past the page of %d lines, %d lines past it' % (len(paged), power10.PAGE,
                                                                                    sum(paged)),
           'power10: %d functions past %d paths, %d paths past it' % (len(knotted), power10.KNOTS, sum(knotted))]
    out += ['  rule %-24s %6d' % rn for rn in sorted(by_rule.items(), key=lambda kv: -kv[1])]
    out += ['  %-29s %6d' % dn for dn in by_dir.most_common()]
    return out + ['  not whole: ' + u for u in read.unread]


def _checked(read):
    """1 where a file of `read` holds more of a rule than its row, or a source was not read whole: each told."""
    version, table = laid()
    over = read.unread + (past(counted(read.lines), table, {k[0] for k in read.lines})
                          if tuple(version or ()) == read.version else ['misra: the table was laid by another'])
    print('\n'.join(over) or 'misra: no file past its row')
    return 1 if over else 0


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
        return _checked(read)
    print('\n'.join(summary(read)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
