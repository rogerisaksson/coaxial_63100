#!/usr/bin/env python3
"""No commit adds array work that the interpreter runs in a loop: the cores' C does it there.

    from tools.dev import hot_numpy
    hits = hot_numpy.staged_hits()                           # what the index adds to HEAD: the pre-commit's
    hits = hot_numpy.between('ORIG_HEAD', 'HEAD')            # what a pull or a rebase brought in: incoming.py's
    python -X utf8 host/tools/dev/hot_numpy.py               # the numpy the loops run as the index stands, by folder
    python -X utf8 host/tools/dev/hot_numpy.py --path P      # ... each line of it in the files P names

A numpy call costs the interpreter a microsecond before it has worked an element, allocates what it answers and
branches by type and shape; the cores' C is branch-free, vectorised, laid by cache line. The tree's numpy is not a
fault by itself - most of it is the source its C is traced from -, so a function's uses count unless the function is
proven off the loop. A use: a call on an array library under any name the module gives it (hot_reader.ARRAYS, imported by a
statement, a star or `import_module`, or bound to another name), an array's own method (WORKED), an `@`, and a `for`,
`while` or comprehension that reckons with what it indexes (LOOP). Off the loop:

- compiled: given to `tools.cores.bodied` or `held` (MAKERS), or called by what is alone; the C runs, not the numpy -
  unless a loop's function calls it by its own name;
- laid once: a module's own level, `__init__`, `main`, a `laid` (ONCE), a cached function, and what only they call -
  but one that works arrays and is once by its name alone counts where a loop's function calls it;
- a tool's: called from the folders OFF names alone; one a loop's function calls is the loop's, wherever it stands.

What none of these proves is taken for the loop's (HOT_NUMPY): a function handed on as a value, a closure, a method
some loop's function calls by its name, one nobody calls yet. A hand-written C's numpy twin - its docstring or
its module's names the file, its own name says twin (TWINNED), or the twin alone calls it - grows with its C alone
(HOT_TWIN): the commit stages both. An array handed over to C as it lies (HANDS) is no use. A commit is stopped where
it adds more uses than it takes away among the passes or among the pages (SIDES), so a function moved and a call swapped
for another pass. Not seen: an operator between two arrays (`a * b`), whose kind no text tells.
"""
import argparse
import collections
import itertools
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import blobs, hot_reader
from tools.dev.hot_reader import NAMED_SO, Unit, read

#: What runs no loop of its own: the tools but the cores' glue, the chat and its bridge, an identification, the static
#: solver, a text's compiler. Every other folder is taken for a loop's, one not yet there too. The tracer (TRACER), which
#: runs numpy to compile it, and numpy's libm twin are never a loop's.
OFF = re.compile(r'^host/(tools/(?!cores/)|examples/|coaxial_(mcp|ollama)/|testline|machine/(identify|solver|texts)/|motor/sysid\.py)')
TRACER = re.compile(r'^host/(machine/libm\w*|tools/cores/(trace\w*|emit|held|orders|kept|bodied|bound|arguments|libm\w*|vectorized|'
                    r'manifest|model|footprint|reach|terms|defaults|gmo_probe|layout|build))\.py$')
#: The passes' side and the pages': what leaves one is no room for more in the other.
SIDES = re.compile(r'^host/(coaxial|terminal)/')


def scoped(path):
    """Whether `path` may hold a loop's own functions."""
    return path.startswith('host/') and not OFF.match(path) and not TRACER.match(path)


def _placed(reads):
    """({a unit's dotted name: (its path, it)}, {a method's name: the units of it}, what is compiled) of `reads`."""
    units, made, methods = {}, set(), collections.defaultdict(list)
    for path, (module, rows, compiled) in reads.items():
        made.update(compiled)
        for row in rows:
            unit = Unit(*row)
            name = '%s.%s' % (module, unit.name) if unit.name else module
            units[name] = (path, unit)
            if unit.method:
                methods[unit.name.rsplit('.', 1)[-1]].append(name)
    return units, methods, made & set(units)


def _tied(units, methods):
    """({unit: what it calls}, what a loop's folder calls, what a tool's alone does, what is handed on as a value)."""
    ties, users, seeds, handed = {}, set(), set(), set()
    for name, (path, unit) in units.items():
        ties[name] = {t for t in unit.calls if t in units} | {m for a in unit.asks for m in methods.get(a, ())}
        (users if scoped(path) else seeds).update(ties[name] - {name})
        if scoped(path):
            handed |= {t for t in unit.gives if t in units} | {m for a in unit.hands for m in methods.get(a, ())}
    return ties, users, seeds, handed


def _hot(units, methods, made):
    """({a unit the loops run, or that nothing proves they do not: the C files it is the twin of}) of `units`: what a twin
    alone calls is its C's twin too, run where no C is."""
    ties, users, seeds, handed = _tied(units, methods)
    once = {name for name, (_path, unit) in units.items() if unit.once}
    twins = {name: unit.twin for name, (_path, unit) in units.items() if unit.twin and name not in once}
    proven = _reached(once | made | {s for s in seeds if not units[s][1].method}, ties, frozenset())
    unused = set(units) - users - made - seeds
    under = _reached(twins, ties, once) - set(twins)
    loose = (handed - made | (set(units) - proven) | unused) - once         # one compiled is: its C is what is handed on
    hot = _reached({n for n in loose - under if scoped(units[n][0])}, ties, once, frozenset(made) | set(twins))
    out = {n: twins.get(n, []) for n in hot}
    for twin in sorted(set(twins) & (loose | hot)):
        out.setdefault(twin, twins[twin])
        for name in _reached([twin], ties, once, frozenset(made)) - set(out) - proven:
            out[name] = twins[twin]
    return out


def judged(reads):
    """{a unit's dotted name: (its path, its uses, the C files it is the twin of)} of `reads` {path: `read`}: those the
    loops run, or that nothing proves they do not."""
    units, methods, made = _placed(reads)
    found = {}
    for name, twin in _hot(units, methods, made).items():
        path, unit = units[name]
        uses = [u for u in unit.uses if not (u[1][0] == '.' and methods.get(u[1][1:]))]         # a class's own of that name
        laid = [t for call in unit.calls for t in (call, call + '.__init__') if t in units and t != name]
        uses += [(unit.at, '%s laid anew' % t) for t in laid if units[t][1].once == NAMED_SO and units[t][1].uses]
        if uses and not TRACER.match(path):
            found[name] = (path, uses, twin)
    return found


def _reached(starts, ties, apart, ends=frozenset()):
    """What `starts` call, and what that calls, none of `apart`; what is in `ends` reached, not gone on from."""
    seen, left = set(), [s for s in starts if s not in apart]
    while left:
        name = left.pop()
        if name not in seen:
            seen.add(name)
            left += [t for t in ties[name] if t not in apart] if name not in ends else []
    return seen


#: A unit that stands nowhere: no path, no uses, no C it is the twin of.
NONE: tuple[str, list, list] = ('', [], [])


def _kind(what):
    """What a use is whatever its array module is called: `divide` of `np.divide` and of `self._np.divide`."""
    return what.rsplit('.', 1)[-1]


def _new(uses, before):
    """The `uses` [(line, what)] of a unit past those it had `before`."""
    had = collections.Counter(_kind(what) for _line, what in before)
    out = []
    for line, what in uses:
        had[_kind(what)] -= 1
        out += [(line, what)] if had[_kind(what)] < 0 else []
    return out


def _grown(rule, trees, c_files):
    """`grown`'s hits of one rule on one side: `trees` the units of it, now and before. What a unit holds past its own
    before is paid by the same use gone from another, moved there: counted by number alone, a loop new in one
    package was paid by any taken out of the next."""
    now, *before = trees
    gone = collections.Counter(_kind(what) for name, (_path, uses, _twin) in before[0].items()
                               if len(uses) > len(now.get(name, NONE)[1]) for _line, what in _new(uses, now.get(name, NONE)[1]))
    hits = []
    for name, (path, uses, twin) in sorted(now.items()):
        if len(uses) <= max(len(tree.get(name, NONE)[1]) for tree in before):
            continue
        if rule == 'HOT_TWIN' and any(os.path.basename(c).startswith(tuple(twin)) for c in c_files):
            continue
        why = ("a C's twin, %s not in the commit" % (' or '.join(t + '.c' for t in twin if t) or 'its C')
               if rule == 'HOT_TWIN' else 'the interpreter runs it in a loop')
        for line, what in _new(uses, before[0].get(name, NONE)[1]):
            gone[_kind(what)] -= 1
            hits += [{'rule': rule, 'path': path, 'line': line, 'detail': '%s in %s: %s' % (what, name, why)}] * (gone[_kind(what)] < 0)
    return hits


def grown(now, before, c_files):
    """The hits of a commit: `now` its `judged`, `before` its parents' (the first the one it stands on), `c_files` the
    C it changes. HOT_NUMPY where the passes' or the pages' uses grew, HOT_TWIN where a twin's grew and no C it
    names - the file, or one its name begins - is changed."""
    trees = [now] + [{n: (path, uses, now[n][2] if n in now else twin) for n, (path, uses, twin) in tree.items()}
                     for tree in before]                                    # a function named a twin since is no growth
    hits = []
    for rule, pages in itertools.product(('HOT_NUMPY', 'HOT_TWIN'), (False, True)):
        hits += _grown(rule, [{n: row for n, row in tree.items() if bool(row[2]) == (rule == 'HOT_TWIN')
                               and bool(SIDES.match(row[0])) == pages} for tree in trees], c_files)
    return sorted(hits, key=lambda h: (h['path'], h['line'], h['rule']))


def _reads(refs):
    trees = [blobs.listed(ref, ('.py',)) for ref in refs]
    trees = [{p: b for p, b in tree.items() if '/tests/' not in p} for tree in trees]
    return blobs.read('hot_numpy', [hot_reader.__file__], read, trees)


def _judged(refs):
    return [judged(reads) for reads in _reads(refs)]


def traced(refs):
    """Each of the commits `refs`'s (the index's where None) functions given to a compiler, by their dotted names: the C
    made of one takes what the function does, by its place."""
    return [{name for _module, _units, made in reads.values() for name in made} for reads in _reads(refs)]


def _changed(*refs):
    return [p for p in blobs.git('diff', '--name-only', *refs).splitlines() if p.endswith(('.py', '.c', '.h'))]


def staged_hits():
    """What the index adds to the commit it will stand on, or to both a merge joins."""
    changed = _changed('--cached')
    if not any(p.endswith('.py') for p in changed):
        return []
    now, *before = _judged([None] + blobs.parents())
    return grown(now, before, [p for p in changed if not p.endswith('.py')])


def between(a, b):
    """What the way from commit `a` to commit `b` added."""
    changed = _changed(a, b)
    if not any(p.endswith('.py') for p in changed):
        return []
    was, now = _judged([a, b])
    return grown(now, [was], [p for p in changed if not p.endswith('.py')])


def standing():
    """The index's `judged`: what stands, the debt a commit may not add to."""
    return _judged([None])[0]


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--path', action='append', default=[], help='each line of the files whose path holds this')
    args = p.parse_args(argv)
    hot = standing()
    by = collections.Counter()
    for name, (path, uses, twin) in sorted(hot.items()):
        by['/'.join(path.split('/')[1:3]) + (' (a C\'s twin)' if twin else '')] += len(uses)
        for line, what in uses if any(q in path for q in args.path) else ():
            print('%s:%d %s in %s%s' % (path, line, what, name, ', a C\'s twin' if twin else ''))
    for folder, n in by.most_common():
        print('%6d %s' % (n, folder))
    print('hot-numpy: %d uses in %d functions no C runs' % (sum(by.values()), len(hot)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
