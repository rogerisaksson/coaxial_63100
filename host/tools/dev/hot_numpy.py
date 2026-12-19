#!/usr/bin/env python3
"""No commit adds numpy that the interpreter runs in a loop: C works the arrays there.

    from tools.dev import hot_numpy
    hits = hot_numpy.staged_hits()                           # what the index adds to HEAD: the pre-commit's
    hits = hot_numpy.between('ORIG_HEAD', 'HEAD')            # what a pull or a rebase brought in: incoming.py's
    python -X utf8 host/tools/dev/hot_numpy.py               # the numpy the loops run as the index stands, by folder
    python -X utf8 host/tools/dev/hot_numpy.py --path P      # ... each line of it in the files P names

A numpy call costs the interpreter a microsecond before it has worked an element, allocates what it answers and
branches by type and shape; the cores' C is branch-free, vectorised, laid by cache line. The tree's numpy is not a
fault by itself - most of it is the source its C is traced from -, so a function's numpy (a call on numpy, scipy or
cupy under any name, a method on what one gave, an `@`) counts unless the function is proven off the loop:

- compiled: given to `tools.cores.bodied` or `held` (MAKERS), or called by what is alone; the C runs, not the numpy;
- laid once: a module's own level, `__init__`, `main`, a `laid` (ONCE), a cached function, and what only they call;
- a tool's: called from outside SCOPE alone.

What none of these proves is taken for the loop's (HOT_NUMPY): a function handed on as a value, a closure, a method
some loop's function calls by its name, one nobody calls yet. A hand-written C's numpy twin - its docstring or
its module's names the file, or its own name says twin (TWINNED) - grows with its C alone
(HOT_TWIN): the commit stages both. An array handed over to C as it lies (HANDS) is no use. A commit is stopped where
it adds more uses than it takes away, tree-wide, so a function moved and a call swapped for another pass. Not seen: an
operator or a method on an array no numpy call is named beside.
"""
import argparse
import ast
import collections
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import blobs

#: What runs a loop: the robot's, a craft's and a board's passes, the pages' frames, the cores' glue. Beside it what
#: never does: an identification, the static solver, a text's compiler, numpy's own libm twin, the cores' tracer.
SCOPE = ('host/machine/', 'host/coaxial/', 'host/motor/', 'host/terminal/', 'host/tools/cores/')
OFF = re.compile(r'^host/(machine/(identify|solver|texts|libm)|motor/sysid|tools/cores/(trace|emit|held|orders|kept|libm|'
                 r'vectorized|manifest|model|footprint|reach|terms|defaults|gmo_probe|layout))')
#: The libraries, and the names an array module goes by where it is handed on (`world._np`, a card's or a CPU's `xp`).
ARRAYS, HANDED = frozenset({'numpy', 'scipy', 'cupy'}), frozenset({'np', '_np', 'xp', 'cp'})
#: What compiles a function it is given, by the module's name; what runs once, by a function's own.
MAKERS = {'bodied': frozenset({'on_body', 'on_args', 'on_shapes'}), 'held': frozenset({'compiled', 'batched'})}
ONCE = re.compile(r'^(__init__|main|_*(laid|lay|compiled?|compiles|glued)|_*re(laid|set|load)\w*|\w+_laid)$')
#: What hands an array over, its elements not worked: a view or the layout C reads, a type.
HANDS = frozenset({'asarray', 'ascontiguousarray', 'frombuffer', 'as_array', 'dtype', 'bool_', 'intp', 'float32', 'float64',
                   'int8', 'int16', 'int32', 'int64', 'uint8', 'uint16', 'uint32', 'uint64'})
#: A C file as a docstring names it - its function's twin, or its module's -, and how a function's name says it is one.
NAMED, TWINNED = re.compile(r'\b(\w+)\.c\b'), re.compile(r'_(twin|py|fallback)(\.|$)')
DEFS = (ast.FunctionDef, ast.AsyncFunctionDef)
#: A unit - a function, a method, a closure, a module's or a class's own level - as `read` lays it.
Unit = collections.namedtuple('Unit', 'name method once twin uses calls gives asks hands')


def scoped(path):
    return path.startswith(SCOPE) and not OFF.match(path)


def _chain(node):
    """The names of a dotted expression from its root, through the calls in it: `np.zeros(3).sum` is np, zeros, sum."""
    names = []
    while isinstance(node, (ast.Attribute, ast.Call)):
        if isinstance(node, ast.Attribute):
            names.append(node.attr)
            node = node.value
        else:
            node = node.func
    return ([node.id] if isinstance(node, ast.Name) else ['']) + names[::-1]


def _names(node):
    """The plain names of `a` or `a, b`, in order."""
    return [n for n in (node.elts if isinstance(node, ast.Tuple) else [node]) if isinstance(n, ast.Name)]


def _own(body):
    """(the nodes of `body` but its inner functions' bodies, those functions)."""
    nodes, inner, left = [], [], list(body)
    while left:
        node = left.pop()
        nodes.append(node)
        for child in ast.iter_child_nodes(node):
            if isinstance(child, DEFS + (ast.Lambda,)):
                inner.append(child)
                left += [d for d in child.args.defaults + child.args.kw_defaults if d]
                left += getattr(child, 'decorator_list', [])
            else:
                left.append(child)
    return nodes, inner


class _Reader:

    """One module's units."""

    def __init__(self, path, tree):
        name = path[len('host/'):-len('.py')].replace('/', '.')
        self.module, self.units, self.made = name.removesuffix('.__init__'), [], set()
        self.bound = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                self.bound.update({a.asname or a.name.split('.')[0]: a.name if a.asname else a.name.split('.')[0]
                                   for a in node.names})
            elif isinstance(node, ast.ImportFrom) and node.module:
                self.bound.update({a.asname or a.name: '%s.%s' % (node.module, a.name) for a in node.names})
        self.lends = {f.name: [self.bound.get(n.id, '') for n in _names(at.value)] for f in tree.body
                      if isinstance(f, DEFS) for at in ast.walk(f) if isinstance(at, ast.Return)}
        self.arrays = HANDED | {k for k, v in self.bound.items() if v.split('.')[0] in ARRAYS}
        level = [s for s in tree.body if not isinstance(s, DEFS + (ast.ClassDef,))]
        env = {s.name: s.name for s in tree.body if isinstance(s, DEFS + (ast.ClassDef,))}
        self.methods = {'%s.%s' % (c.name, f.name) for c in tree.body if isinstance(c, ast.ClassDef)
                        for f in c.body if isinstance(f, DEFS)}
        docs = [ast.get_docstring(tree) or '']
        self._unit('', '', level, env, docs, True)
        for s in tree.body:
            if isinstance(s, DEFS):
                self._function(s.name, '', s, env, docs)
            elif isinstance(s, ast.ClassDef):
                inner = docs + [ast.get_docstring(s) or '']
                self._unit(s.name, s.name, [x for x in s.body if not isinstance(x, DEFS)], env, inner, True)
                for f in s.body:
                    if isinstance(f, DEFS):
                        self._function('%s.%s' % (s.name, f.name), s.name, f, env, inner)

    def _function(self, name, owner, node, env, docs):
        doc = '' if isinstance(node, ast.Lambda) else ast.get_docstring(node) or ''
        cached = any('cache' in ast.unparse(d) for d in getattr(node, 'decorator_list', ()))
        self._unit(name, owner, node.body if isinstance(node.body, list) else [node.body], env, docs + [doc],
                   cached or bool(ONCE.match(name.rsplit('.', 1)[-1])))

    def _told(self, node, owner, env):
        """The unit or the import `node` names, dotted; '' where it names neither."""
        if isinstance(node, ast.Name):
            return '%s.%s' % (self.module, env[node.id]) if node.id in env else self.bound.get(node.id, '')
        if not isinstance(node, ast.Attribute):
            return ''
        on = node.value
        if isinstance(on, ast.Name) and on.id == 'self' and '%s.%s' % (owner, node.attr) in self.methods:
            return '%s.%s.%s' % (self.module, owner, node.attr)
        module = self.bound.get(on.id, '') if isinstance(on, ast.Name) else ''.join(self._lent(on)[:1])
        return module and '%s.%s' % (module, node.attr)

    def _lent(self, node):
        """The modules a call of this module's own function gives: one imported late, where it is first asked of."""
        return self.lends.get(node.func.id, []) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) else []

    def _unit(self, name, owner, body, env, docs, once):
        nodes, inner = _own(body)
        named = {id(f): '%s.<%s>' % (name, f.name if isinstance(f, DEFS) else 'lambda %d' % f.lineno) for f in inner}
        env = dict(env, **{f.name: named[id(f)] for f in inner if isinstance(f, DEFS)})
        uses, calls, gives, asks, hands, called, compiled = [], set(), set(), set(), set(), set(), set()
        for node in nodes:
            if isinstance(node, ast.Assign):
                self.bound.update({t.id: m for t, m in zip(_names(node.targets[0]), self._lent(node.value)) if m})
        for node in nodes:
            if isinstance(node, ast.Call):
                chain = _chain(node.func)
                held = chain[0] in self.arrays and (len(chain) > 1 or chain[0] in self.bound)
                if (held or HANDED.intersection(chain[1:-1])) and chain[-1] not in HANDS:
                    uses.append((node.lineno, '.'.join(chain)))
                called.add(id(node.func))
                maker = self.bound.get(chain[0], chain[0]).rsplit('.', 1)[-1]
                if len(chain) == 2 and chain[1] in MAKERS.get(maker, ()) and node.args:
                    self.made.add(self._told(node.args[0], owner, env) or '%s.%s' % (self.module, named.get(id(node.args[0]))))
                    compiled.add(id(node.args[0]))
            elif isinstance(node, (ast.BinOp, ast.AugAssign)) and isinstance(node.op, ast.MatMult):
                uses.append((node.lineno, '@'))
        for node in nodes:
            if id(node) in compiled or not isinstance(node, (ast.Name, ast.Attribute)) or not isinstance(node.ctx, ast.Load):
                continue
            told, call = self._told(node, owner, env), id(node) in called
            if told:
                (calls if call else gives).add(told)
            elif isinstance(node, ast.Attribute):
                (asks if call else hands).add(node.attr)
        twin = sorted({c for d in docs for c in NAMED.findall(d)}) or [''] * bool(TWINNED.search(name))     # '': any C's
        self.units.append(Unit(name, bool(owner) and name.count('.') == 1 and '<' not in name, once, twin, sorted(uses),
                               *(sorted(s) for s in (calls, gives, asks, hands))))
        for f in inner:
            self._function(named[id(f)], owner, f, env, docs)


def read(path, text):
    """(the module's name, its units, what it has compiled) of `path`'s `text`; a text that is no Python holds none."""
    try:
        got = _Reader(path, ast.parse(text))
    except SyntaxError:
        return path, [], []
    return got.module, got.units, sorted(got.made)


def judged(reads):
    """{a unit's dotted name: (its path, its uses, the C files it is the twin of)} of `reads` {path: `read`}: those the
    loops run, or that nothing proves they do not."""
    units, made, methods = {}, set(), collections.defaultdict(list)
    for path, (module, rows, compiled) in reads.items():
        made.update(compiled)
        for row in rows:
            unit = Unit(*row)
            name = '%s.%s' % (module, unit.name) if unit.name else module
            units[name] = (path, unit)
            if unit.method:
                methods[unit.name.rsplit('.', 1)[-1]].append(name)
    once = {name for name, (_path, unit) in units.items() if unit.once}
    users, seeds, handed = collections.defaultdict(set), set(), set()
    ties = {}
    for name, (path, unit) in units.items():
        ours = scoped(path)
        ties[name] = {t for t in unit.calls if t in units} | {m for a in unit.asks for m in methods[a]}
        for told in ties[name] - {name}:
            (users[told].add(name) if ours else seeds.add(told))
        if ours:
            handed |= {t for t in unit.gives if t in units} | {m for a in unit.hands for m in methods[a]}
    proven = _reached(once | (made & set(units)) | {s for s in seeds if not units[s][1].method}, ties, frozenset())
    loose = {n for n in units if n not in once and (n in handed or n not in proven or not users[n] and n not in made | seeds)}
    hot = _reached({n for n in loose if scoped(units[n][0])}, ties, once, frozenset(made))
    return {n: (units[n][0], units[n][1].uses, units[n][1].twin) for n in hot if scoped(units[n][0]) and units[n][1].uses}


def _reached(starts, ties, apart, ends=frozenset()):
    """What `starts` call, and what that calls, none of `apart`; what is in `ends` reached, not gone on from."""
    seen, left = set(), [s for s in starts if s not in apart]
    while left:
        name = left.pop()
        if name not in seen:
            seen.add(name)
            left += [t for t in ties[name] if t not in apart] if name not in ends else []
    return seen


def grown(now, before, c_files):
    """The hits of a commit: `now` its `judged`, `before` its parents' (the first the one it stands on), `c_files` the
    C it changes. HOT_NUMPY where the loops' numpy grew over the whole tree, HOT_TWIN where a twin's grew and no C it
    names - the file, or one its name begins - is changed."""
    hits = []
    for rule in ('HOT_NUMPY', 'HOT_TWIN'):
        twins = rule == 'HOT_TWIN'
        count = [{n: (path, uses, twin) for n, (path, uses, twin) in tree.items() if bool(twin) == twins}
                 for tree in [now] + before]
        sizes = [{name: len(row[1]) for name, row in tree.items()} for tree in count]
        for name in sorted(blobs.grown(sizes[0], sizes[1:])):
            path, uses, twin = count[0][name]
            if any(os.path.basename(c).startswith(tuple(twin)) for c in c_files if twins):
                continue
            was = collections.Counter(what for tree in count[1:2] if name in tree for _line, what in tree[name][1])
            for line, what in uses:
                was[what] -= 1
                if was[what] < 0:
                    hits.append({'rule': rule, 'path': path, 'line': line, 'detail': '%s in %s: %s' % (
                        what, name, 'a C\'s twin, %s not in the commit' % (' or '.join(t + '.c' for t in twin if t) or 'its C')
                        if twins
                        else 'the interpreter runs it in a loop')})
    return sorted(hits, key=lambda h: (h['path'], h['line'], h['rule']))


def _judged(refs):
    trees = [blobs.listed(ref, ('.py',)) for ref in refs]
    trees = [{p: b for p, b in tree.items() if '/tests/' not in p} for tree in trees]
    return [judged(reads) for reads in blobs.read('hot_numpy', [__file__], read, trees)]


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


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--path', action='append', default=[], help='each line of the files whose path holds this')
    args = p.parse_args(argv)
    hot = _judged([None])[0]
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
