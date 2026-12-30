#!/usr/bin/env python3
"""No commit adds a number or a file's name that no definition states: specs, named constants, reasons.

    from tools.dev import magic_static
    hits = magic_static.staged_hits()                        # what the index adds to HEAD: the pre-commit's
    hits = magic_static.between('ORIG_HEAD', 'HEAD')         # what a pull or a rebase brought in: incoming.py's
    python -X utf8 host/tools/dev/magic_static.py            # what stands in the tree, by rule and folder
    python -X utf8 host/tools/dev/magic_static.py --path P   # ... each line of it in the files P names

docs/CONSTANTS.md says who owns a value: a spec (.toml) what the hardware and a build are, the meta-compiler what
follows from them, a named constant the rest, its unit and reason said. Own Python and C are read, tests aside:

- MAGIC_NUMBER: a number inside a function that is no count, unit's factor or power (tools/dev/magic_audit.py), a
  command line's argument aside;
- MAGIC_NAME: a file's name, an absolute path, an address, a port or a variable of the environment inside a function
  (NAMES);
- MAGIC_COPY: a named constant a spec or another module states already, by a word of its name and its value, unless
  test_mirrors holds the two alike (MIRRORED); a name of NAMES' kind that another module states, by its value alone;
- MAGIC_UNSAID: a named number nothing tells of: no comment on its line or over its block, no docstring under it, its
  name in no docstring of its module or class - and no meaning its value itself tells: one of mathematics' (MATHS),
  the next of an enumeration, a colour of three bytes, a character's code;
- MAGIC_CODE: a whole number past one that `==`, `!=` or a `case` tells a code by, no count's (tools/dev/bare_codes.py);
- MAGIC_UNREAD: a text that is no Python or no TOML, which none of these could read.

The meta-compiler's own files (SOLVERS) are definitions: their numbers stand where the numbers belong.

Under the roots magic_audit holds at none, one number stops the commit. Elsewhere and by the other rules a commit is
stopped where it adds more than it takes away in a package: what is moved or swapped there for another passes.
"""
import argparse
import ast
import collections
import math
import os
import re
import sys
import tomllib

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import bare_codes, blobs, known_numbers, magic_audit, misra, power10, token_budget

ENDS = ('.py', '.c', '.h', '.toml')
#: A string that is a file's name, an absolute path, an address, a port or an environment's variable of ours, whole; an
#: ending or a glob alone is none.
NAMES = re.compile(r'(?:[^\s*?]*[\w%})]\.(?:toml|jsonl?|lisp|[ct]sv|png|jpe?g|svg|gif|bmp|webp|np[yz]|bin|log|txt|md|[ch]|py|js'
                   r'|html|css|dll|so|exe|fbx|step|stl|obj|glb|xml|ya?ml|pkl|db|sqlite|elf|hex|resc?|repl|ps1|sh|lock|cfg|ini'
                   r'|ioc|ld|onnx|pt|mp4|wav|zip|gz|tar|whl|cmake|ipynb|pdf)|COAXIAL_[A-Z0-9_]+'
                   r'|(?:[A-Za-z]:[\\/]|~/|/(?:tmp|usr|etc|var|home|dev|opt|mnt|proc|sys)/)\S*|\w+://\S+'
                   r'|\d{1,3}(?:\.\d{1,3}){3}(?::\d+)?|localhost(?::\d+)?|COM\d+)')
#: Digits a value must carry to be taken for a copy of another: fewer meet by chance; and the words that tie none.
DIGITS, WORD = 3, 3
#: The suite that holds the host's and the C's constants alike, by their names.
MIRRORED = 'host/tests/test_mirrors.py'
#: The meta-compiler: what states a build's ratios and solves the rest of them (docs/CONSTANTS.md's owners).
SOLVERS = ('host/machine/body/compile', 'host/machine/body/peripherals_cfg.py', 'host/machine/aircraft/compile.py',
           'host/machine/aircraft/design.py')
#: The numbers mathematics states, each with its halves, doubles and inverses; how near a float32's digits hold them.
MATHS = tuple(v * k for v in (math.pi, math.e, math.sqrt(2.0), math.sqrt(3.0), math.log(2.0), math.log2(math.e),
                              math.log(10.0), 1.0 / 3.0, math.pi / 180.0) for k in (0.5, 1.0, 2.0))
NEAR = 1e-6
#: A colour's greatest byte.
BYTE = 255
#: What marks a comment in Python and in C, its line's beginning or its end.
SAID_PY, SAID_C = ('#',), ('/*', '//', '*/')
#: A rule drawn across a file: a heading, no reason.
BANNER = re.compile(r'[-=]{4}')
#: A C constant: its name, its number.
DEFINED = re.compile(r'^(?:\s*#\s*define\s+(\w+)\s+|(?:static\s+)?const\s+\w+\s+(\w+)\s*=\s*)\(?(-?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?)[fFuUlL]*\)?')
#: A C macro that reckons: its name, what it stands for; and a number in that.
MACRO = re.compile(r'^\s*#\s*define\s+(\w+)(?:\([^)]*\))?\s+(.*)')
IN_MACRO = re.compile(r'(?<![\w.])(\d+\.\d*(?:[eE][-+]?\d+)?|\d+[eE][-+]?\d+)[fFlL]?\b')
#: What is a definition where it stands, its meaning beside it: a command line's argument and help; and a C struct's
#: layout, its sizes the C's.
ARGUMENT, LAYOUT = 'add_argument', '_fields_'


def owned(path):
    """Whether `path` is read: own Python and C, no test's, and the specs."""
    if path.endswith('.toml') or path == MIRRORED:
        return path.startswith('host/')
    if '/tests/' in path or '/test/' in path or path.endswith(magic_audit.UNREAD) or '/notebook' in path:
        return False
    return path.startswith('host/') if path.endswith('.py') else misra.own(path)


def _maths(value):
    """Whether `value` is one of MATHS, or its inverse."""
    return any(math.isclose(value, m, rel_tol=NEAR) or math.isclose(value * m, 1.0, rel_tol=NEAR) for m in MATHS)


def _tells(node):
    """Whether the value `node` tells its own meaning: a colour of three bytes, or a tuple of them; a character."""
    if isinstance(node, ast.Call):
        return getattr(node.func, 'id', '') == 'chr'
    if not isinstance(node, ast.Tuple) or not node.elts:
        return False
    whole = [n.value for n in node.elts if isinstance(n, ast.Constant) and type(n.value) is int and 0 <= n.value <= BYTE]
    return len(whole) == len(node.elts) == 3 or all(_tells(n) for n in node.elts)


def digits(value):
    """The significant digits of `value` as written."""
    return len(repr(abs(float(value))).split('e')[0].replace('.', '').strip('0'))


def _words(name):
    return {w for w in re.split(r'[_\W]+', name.lower()) if len(w) >= WORD and not w.isdigit()}


def _stated(table, at=()):
    """[key, value] of a spec's every number, the key its last two names."""
    if isinstance(table, (dict, list)):
        pairs = table.items() if isinstance(table, dict) else [(None, v) for v in table]
        return [row for k, v in pairs for row in _stated(v, at + (k,) if k is not None else at)]
    return [['.'.join(at[-2:]), abs(float(table))]] if type(table) in (int, float) else []


def _said(lines, first, last, marks):
    """Whether lines `first` to `last` (from 1) carry a comment, one of `marks`, or the block they stand in opens on
    one, an empty line between them at most."""
    if any(mark in line for line in lines[first - 1:last] for mark in marks):
        return True
    empty = 0
    for line in reversed(lines[:first - 1]):
        told = line.strip()
        empty += not told
        if empty > 1 or told.startswith(('def ', 'class ', 'import ', 'from ')):
            return False
        if told and (told.startswith(marks) or told.endswith(marks)):
            return not BANNER.search(told)
        if told and empty:
            return False
    return False


def _words_of(*nodes):
    """The words of the docstrings of `nodes`, an article's length left out: the constants they name are told of there."""
    return {word for node in nodes for word in re.findall(r'\w+', ast.get_docstring(node) or '') if len(word) > 1}


def _arguments(tree):
    """The calls that state a command line's arguments in `tree`."""
    return [n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, 'attr', '') == ARGUMENT]


def _needs(value):
    """Whether the number `value` needs a name: neither trivial nor mathematics' own."""
    if not isinstance(value, (int, float)):
        return False
    return not magic_audit.trivial(value) and not _maths(abs(float(value)))


def _numbers(path, text, arguments):
    """The hits of the numbers in the functions of a Python `text`, its command line's `arguments` aside."""
    stated = set() if magic_audit.held(path) else {
        at for n in arguments for at in range(n.lineno, (n.end_lineno or n.lineno) + 1)}
    return [['MAGIC_NUMBER', line, '%r in %s' % (value, scope)]
            for _p, line, scope, value in magic_audit.scan_py(path, text)
            if line not in stated and not path.startswith(SOLVERS) and not _maths(abs(value))]


def _in_functions(tree, stated):
    """The hits of the files, paths and addresses named in the functions of `tree`, docstrings and `stated` aside."""
    hits = []
    for fn in [n for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]:
        told = stated | {id(s.value) for s in ast.walk(fn) if isinstance(s, ast.Expr)}
        hits += [['MAGIC_NAME', n.lineno, '%r in %s' % (n.value, fn.name)] for n in ast.walk(fn)
                 if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in told
                 and NAMES.fullmatch(n.value)]
    return hits


def _in_scripts(tree, stated):
    """The hits of what the guards `if __name__ == '__main__':` of `tree` run."""
    ran = [n for guard in magic_audit.level(tree.body) if _guards(guard) for s in guard.body for n in ast.walk(s)
           if isinstance(n, ast.Constant) and id(n) not in stated]
    return [['MAGIC_NAME' if isinstance(n.value, str) else 'MAGIC_NUMBER', n.lineno, '%r in a script' % (n.value,)]
            for n in ran if (NAMES.fullmatch(n.value) if isinstance(n.value, str) else _needs(n.value))]


def _unsaid(s, under, name, docs, lines):
    """Whether the constant `name` that `s` lays has a number nothing tells of; `under` the statement after `s`, `docs`
    the words of the docstrings over it."""
    coded = {id(a) for n in ast.walk(s.value) if isinstance(n, ast.Call) and _tells(n) for a in n.args}
    if not any(isinstance(n, ast.Constant) and id(n) not in coded and _needs(n.value) for n in ast.walk(s.value)):
        return False
    told = (name == LAYOUT or _tells(s.value) or docs.intersection(re.findall(r'\w+', name))
            or isinstance(under, ast.Expr) and isinstance(under.value, ast.Constant))
    return not told and not _said(lines, s.lineno, s.end_lineno, SAID_PY)


def _constants(level, docs, lines):
    """(the hits, the named numbers and names [name, value, line]) of a module's or a class's own `level`."""
    hits, named, last, body = [], [], math.nan, magic_audit.level(level.body)
    for s, under in zip(body, body[1:] + [None]):
        target = s.targets[0] if isinstance(s, ast.Assign) else s.target if isinstance(s, ast.AnnAssign) and s.value else None
        if target is None or isinstance(target, ast.Subscript):                     # a table's entry: the table tells
            continue
        now = s.value.value if isinstance(s.value, ast.Constant) and type(s.value.value) is int else math.nan
        counted, last, name = now == last + 1, now, ast.unparse(target)
        hits += [['MAGIC_UNSAID', s.lineno, name]] if not counted and _unsaid(s, under, name, docs, lines) else []
        named += [[ast.unparse(t), v, s.lineno] for t, v in _pairs(target, s.value)]
    return hits, named


def _python(path, text):
    tree, lines = ast.parse(text), text.splitlines()
    arguments = _arguments(tree)
    stated = {id(n) for call in arguments for n in ast.walk(call)}
    hits, named = _numbers(path, text, arguments) + _in_functions(tree, stated) + _in_scripts(tree, stated), []
    hits += [['MAGIC_CODE', line, what] for line, what in bare_codes.of_python(tree, lines)]
    for level in [tree] + [n for n in magic_audit.level(tree.body) if isinstance(n, ast.ClassDef)]:
        told, laid = _constants(level, _words_of(tree, level), lines)
        hits, named = hits + told, named + laid
    return hits, named


def _guards(node):
    """Whether `node` is a script's guard, `if __name__ == '__main__':`."""
    return isinstance(node, ast.If) and '__main__' in ast.unparse(node.test)


def _pairs(target, value):
    """[(target, value)] of `A = 1.5` or `A, B = 1.5, 'x.y'`: each constant a number not trivial, or a NAMES name."""
    both = isinstance(target, ast.Tuple) and isinstance(value, ast.Tuple) and len(target.elts) == len(value.elts)
    out = []
    for t, v in zip(target.elts, value.elts) if both else [(target, value)]:
        v = v.operand if isinstance(v, ast.UnaryOp) and isinstance(v.op, ast.USub) else v
        held = v.value if isinstance(v, ast.Constant) else None
        if isinstance(held, str) and NAMES.fullmatch(held):
            out.append((t, held))
        elif isinstance(held, (int, float)) and _needs(held):
            out.append((t, abs(float(held))))
    return out


def _macro_unsaid(lines, at):
    """The name of the macro line `at` of C `lines` defines where it reckons with a number nothing tells of, else ''."""
    macro = MACRO.match(lines[at - 1])
    said = IN_MACRO.findall(re.sub(r'"[^"]*"', '', macro[2])) if macro else []
    return macro[1] if macro and any(_needs(float(n)) for n in said) and not _said(lines, at, at, SAID_C) else ''


def _c(path, text):
    hits = [['MAGIC_NUMBER', line, '%r' % value] for _p, line, _scope, value in magic_audit.scan_c(path, text)
            if not _maths(abs(value))] + [['MAGIC_CODE', line, what] for line, what in bare_codes.of_c(text)]
    lines, named, last = text.splitlines(), [], math.nan
    for at, line in enumerate(lines, 1):
        got = DEFINED.match(line)
        if not got:
            macro = _macro_unsaid(lines, at)
            hits += [['MAGIC_UNSAID', at, macro]] if macro else []
            continue
        name, value = got[1] or got[2], float(got[3])
        counted, last = value == last + 1.0, value
        if _needs(int(value) if value.is_integer() else value):
            named.append([name, abs(value), at])
            hits += [['MAGIC_UNSAID', at, name]] if not counted and not _said(lines, at, at, SAID_C) else []
    return hits, named


def read(path, text):
    """(its hits [rule, line, what], its named numbers [name, value, line], a spec's [key, value]) of `path`'s `text`."""
    if token_budget.GENERATED in text.split('\n', 1)[0]:
        return [], [], []
    try:
        if path.endswith('.toml'):
            return [], [], _stated(tomllib.loads(text))
        if path == MIRRORED:
            return [], [], [[n.value, None] for n in ast.walk(ast.parse(text)) if isinstance(n, ast.Constant)
                            and isinstance(n.value, str) and n.value.isidentifier()]
        hits, named = (_python if path.endswith('.py') else _c)(path, text)
    except (SyntaxError, tomllib.TOMLDecodeError) as fault:
        return [['MAGIC_UNREAD', getattr(fault, 'lineno', 0) or 0, str(fault)]], [], []
    return hits, [row for row in named if isinstance(row[1], str) or digits(row[1]) >= DIGITS], []


def _copied(name, value, rows, spec, alike):
    """The hits of the constant `name` of `value` that `rows` [(path, line)] state: `spec`'s of that value, [(a spec's
    file, its key)]; `alike` the names test_mirrors holds."""
    if isinstance(value, str):                                           # a name states itself, whatever it is called
        return [('MAGIC_COPY', path, line, '%r, also in %s' % (value, rows[0][0])) for path, line in rows
                if path != rows[0][0]]
    of = [(f, key) for f, key in spec if _words(name) & _words(key)]
    if of:
        return [('MAGIC_COPY', path, line, '%s = %g, %s of %s' % ((name, value) + of[0][::-1])) for path, line in rows]
    return [('MAGIC_COPY', path, line, '%s = %g, also in %s' % (name, value, rows[0][0])) for path, line in rows[1:]
            if name not in alike]


def judged(reads):
    """[(rule, path, line, what)] of `reads` {path: `read`}: each file's own, and the constants stated twice."""
    hits = [(rule, path, line, what) for path, (own, _named, _spec) in reads.items() for rule, line, what in own]
    spec, held = collections.defaultdict(list), collections.defaultdict(list)
    alike = {name for name, _value in reads.get(MIRRORED, ([], [], []))[2]}
    for path, (_own, named, stated) in sorted(reads.items()):
        for key, value in stated:
            spec[value].append((os.path.basename(path), key))
        for name, value, line in named:
            held['' if isinstance(value, str) else name.lstrip('_'), value].append((path, line))
    for (name, value), rows in held.items():
        hits += _copied(name, value, rows, spec.get(value, ()), alike)
    return hits


def _side(path):
    return '/'.join(path.split('/')[:2]), magic_audit.held(path)


def grown(now, before):
    """What `now` (`judged`) adds to each of `before`, its parents': the hits, each rule's and each package's (its path's
    first two names) apart, the roots magic_audit holds at none apart from the rest."""
    hits = []
    trees = [collections.defaultdict(collections.Counter) for _ in [now] + before]
    for tree, rows in zip(trees, [now] + before):
        for rule, path, _line, what in rows:
            tree[rule, _side(path)][path, what] += 1
    for group, counts in trees[0].items():
        more = blobs.grown(counts, [tree[group] for tree in trees[1:]])
        for rule, path, line, what in sorted(now, reverse=True):
            if (rule, _side(path)) == group and more.get((path, what), 0) > 0:
                more[path, what] -= 1
                hits.append({'rule': rule, 'path': path, 'line': line, 'detail': what})
    return sorted(hits, key=lambda h: (h['path'], h['line'], h['rule']))


def _judged(refs):
    trees = [{p: b for p, b in blobs.listed(ref, ENDS, '.').items() if owned(p)} for ref in refs]
    rules = [m.__file__ for m in (bare_codes, magic_audit, known_numbers, power10)]
    return [judged(reads) for reads in blobs.read('magic_static', [__file__] + rules, read, trees)]


def staged_hits():
    """What the index adds to the commit it will stand on, or to both a merge joins."""
    if not any(owned(p) for p in blobs.git('diff', '--cached', '--name-only').splitlines() if p.endswith(ENDS)):
        return []
    now, *before = _judged([None] + blobs.parents())
    return grown(now, before)


def between(a, b):
    """What the way from commit `a` to commit `b` added."""
    was, now = _judged([a, b])
    return grown(now, [was])


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--path', action='append', default=[], help='each line of the files whose path holds this')
    args = p.parse_args(argv)
    by = collections.defaultdict(collections.Counter)
    for rule, path, line, what in sorted(_judged([None])[0], key=lambda h: h[1:3]):
        by[rule]['/'.join(path.split('/')[:3])] += 1
        if any(q in path for q in args.path):
            print('%s:%d [%s] %s' % (path, line, rule, what))
    for rule, folders in sorted(by.items()):
        print('%6d %s: %s' % (sum(folders.values()), rule, ', '.join('%s %d' % f for f in folders.most_common(6))))
    return 0


if __name__ == '__main__':
    sys.exit(main())
