#!/usr/bin/env python3
"""The hot loop's static rules: no branch, loop or dict, no thread, no held GIL, no SIMD loop lost.

    from tools.dev import hot_static
    hits = hot_static.staged_hits(items)             # (path, text) each, as staged: the pre-commit's
    hits = hot_static.simd(paths)                    # the cores' sources among `paths`, built here
    python -X utf8 host/tools/dev/hot_static.py      # the same rules on the tree as it stands; 1 where one bites

What the robot's 1 kHz pass runs is held to five rules, each hit a {rule, path, line, detail}:

- HOT_BRANCH: the law's core and renderer (PURE, INNER, MODAL) hold no `if`, no conditional expression, no
  `while`, `match` or `try`, no `and` or `or`, no class, lambda or `with`, no filter in a comprehension: a choice
  is a number of 0 or 1 (test_ortho_texts holds the same modules, by these names).
- HOT_LOOP_OR_DICT: PURE holds no `for` and no dict either - its state is flat arrays laid once, data-oriented.
- HOT_THREAD: nothing under LAW starts a thread or a pool: a Python thread beside the loop takes the interpreter
  from it, a pass's worth at a time.
- HOT_GIL: a compiled part's and the step's C run with the interpreter let go (quick*.c: their calls between
  Py_BEGIN_ALLOW_THREADS and Py_END_ALLOW_THREADS); no C calls back into it (PyGILState_Ensure); no library is
  loaded holding it, no callback typed to take it (ctypes' PyDLL, pythonapi, PYFUNCTYPE) under GIL.
- HOT_SIMD: a core's source (`vectorized.sources`) keeps every loop its row says the compiler vectorises
  (`vectorized_rows`), built here a target at a time from the tree as it stands; no hit where this host has no
  compiler or no section of the table (test_vectorized tells that).
- HOT_SEARCH: no function under LAW searches the disk or the import path (SEARCHES, a path's glob): a PATH search
  once cost 2.9 ms a pass. A module is imported by an `import` statement, not by its name.
- HOT_IO: no function under LAW opens a file, prints, logs, writes a stream or sleeps (IO): a gate writer's close
  once ran on the loop's thread.
"""
import ast
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO

#: The law's modules under host/machine/ that branch nowhere and hold no loop and no dict; those that branch
#: nowhere; the one whose dicts are its ask's alone (test_ortho_texts).
PURE = ('law/latent', 'law/impedance', 'law/placing', 'law/rocking', 'law/soled', 'law/softly', 'law/swing', 'law/stride', 'law/treads', 'law/vault',
        'law/rocker', 'law/poise', 'law/support', 'moves/fours', 'world/groundwork', 'world/substrate', 'moves/crawl', 'moves/bedside')
INNER = ('senses/touch', 'law/motion', 'senses/grip')
MODAL = 'law/modal'
#: What a pass runs on the loop's own thread: no thread or pool is started under these.
LAW = ('host/machine/law/', 'host/machine/senses/', 'host/machine/stack/', 'host/machine/moves/',
       'host/machine/world/')
#: Where the interpreter's lock is ruled: the loop's Python and the cores' glue; the glue's C by its names.
GIL = ('host/machine/', 'host/tools/cores/')
GLUE = re.compile(r'^host/tools/cores/quick\w*\.c$')
#: A branch, as the law's suite names one; what starts a thread or a pool; what holds or retakes the interpreter.
BRANCHES = (ast.If, ast.IfExp, ast.While, ast.Match, ast.Try, ast.BoolOp, ast.ClassDef, ast.Lambda, ast.With)
STARTS = frozenset({'Thread', 'Timer', 'ThreadPoolExecutor', 'ProcessPoolExecutor', 'Pool'})
HOLDS = frozenset({'PyDLL', 'pythonapi', 'PYFUNCTYPE'})
#: A compiled part's or the step's C called through its pointer (quick.h's part_i, part_v; quick_step.c's step).
CALLED = re.compile(r'\(\(part_[iv]\)\(uintptr_t\)|\bt->step\(')
#: What searches the disk or the import path, and what waits on a file, a stream or the clock, by dotted name; a log.
SEARCHES = frozenset({'os.walk', 'glob.glob', 'glob.iglob', 'shutil.which', 'os.listdir', 'os.scandir',
                      'importlib.import_module', '__import__'})
IO = frozenset({'open', 'io.open', 'print', 'sys.stdout.write', 'sys.stderr.write', 'time.sleep'})
LOGS = re.compile(r'^logging\.|\b_*log\w*\.(debug|info|warning|warn|error|exception|critical|log)$', re.I)


def _hit(rule, path, line, detail):
    return {'rule': rule, 'path': path, 'line': line, 'detail': detail}


def _law(path):
    """`path`'s name among the law's modules ('law/latent'), None where it is none of them."""
    name = path[len('host/machine/'):-len('.py')] if path.startswith('host/machine/') and path.endswith('.py') else None
    return name if name in PURE + INNER + (MODAL,) else None


def _branched(name, path, node):
    """The hits of `node` in the law's module `name`: a branch, a loop or a dict there."""
    line, kind = getattr(node, 'lineno', 0), type(node).__name__
    if isinstance(node, ast.comprehension) and node.ifs:
        return [_hit('HOT_BRANCH', path, node.ifs[0].lineno, 'a filter in the law: a choice is a number')]
    if isinstance(node, BRANCHES):
        return [_hit('HOT_BRANCH', path, line, '%s in the law: a choice is a number' % kind)]
    if name in PURE and isinstance(node, (ast.For, ast.Dict, ast.DictComp)):
        return [_hit('HOT_LOOP_OR_DICT', path, line, '%s in the law: flat arrays laid once' % kind)]
    return []


def _taking(path, node):
    """The hits of `node` of `path` that takes the interpreter: held across a call, or by what is started beside the
    loop."""
    line = getattr(node, 'lineno', 0)
    told = node.attr if isinstance(node, ast.Attribute) else node.id if isinstance(node, ast.Name) else ''
    if told in HOLDS and path.startswith(GIL):
        return [_hit('HOT_GIL', path, line, '%s holds the interpreter across the call' % told)]
    if not (isinstance(node, ast.Call) and path.startswith(LAW)):
        return []
    made = node.func.attr if isinstance(node.func, ast.Attribute) else getattr(node.func, 'id', '')
    return [_hit('HOT_THREAD', path, line, '%s started beside the loop takes its interpreter' % made)] if made in STARTS else []


def scan_py(path, src):
    """The rules on `src`, the Python text of `path`: its hits."""
    name, hits = _law(path), []
    if name is None and not path.startswith(LAW + GIL):
        return hits
    try:
        tree = ast.parse(src, filename=path)
    except SyntaxError:
        return hits
    for node in ast.walk(tree):
        hits += (_branched(name, path, node) if name is not None else []) + _taking(path, node)
    return hits + (_waits(tree, path) if path.startswith(LAW) else [])


def _spelled(tree):
    """{a name an import of `tree` binds: the dotted name it stands for}."""
    named = {a.asname or a.name: '%s.%s' % (n.module, a.name) for n in ast.walk(tree)
             if isinstance(n, ast.ImportFrom) and n.module for a in n.names}
    named.update({a.asname: a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names if a.asname})
    return named


def _calls(tree):
    """The calls in the functions of `tree`, by their place."""
    calls = {node for fn in ast.walk(tree) if isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda))
             for node in ast.walk(fn) if isinstance(node, ast.Call)}
    return sorted(calls, key=lambda n: (n.lineno, n.col_offset))


def _waits(tree, path):
    """HOT_SEARCH and HOT_IO hits of the calls in the functions of `tree`, a module under LAW: a module's own
    level runs once, at its import."""
    named, hits = _spelled(tree), []
    for node in _calls(tree):
        head, _dot, tail = ast.unparse(node.func).partition('.')
        name = (named.get(head, head) + _dot + tail) if head.isidentifier() else head + _dot + tail
        if name in SEARCHES or name.endswith(('.glob', '.rglob', '.iterdir')):
            hits.append(_hit('HOT_SEARCH', path, node.lineno, '%s in a function of the loop: search once, at import'
                             % name))
        elif name in IO or LOGS.search(name):
            hits.append(_hit('HOT_IO', path, node.lineno, '%s in a function of the loop: none on its thread' % name))
    return hits


def scan_c(path, src):
    """The rules on `src`, the C text of the glue `path`: a part's or the step's call with the interpreter held, a
    call back into it."""
    hits, free = [], False
    for at, line in enumerate(src.splitlines() if GLUE.match(path) else (), 1):
        free = (free or 'Py_BEGIN_ALLOW_THREADS' in line) and 'Py_END_ALLOW_THREADS' not in line
        if 'PyGILState_Ensure' in line:
            hits.append(_hit('HOT_GIL', path, at, 'C calls back into the interpreter'))
        elif CALLED.search(line) and not free:
            hits.append(_hit('HOT_GIL', path, at, "a part's or the step's C called with the interpreter held"))
    return hits


def staged_hits(items):
    """The text rules on `(path, text)` each, as staged: every hit, in the files' order."""
    hits = []
    for path, text in items:
        hits += scan_py(path, text) if path.endswith('.py') else scan_c(path, text) if path.endswith('.c') else []
    return sorted(hits, key=lambda h: (h['path'], h['line'], h['rule']))


def _scalar(path, isa, laid, now, at):
    """HOT_SIMD hits of the core `path` built for `isa`, `now` the vectorised loops of each of its functions: those
    fewer than its rows `laid` tell, `isa` the `at`-th of their columns."""
    return [_hit('HOT_SIMD', os.path.relpath(path, REPO).replace('\\', '/'), 0,
                 '%s vectorises %d of its %d loops on %s' % (fn, now.get(fn, 0), was[at], isa))
            for fn, was in sorted(laid.items()) if now.get(fn, 0) < was[at]]


def simd(paths):
    """HOT_SIMD hits of the cores' sources among the tree's `paths`: a function that holds fewer vectorised loops
    than its row, built here for each target this host's compiler builds."""
    from tools.cores import build, vectorized
    asked = {os.path.normcase(os.path.abspath(os.path.join(REPO, p))) for p in paths if p.endswith('.c')}
    ours = {name: path for name, path in vectorized.sources().items() if os.path.normcase(path) in asked} if asked else {}
    cc = build.find_cc() if ours else None
    rows = vectorized.laid() if cc else {}
    key = vectorized.section(cc) if cc else ''
    if key not in rows:
        return []
    of, laid = rows[key]
    hits = []
    for isa in (t for t in vectorized.targets(cc) if t in of):
        for name, path in sorted(ours.items()):
            now, _fused = vectorized.read(cc, isa, path)
            hits += _scalar(path, isa, laid.get(name, {}), now, of.index(isa))
    return hits


def listed(roots, ends, top=REPO):
    """The files under `roots` (from the tree's `top`) ending in one of `ends`, as git tracks them - walked where git
    tracks none there, a copy with no repository of its own (the sanitizers' runner's): a rule that read no text
    passed nothing, and its check failed as if it had."""
    done = subprocess.run(['git', 'ls-files', '--'] + [root.rstrip('/') or '.' for root in roots], cwd=top,
                          capture_output=True, text=True, encoding='utf-8', errors='replace')
    paths = [path for path in done.stdout.split('\n') if path.endswith(ends)] if done.returncode == 0 else []
    if paths:
        return paths
    for root in roots:
        for folder, dirs, files in os.walk(os.path.join(top, root)):
            dirs[:] = [d for d in dirs if not d.startswith('.') and d not in ('build', '__pycache__')]
            paths += [os.path.relpath(os.path.join(folder, f), top).replace('\\', '/') for f in files if f.endswith(ends)]
    return sorted(paths)


def tree_hits():
    """(the text rules' hits on the tree as it stands - its tracked Python and C under GIL -, the texts read)."""
    items = []
    for path in listed(GIL, ('.py', '.c')):
        with open(os.path.join(REPO, path), encoding='utf-8', errors='replace') as handle:
            items.append((path, handle.read()))
    return staged_hits(items), len(items)


def main():
    hits, texts = tree_hits()
    for hit in hits:
        print('[%s] %s:%d %s' % (hit['rule'], hit['path'], hit['line'], hit['detail']))
    print('hot-static: %d hits in %d texts' % (len(hits), texts))
    return 1 if hits else 0


if __name__ == '__main__':
    sys.exit(main())
