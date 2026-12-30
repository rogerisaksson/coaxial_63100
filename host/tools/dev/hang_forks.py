#!/usr/bin/env python3
"""The fork rules hang_static reads: no process forked with another thread's lock, a C pool rearmed.

    from tools.dev import hang_forks
    hits = hang_forks.py_hits(tree, rel, src)   # HANG_FORK of one module, as hang_static.scan_py reads it
    hits = hang_forks.c_hits(rel, src)          # HANG_ATFORK of one C text, as hang_static.scan_c reads it
    hits, texts = hang_forks.tree_hits()        # both, on the tree as it stands

A forked child holds each lock another thread of its parent held at the fork, for good: so the tree forks no
process. Each is spawned (`get_context('spawn')`) or forkserved - multiprocessing's default context forks on Linux
under Python 3.12 (3.14 forkserves; Windows spawns). A HANG_FORK hit: `os.fork`, `os.forkpty` or `pty.fork`
outside FORKED; a Process, Pool or Manager of the default context, or a subclass of its Process; a context or a
start method of 'fork' or none; a ProcessPoolExecutor with no mp_context; a `preexec_fn` (Python run in a forked
child before its exec). HANG_ATFORK: a C source that starts threads (pthread_create, _beginthreadex,
CreateThread, world_worker.h's worker_begun) registers `pthread_atfork`, its pool rearmed in a forked child, by
itself (harness_world.c) or by that header's worker_fork_told (mppi_pool.c, vision_epi.c, world_drive.c).
"""
import ast
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import hot_static, leak_audit

#: Raw forks kept, (path, function): why the child holds no lock another thread held.
FORKED = {
    ('host/tools/dev/typed_at.py', '_unix'): "a driver's own step on one thread: the child sizes its terminal and "
                                             'execs the program at once',
    ('host/tests/depends_round6_pools_kit.py', '_forked'): "forks beside the cores' pools on purpose: the check "
                                                           'that their pthread_atfork rearms the child',
    ('host/tests/depends_round7_py_kit.py', '_forked'): "forks on purpose: the check that the stand-ins' and the "
                                                        "builds' locks are freed in a forked child",
}
#: What a context starts; the start methods that fork no lock into a child.
FORKS, SPAWNS = frozenset({'Process', 'Pool', 'Manager'}), frozenset({'spawn', 'forkserver'})
#: A text that can start a process by a fork: none else is parsed.
FORKING = re.compile(r'fork|Pool|Process|Manager|get_context|set_start_method|preexec_fn')
#: Vendored and generated C, read by none of the rules; a C call that starts a thread, one that tells the fork of it.
C_SKIP = leak_audit.C_SKIP + ('core/src/',)
THREADS = re.compile(r'\b(pthread_create|_beginthreadex|CreateThread|worker_begun)\s*\(')
REARMED = re.compile(r'\b(pthread_atfork|worker_fork_told)\s*\(')


def _dotted(node):
    """A callee's dotted name as written ('multiprocessing.pool.Pool'), '' where it is no name."""
    parts = []
    while isinstance(node, ast.Attribute):
        parts.append(node.attr)
        node = node.value
    return '.'.join([node.id] + parts[::-1]) if isinstance(node, ast.Name) else ''


def _forked_class(node, mp, bare):
    """Why the class `node` starts a process by a fork: a Process of the default context among its bases; '' where not."""
    named = [_dotted(b) for b in node.bases]
    return '%s: a Process of the default context' % node.name if any(
        n.rpartition('.')[2] == 'Process' and (n.rpartition('.')[0] in mp or n in bare) for n in named) else ''


def _spawns(node):
    """Whether the call `node` asks for a context that does not fork (SPAWNS)."""
    asked = (node.args[:1] + [k.value for k in node.keywords if k.arg == 'method'])[:1]
    return bool(asked) and isinstance(asked[0], ast.Constant) and asked[0].value in SPAWNS


def _forked(node, mp, bare):
    """Why `node` - a call or a class - starts a process by a fork, '' where it does not."""
    if isinstance(node, ast.ClassDef):
        return _forked_class(node, mp, bare)
    name = _dotted(node.func)
    head, _dot, tail = name.rpartition('.')
    ours, given = head in mp or not head and name in bare, {k.arg for k in node.keywords}
    if name in ('os.fork', 'os.forkpty', 'pty.fork'):
        return '%s(): the child holds each lock another thread held' % name
    if ours and tail in FORKS:
        return '%s() on the default context: forked on Linux under 3.12 - spawn it' % name
    if ours and tail in ('get_context', 'set_start_method') and not _spawns(node):
        return "%s(): a context that forks - ask 'spawn'" % name
    if tail == 'ProcessPoolExecutor' and len(node.args) < 2 and 'mp_context' not in given:
        return 'ProcessPoolExecutor with no mp_context: forked on Linux under 3.12 - give it spawn'
    return 'preexec_fn: Python in a forked child before its exec' if 'preexec_fn' in given else ''


def _processes(tree):
    """(the names multiprocessing goes by in `tree`, those it gives bare, the calls and classes) of a module."""
    mp, bare, found = set(), set(), []
    for n in ast.walk(tree):
        if isinstance(n, ast.Import):
            mp |= {a.asname or a.name for a in n.names if a.name == 'multiprocessing'}
        elif isinstance(n, ast.ImportFrom) and n.module in ('multiprocessing', 'multiprocessing.pool'):
            bare |= {a.asname or a.name for a in n.names}
        elif isinstance(n, (ast.Call, ast.ClassDef)):
            found.append(n)
    return mp | {m + '.pool' for m in mp}, bare, found


def py_hits(tree, rel, src):
    """HANG_FORK hits of the module `tree`, the text `src` of `rel`; a fork FORKED keeps by its function, none."""
    if not FORKING.search(src):
        return []
    mp, bare, found = _processes(tree)
    fns = [f for f in ast.walk(tree) if isinstance(f, (ast.FunctionDef, ast.AsyncFunctionDef))]
    hits = []
    for node in found:
        why = _forked(node, mp, bare)
        within = [f.name for f in fns if f.lineno <= node.lineno <= (f.end_lineno or f.lineno)] if why else []
        if why and (rel, within[-1] if within else '') not in FORKED:
            hits.append({'rule': 'HANG_FORK', 'path': rel, 'line': node.lineno, 'detail': why})
    return hits


def c_hits(rel, src):
    """HANG_ATFORK hits of the C text `src` of `rel`: threads started, no pthread_atfork registered."""
    code = re.sub(r'/\*.*?\*/|//[^\n]*', lambda m: '\n' * m.group().count('\n'), src, flags=re.S)
    made = THREADS.search(code)
    if made is None or REARMED.search(code):
        return []
    return [{'rule': 'HANG_ATFORK', 'path': rel, 'line': code.count('\n', 0, made.start()) + 1,
             'detail': '%s starts threads and registers no pthread_atfork: a forked child waits on a pool whose '
                       'threads it lacks' % made.group(1)}]


def tree_hits():
    """(the fork rules' hits on the tree as it stands - its tracked Python under host/, its own C -, texts read)."""
    hits, texts = [], 0
    for path in hot_static.listed(('.',), ('.py', '.c', '.h')):
        own = path.endswith('.py') and path.startswith('host/') or path.endswith(('.c', '.h')) and not any(
            skip in path for skip in C_SKIP)
        if not own:
            continue
        with open(os.path.join(REPO, path), encoding='utf-8', errors='replace') as handle:
            src = handle.read()
        texts += 1
        if path.endswith(('.c', '.h')):
            hits += c_hits(path, src)
        elif FORKING.search(src):
            try:
                hits += py_hits(ast.parse(src, filename=path), path, src)
            except SyntaxError:
                continue
    return hits, texts
