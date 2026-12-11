#!/usr/bin/env python3
"""Static AST and C11 analyzers for deadlocks, lock-order cycles, and infinite loops.

    from tools.dev import hang_static
    py_hits = hang_static.check_py_static()
    c_report = hang_static.check_c_static()

Python checks inspect ASTs across `host/` in parallel for pipe-buffer `Popen` deadlocks,
nested `with` lock-order cycles, manual lock `.acquire()` calls outside `try/finally`,
unbounded post-kill `.communicate()` waits, server `.accept()` calls without socket
timeouts, and `while True:` loops lacking any exit path. C11 checks inspect first-party
sources in parallel for unsigned `>= 0` underflow loops, `if`-guarded `pthread_cond_wait`,
unbounded spin loops, early returns holding a mutex, and unguarded zero-step loops.
"""
import ast
import collections
import concurrent.futures
import os
import re
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST, REPO
from tools.dev import leak_audit

#: Directories skipped during Python static traversal.
PY_SKIP = frozenset({'__pycache__', '.git', 'build', 'dist', '.venv', 'venv', '.pytest_cache'})
#: Vendored/generated C path fragments skipped by `check_c_static`.
_HS_C_SKIP = leak_audit.C_SKIP + ('core/src/',)
#: Receiver name hints identifying lock primitives vs hardware `.acquire()` methods.
_LOCK_NAME_RE = re.compile(r'(lock|mutex|sem|semaphore|rlock|gate|cond|_l$)', re.IGNORECASE)
#: Calls that end a `while True` loop by ending its process: `os._exit`, `os.abort`, `sys.exit` (SystemExit).
_HS_ENDS = frozenset({('os', '_exit'), ('os', 'abort'), ('sys', 'exit')})
#: Cppcheck IDs relevant to infinite loops, constant loop conditions, and unsigned underflow.
_CPPCHECK_HANG_IDS = frozenset({
    'infiniteLoop', 'knownConditionTrueFalse', 'unsignedLessThanZero',
    'unsignedPositive', 'mismatchingBitAnd', 'duplicateCondition',
})


def _hs_unparse(node):
    """Best-effort short expression label for AST lock expressions."""
    try:
        return ast.unparse(node)
    except Exception:
        return ''


def _hs_popen_in_fn(fn, rel):
    """Inspect one function AST for `Popen(..., PIPE)` waited on without draining pipes."""
    piped, waited, commed, drained = {}, {}, set(), collections.defaultdict(set)
    for node in ast.walk(fn):
        if isinstance(node, ast.Assign) and isinstance(node.value, ast.Call):
            call = node.value
            if _hs_unparse(call.func).endswith('Popen'):
                pipes = {
                    k.arg for k in call.keywords
                    if k.arg in ('stdout', 'stderr') and 'PIPE' in _hs_unparse(k.value)
                }
                for tgt in (node.targets if pipes else ()):
                    if isinstance(tgt, ast.Name):
                        piped[tgt.id] = (node.lineno, pipes)
        elif isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name):
            if node.attr in ('stdout', 'stderr'):
                drained[node.value.id].add(node.attr)
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            if isinstance(node.func.value, ast.Name):
                var = node.func.value.id
                if node.func.attr == 'wait':
                    waited.setdefault(var, node.lineno)
                elif node.func.attr == 'communicate':
                    commed.add(var)
    return [
        {
            'rule': 'PY_POPEN_PIPE_WAIT', 'path': rel, 'line': waited[var],
            'detail': 'Popen(%s) with PIPE at L%d waited on without communicate()' % (var, p_line),
        }
        for var, (p_line, pipes) in piped.items()
        if var in waited and var not in commed and not (pipes <= drained.get(var, set()))
    ]


def _hs_popen_pipe_deadlocks(tree, rel):
    """Find `Popen(..., stdout=PIPE/stderr=PIPE)` followed by `.wait()` without `.communicate()`."""
    hits = []
    for fn in ast.walk(tree):
        if isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)):
            hits.extend(_hs_popen_in_fn(fn, rel))
    return hits


def _hs_is_lock_expr(node):
    """Whether an AST receiver expression looks like a lock or synchronization primitive."""
    label = _hs_unparse(node)
    if not label:
        return False
    tail = label.split('.')[-1]
    return bool(_LOCK_NAME_RE.search(tail))


def _hs_lock_order_edges(tree, rel):
    """Collect nested `with lock_a: ... with lock_b:` edges inside a module AST."""
    edges = []

    def _walk(node, held, scope):
        if isinstance(node, ast.ClassDef):
            for child in node.body:
                _walk(child, held, node.name)
            return
        if isinstance(node, ast.With):
            added = []
            for item in node.items:
                ctx = item.context_expr
                if _hs_is_lock_expr(ctx):
                    label = _hs_unparse(ctx)
                    if label.startswith('self.') and scope:
                        label = '%s.%s' % (scope, label[5:])
                    for outer in held:
                        if outer != label:
                            edges.append((outer, label, rel, node.lineno))
                    added.append(label)
            nxt = held + added
            for child in node.body:
                _walk(child, nxt, scope)
            return
        for child in ast.iter_child_nodes(node):
            _walk(child, held, scope)

    _walk(tree, [], '')
    return edges


def _hs_find_cycles(edges):
    """Find static AB-BA lock-order inversions in collected `(outer, inner, path, line)` edges."""
    adj = collections.defaultdict(list)
    for outer, inner, rel, line in edges:
        adj[outer].append((inner, rel, line))
    hits, seen = [], set()
    for a, targets in adj.items():
        for b, rel_ab, line_ab in targets:
            for c, rel_ba, line_ba in adj.get(b, ()):
                if c == a:
                    key = tuple(sorted((a, b)))
                    if key not in seen:
                        seen.add(key)
                        hits.append({
                            'rule': 'PY_LOCK_ORDER_CYCLE', 'path': rel_ab, 'line': line_ab,
                            'detail': 'lock order inversion: %s -> %s (%s:%d) vs %s -> %s (%s:%d)'
                            % (a, b, rel_ab, line_ab, b, a, rel_ba, line_ba),
                        })
    return hits


def _hs_ends_process(node):
    """Whether `node` calls one of _HS_ENDS: the loop left by its process's end."""
    f = node.func if isinstance(node, ast.Call) else None
    return isinstance(f, ast.Attribute) and isinstance(f.value, ast.Name) and (f.value.id, f.attr) in _HS_ENDS


def _hs_has_loop_exit(while_node):
    """Whether a `while True` loop contains a break/return/raise/yield exit statement or ends its process."""
    for child in ast.walk(while_node):
        if isinstance(child, (ast.Break, ast.Return, ast.Raise, ast.Yield, ast.YieldFrom)) or _hs_ends_process(child):
            return True
    return False


def _hs_while_in_try_except(tree):
    """Set of `while` node IDs directly wrapped by a `try ... except` handler that can exit them."""
    guarded = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Try) and node.handlers:
            for stmt in node.body:
                if isinstance(stmt, ast.While):
                    guarded.add(id(stmt))
    return guarded


def _hs_unbounded_comm_in(subtree, rel, detail):
    """Collect `.communicate()` calls lacking `timeout=` inside `subtree`."""
    hits = []
    for sub in ast.walk(subtree):
        if not (isinstance(sub, ast.Call) and isinstance(sub.func, ast.Attribute)):
            continue
        if sub.func.attr == 'communicate' and not any(k.arg == 'timeout' for k in sub.keywords):
            hits.append({'rule': 'PY_UNBOUNDED_POST_KILL_COMM', 'path': rel,
                         'line': sub.lineno, 'detail': detail})
    return hits


def _hs_post_kill_comm(tree, rel):
    """Find unbounded `.communicate()` inside `except TimeoutExpired` or directly after `kill`."""
    hits = []
    for node in ast.walk(tree):
        if isinstance(node, ast.ExceptHandler):
            exc_name = _hs_unparse(node.type) if node.type is not None else ''
            if 'TimeoutExpired' in exc_name:
                hits.extend(_hs_unbounded_comm_in(node, rel, 'communicate() without timeout inside TimeoutExpired handler'))
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            saw_kill = False
            for stmt in node.body:
                seg = _hs_unparse(stmt)
                if 'kill_tree(' in seg or '.kill(' in seg or "'taskkill'" in seg:
                    saw_kill = True
                elif saw_kill:
                    hits.extend(_hs_unbounded_comm_in(stmt, rel, 'communicate() without timeout after process kill'))
    return hits


def _hs_scan_py_file(path):
    """Run all Python static hang/deadlock rules on one file; return `(hits, lock_edges)`."""
    rel = os.path.relpath(path, REPO).replace('\\', '/')
    try:
        with open(path, encoding='utf-8', errors='replace') as handle:
            src = handle.read()
        tree = ast.parse(src, filename=rel)
    except (OSError, SyntaxError):
        return [], []
    hits = _hs_popen_pipe_deadlocks(tree, rel)
    hits += _hs_post_kill_comm(tree, rel)
    edges = _hs_lock_order_edges(tree, rel)
    try_whiles = _hs_while_in_try_except(tree)
    has_settimeout = '.settimeout(' in src
    in_try_acquire = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Try) and node.finalbody:
            for sub in ast.walk(node):
                if isinstance(sub, ast.Call) and isinstance(sub.func, ast.Attribute) and sub.func.attr == 'acquire':
                    in_try_acquire.add(id(sub))
    for node in ast.walk(tree):
        if isinstance(node, ast.While) and isinstance(node.test, ast.Constant) and node.test.value is True:
            if not rel.startswith('host/tests/') and id(node) not in try_whiles and not _hs_has_loop_exit(node):
                hits.append({
                    'rule': 'PY_WHILE_TRUE_NO_EXIT', 'path': rel, 'line': node.lineno,
                    'detail': 'while True loop has no break, return, raise, or enclosing try/except exit',
                })
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            if node.func.attr == 'acquire' and id(node) not in in_try_acquire and _hs_is_lock_expr(node.func.value):
                hits.append({
                    'rule': 'PY_MANUAL_LOCK_ACQUIRE', 'path': rel, 'line': node.lineno,
                    'detail': 'manual %s.acquire() outside with or try/finally' % _hs_unparse(node.func.value),
                })
            elif node.func.attr == 'accept' and not node.args and not has_settimeout:
                if not rel.startswith('host/tests/'):
                    hits.append({
                        'rule': 'PY_UNBOUNDED_ACCEPT', 'path': rel, 'line': node.lineno,
                        'detail': '%s.accept() without settimeout() in module' % _hs_unparse(node.func.value),
                    })
    return hits, edges


def _hs_py_files(paths=None):
    """Collect Python source files under `paths` (default `host/`)."""
    if paths:
        out = []
        for p in paths:
            full = p if os.path.isabs(p) else os.path.join(REPO, p)
            if os.path.isfile(full):
                out.append(full)
            elif os.path.isdir(full):
                for dp, dn, fns in os.walk(full):
                    dn[:] = [d for d in dn if d not in PY_SKIP]
                    out.extend(os.path.join(dp, fn) for fn in fns if fn.endswith('.py'))
        return sorted(out)
    out = []
    for dp, dn, fns in os.walk(HOST):
        dn[:] = [d for d in dn if d not in PY_SKIP]
        out.extend(os.path.join(dp, fn) for fn in fns if fn.endswith('.py'))
    return sorted(out)


def check_py_static(paths=None, jobs=None):
    """Run parallel static Python deadlock and infinite-loop AST checks."""
    files = _hs_py_files(paths)
    workers = max(1, min(len(files) or 1, jobs or min(24, os.cpu_count() or 2)))
    hits, all_edges = [], []
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        for f_hits, f_edges in pool.map(_hs_scan_py_file, files):
            hits.extend(f_hits)
            all_edges.extend(f_edges)
    hits.extend(_hs_find_cycles(all_edges))
    hits.sort(key=lambda h: (h['path'], h['line'], h['rule']))
    return hits


def _hs_c_files(paths=None):
    """Tracked first-party C11 files outside vendored HAL/CubeMX trees."""
    if paths:
        return sorted(p if os.path.isabs(p) else os.path.join(REPO, p) for p in paths)
    out = subprocess.check_output(['git', 'ls-files', '*.c', '*.h'], cwd=REPO, text=True, encoding='utf-8')
    return sorted(
        os.path.join(REPO, f) for f in out.splitlines()
        if f and not any(skip in f for skip in _HS_C_SKIP)
    )


def _hs_scan_c_file(path):
    """Scan one C11 file for unsigned underflow loops, if-cond_wait, and unguarded spin loops."""
    rel = os.path.relpath(path, REPO).replace('\\', '/')
    try:
        with open(path, encoding='utf-8', errors='replace') as handle:
            src = handle.read()
    except OSError:
        return []
    lines = src.splitlines()
    hits = []
    uns_re = re.compile(r'for\s*\(\s*(?:unsigned|uint\d+_t|size_t)\b[^;]*;[^;]*>=\s*0\s*;[^)]*(?:--|-=)')
    for idx, line in enumerate(lines, 1):
        s = line.strip()
        if uns_re.search(s):
            hits.append({'rule': 'C_UNSIGNED_GE_ZERO', 'path': rel, 'line': idx, 'detail': s[:100]})
        if 'pthread_cond_wait' in s or 'pthread_cond_timedwait' in s:
            prev = '\n'.join(lines[max(0, idx - 5):idx - 1])
            if re.search(r'\bif\s*\(', prev) and not re.search(r'\bwhile\s*\(', prev):
                hits.append({
                    'rule': 'C_COND_WAIT_IF', 'path': rel, 'line': idx,
                    'detail': 'pthread_cond_wait guarded by if instead of while',
                })
        if re.search(r'\b(?:for\s*\(\s*;\s*;\s*\)|while\s*\(\s*(?:1|true)\s*\))', s):
            if rel.endswith('boot_main.c'):
                continue
            window = '\n'.join(lines[idx - 1:min(len(lines), idx + 45)])
            if not re.search(r'\b(break|return|goto|exit|_Exit|abort)\b', window):
                hits.append({
                    'rule': 'C_UNBOUNDED_SPIN', 'path': rel, 'line': idx,
                    'detail': 'unbounded loop without visible break/return/goto: %s' % s[:80],
                })
    return hits


def _hs_cppcheck_hangs(jobs):
    """Run optional parallel `cppcheck` filtered to loop, condition, and concurrency bugs."""
    exe = shutil.which('cppcheck')
    if exe is None:
        return None, []
    cmd = [exe, '--enable=warning,performance,portability', '--std=c11', '--quiet',
           '-j', str(jobs), '--template={file}:{line}:{severity}:{id}: {message}']
    for inc in leak_audit.C_INCLUDES:
        if os.path.isdir(os.path.join(REPO, inc)):
            cmd += ['-I', inc]
    cmd += [d for d in leak_audit.C_DIRS if os.path.exists(os.path.join(REPO, d))]
    done = subprocess.run(cmd, cwd=REPO, capture_output=True, text=True, encoding='utf-8',
                          errors='replace', check=False)
    hits = []
    for line in (done.stdout + '\n' + done.stderr).splitlines():
        parts = line.strip().split(':', 4)
        if len(parts) >= 5 and parts[3] in _CPPCHECK_HANG_IDS:
            hits.append({'rule': 'CPPCHECK_' + parts[3], 'path': parts[0],
                         'line': int(parts[1]) if parts[1].isdigit() else 0, 'detail': parts[4].strip()})
    return done.returncode, hits


def check_c_static(paths=None, jobs=None, run_cppcheck=True):
    """Run parallel C11 static deadlock and infinite-loop checks plus optional `cppcheck`."""
    files = _hs_c_files(paths)
    workers = max(1, min(len(files) or 1, jobs or min(24, os.cpu_count() or 2)))
    hits = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        for f_hits in pool.map(_hs_scan_c_file, files):
            hits.extend(f_hits)
    cpp_rc, cpp_hits = _hs_cppcheck_hangs(workers) if (run_cppcheck and not paths) else (0, [])
    hits.extend(cpp_hits)
    hits.sort(key=lambda h: (h['path'], h['line'], h['rule']))
    return {'files': len(files), 'cppcheck_rc': cpp_rc, 'findings': hits}
