#!/usr/bin/env python3
"""Static and dynamic deadlock, lock-order, and infinite-loop analyzer for Python and C11.

    python -X utf8 host/tools/dev/hang_audit.py static-py [--path host/machine]
    python -X utf8 host/tools/dev/hang_audit.py static-c [--jobs N]
    python -X utf8 host/tools/dev/hang_audit.py lockdep [--suite test_broker.py ...]
    python -X utf8 host/tools/dev/hang_audit.py watchdog [--suite test_buses.py ...] [--timeout 60]
    python -X utf8 host/tools/dev/hang_audit.py pytest-timeout [--suite FILE] [--timeout 30]
    python -X utf8 host/tools/dev/hang_audit.py c-tsan [--suite test_mppi_core.py ...]
    python -X utf8 host/tools/dev/hang_audit.py all [--jobs N] [--container]

Combines parallel static AST/C11 analysis (`tools.dev.hang_static`), a runtime Linux-style
`Lockdep` lock-order cycle detector for `threading.Lock` and `threading.RLock`, a live
`Watchdog` hang classifier (`faulthandler`, `psutil` CPU sampling, and optional `py-spy`
native stack dumps), optional `pytest-timeout`, and Linux container ThreadSanitizer
(`-O1 -g -fsanitize=thread`) across multi-threaded C11 cores.
"""
import argparse
import collections
import concurrent.futures
from contextlib import contextmanager, suppress
import inspect
import json
import os
import sys
import _thread
import threading

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST
from tools.dev import hang_static, hang_watchdog as _hw
from tools.dev.leak_audit import FALLBACK

#: The library's own module: a lock it makes for itself is left as it is.
LOCKS = 'threading.py'

DEFAULT_LOCKDEP_SUITES, DEFAULT_TSAN_SUITES = _hw.DEFAULT_LOCKDEP_SUITES, _hw.DEFAULT_TSAN_SUITES
watch_command, run_watchdog = _hw.watch_command, _hw.run_watchdog
check_pytest_timeout, run_c_tsan = _hw.check_pytest_timeout, _hw.run_c_tsan
#: Marker prefix printed by `lockdep` subprocesses for machine-readable JSON collection.
_LOCKDEP_TAG = 'LOCKDEP_JSON:'


class LockOrderError(RuntimeError):
    """Raised when `Lockdep` detects a lock-order inversion (AB-BA cycle) or self-deadlock."""


def frame_up(depth):
    """The frame `depth` calls above the function asking (0 that function's own), none past the stack's top: what
    `sys._getframe(depth)` hands it, through inspect's public door."""
    f = inspect.currentframe()
    for _ in range(depth + 1):
        f = f.f_back if f is not None else None
    return f


def _ha_callsite(skip=2):
    """Compact `file:line@offset` callsite outside `hang_audit.py` and `threading.py`."""
    frame = frame_up(skip)
    while frame is not None:
        base = os.path.basename(frame.f_code.co_filename)
        if base not in (os.path.basename(__file__), LOCKS):
            return '%s:%d@%d' % (base, frame.f_lineno, frame.f_lasti)
        frame = frame.f_back
    return 'unknown:0@0'


class Lockdep:
    """Runtime lock-order graph verifier for `threading.Lock` and `threading.RLock`.

    Records directed acquisition edges `outer_class -> inner_class` across all threads and
    reports cycles (`A -> B -> ... -> A`) even when no live deadlock collision occurs.
    """

    def __init__(self, strict=False, raw_lock_factory=None):
        self.strict = strict
        self._raw_alloc = raw_lock_factory or _thread.allocate_lock
        self._guard = self._raw_alloc()
        self._local = threading.local()
        self._edges = collections.defaultdict(dict)
        self.findings = []

    def _stack(self):
        stack = getattr(self._local, 'held', None)
        if stack is None:
            stack = []
            self._local.held = stack
        return stack

    def _path(self, start, goal):
        """BFS path `[start, ..., goal]` in `self._edges`, or None when unreachable."""
        queue = collections.deque([(start, [start])])
        seen = {start}
        while queue:
            node, trail = queue.popleft()
            if node == goal:
                return trail
            for nxt in self._edges.get(node, ()):
                if nxt not in seen:
                    seen.add(nxt)
                    queue.append((nxt, trail + [nxt]))
        return None

    def before_acquire(self, lock_id, lock_class, reentrant, blocking=True, timeout=-1):
        """Record acquisition edges and check for self-deadlock or AB-BA lock-order cycles."""
        if not blocking:
            return
        stack = self._stack()
        if not reentrant and timeout < 0 and any(lid == lock_id for lid, _cls in stack):
            msg = 'self-deadlock on non-reentrant lock %s at %s' % (lock_class, _ha_callsite())
            self._record('SELF_DEADLOCK', msg)
            return
        if reentrant and any(lid == lock_id for lid, _cls in stack):
            return
        self._record_edges(stack, lock_class)

    def _record_edges(self, stack, lock_class):
        """Insert `outer -> lock_class` edges and report any directed cycle."""
        site = _ha_callsite()
        with self._guard:
            for _lid, outer in stack:
                if outer == lock_class:
                    continue
                if lock_class in self._edges[outer]:
                    continue
                cycle = self._path(lock_class, outer)
                if cycle is not None:
                    chain = ' -> '.join([outer] + cycle)
                    msg = 'lock-order cycle: %s (edge %s -> %s at %s)' % (chain, outer, lock_class, site)
                    self._record('LOCK_ORDER_CYCLE', msg)
                else:
                    self._edges[outer][lock_class] = site

    def after_acquire(self, lock_id, lock_class, record_edges=False):
        """Push acquired `(lock_id, lock_class)` onto the current thread's held stack."""
        stack = self._stack()
        if record_edges:
            self._record_edges(stack, lock_class)
        stack.append((lock_id, lock_class))

    def on_release(self, lock_id):
        """Pop the most recent matching `lock_id` from the current thread's held stack."""
        stack = self._stack()
        for idx in range(len(stack) - 1, -1, -1):
            if stack[idx][0] == lock_id:
                stack.pop(idx)
                return

    def _record(self, kind, message):
        entry = {'rule': kind, 'detail': message}
        if entry not in self.findings:
            self.findings.append(entry)
        if self.strict:
            raise LockOrderError(message)


class _TrackedLock:
    """Drop-in wrapper around a raw `Lock` or `RLock` reporting acquire/release to `Lockdep`."""

    def __init__(self, inner, dep, lock_class, reentrant):
        self._inner = inner
        self._dep = dep
        self._class = lock_class
        self._reentrant = reentrant
        self._id = id(self)

    def acquire(self, blocking=True, timeout=-1):
        self._dep.before_acquire(self._id, self._class, self._reentrant, blocking=blocking, timeout=timeout)
        got = self._inner.acquire(blocking) if timeout == -1 else self._inner.acquire(blocking, timeout)
        if got:
            self._dep.after_acquire(self._id, self._class, record_edges=not blocking)
        return got

    def release(self):
        self._dep.on_release(self._id)
        return self._inner.release()

    def locked(self):
        return self._inner.locked()

    def __enter__(self):
        self.acquire()
        return True

    def __exit__(self, *exc):
        self.release()
        return False

    def __getattr__(self, name):
        return getattr(self._inner, name)


class _TrackedRLock(_TrackedLock):
    """Reentrant `_TrackedLock` also tracking `Condition._release_save` / `_acquire_restore`."""

    def _release_save(self):
        self._dep.on_release(self._id)
        return self._inner._release_save()

    def _acquire_restore(self, state):
        self._inner._acquire_restore(state)
        self._dep.after_acquire(self._id, self._class)


@contextmanager
def lockdep_guard(strict=False):
    """Monkeypatch `threading.Lock` and `threading.RLock` inside a block to verify lock ordering."""
    orig_lock = threading.Lock
    orig_rlock = threading.RLock
    dep = Lockdep(strict=strict, raw_lock_factory=orig_lock)

    def _make_lock(name=None):
        caller = frame_up(1)
        if name is None and caller is not None and os.path.basename(caller.f_code.co_filename) == LOCKS:
            return orig_lock()
        cls = name or ('Lock@%s' % _ha_callsite(skip=1))
        return _TrackedLock(orig_lock(), dep, cls, reentrant=False)

    def _make_rlock(name=None):
        caller = frame_up(1)
        if name is None and caller is not None and os.path.basename(caller.f_code.co_filename) == LOCKS:
            return orig_rlock()
        cls = name or ('RLock@%s' % _ha_callsite(skip=1))
        return _TrackedRLock(orig_rlock(), dep, cls, reentrant=True)

    threading.Lock = _make_lock
    threading.RLock = _make_rlock
    try:
        yield dep
    finally:
        threading.Lock = orig_lock
        threading.RLock = orig_rlock


def _ha_run_lockdep_suite(suite, timeout_s):
    """Run one host suite under `lockdep_guard` in an isolated subprocess."""
    path = suite if os.path.isabs(suite) else os.path.join(HOST, 'tests', suite)
    if not os.path.isfile(path):
        return {'suite': suite, 'returncode': -1, 'findings': [{'rule': 'MISSING', 'detail': path}]}
    runner = (
        'import json, os, runpy, sys\n'
        'from tools.dev.hang_audit import lockdep_guard, _LOCKDEP_TAG\n'
        'target = sys.argv[1]\n'
        'sys.path.insert(0, os.path.dirname(os.path.abspath(target)))\n'
        'sys.argv = [target]\n'
        'with lockdep_guard(strict=False) as dep:\n'
        '    try:\n'
        '        runpy.run_path(target, run_name="__main__")\n'
        '        rc = 0\n'
        '    except SystemExit as exc:\n'
        '        rc = exc.code if isinstance(exc.code, int) else (1 if exc.code else 0)\n'
        'print(_LOCKDEP_TAG + json.dumps({"rc": rc, "findings": dep.findings}), flush=True)\n'
        'sys.exit(rc)\n'
    )
    env = dict(os.environ, PYTHONPATH=HOST, PYTHONUTF8='1', PYTHONFAULTHANDLER='1',
               OPENBLAS_NUM_THREADS='1')
    env.setdefault(FALLBACK, 'simulated')
    res = watch_command([sys.executable, '-X', 'utf8', '-c', runner, path],
                        timeout_s=timeout_s, cwd=HOST, env=env)
    findings = []
    for line in res.get('stdout', '').splitlines():
        if line.startswith(_LOCKDEP_TAG):
            with suppress(ValueError, KeyError):
                findings = json.loads(line[len(_LOCKDEP_TAG):]).get('findings', [])
    if res['status'] != 'ok':
        findings.append({'rule': res['status'], 'detail': res.get('summary', 'stalled')})
    return {'suite': suite, 'returncode': res['returncode'], 'elapsed_s': res['elapsed_s'],
            'status': res['status'], 'findings': findings}


def run_lockdep(suites=None, jobs=None, timeout_s=120.0):
    """Run `suites` in parallel under runtime `Lockdep` and return per-suite reports."""
    chosen = list(suites or DEFAULT_LOCKDEP_SUITES)
    workers = max(1, min(len(chosen), jobs or min(12, os.cpu_count() or 2)))
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(lambda s: _ha_run_lockdep_suite(s, timeout_s), chosen))


def _ha_print_findings(label, findings):
    print('%s: %d findings' % (label, len(findings)))
    for item in findings[:40]:
        loc = '%s:%s' % (item['path'], item['line']) if 'path' in item else ''
        print('  [%s] %s %s' % (item['rule'], loc, item['detail']))
    return 1 if findings else 0


def _ha_told_lockdep(rows):
    """Each row of `run_lockdep` printed: 1 where one found something or failed."""
    for row in rows:
        print('lockdep [%s]: status=%s rc=%d findings=%d (%.1fs)'
              % (row['suite'], row['status'], row['returncode'], len(row['findings']), row['elapsed_s']))
        for item in row['findings']:
            print('  [%s] %s' % (item['rule'], item['detail']))
    return int(any(row['findings'] or row['returncode'] != 0 for row in rows))


def _ha_told_watchdog(rows):
    """Each row of `run_watchdog` printed, a hung one's stacks with it: 1 where one is not ok."""
    for row in rows:
        print('watchdog [%s]: status=%s rc=%d (%.1fs)'
              % (row['suite'], row['status'], row['returncode'], row['elapsed_s']))
        if row['status'] == 'ok':
            continue
        print('  %s' % row['summary'])
        if row.get('pyspy'):
            print(row['pyspy'][:1500])
    return int(any(row['status'] != 'ok' for row in rows))


def main(argv=None):
    """CLI entry point for Python and C11 deadlock and infinite-loop analysis."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('mode', choices=('static-py', 'static-c', 'lockdep', 'watchdog',
                                     'pytest-timeout', 'c-tsan', 'all'))
    ap.add_argument('--path', action='append', help='file or folder for static checks (repeatable)')
    ap.add_argument('--suite', action='append', help='test suite filename or path (repeatable)')
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--jobs', type=int, default=None)
    ap.add_argument('--container', action='store_true', help='include Linux container c-tsan in all mode')
    args = ap.parse_args(argv)
    code = 0
    if args.mode in ('static-py', 'all'):
        code |= _ha_print_findings('static-py', hang_static.check_py_static(args.path, jobs=args.jobs))
    if args.mode in ('static-c', 'all'):
        rep = hang_static.check_c_static(args.path, jobs=args.jobs)
        code |= _ha_print_findings('static-c (%d files)' % rep['files'], rep['findings'])
    if args.mode in ('lockdep', 'all'):
        code |= _ha_told_lockdep(run_lockdep(args.suite, jobs=args.jobs, timeout_s=args.timeout))
    if args.mode == 'watchdog':
        code |= _ha_told_watchdog(run_watchdog(args.suite, timeout_s=args.timeout, jobs=args.jobs))
    if args.mode == 'pytest-timeout':
        res = check_pytest_timeout(args.suite[0] if args.suite else None, timeout_s=args.timeout)
        print('pytest-timeout (%s): %s' % (res['mode'], res.get('reason') or res.get('output', '')[-800:]))
        code |= int(res['returncode'] != 0)
    if args.mode == 'c-tsan' or (args.mode == 'all' and args.container):
        rc, out = run_c_tsan(args.suite, jobs=args.jobs or 4)
        print(out[-4000:])
        code |= int(rc != 0)
    return 1 if code else 0


if __name__ == '__main__':
    sys.exit(main())
