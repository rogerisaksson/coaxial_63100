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
import base64
import collections
import concurrent.futures
from contextlib import contextmanager, suppress
import importlib.util
import json
import os
import shutil
import signal
import subprocess
import sys
import _thread
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST, REPO
from tools.dev import focus, hang_static, leak_audit

#: Default concurrent host suites audited by `lockdep` and `watchdog`.
DEFAULT_LOCKDEP_SUITES = (
    'test_broker.py', 'test_buses.py', 'test_daq_api.py', 'test_mcp.py',
    'test_native.py', 'test_placed.py', 'test_ci.py', 'test_controller.py',
)
#: Default multi-threaded C11 core suites audited under Linux ThreadSanitizer (`c-tsan`).
DEFAULT_TSAN_SUITES = (
    'test_mppi_core.py', 'test_world_core.py', 'test_native.py', 'test_qp.py',
)
#: Marker prefix printed by `lockdep` subprocesses for machine-readable JSON collection.
_LOCKDEP_TAG = 'LOCKDEP_JSON:'


class LockOrderError(RuntimeError):
    """Raised when `Lockdep` detects a lock-order inversion (AB-BA cycle) or self-deadlock."""


def _ha_callsite(skip=2):
    """Compact `file:line@offset` callsite outside `hang_audit.py` and `threading.py`."""
    frame = sys._getframe(skip)
    while frame is not None:
        base = os.path.basename(frame.f_code.co_filename)
        if base not in ('hang_audit.py', 'threading.py'):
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
                if lock_class not in self._edges[outer]:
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
        caller = sys._getframe(1)
        if name is None and os.path.basename(caller.f_code.co_filename) == 'threading.py':
            return orig_lock()
        cls = name or ('Lock@%s' % _ha_callsite(skip=1))
        return _TrackedLock(orig_lock(), dep, cls, reentrant=False)

    def _make_rlock(name=None):
        caller = sys._getframe(1)
        if name is None and os.path.basename(caller.f_code.co_filename) == 'threading.py':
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
    env.setdefault('COAXIAL_FALLBACK', 'simulated')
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


def _ha_pyspy_dump(pid):
    """Capture live Python + native stack dump via `py-spy` when available; else empty string."""
    exe = shutil.which('py-spy')
    if exe is None:
        return ''
    cmd = [exe, 'dump', '--pid', str(pid)]
    if sys.platform != 'win32':
        cmd.insert(2, '--native')
    try:
        done = subprocess.run(cmd, capture_output=True, text=True, encoding='utf-8',
                              errors='replace', timeout=6.0, check=False)
    except (OSError, subprocess.TimeoutExpired):
        return ''
    return (done.stdout or '').strip()


def _ha_tree_cpu(root_pid, samples=3, gap_s=0.25):
    """Sample combined CPU percent across `root_pid` and its descendants."""
    import psutil
    try:
        root = psutil.Process(root_pid)
        procs = [root] + root.children(recursive=True)
    except psutil.Error:
        return 0.0
    for proc in procs:
        with suppress(psutil.Error):
            proc.cpu_percent(interval=None)
    totals = []
    for _ in range(samples):
        time.sleep(gap_s)
        total = 0.0
        for proc in procs:
            with suppress(psutil.Error):
                total += proc.cpu_percent(interval=None)
        totals.append(total)
    return sum(totals) / max(1, len(totals))


def _ha_bounded_comm(proc, timeout_s=5.0):
    """Drain `proc` stdout/stderr with a hard timeout so orphaned pipe handles cannot hang."""
    try:
        out, err = proc.communicate(timeout=timeout_s)
        return out or '', err or ''
    except subprocess.TimeoutExpired:
        for pipe in (proc.stdout, proc.stderr, proc.stdin):
            if pipe is not None:
                with suppress(OSError):
                    pipe.close()
        with suppress(OSError, subprocess.TimeoutExpired):
            proc.wait(timeout=2.0)
        return '', 'pipe drain timed out after %.1f s' % timeout_s


def watch_command(argv, timeout_s=30.0, sample_s=0.25, cwd=HOST, env=None):
    """Run `argv` under a hang watchdog that distinguishes deadlocks from infinite loops."""
    run_env = dict(env if env is not None else os.environ)
    run_env.setdefault('PYTHONFAULTHANDLER', '1')
    run_env.setdefault('PYTHONUNBUFFERED', '1')
    started = time.monotonic()
    kwargs = {'cwd': cwd, 'env': run_env, 'stdout': subprocess.PIPE, 'stderr': subprocess.PIPE,
              'text': True, 'encoding': 'utf-8', 'errors': 'replace'}
    if os.name != 'nt':
        kwargs['start_new_session'] = True
    proc = subprocess.Popen(argv, **kwargs)
    try:
        out, err = proc.communicate(timeout=timeout_s)
        return {
            'status': 'ok', 'returncode': proc.returncode,
            'elapsed_s': time.monotonic() - started, 'stdout': out, 'stderr': err,
        }
    except subprocess.TimeoutExpired:
        avg_cpu = _ha_tree_cpu(proc.pid, samples=3, gap_s=sample_s)
        dump1 = _ha_pyspy_dump(proc.pid)
        time.sleep(0.35)
        dump2 = _ha_pyspy_dump(proc.pid) if dump1 else ''
        if os.name != 'nt':
            with suppress(OSError):
                os.killpg(proc.pid, signal.SIGABRT)
            with suppress(subprocess.TimeoutExpired):
                proc.wait(timeout=3.0)
        focus.kill_tree(proc.pid)
        out, err = _ha_bounded_comm(proc, timeout_s=5.0)
        if avg_cpu >= 50.0:
            kind = 'INFINITE_LOOP_OR_SPIN'
        elif avg_cpu <= 15.0:
            kind = 'DEADLOCK_OR_WAIT'
        else:
            kind = 'STALLED_MIXED'
        same_stack = bool(dump1 and dump2 and dump1 == dump2)
        summary = '%s after %.1f s (avg_cpu=%.1f%%, static_stack=%s)' % (
            kind, time.monotonic() - started, avg_cpu, same_stack)
        return {
            'status': kind, 'returncode': proc.returncode if proc.returncode is not None else -1,
            'elapsed_s': time.monotonic() - started, 'avg_cpu': avg_cpu,
            'static_stack': same_stack, 'summary': summary,
            'pyspy': dump1, 'stdout': out, 'stderr': err,
        }


def run_watchdog(suites=None, timeout_s=60.0, jobs=None):
    """Run `suites` in parallel under `watch_command` to catch and classify hangs."""
    chosen = list(suites or DEFAULT_LOCKDEP_SUITES)
    workers = max(1, min(len(chosen), jobs or min(12, os.cpu_count() or 2)))
    env = dict(os.environ, PYTHONPATH=HOST, PYTHONUTF8='1', PYTHONFAULTHANDLER='1',
               OPENBLAS_NUM_THREADS='1')
    env.setdefault('COAXIAL_FALLBACK', 'simulated')

    def _one(suite):
        path = suite if os.path.isabs(suite) else os.path.join(HOST, 'tests', suite)
        res = watch_command([sys.executable, '-X', 'utf8', path], timeout_s=timeout_s, cwd=HOST, env=env)
        res['suite'] = suite
        return res

    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(_one, chosen))


def check_pytest_timeout(suite=None, timeout_s=30.0):
    """Run `pytest --timeout=N --timeout-method=thread` when `pytest-timeout` is installed."""
    has_plugin = importlib.util.find_spec('pytest_timeout') is not None
    if not has_plugin:
        return {'mode': 'unavailable', 'returncode': 0,
                'reason': 'pytest-timeout not installed (host/requirements-hangs.txt)'}
    target = os.path.abspath(suite or os.path.join(HOST, 'examples', 'pytest_production_line.py'))
    rootdir = os.path.dirname(target)
    done = subprocess.run(
        [sys.executable, '-X', 'utf8', '-m', 'pytest', '--rootdir', rootdir, '-p', 'no:cacheprovider',
         '--timeout=%d' % max(1, int(timeout_s)), '--timeout-method=thread', target],
        cwd=rootdir, capture_output=True, text=True, encoding='utf-8', errors='replace', check=False,
    )
    return {'mode': 'pytest-timeout', 'returncode': done.returncode,
            'output': (done.stdout + '\n' + done.stderr).strip()}


def run_c_tsan(suites=None, jobs=4, image=leak_audit.RUNNER_IMAGE):
    """Run threaded C11 core suites under `-O1 -g -fsanitize=thread` inside the Linux container."""
    docker = shutil.which('docker')
    if docker is None:
        return 1, 'docker not on PATH: c-tsan runs inside the coaxial-runner Linux container'
    chosen = list(suites or DEFAULT_TSAN_SUITES)
    py_code = (
        'from pathlib import Path\n'
        'import concurrent.futures, os, subprocess, sys\n'
        'p = Path("/tmp/work/host/tools/cores/build.py")\n'
        't = p.read_text(encoding="utf-8")\n'
        't = t.replace("\'-Wall\'", "\'-g\', \'-fno-omit-frame-pointer\', \'-fsanitize=thread\', \'-Wall\'", 1)\n'
        't = t.replace("\'-Wconversion\'", "\'-Wno-conversion\'")\n'
        't = t.replace("\'-O3\'", "\'-O1\'").replace("\'-O2\'", "\'-O1\'")\n'
        't = t.replace("capture_output=True, text=True,", "capture_output=True, text=True, env={k: v for k, v in os.environ.items() if k != \'LD_PRELOAD\'},")\n'
        'p.write_text(t, encoding="utf-8")\n'
        'Path("/tmp/tsan.supp").write_text("called_from_lib:libgallium\\ncalled_from_lib:libLLVM\\n", encoding="utf-8")\n'
        'tsan = subprocess.check_output(["gcc", "-print-file-name=libtsan.so"], text=True).strip()\n'
        'env = dict(os.environ, PYTHONPATH="/tmp/work/host", LD_PRELOAD=tsan,\n'
        '           TSAN_OPTIONS="halt_on_error=0:detect_deadlocks=1:second_deadlock_stack=1:suppressions=/tmp/tsan.supp",\n'
        '           OPENBLAS_NUM_THREADS="1", COAXIAL_FALLBACK="simulated", MUJOCO_GL="egl")\n'
        'suites = %r\n'
        'def one(s):\n'
        '    try:\n'
        '        r = subprocess.run([sys.executable, "-X", "utf8", "tests/" + s], cwd="/tmp/work/host",\n'
        '                           env=env, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=300)\n'
        '        comb, rc = r.stdout + "\\n" + r.stderr, r.returncode\n'
        '    except subprocess.TimeoutExpired as exc:\n'
        '        out = (exc.stdout or "") if isinstance(exc.stdout, str) else (exc.stdout or b"").decode("utf-8", "replace")\n'
        '        err = (exc.stderr or "") if isinstance(exc.stderr, str) else (exc.stderr or b"").decode("utf-8", "replace")\n'
        '        comb, rc = out + "\\n" + err + "\\nTIMEOUT after 300s", -1\n'
        '    hits = [l for l in comb.splitlines() if any(k in l for k in ("WARNING: ThreadSanitizer", "SUMMARY: ThreadSanitizer", "lock-order-inversion", "data race", "TIMEOUT after"))]\n'
        '    return s, rc, hits, comb\n'
        'bad = 0\n'
        'with concurrent.futures.ThreadPoolExecutor(max_workers=%d) as pool:\n'
        '    for s, rc, hits, comb in pool.map(one, suites):\n'
        '        print(f"[{s}] rc={rc} tsan_lines={len(hits)}", flush=True)\n'
        '        for h in hits[:30]:\n'
        '            print("  TSAN:", h, flush=True)\n'
        '        if rc != 0 and not hits:\n'
        '            for tail in [l for l in comb.splitlines() if l.strip()][-5:]:\n'
        '                print("  ERR:", tail, flush=True)\n'
        '            bad += 1\n'
        '        bad += len(hits)\n'
        'sys.exit(1 if bad else 0)\n'
    ) % (chosen, max(1, jobs))
    b64 = base64.b64encode(py_code.encode('utf-8')).decode('ascii')
    bash = (
        'set -euo pipefail; mkdir -p /tmp/work; cp -a /src/. /tmp/work/; cd /tmp/work; '
        'python -m pip install -q --no-deps --no-build-isolation -e host; '
        'echo %s | base64 -d > /tmp/run_tsan.py; python -X utf8 /tmp/run_tsan.py' % b64
    )
    done = subprocess.run(
        [docker, 'run', '--rm', '--security-opt', 'seccomp=unconfined',
         '--cpus=%d' % max(2, jobs), '--memory=12g', '--shm-size=4g',
         '-v', '%s:/src:ro' % REPO, image, 'bash', '-c', bash],
        capture_output=True, text=True, encoding='utf-8', errors='replace', check=False,
    )
    return done.returncode, (done.stdout + '\n' + done.stderr).strip()


def _ha_print_findings(label, findings):
    print('%s: %d findings' % (label, len(findings)))
    for item in findings[:40]:
        loc = '%s:%s' % (item['path'], item['line']) if 'path' in item else ''
        print('  [%s] %s %s' % (item['rule'], loc, item['detail']))
    return 1 if findings else 0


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
        rows = run_lockdep(args.suite, jobs=args.jobs, timeout_s=args.timeout)
        for row in rows:
            print('lockdep [%s]: status=%s rc=%d findings=%d (%.1fs)'
                  % (row['suite'], row['status'], row['returncode'], len(row['findings']), row['elapsed_s']))
            for item in row['findings']:
                print('  [%s] %s' % (item['rule'], item['detail']))
            if row['findings'] or row['returncode'] != 0:
                code |= 1
    if args.mode == 'watchdog':
        rows = run_watchdog(args.suite, timeout_s=args.timeout, jobs=args.jobs)
        for row in rows:
            print('watchdog [%s]: status=%s rc=%d (%.1fs)'
                  % (row['suite'], row['status'], row['returncode'], row['elapsed_s']))
            if row['status'] != 'ok':
                print('  %s' % row['summary'])
                if row.get('pyspy'):
                    print(row['pyspy'][:1500])
                code |= 1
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
