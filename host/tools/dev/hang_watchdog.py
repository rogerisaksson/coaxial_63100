"""Runtime hang watchdog, pytest-timeout runner, and Linux ThreadSanitizer C11 harness."""
import concurrent.futures
from contextlib import suppress
import importlib.util
import os
import shutil
import signal
import subprocess
import sys
import time
from typing import Any

from tools import HOST
from tools.dev import focus, leak_audit
from tools.dev.suites_named import (BROKER, BUSES, CI_LEDGER, CONTROLLER, DAQ_API, MCP, MPPI_CORE, NATIVE, PLACED, QP,
                                    WORLD_CORE)

#: A hung process: between two of its stacks, s; the CPU of one core at or over which it spins, percent.
DUMPS_S, SPINNING = 0.35, 50.0
#: Default concurrent host suites audited by `lockdep` and `watchdog`.
DEFAULT_LOCKDEP_SUITES = (
    BROKER, BUSES, DAQ_API, MCP,
    NATIVE, PLACED, CI_LEDGER, CONTROLLER,
)
#: Default multi-threaded C11 core suites audited under Linux ThreadSanitizer (`c-tsan`).
DEFAULT_TSAN_SUITES = (
    MPPI_CORE, WORLD_CORE, NATIVE, QP,
)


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


def watch_command(argv, timeout_s=30.0, sample_s=0.25, cwd=HOST, env=None) -> dict[str, Any]:
    """Run `argv` under a hang watchdog that distinguishes deadlocks from infinite loops."""
    run_env = dict(env if env is not None else os.environ)
    run_env.setdefault('PYTHONFAULTHANDLER', '1')
    run_env.setdefault('PYTHONUNBUFFERED', '1')
    started = time.monotonic()
    kwargs: dict[str, Any] = {'cwd': cwd, 'env': run_env, 'stdout': subprocess.PIPE, 'stderr': subprocess.PIPE,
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
        time.sleep(DUMPS_S)
        dump2 = _ha_pyspy_dump(proc.pid) if dump1 else ''
        if os.name != 'nt':
            with suppress(OSError):
                os.killpg(proc.pid, signal.SIGABRT)
            with suppress(subprocess.TimeoutExpired):
                proc.wait(timeout=3.0)
        focus.kill_tree(proc.pid)
        out, err = _ha_bounded_comm(proc, timeout_s=5.0)
        if avg_cpu >= SPINNING:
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
    except BaseException:           # interrupted while it runs: its tree killed and its pipes drained, not left
        focus.kill_tree(proc.pid)
        _ha_bounded_comm(proc, timeout_s=5.0)
        raise


def run_watchdog(suites=None, timeout_s=60.0, jobs=None):
    """Run `suites` in parallel under `watch_command` to catch and classify hangs."""
    chosen = list(suites or DEFAULT_LOCKDEP_SUITES)
    workers = max(1, min(len(chosen), jobs or min(12, os.cpu_count() or 2)))
    env = dict(os.environ, PYTHONPATH=HOST, PYTHONUTF8='1', PYTHONFAULTHANDLER='1',
               OPENBLAS_NUM_THREADS='1')
    env.setdefault(leak_audit.FALLBACK, 'simulated')

    def _one(suite):
        path = suite if os.path.isabs(suite) else os.path.join(HOST, 'tests', suite)
        res = watch_command([sys.executable, '-X', 'utf8', path], timeout_s=timeout_s, cwd=HOST, env=env)
        res['suite'] = suite
        return res

    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(_one, chosen))


def check_pytest_timeout(suite=None, timeout_s=30.0) -> dict[str, Any]:
    """Run `pytest --timeout=N --timeout-method=thread` when `pytest-timeout` is installed."""
    has_plugin = importlib.util.find_spec('pytest_timeout') is not None
    if not has_plugin:
        return {'mode': 'unavailable', 'returncode': 0,
                'reason': 'pytest-timeout not installed (host/requirements-hangs.txt)'}
    target = os.path.abspath(suite or os.path.join(HOST, 'examples', leak_audit.EXAMPLE))
    rootdir = os.path.dirname(target)
    done = subprocess.run(
        [sys.executable, '-X', 'utf8', '-m', 'pytest', '--rootdir', rootdir, '-p', 'no:cacheprovider',
         '--timeout=%d' % max(1, int(timeout_s)), '--timeout-method=thread', target],
        cwd=rootdir, capture_output=True, text=True, encoding='utf-8', errors='replace', check=False,
    )
    return {'mode': 'pytest-timeout', 'returncode': done.returncode,
            'output': (done.stdout + '\n' + done.stderr).strip()}


def run_c_tsan(suites=None, jobs=4, image=leak_audit.RUNNER_IMAGE):
    """Run threaded C11 core suites under `-O1 -g -fsanitize=thread` inside the Linux container
    (`tools.dev.sanitized`: git's tree, each suite timed by its own work, each report from its own file)."""
    from tools.dev import sanitized
    return sanitized.run('thread', list(suites or DEFAULT_TSAN_SUITES), max(1, min(2, jobs)), image)
