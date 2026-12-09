"""Runtime hang watchdog, pytest-timeout runner, and Linux ThreadSanitizer C11 harness."""
import base64
import concurrent.futures
from contextlib import suppress
import importlib.util
import os
import shutil
import signal
import subprocess
import sys
import time

from tools import HOST, REPO
from tools.dev import focus, leak_audit

#: Default concurrent host suites audited by `lockdep` and `watchdog`.
DEFAULT_LOCKDEP_SUITES = (
    'test_broker.py', 'test_buses.py', 'test_daq_api.py', 'test_mcp.py',
    'test_native.py', 'test_placed.py', 'test_ci.py', 'test_controller.py',
)
#: Default multi-threaded C11 core suites audited under Linux ThreadSanitizer (`c-tsan`).
DEFAULT_TSAN_SUITES = (
    'test_mppi_core.py', 'test_world_core.py', 'test_native.py', 'test_qp.py',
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
        't = t.replace("extra = list(extra)", "extra = [\'-O1\', \'-g\', \'-fno-omit-frame-pointer\', \'-fsanitize=thread\', \'-Wno-conversion\'] + [x for x in extra if x not in (\'-O2\', \'-O3\')]", 1)\n'
        'p.write_text(t, encoding="utf-8")\n'
        'Path("/tmp/tsan.supp").write_text("called_from_lib:libgallium\\ncalled_from_lib:libLLVM\\n", encoding="utf-8")\n'
        'tsan = subprocess.check_output(["gcc", "-print-file-name=libtsan.so"], text=True).strip()\n'
        'env = dict(os.environ, PYTHONPATH="/tmp/work/host", LD_PRELOAD=tsan,\n'
        '           TSAN_OPTIONS="halt_on_error=0:detect_deadlocks=1:second_deadlock_stack=1:suppressions=/tmp/tsan.supp",\n'
        '           OPENBLAS_NUM_THREADS="1", COAXIAL_FALLBACK="simulated", MUJOCO_GL="egl")\n'
        'subprocess.run([sys.executable, "-X", "utf8", "-c", "from tools.cores import native, quick, wbc; native.ensure(); quick.module(); wbc.library()"],\n'
        '               cwd="/tmp/work/host", env=env, check=False)\n'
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
        '            fails = [l for l in comb.splitlines() if "FAIL" in l or "Error" in l or "Traceback" in l]\n'
        '            for tail in (fails or [l for l in comb.splitlines() if l.strip()])[-5:]:\n'
        '                print("  ERR:", tail, flush=True)\n'
        '            bad += 1\n'
        '        bad += len(hits)\n'
        'sys.exit(1 if bad else 0)\n'
    ) % (chosen, max(1, min(2, jobs)))
    b64 = base64.b64encode(py_code.encode('utf-8')).decode('ascii')
    bash = (
        'set -euo pipefail; mkdir -p /tmp/work; '
        'tar -C /src --exclude=./build --exclude=./.git -cf - . | tar -C /tmp/work -xf -; cd /tmp/work; '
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
