#!/usr/bin/env python3
"""Static and dynamic memory and resource leak analyzer for Python and C11 sources.

    python -X utf8 host/tools/dev/leak_audit.py warnings [--suite test_broker.py ...]
    python -X utf8 host/tools/dev/leak_audit.py python [--target native|relays|recordings] [--cycles 15]
    python -X utf8 host/tools/dev/leak_audit.py pytest-leaks [--suite host/examples/pytest_production_line.py]
    python -X utf8 host/tools/dev/leak_audit.py memray [--script FILE] [--container]
    python -X utf8 host/tools/dev/leak_audit.py c-static [--jobs N]
    python -X utf8 host/tools/dev/leak_audit.py c-asan [--suite test_filter_core.py ...]
    python -X utf8 host/tools/dev/leak_audit.py all [--jobs N]

Python runtime checks combine `ResourceWarning`, `tracemalloc`, `psutil` (private bytes or USS,
file descriptors or Windows handles, threads, and child processes), `gc`, `pytest-leaks`, and
`memray` (native C and Python heap profiling on Linux/macOS or via the `coaxial-runner` container).
C11 checks combine parallel `cppcheck`, `gcc -c -O1 -fanalyzer`, and container AddressSanitizer
plus UndefinedBehaviorSanitizer runs across compiled cores and test harnesses.
"""
import argparse
import base64
import collections
import concurrent.futures
import gc
import importlib.util
import os
import shutil
import subprocess
import sys
import sysconfig
import tempfile
import tracemalloc
import warnings

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST, REPO

#: Default suites checked by `warnings` when no `--suite` argument is given.
DEFAULT_WARNING_SUITES = (
    'test_broker.py', 'test_depends.py', 'test_daq_api.py', 'test_boot_client.py',
    'test_protocol_doc.py', 'test_modbus_core.py', 'test_filter_core.py', 'test_thermal_core.py',
    'test_drive_core.py', 'test_ctrl_core.py', 'test_world_core.py', 'test_mcp.py',
)
#: Default C11 core suites checked by `c-asan`.
DEFAULT_ASAN_SUITES = (
    'test_filter_core.py', 'test_thermal_core.py', 'test_drive_core.py', 'test_ctrl_core.py',
    'test_modbus_core.py', 'test_aero_core.py', 'test_se3_core.py', 'test_mppi_core.py',
    'test_world_core.py', 'test_daq_core.py', 'test_boot_core.py', 'test_shtp_core.py',
    'test_qp.py', 'test_wire.py', 'test_libm.py',
)
#: First-party C directories analyzed by `c-static` (excluding vendored CubeMX/HAL trees).
C_DIRS = (
    'aero', 'board/fake', 'board/inc', 'board/native', 'board/src', 'boot', 'comms', 'ctrl',
    'daq', 'drive', 'filter', 'host/tools/cores', 'modbus', 'mppi', 'se3', 'shtp', 'thermal',
    'wbc', 'world',
)
#: Include paths for first-party C11 analysis.
C_INCLUDES = (
    'aero/inc', 'aero/src', 'board/native', 'board/inc', 'board/fake', 'boot/inc', 'comms/inc',
    'comms/inc/board', 'ctrl/inc', 'daq/inc', 'drive/inc', 'filter/inc', 'modbus/inc', 'mppi/inc',
    'se3/inc', 'shtp/inc', 'thermal/inc', 'wbc/inc', 'wbc/src', 'world/inc', 'host/tools/cores',
)
#: Vendored/generated C path fragments skipped by `c-static`.
C_SKIP = ('Drivers/', 'Middlewares/', 'CMSIS/', 'Core/Src', 'board/cube')
#: Container runner image for Linux-only `memray` and ASan/UBSan runs from Windows.
RUNNER_IMAGE = 'coaxial-runner:latest-3.12'


def _la_snapshot():
    """Capture process RSS/private MB, OS handle or FD count, thread count, and child count."""
    import psutil
    while gc.collect():
        pass
    proc = psutil.Process()
    mem = proc.memory_info()
    priv = getattr(mem, 'private', None)
    if priv is None:
        try:
            priv = proc.memory_full_info().uss
        except psutil.Error:
            priv = mem.rss
    counter = getattr(proc, 'num_handles', None) or getattr(proc, 'num_fds', None)
    handles = counter() if counter is not None else 0
    return {
        'private_mb': priv / float(2 ** 20),
        'rss_mb': mem.rss / float(2 ** 20),
        'handles': int(handles),
        'threads': int(proc.num_threads()),
        'children': len(proc.children(recursive=True)),
        'objects': len(gc.get_objects()),
    }


def _la_run_warning_suite(suite, timeout_s):
    """Run one host suite under `-W default::ResourceWarning` and return matching warning lines."""
    path = suite if os.path.isabs(suite) else os.path.join(HOST, 'tests', suite)
    if not os.path.isfile(path):
        return suite, -1, ['missing suite: %s' % path]
    env = dict(os.environ, PYTHONPATH=HOST, PYTHONWARNINGS='default::ResourceWarning',
               PYTHONUTF8='1', OPENBLAS_NUM_THREADS='1')
    env.setdefault('COAXIAL_FALLBACK', 'simulated')
    try:
        done = subprocess.run(
            [sys.executable, '-X', 'utf8', '-W', 'default::ResourceWarning', path],
            cwd=HOST, env=env, capture_output=True, text=True, encoding='utf-8',
            errors='replace', timeout=timeout_s, check=False,
        )
    except subprocess.TimeoutExpired:
        return suite, -1, ['TIMEOUT after %.0f s' % timeout_s]
    lines = [
        line.strip() for line in (done.stdout + '\n' + done.stderr).splitlines()
        if 'ResourceWarning:' in line and 'Enable tracemalloc' not in line
    ]
    return suite, done.returncode, lines


def check_warnings(suites=None, jobs=None, timeout_s=120.0):
    """Run `suites` in parallel under `-W default::ResourceWarning` and return `{suite: [lines]}`."""
    chosen = list(suites or DEFAULT_WARNING_SUITES)
    workers = max(1, min(len(chosen), jobs or min(12, os.cpu_count() or 2)))
    findings = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        futs = [pool.submit(_la_run_warning_suite, s, timeout_s) for s in chosen]
        for fut in futs:
            suite, _rc, lines = fut.result()
            if lines:
                findings[suite] = lines
    return findings


def probe_callable(fn, warmup=3, cycles=15, top=5):
    """Measure private MB, handles/FDs, threads, children, `gc`, and `tracemalloc` deltas for `fn`."""
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('default', ResourceWarning)
        for _ in range(max(1, warmup)):
            fn()
        was_tracing = tracemalloc.is_tracing()
        if not was_tracing:
            tracemalloc.start(10)
        try:
            before = _la_snapshot()
            snap0 = tracemalloc.take_snapshot()
            for _ in range(max(1, cycles)):
                fn()
            after = _la_snapshot()
            snap1 = tracemalloc.take_snapshot()
        finally:
            if not was_tracing:
                tracemalloc.stop()
    diff_stats = [
        st for st in snap1.compare_to(snap0, 'lineno')
        if 'tracemalloc.py' not in str(st.traceback) and st.size_diff > 0
    ]
    res_warns = [str(w.message) for w in caught if issubclass(w.category, ResourceWarning)]
    return {
        'cycles': cycles,
        'private_mb_diff': after['private_mb'] - before['private_mb'],
        'rss_mb_diff': after['rss_mb'] - before['rss_mb'],
        'handles_diff': after['handles'] - before['handles'],
        'threads_diff': after['threads'] - before['threads'],
        'children_diff': after['children'] - before['children'],
        'objects_diff': after['objects'] - before['objects'],
        'resource_warnings': res_warns,
        'top_allocs': [str(st) for st in diff_stats[:top]],
        'before': before,
        'after': after,
    }


def _la_builtin_workload(target):
    """Return a zero-argument callable for built-in workload `target` (`native`, `relays`, `recordings`)."""
    if target == 'native':
        import tools.cores.native  # noqa: F401
        from coaxial import Coaxial63100

        def _native_cycle():
            with Coaxial63100(port='native://?world=bench') as rig:
                _ = rig.board.version_info
        return _native_cycle
    if target == 'recordings':
        from tools.sim import leaks
        return lambda: leaks.recordings(count=1, passes=20)
    if target == 'relays':
        from tools.sim import leaks
        return lambda: leaks.relays(count=2, passes=40)
    raise ValueError('unknown target %r (choose native, relays, or recordings)' % target)


def check_pytest_leaks(suite=None, stab=3, runs=3):
    """Run `pytest -R stab:runs` when debug CPython (`sys.gettotalrefcount`) and `pytest-leaks` exist."""
    has_refcount = hasattr(sys, 'gettotalrefcount')
    has_plugin = importlib.util.find_spec('pytest_leaks') is not None
    target = suite or os.path.join(HOST, 'examples', 'pytest_production_line.py')
    if has_refcount and has_plugin:
        done = subprocess.run(
            [sys.executable, '-X', 'utf8', '-m', 'pytest', '-R', '%d:%d' % (stab, runs), target],
            cwd=HOST, capture_output=True, text=True, encoding='utf-8', errors='replace', check=False,
        )
        return {'mode': 'pytest-leaks', 'returncode': done.returncode,
                'output': (done.stdout + '\n' + done.stderr).strip()}
    reason = ('requires a debug CPython build exposing sys.gettotalrefcount'
              if not has_refcount else 'pytest-leaks not installed (host/requirements-leaks.txt)')
    return {'mode': 'unavailable', 'returncode': 0, 'reason': reason,
            'has_refcount': has_refcount, 'has_plugin': has_plugin}


def _la_c_files():
    """Tracked first-party C source files outside vendored HAL/CubeMX trees."""
    out = subprocess.check_output(['git', 'ls-files', '*.c'], cwd=REPO, text=True, encoding='utf-8')
    return sorted(f for f in out.splitlines() if f and not any(skip in f for skip in C_SKIP))


def _la_run_cppcheck(jobs):
    """Run parallel `cppcheck` over `C_DIRS` and return filtered error/warning findings."""
    exe = shutil.which('cppcheck')
    if exe is None:
        return None, ['cppcheck not found on PATH (optional WinLibs/system static analyzer)']
    cmd = [exe, '--enable=warning,performance,portability', '--std=c11', '--quiet',
           '-j', str(jobs), '--template={file}:{line}:{severity}:{id}: {message}']
    for inc in C_INCLUDES:
        if os.path.isdir(os.path.join(REPO, inc)):
            cmd += ['-I', inc]
    cmd += [d for d in C_DIRS if os.path.exists(os.path.join(REPO, d))]
    done = subprocess.run(cmd, cwd=REPO, capture_output=True, text=True, encoding='utf-8',
                          errors='replace', check=False)
    hits = [
        line.strip() for line in (done.stdout + '\n' + done.stderr).splitlines()
        if line.strip() and ':information:' not in line and ':invalidPointerCast:' not in line
        and ':unknownMacro:' not in line
    ]
    return done.returncode, hits


def _la_gcc_one(cc, tmp, idx, rel, py_inc, np_inc, mj_flags):
    """Compile one C source with `gcc -c -O1 -fanalyzer` and return `(rel, warnings)`."""
    extra = []
    if rel.startswith('host/tools/cores/'):
        extra += ['-I', py_inc]
        if np_inc:
            extra += ['-I', np_inc]
    if any(tag in rel for tag in ('wbc_world', 'harness_world', 'quick')):
        extra += list(mj_flags)
    if rel.startswith(('comms/', 'board/fake/', 'board/native/', 'ctrl/test/', 'daq/test/', 'drive/test/')):
        incs = ['drive/inc', 'daq/inc', 'ctrl/inc', 'filter/inc', 'thermal/inc'] + list(C_INCLUDES)
    else:
        incs = list(C_INCLUDES)
    cmd = [cc, '-std=c11', '-O1', '-fanalyzer', '-Wall', '-Wextra', '-Wno-pointer-to-int-cast',
           '-c', '-o', os.path.join(tmp, 'u_%d.o' % idx)]
    for inc in incs:
        if os.path.isdir(os.path.join(REPO, inc)):
            cmd += ['-I', inc]
    cmd += extra + [rel]
    done = subprocess.run(cmd, cwd=REPO, capture_output=True, text=True, encoding='utf-8',
                          errors='replace', check=False)
    warns = [line.strip() for line in done.stderr.splitlines() if '-Wanalyzer-' in line]
    return rel, done.returncode, warns


def check_c_static(jobs=None):
    """Run parallel `cppcheck` and `gcc -c -O1 -fanalyzer` across all first-party C11 files."""
    from tools.cores import build
    workers = max(1, jobs or min(24, os.cpu_count() or 2))
    cpp_rc, cpp_hits = _la_run_cppcheck(workers)
    cc = build.find_cc()
    gcc_hits, compiled = {}, 0
    if cc is not None:
        py_inc = sysconfig.get_path('include') or ''
        try:
            import numpy as np
            np_inc = np.get_include()
        except ImportError:
            np_inc = ''
        mj_flags = build.mujoco_headers()
        files = _la_c_files()
        with tempfile.TemporaryDirectory(prefix='coaxial_fanalyzer_') as tmp:
            with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
                futs = [pool.submit(_la_gcc_one, cc, tmp, i, f, py_inc, np_inc, mj_flags)
                        for i, f in enumerate(files)]
                for fut in futs:
                    rel, rc, warns = fut.result()
                    compiled += int(rc == 0)
                    if warns:
                        gcc_hits[rel] = warns
    return {'cppcheck_rc': cpp_rc, 'cppcheck': cpp_hits, 'gcc': cc,
            'gcc_compiled': compiled, 'fanalyzer': gcc_hits}


def run_memray(script=None, container=False, image=RUNNER_IMAGE):
    """Profile Python + native C allocations with `memray run --native` locally or in Linux Docker."""
    if not container and sys.platform != 'win32':
        if importlib.util.find_spec('memray') is None:
            return 1, 'memray not installed: pip install -r host/requirements-leaks.txt'
        with tempfile.TemporaryDirectory(prefix='coaxial_memray_') as tmp:
            prof = os.path.join(tmp, 'profile.bin')
            target = script or os.path.join(HOST, 'tools', 'sim', 'leaks.py')
            extra = [] if script else ['relays', '--relays', '4', '--passes', '40']
            done = subprocess.run(
                [sys.executable, '-X', 'utf8', '-m', 'memray', 'run', '--native', '-f', '-o', prof, target] + extra,
                cwd=HOST, capture_output=True, text=True, encoding='utf-8', errors='replace', check=False,
            )
            stats = subprocess.run([sys.executable, '-X', 'utf8', '-m', 'memray', 'stats', prof],
                                   capture_output=True, text=True, encoding='utf-8', errors='replace', check=False)
            summary = subprocess.run([sys.executable, '-X', 'utf8', '-m', 'memray', 'summary', prof],
                                     capture_output=True, text=True, encoding='utf-8', errors='replace', check=False)
            return done.returncode, '\n'.join((done.stdout, stats.stdout, summary.stdout))
    docker = shutil.which('docker')
    if docker is None:
        return 1, 'docker not on PATH: memray requires Linux/macOS or the coaxial-runner container'
    rel_script = os.path.relpath(script, REPO).replace('\\', '/') if script else 'host/tools/sim/leaks.py'
    extra_arg = '' if script else ' relays --relays 4 --passes 40'
    bash = (
        'set -euo pipefail; mkdir -p /tmp/work /tmp/mp; '
        'tar -C /src --exclude=./build --exclude=./.git -cf - . | tar -C /tmp/work -xf -; cd /tmp/work; '
        'python -m pip install -q --no-deps --no-build-isolation -e host; '
        'python -m pip install -q --target /tmp/mp memray; '
        'export PYTHONPATH=/tmp/work/host:/tmp/mp; '
        'python -X utf8 -m memray run --native -f -o /tmp/prof.bin /tmp/work/%s%s; '
        'python -X utf8 -m memray stats /tmp/prof.bin; '
        'python -X utf8 -m memray summary /tmp/prof.bin || true' % (rel_script, extra_arg)
    )
    done = subprocess.run(
        [docker, 'run', '--rm', '--cpus=4', '--memory=8g', '--shm-size=4g',
         '-v', '%s:/src:ro' % REPO, image, 'bash', '-c', bash],
        capture_output=True, text=True, encoding='utf-8', errors='replace', check=False,
    )
    return done.returncode, (done.stdout + '\n' + done.stderr).strip()


def run_c_asan(suites=None, jobs=4, image=RUNNER_IMAGE):
    """Run C11 core test suites under `-O1 -fsanitize=address,undefined` inside the Linux container."""
    docker = shutil.which('docker')
    if docker is None:
        return 1, 'docker not on PATH: c-asan runs inside the coaxial-runner Linux container'
    chosen = list(suites or DEFAULT_ASAN_SUITES)
    py_code = (
        'from pathlib import Path\n'
        'import concurrent.futures, os, subprocess, sys\n'
        'p = Path("/tmp/work/host/tools/cores/build.py")\n'
        't = p.read_text(encoding="utf-8")\n'
        't = t.replace("extra = list(extra)", "extra = [\'-O1\', \'-g\', \'-fno-omit-frame-pointer\', \'-fsanitize=address,undefined\', \'-Wno-conversion\'] + [x for x in extra if x not in (\'-O2\', \'-O3\')]", 1)\n'
        'p.write_text(t, encoding="utf-8")\n'
        'asan = subprocess.check_output(["gcc", "-print-file-name=libasan.so"], text=True).strip()\n'
        'ubsan = subprocess.check_output(["gcc", "-print-file-name=libubsan.so"], text=True).strip()\n'
        'preload = ":".join(p for p in (asan, ubsan) if os.path.isabs(p) and os.path.exists(p))\n'
        'env = dict(os.environ, PYTHONPATH="/tmp/work/host", LD_PRELOAD=preload,\n'
        '           ASAN_OPTIONS="detect_leaks=0:halt_on_error=0:print_summary=1",\n'
        '           UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=0", OPENBLAS_NUM_THREADS="1")\n'
        'subprocess.run([sys.executable, "-X", "utf8", "-c", "from tools.cores import native, quick, wbc; native.ensure(); quick.module(); wbc.library()"],\n'
        '               cwd="/tmp/work/host", env=env, check=False)\n'
        'suites = %r\n'
        'def one(s):\n'
        '    try:\n'
        '        r = subprocess.run([sys.executable, "-X", "utf8", "tests/" + s], cwd="/tmp/work/host",\n'
        '                           env=env, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=240)\n'
        '        comb, rc = r.stdout + "\\n" + r.stderr, r.returncode\n'
        '    except subprocess.TimeoutExpired as exc:\n'
        '        out = exc.stdout if isinstance(exc.stdout, str) else (exc.stdout or b"").decode("utf-8", "replace")\n'
        '        err = exc.stderr if isinstance(exc.stderr, str) else (exc.stderr or b"").decode("utf-8", "replace")\n'
        '        comb, rc = out + "\\n" + err + "\\nTIMEOUT after 240s", -1\n'
        '    hits = [l for l in comb.splitlines() if any(k in l for k in ("AddressSanitizer", "runtime error:", "LeakSanitizer", "SUMMARY:"))]\n'
        '    return s, rc, hits, comb\n'
        'bad = 0\n'
        'with concurrent.futures.ThreadPoolExecutor(max_workers=%d) as pool:\n'
        '    for s, rc, hits, comb in pool.map(one, suites):\n'
        '        print(f"[{s}] rc={rc} sanitizer_lines={len(hits)}", flush=True)\n'
        '        for h in hits[:20]:\n'
        '            print("  SAN:", h, flush=True)\n'
        '        if rc != 0 and not hits:\n'
        '            fails = [l for l in comb.splitlines() if "FAIL" in l or "Error" in l or "Traceback" in l]\n'
        '            for tail in (fails or [l for l in comb.splitlines() if l.strip()])[-5:]:\n'
        '                print("  ERR:", tail, flush=True)\n'
        '            bad += 1\n'
        '        bad += len(hits)\n'
        'sys.exit(1 if bad else 0)\n'
    ) % (chosen, max(1, jobs))
    b64 = base64.b64encode(py_code.encode('utf-8')).decode('ascii')
    bash = (
        'set -euo pipefail; mkdir -p /tmp/work; '
        'tar -C /src --exclude=./build --exclude=./.git -cf - . | tar -C /tmp/work -xf -; cd /tmp/work; '
        'python -m pip install -q --no-deps --no-build-isolation -e host; '
        'echo %s | base64 -d > /tmp/run_asan.py; python -X utf8 /tmp/run_asan.py' % b64
    )
    done = subprocess.run(
        [docker, 'run', '--rm', '--cpus=%d' % max(2, jobs), '--memory=12g', '--shm-size=4g',
         '-v', '%s:/src:ro' % REPO, image, 'bash', '-c', bash],
        capture_output=True, text=True, encoding='utf-8', errors='replace', check=False,
    )
    return done.returncode, (done.stdout + '\n' + done.stderr).strip()


def _la_print_warnings(findings):
    if not findings:
        print('warnings: 0 ResourceWarning lines')
        return 0
    for suite, lines in sorted(findings.items()):
        counts = collections.Counter(lines)
        print('warnings: %s (%d lines)' % (suite, len(lines)))
        for line, n in counts.most_common(10):
            print('  [%dx] %s' % (n, line))
    return 1


def _la_print_c_static(res):
    print('c-static: cppcheck=%d findings, gcc -fanalyzer=%d files (%d compiled)'
          % (len(res['cppcheck']), len(res['fanalyzer']), res['gcc_compiled']))
    for hit in res['cppcheck'][:30]:
        print('  CPPCHECK: %s' % hit)
    for rel, warns in sorted(res['fanalyzer'].items()):
        for warn in warns[:10]:
            print('  FANALYZER %s: %s' % (rel, warn))
    return 1 if (res['cppcheck'] or res['fanalyzer']) else 0


def main(argv=None):
    """CLI entry point for Python and C11 memory/resource leak checks."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('mode', choices=('warnings', 'python', 'pytest-leaks', 'memray', 'c-static', 'c-asan', 'all'))
    ap.add_argument('--suite', action='append', help='test suite filename or path (repeatable)')
    ap.add_argument('--target', default='native', choices=('native', 'relays', 'recordings'))
    ap.add_argument('--cycles', type=int, default=15)
    ap.add_argument('--script', help='Python script to profile under memray')
    ap.add_argument('--container', action='store_true', help='run memray inside the Linux runner container')
    ap.add_argument('--jobs', type=int, default=None)
    args = ap.parse_args(argv)
    code = 0
    if args.mode in ('warnings', 'all'):
        code |= _la_print_warnings(check_warnings(args.suite, jobs=args.jobs))
    if args.mode in ('python', 'all'):
        res = probe_callable(_la_builtin_workload(args.target), cycles=args.cycles)
        print('python (%s x%d): priv %+.2f MB, handles %+d, threads %+d, children %+d, objs %+d, warns %d'
              % (args.target, res['cycles'], res['private_mb_diff'], res['handles_diff'],
                 res['threads_diff'], res['children_diff'], res['objects_diff'], len(res['resource_warnings'])))
        for line in res['top_allocs']:
            print('  TRACEMALLOC: %s' % line)
        if res['handles_diff'] > 0 or res['threads_diff'] > 0 or res['children_diff'] > 0 or res['resource_warnings']:
            code |= 1
    if args.mode == 'pytest-leaks':
        res = check_pytest_leaks(args.suite[0] if args.suite else None)
        print('pytest-leaks (%s): %s' % (res['mode'], res.get('reason') or res.get('output', '')[-800:]))
        code |= int(res['returncode'] != 0)
    if args.mode == 'memray' or (args.mode == 'all' and args.container):
        rc, out = run_memray(args.script, container=args.container or sys.platform == 'win32')
        print(out[-4000:])
        code |= int(rc != 0)
    if args.mode in ('c-static', 'all'):
        code |= _la_print_c_static(check_c_static(jobs=args.jobs))
    if args.mode == 'c-asan' or (args.mode == 'all' and args.container):
        rc, out = run_c_asan(args.suite, jobs=args.jobs or 4)
        print(out[-4000:])
        code |= int(rc != 0)
    return 1 if code else 0


if __name__ == '__main__':
    sys.exit(main())
