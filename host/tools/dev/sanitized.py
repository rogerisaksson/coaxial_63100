#!/usr/bin/env python3
"""The C cores' suites under a sanitizer in the Linux runner, each suite timed by its own work."""
import concurrent.futures
import glob
import os
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO

#: Where the sanitizers write their reports in the container, and what they are told to pass over.
REPORTS, SUPPRESSED = '/tmp/san', '/tmp/tsan.supp'

#: Each sanitizer by its -fsanitize= word: the runtimes it preloads, its options, the words a report of it holds, and
#: how much slower a suite runs under it than plain at the most - ThreadSanitizer five to fifteen times, as its own
#: documentation has it; AddressSanitizer twice as its documentation has it for code at -O2, ten times as measured
#: here on the cores' numeric C at -O1 with UndefinedBehaviorSanitizer beside it (test_quick ran past three).
#: A report goes to a file of its own a process (log_path): a suite that captures its children's output, or a
#: report past a run's tail, left none told before. A forked child of a threaded process starts threads of its own
#: under ThreadSanitizer too (die_after_fork=0): the cores' pools are checked doing just that.
KINDS = {
    'address,undefined': (('libasan.so', 'libubsan.so'),
                          {'ASAN_OPTIONS': 'detect_leaks=0:halt_on_error=0:print_summary=1',
                           'UBSAN_OPTIONS': 'print_stacktrace=1:halt_on_error=0'},
                          ('AddressSanitizer', 'runtime error:', 'LeakSanitizer'), 10.0),
    'thread': (('libtsan.so',),
               {'TSAN_OPTIONS': 'halt_on_error=0:detect_deadlocks=1:second_deadlock_stack=1:die_after_fork=0'
                                ':suppressions=/tmp/tsan.supp',
                'COAXIAL_FALLBACK': 'simulated', 'MUJOCO_GL': 'egl'},
               ('WARNING: ThreadSanitizer', 'lock-order-inversion', 'data race'), 15.0),
}
#: Where each sanitizer's options name its reports' files, by the options' variable.
LOGGED = {'ASAN_OPTIONS': 'asan', 'UBSAN_OPTIONS': 'ubsan', 'TSAN_OPTIONS': 'tsan'}
#: The line build.py lays its extra flags on, the sanitizer's put in front of them in the runner's copy alone.
ANCHOR = 'extra = list(extra)'
#: The cores' builder, the file copied.
BUILDER = 'build.py'


def listed():
    """The tree's files as git lists them - tracked, and new ones not ignored - that stand: what a checkout of it
    holds and no build's or cache's output. The live tree copied whole, its cache rewritten as it was read stopped
    the copy (tar: file changed as we read it), the sanitizer run never begun."""
    out = subprocess.run(['git', 'ls-files', '-co', '--exclude-standard', '-z'], cwd=REPO, capture_output=True,
                         check=True).stdout.decode('utf-8', 'replace')
    return [path for path in out.split('\0') if path and os.path.isfile(os.path.join(REPO, path))]


def run(kind, suites, jobs, image):
    """`suites` (tests/' file names) under the sanitizer `kind` (KINDS) in the runner's `image`, `jobs` at once:
    (its exit code, what it said)."""
    docker = shutil.which('docker')
    if docker is None:
        return 1, 'docker not on PATH: the sanitizers run in the coaxial-runner Linux container'
    with tempfile.TemporaryDirectory() as folder:
        names = os.path.join(folder, 'files')
        with open(names, 'wb') as f:
            f.write('\0'.join(listed()).encode('utf-8'))
        bash = ('set -euo pipefail; mkdir -p /tmp/work; '
                '{ tar -C /src --null -T /files --warning=no-file-changed -cf - || [ $? -eq 1 ]; } '
                '| tar -C /tmp/work -xf -; cd /tmp/work/host; '
                'python -m pip install -q --no-deps --no-build-isolation -e .; '
                'python -X utf8 tools/dev/sanitized.py --inside %s %d %s' % (kind, max(1, jobs), ' '.join(suites)))
        done = subprocess.run([docker, 'run', '--rm', '--security-opt', 'seccomp=unconfined',
                               '--cpus=%d' % max(2, jobs), '--memory=12g', '--shm-size=4g',
                               '-v', '%s:/src:ro' % REPO, '-v', '%s:/files:ro' % names, image, 'bash', '-c', bash],
                              capture_output=True, text=True, encoding='utf-8', errors='replace', check=False)
    return done.returncode, (done.stdout + '\n' + done.stderr).strip()


def _built(kind):
    """build.py's copy in the runner made to lay `kind`'s flags before the rest, unoptimised past -O1."""
    path = os.path.join('tools', 'cores', BUILDER)
    with open(path, encoding='utf-8') as f:
        text = f.read()
    if ANCHOR not in text:
        raise SystemExit('sanitized: build.py lays its extra flags elsewhere - %r is gone' % ANCHOR)
    with open(path, 'w', encoding='utf-8', newline='') as f:
        f.write(text.replace(ANCHOR, "extra = ['-O1', '-g', '-fno-omit-frame-pointer', '-fsanitize=%s', "
                                     "'-Wno-conversion'] + [x for x in extra if x not in ('-O2', '-O3')]" % kind))


def _env(kind, suite):
    """`suite`'s environment under `kind`: its runtimes preloaded, its options, its reports in files of its own."""
    runtimes, options, _marks, _slow = KINDS[kind]
    preload = [subprocess.check_output(['gcc', '-print-file-name=' + lib], text=True).strip() for lib in runtimes]
    logged = {key: '%s:log_path=/tmp/san/%s.%s' % (value, suite, LOGGED[key]) if key in LOGGED else value
              for key, value in options.items()}
    return dict(os.environ, PYTHONPATH=os.getcwd(), OPENBLAS_NUM_THREADS='1',
                LD_PRELOAD=':'.join(p for p in preload if os.path.isabs(p) and os.path.exists(p)), **logged)


def inside(kind, jobs, suites):
    """In the runner: the cores built under `kind`, this host's pace measured plain, each suite run whole within
    its own time - its work over that pace (`machine_detector.expected`), `kind`'s slowdown on it -, then what each
    told: its reports, cut at its time (not judged: none passes unrun), red with none. 1 where any is."""
    from tools.dev import machine_detector
    # the pace measured and anything this process loads laid plain first: a core built under the sanitizer and
    # loaded here, its runtime not preloaded, ended this process at once ("runtime does not come first")
    pace = machine_detector.paced(jobs)
    took = machine_detector.expected({}, {}, pace, suites=suites)
    _built(kind)
    os.makedirs(REPORTS, exist_ok=True)
    with open(SUPPRESSED, 'w', encoding='utf-8') as f:
        f.write('called_from_lib:libgallium\ncalled_from_lib:libLLVM\n')
    marks, slow = KINDS[kind][2], KINDS[kind][3]
    subprocess.run([sys.executable, '-X', 'utf8', '-c', 'from tools.cores import native_library, quick, wbc; '
                    'native_library.ensure(); quick.module(); wbc.library()'], env=_env(kind, 'build'), check=False)

    def one(suite):
        limit = slow * took[suite]
        try:
            done = subprocess.run([sys.executable, '-X', 'utf8', os.path.join('tests', suite)], env=_env(kind, suite),
                                  capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=limit)
            code, said = done.returncode, done.stdout + '\n' + done.stderr
        except subprocess.TimeoutExpired:
            code, said = None, ''
        reports = []
        for path in sorted(glob.glob('%s/%s.*' % (REPORTS, suite))):
            with open(path, encoding='utf-8', errors='replace') as f:
                reports += [line for line in f.read().splitlines() if any(mark in line for mark in marks)]
        return suite, code, said, reports, limit

    bad = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        for suite, code, said, reports, limit in pool.map(one, suites):
            state = 'cut at %.0f s' % limit if code is None else 'rc=%d' % code
            print('[%s] %s, %d reports' % (suite, state, len(reports)), flush=True)
            for line in reports[:30]:
                print('  SAN: ' + line, flush=True)
            if code not in (0, None) and not reports:
                for line in [line for line in said.splitlines() if 'FAIL' in line or 'Traceback' in line][-6:]:
                    print('  ERR: ' + line, flush=True)
            bad += bool(reports or code != 0)
    print('%s: %d of %d suites with a report, cut or red' % (kind, bad, len(suites)))
    return 1 if bad else 0


if __name__ == '__main__' and sys.argv[1:2] != ['--inside']:
    raise SystemExit('sanitized: run by tools/dev/leak_audit.py c-asan and tools/dev/hang_audit.py c-tsan')
if __name__ == '__main__':
    sys.exit(inside(sys.argv[2], int(sys.argv[3]), sys.argv[4:]))
