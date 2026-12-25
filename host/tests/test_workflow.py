#!/usr/bin/env python3
"""The gate as GitHub runs it, held here. The one workflow's jobs take what they need from outside kept
(.github/actions/inputs), the tools pinned (.github/inputs.txt); the runner's image here is of its host job
(`tools.dev.linux`); the robot's C built for its target (`tools.cores.build.TARGETS`); and the last commit each job
and the gate whole left green named as the reference (`ci.covered`, `ci.newest`, `ci.whole`, `ci.behind`, `ci.said`).
Which suites run on which of its machines is test_spread's."""
import os
import pathlib
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev import focus
from tools.dev.focus import chosen
from gynoid_kit import Report
from workflow_fetched_kit import test_no_download_runs_unchecked
from workflow_probe_kit import test_a_probe_s_runs_are_laid_bounded_told_and_counted


def test_the_jobs_take_their_inputs_kept(report):
    """.github/inputs.txt, Windows' two tables and .github/xterm.txt pin each tool a job takes from outside: a row a
    tool, the sha256 of what its
    source serves, its program inside that, and an https archive of a kind .github/inputs.sh unpacks; a
    tool's sources of one kind name one program. The workflows running the robot's suites (the gate, the
    firmware's, the runner probe's) take their inputs through the inputs
    action (.github/actions/inputs, kept in the Actions cache) and fetch nothing themselves - apt's
    mirrors not resolving had failed the host's gate before a suite ran, three pushes running. Every
    fetcher's fallbacks are checked by the inputs workflow, run when the fetcher changes."""
    root = pathlib.Path(__file__).resolve().parents[2] / '.github'
    tables = {table: [line.split() for line in (root / table).read_text(encoding='utf-8').splitlines()
                      if line.strip() and not line.startswith('#')]
              for table in ('inputs.txt', 'inputs_windows.txt', 'inputs_windows_arm64.txt', 'xterm.txt')}
    rows = sum(tables.values(), [])
    kinds = ('.zip', '.tar.gz', '.deb', '.tgz', '.7z')
    bad = [row for row in rows if len(row) != 4 or not re.fullmatch('[0-9a-f]{64}', row[1])
           or not row[3].startswith('https://') or not row[3].endswith(kinds)]
    report.check('every pinned source: a tool, its sha256, its program, an https archive', rows and not bad,
                 str(bad[:2]))
    programs = {}
    for table, tool, _sum, program, source in ((table, *row) for table, held in tables.items() for row in held
                                               if len(row) == 4 and row[3].endswith(kinds)):
        programs.setdefault((table, tool, next(k for k in kinds if source.endswith(k))), set()).add(program)
    report.check("a tool's sources of one kind name one program, in each machine's table",
                 all(len(names) == 1 for names in programs.values()), str(programs))
    raw = [name for name in ('gate.yml', 'probe.yml')
           if './.github/actions/inputs' not in (text := (root / 'workflows' / name).read_text(encoding='utf-8'))
           or re.search(r'apt-get|curl |pip install', text)]
    report.check('every job running the robot\'s suites takes its inputs kept, fetching nothing itself', not raw, str(raw))
    health = (root / 'workflows' / 'inputs.yml').read_text(encoding='utf-8')
    watched = re.findall(r'paths: \[([^\]]*)\]', health)
    unchecked = [name for name in ('inputs.sh', 'apt.sh')
                 if not watched or any("'.github/%s'" % name not in paths for paths in watched)
                 or not re.search(r'run: bash \.github/%s --every' % re.escape(name), health)]
    report.check("every fetcher's fallbacks checked, whenever it changes", not unchecked, str(unchecked))
    gate = (root / 'workflows' / 'gate.yml').read_text(encoding='utf-8')
    probe = (root / 'workflows' / 'probe.yml').read_text(encoding='utf-8')
    without = [job for job, text in (('arch-x86-64', gate), ('arch-arm64', gate), ('linux', probe))
               if "xterm: 'true'" not in re.split(r'^  [\w-]+:$', text.split('\n  %s:\n' % job, 1)[1], maxsplit=1, flags=re.M)[0]]
    report.check('every job that runs the host\'s suites takes xterm.js pinned (.github/xterm.txt), its sources checked',
                 not without and 'inputs.sh --every .github/xterm.txt' in health, str(without))
    jobs = re.findall(r'runs-on: (\S+)\n(?:(?!    runs-on).)*?run: bash \.github/apt\.sh --every', health, re.S)
    report.check("apt's fallbacks checked on both machines it serves: the archive's on amd64, the ports' on arm64",
                 'ubuntu-latest' in jobs and 'ubuntu-24.04-arm' in jobs, str(jobs))


def test_the_runner_here_is_gate_yml_s(report):
    """`tools.dev.linux` on gate.yml and on engines laid here: its image is of the release, the Pythons, the apt
    packages and the environment gate.yml's host job names; a container takes whole cores to the runner's four
    processors - two of two threads, four of one -, apart from the first core and from each other, one set where
    the engine has too few, none where it holds fewer than four; and this host counts what its group is given - the
    system's own count too (glibc's, os.cpu_count): a container shown its processors online as Linux writes them,
    an LF alone (with a CR glibc read the engine's 64)."""
    from tools.dev import census, linux
    info = linux.workflow()
    report.check("gate.yml's host job's own: an Ubuntu release, its matrix, its apt packages, its environment and folder",
                 bool(info['release']) and bool(info['pythons'])
                 and all(re.fullmatch(r'\d+\.\d+', minor) for minor in info['pythons'])
                 and 'libegl1' in info['apt'] and 'MUJOCO_GL' in info['env'] and info['directory'] == 'host', str(info))
    smt, single = [0b11 << 2 * k for k in range(32)], [1 << k for k in range(8)]
    took = [linux.shaped(smt, 2), linux.shaped(single, 2), linux.shaped(smt[:2], 2), linux.shaped(smt[:1], 1)]
    report.check('two cores of two threads a container, apart; four of one, the first core last; one set of two '
                 'cores; none of one core', took == [[0x3c, 0x3c0], [0x1e, 0xe1], [0xf], []], str(took))
    apart = linux.shaped(smt, 2, held=0x3c)
    arm_sets = [linux.shaped(smt, 2, cores=linux.ARM_CORES), linux.shaped(single, 2, cores=linux.ARM_CORES),
                linux.shaped(smt[:3], 1, cores=linux.ARM_CORES)]
    fitted = [linux.room(width=28, free=48.0, engine_gb=32.0),
              linux.room(width=28, free=12.0, engine_gb=32.0),
              linux.room(width=28, free=48.0, engine_gb=16.0),
              linux.room(width=20, free=64.0, engine_gb=64.0, arch='arm64')]
    report.check('busy container cores deferred behind free ones; arm64 takes 4 physical cores; parallel container '
                 'count leaves background RAM and cores free on host and engine',
                 apart == [0x3c0, 0x3c00] and linux.ARM_CORES == 4
                 and arm_sets == [[0x3fc, 0x3fc00], [0x1e, 0xe1], []] and fitted == [9, 1, 4, 5],
                 '%s | %s | %s' % (apart, arm_sets, fitted))
    told = census.counted()
    report.check("this host's count: its control group's where Linux tells one, the batch sized by the same",
                 told is None or told == (census.physical_cores(), census.threads()), str(told))
    report.check("and the system's own count the same: os.cpu_count, its group's processors online",
                 told is None or os.cpu_count() == told[1], '%s of %s' % (os.cpu_count(), told))
    action = (linux.REPO / '.github' / 'actions' / 'inputs' / 'action.yml').read_text(encoding='utf-8')
    image = linux.DOCKERFILE.read_text(encoding='utf-8')
    held = [bool(info['constraints']) and (linux.REPO / str(info['constraints'])).is_file(),
            '${CONSTRAINTS:+-c "$CONSTRAINTS"}' in action, '${CONSTRAINTS:+"$CONSTRAINTS"}' in action,
            '-c /tmp/inputs/constraints.txt' in image]
    report.check("gate.yml's environment held to its lock: the file there, CI installing through it and keying its "
                 "cached environment by it, the runner's image installing through it", all(held), held)
    arm = linux.environment(info, 'arm64', 'sme2', 'max,sve-default-vector-length=64')
    own = linux.environment(info)
    report.check("an arm64 container: gate.yml's environment without its x86 keys, the robot's target and QEMU's processor "
                 "named; the runner's as gate.yml's; each image its own tag, the arch the image's build is told",
                 not set(linux.X86_ENV) & set(arm) - {'COAXIAL_ISA'} and arm['COAXIAL_ISA'] == 'sme2'
                 and arm['QEMU_CPU'] == 'max,sve-default-vector-length=64' and own == info['env']
                 and linux.tagged(info, '3.12') != linux.tagged(info, '3.12', 'arm64') and '"${ARCH}"' in image,
                 '%s | %s' % (arm, linux.tagged(info, '3.12', 'arm64')))
    from tools.dev import focus, linux_pool, run_tests
    presets = [linux_pool.resolved('linux'), linux_pool.resolved('avx512'), linux_pool.resolved('sve2'),
               linux_pool.resolved('sme2'), linux_pool.resolved(isa='sme2')]
    opts = run_tests.options(['--container', 'sme2', '--bare', '--jobs', '2', '--file', 'test_se3_core.py'])
    bare = run_tests.asked_suites(opts)
    seen = []
    ran_pool = list(focus.relay([focus.Job('a', ['a'], lock='alone'), focus.Job('b', ['b']), focus.Job('c', ['c'])],
                                batons=2, runner=lambda j: (seen.append(j.name) or ('1 passed, 0 failed\n', 0, 0.1))))
    report.check('container relay presets resolve arch, ISA and QEMU CPU; --bare skips prepended suites; focus.relay '
                 'drives a custom container runner under locks',
                 presets == [('amd64', None, None), ('amd64', 'avx512', None),
                             ('arm64', 'sve2', linux_pool.ARM_CPUS['sve2']),
                             ('arm64', 'sme2', linux_pool.ARM_CPUS['sme2']),
                             ('arm64', 'sme2', linux_pool.ARM_CPUS['sme2'])]
                 and opts.container == 'sme2' and bare == ['test_se3_core.py']
                 and len(ran_pool) == 3 and seen[0] == 'a' and set(seen) == {'a', 'b', 'c'},
                 '%s | %s | %s' % (presets, bare, seen))
    from tools.dev import arithmetic
    x86_env = linux_pool.environment(info, 'amd64', None, None)
    arm_env = linux_pool.environment(info, 'arm64', 'sve2', linux_pool.ARM_CPUS['sve2'])
    report.check('warm container jobs pin OpenBLAS on x86-64 and leave arm64 unpinned',
                 x86_env.get('OPENBLAS_CORETYPE') == arithmetic.CORE and 'OPENBLAS_CORETYPE' not in arm_env,
                 '%s | %s' % (x86_env.get('OPENBLAS_CORETYPE'), arm_env.get('OPENBLAS_CORETYPE')))


def test_the_gate_builds_the_robots_c_for_its_target(report):
    """gate.yml's host job names no target: its step resolves the widest its machine runs (`metal.resolved`), one of
    `build.TARGETS` or none, its flags those `native` gives under it, nothing contracted; a name none of them
    refused; unset, this host's own (or a target's). A container here resolves it by the same step. And the probe
    (isa.c) says of this processor what numpy finds where nothing disables its sets: AVX on x86-64-v2, AVX2 as
    x86-64-v3."""
    from tools.cores import build
    from tools.dev import arithmetic, linux, metal
    found = set(build.host().split(','))
    off = set(os.environ.get('NPY_DISABLE_CPU_FEATURES', '').replace(',', ' ').split())
    probed = {isa: (build.held(isa), needs <= found) for isa, needs in
              (('avx', {'X86_V2', 'AVX'}), ('fma3', {'X86_V2', 'AVX', 'FMA3'}), ('avx2', {'X86_V3'}))
              if not needs & off}
    report.check("the probe's targets numpy's sets", all(a == b for a, b in probed.values()), str(probed))
    named = linux.workflow()['env'].get('COAXIAL_ISA')
    isa = metal.resolved('', arithmetic.machine(), arithmetic.machine(), build.held, metal.builds)[0]
    kept = os.environ.pop('COAXIAL_ISA', None)
    try:
        os.environ['COAXIAL_ISA'] = isa
        given = build.native() if isa else None
        os.environ['COAXIAL_ISA'] = 'none'
        try:
            build.native()
            refused = False
        except RuntimeError:
            refused = True
        del os.environ['COAXIAL_ISA']
        own = build.native()
    finally:
        os.environ.pop('COAXIAL_ISA', None)
        if kept is not None:
            os.environ['COAXIAL_ISA'] = kept
    report.check("the gate names no target and a container here none: each resolves its machine's by the one step; what "
                 "this machine resolves to is one of the robot's targets or its family's vectors alone, its flags given "
                 'under it, nothing contracted',
                 named is None and 'tools/dev/metal.py' in linux.HELD and linux.HELD.strip() in linux.GATE
                 and (isa == '' or (isa in build.TARGETS and given == ('-ffp-contract=off',) + build.TARGETS[isa])),
                 '%s: %s' % (isa, given))
    its = own[1:] in build.TARGETS.values() or all(f.endswith('=native') for f in own[1:])
    report.check('a name none of the robot\'s targets refused; unset, this host\'s own', refused
                 and own[0] == '-ffp-contract=off' and its, str(own))


def test_a_sharded_suite_builds_and_splits_soundly(report):
    """A sharded suite's shards run side by side: none builds a core uncached in its main (`tools.cores.build.build`), one
    shard's file under another's; and a heavy one goes on as shards past half its limit, each with half as much time
    again as the suite is expected to take (`runner.jobs`)."""
    import ast
    import types
    from tools.dev import runner, suites
    races = []
    for name in suites.SHARDED:
        tree = ast.parse((suites.ROOT / 'tests' / name).read_text(encoding='utf-8'))
        imports_build = any(isinstance(n, ast.ImportFrom) and n.module == 'tools.cores.build'
                            and any(a.name == 'build' for a in n.names) for n in ast.walk(tree))
        if not imports_build:
            continue
        for node in tree.body:
            if isinstance(node, ast.FunctionDef) and node.name == 'main' and any(
                    isinstance(c, ast.Call) and isinstance(c.func, ast.Name) and c.func.id == 'build'
                    for c in ast.walk(node)):
                races.append(name)
    report.check('no sharded suite calls uncached tools.cores.build.build() in main()', not races, str(races))
    args = types.SimpleNamespace(jobs=2, measure=False, container_pool=None, model='auto', only=None, match=None)
    cam_jobs = runner.jobs('test_camera.py', args, None, None, {'test_camera.py': 306.0}, 360.0)
    tick_jobs = runner.jobs('test_tick.py', args, None, None, {'test_tick.py': 270.0}, 280.0)
    report.check('heavy sharded suites split past half-timeout and carry 1.5x expected headroom',
                 len(cam_jobs) >= 2 and len(tick_jobs) >= 2 and cam_jobs[0].timeout >= 459.0
                 and tick_jobs[0].timeout >= 405.0,
                 'cam=%d(%.1fs) tick=%d(%.1fs)' % (len(cam_jobs), cam_jobs[0].timeout, len(tick_jobs), tick_jobs[0].timeout))


def test_the_last_green_commit_is_the_reference(report):
    """`ci.whole`: the newest commit green in every workflow's list; `ci.behind`: how
    many commits HEAD is past it, None for one not here; `ci.said`: a line a name - its commit, that distance
    and its subject -, 'none green' where none ended green; `ci.main` on another word: usage, 2."""
    import subprocess
    from tools.dev import ci, spread
    host = [('c', '3', 3), ('b', '2', 2), ('a', '1', 1)]
    firmware = [('d', '4', 4), ('b', '2', 2), ('a', '1', 1)]
    report.check('the newest commit green in both lists, each newest first; none where they share none',
                 ci.whole(host, firmware) == ('b', '2', 2) and ci.whole(host, [('z', '0', 0)]) is None
                 and ci.whole(host) == host[0] and ci.whole([], firmware) is None, ci.whole(host, firmware))
    head = subprocess.run(['git', 'rev-parse', 'HEAD'], capture_output=True, text=True, cwd=ci.ROOT).stdout.strip()
    report.check('HEAD is 0 behind itself, its parent 1, a merge more; a commit not here None', ci.behind(head) == 0
                 and (ci.behind(head + '~1') == 1) == (ci.behind(head + '^2') is None) and ci.behind('0' * 40) is None, head)
    lines = ci.said({'host': (head, '', 1), 'gate': None})
    report.check("a line a name: the commit, how far HEAD is past it, its subject; 'none green' where none",
                 len(lines) == 2 and head[:8] in lines[0] and '0 commits behind HEAD' in lines[0]
                 and lines[1].startswith('ci: gate') and 'none green' in lines[1], lines)
    ended = {'status': 'completed', 'conclusion': 'success'}
    def ran(name, platform='', **more):
        """A job of the gate that ran the host's suites on `platform`, or `more` of it."""
        step = 'Run python tools/dev/run_tests.py --offline --on %s --seed 7 --part 1/2  2>&1 | tee run.log' % platform
        return {**ended, 'name': name, 'steps': [{'name': 'Set up job'}] + [{'name': step}] * bool(platform), **more}

    built = ran('Release', steps=[{'name': 'Run cmake --preset Release'}])
    jobs = [ran('linux 3.12 1/11', spread.REFERENCE), ran('linux 3.12 2/11', spread.REFERENCE, conclusion='failure'),
            built, ran('linux 3.14 1/2', spread.AGAIN, conclusion='cancelled')]
    report.check("a job green in a run where each of its kind ended green, one at least; the newest run by its time",
                 not ci.covered('host', jobs) and ci.covered('firmware', jobs) and not ci.covered('arch', jobs)
                 and not ci.covered('probe', jobs) and ci.newest(None, ('a', '1', 1), ('b', '2', 2)) == ('b', '2', 2)
                 and ci.newest(None) is None, str([ci.covered(j, jobs) for j in ci.JOBS]))
    arm, again = ran('linux 3.12 1/6', spread.ARM64), {**jobs[3], 'conclusion': 'success'}
    told = ran('macos', steps=[{'name': 'Run python3 host/tools/dev/given.py follow 7'}])
    asked = ran('macos asked', steps=[{'name': 'Run python3 host/tools/dev/given.py ask main'}])
    before = [{**ended, 'name': name} for name in ('host (3.12, 1, 9)', 'firmware (Debug)', 'arch (macos, macos-latest, 3.12, 1, 2)')]
    named = [{**ended, 'name': name} for name in ('arch x86-64 (x86-64, ubuntu-latest, avx2, 3.12, 1, 11)', 'arch stm32h7 (Release)',
                                                  'arch arm64 (arm64, ubuntu-24.04-arm, sve2, 3.12, 1, 6)')]
    kinds = [[ci.covered(kind, rows) for kind in ci.JOBS] for rows in (
        [jobs[0], built, arm, again, told, asked], [jobs[0], built, arm, jobs[3]], [jobs[0], built, arm],
        [jobs[0], built, arm, {**told, 'conclusion': 'failure'}], before, named,
        [jobs[0], built, arm, {**ended, 'name': 'linux 3.12 2/6', 'conclusion': 'cancelled', 'steps': []}],
        [jobs[0], built, arm, {**asked, 'conclusion': 'skipped'}],
        [jobs[0], built, arm, ran('windows 3.14 1/2', spread.WINDOWS, conclusion='failure')],
        [jobs[0], built, arm, ran('windows 3.14 1/2', spread.WINDOWS), ran('windows 3.14 1/1', spread.WINARM)])]
    report.check("a job's kind is what it runs, its name its row's alone - the suites on the reference the host's, on "
                 "another platform the others' - a Windows row of either matrix among them -, with the job that tells a "
                 "scarce platform's own run; a preset built the "
                 "firmware's -, and a run's of before, named by its matrix or its job, counts as it did; a job no machine "
                 'came for ran no step, tells no kind and leaves none green; one not run by design leaves all',
                 kinds == [[True, True, True], [True, True, False], [True, True, True], [True, True, False],
                           [True, True, True], [True, True, True], [False, False, False], [True, True, True],
                           [True, True, False], [True, True, True]], kinds)
    report.check('another word: usage, 2; the gate one workflow, its jobs host, firmware and arch',
                 ci.main(['--red']) == 2 and ci.WORKFLOW == 'gate.yml' and tuple(ci.JOBS) == ('host', 'firmware', 'arch'))


def test_c_builds_bound_their_workers_and_claim_one_builder(report):
    """`build.compile_workers` honours OS CPU affinity on Windows and Linux so pinned relay batons spawn only their
    core's C compilers; `build.claimed` publishes its `pid@node` marker atomically so concurrent waiters elect one
    builder without unlinking a live 0-byte marker."""
    import subprocess
    import tempfile
    from machine.process import placed
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env = dict(os.environ, PYTHONPATH=host)
    mask, held = placed.claim()
    try:
        if mask:
            with subprocess.Popen(
                    [sys.executable, '-X', 'utf8', '-c',
                     'import sys; from tools.cores import build; sys.stdin.readline(); '
                     'print(build.compile_workers(64), flush=True)'],
                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env) as child:
                bound = placed.bind(child.pid, mask)
                workers = int(child.communicate('\n')[0].strip() or '0')
            want = bin(mask).count('1')
            report.check('pinned process bounds _compile_workers to its affinity mask',
                         (not bound) or workers == want, 'bound=%s mask=%x workers=%d want=%d' % (bound, mask, workers, want))
        else:
            from tools.cores import build
            report.check('_compile_workers stays positive when no core is free to bind',
                         1 <= build.compile_workers(64) <= 64)
    finally:
        placed.free(held)
    claim_script = (
        'import os, sys, time; from tools.cores import build, kept_libs\n'
        'build.OUT = sys.argv[1]; lib = os.path.join(sys.argv[1], "probe.dll")\n'
        'got = build.claimed(lib)\n'
        'if got:\n'
        '    time.sleep(0.35)\n'
        '    kept_libs.told(lib, [])\n'           # laid as `build.cached` lays one: its warnings, then itself
        '    with open(lib, "wb") as f:\n'
        '        f.write(b"ok")\n'
        '    build.unmarked(lib + ".building")\n'
        'print("1" if got else "0", flush=True)\n'
    )
    with tempfile.TemporaryDirectory() as tmp:
        procs = [subprocess.Popen([sys.executable, '-X', 'utf8', '-c', claim_script, tmp],
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
                 for _ in range(8)]
        try:
            claims = [p.communicate(timeout=30)[0].strip() for p in procs]
        finally:
            for p in procs:
                if p.poll() is None:
                    focus.last_words(p)
    report.check('eight processes racing on a cold C build elect one builder and seven waiters',
                 claims.count('1') == 1 and claims.count('0') == 7, str(claims))


ROSTER = (test_the_jobs_take_their_inputs_kept, test_the_runner_here_is_gate_yml_s,
          test_the_gate_builds_the_robots_c_for_its_target, test_a_sharded_suite_builds_and_splits_soundly,
          test_the_last_green_commit_is_the_reference, test_c_builds_bound_their_workers_and_claim_one_builder,
          test_a_probe_s_runs_are_laid_bounded_told_and_counted, test_no_download_runs_unchecked)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
