#!/usr/bin/env python3
"""The offline gate on Linux, here: GitHub's runner as a container on this host's engine.

    python -X utf8 tools/dev/run_tests.py --container [linux|avx512|arm64|sve2|sme2] [--jobs N] [--bare] [--file ...]
    python -X utf8 tools/dev/run_tests.py --linux [--python 3.12] [--parts N] [the relay's arguments]
    python -X utf8 tools/dev/linux.py --build [--fresh]   # the runner's images alone; --fresh: from scratch
    python -X utf8 tools/dev/linux.py --kept              # whether each stands: 0 where all do

What .github/workflows/gate.yml's host job runs, run as that job runs on GitHub: an Ubuntu runner image
(.github/runner.Dockerfile), the tree copied in as a checkout and installed offline, and the gate invoked as
runner with CI true and --offline. Each container takes the runner's shape (two cores of two threads on amd64,
four physical cores on arm64, 16 GB, 8 GB /dev/shm) and books its cores and BOOKED_GB in tools.dev.ledger;
`--container` feeds the host relay's queue across warm persistent containers (`Pool`), while `--linux --parts`
runs whole `--part k/n` containers.
"""
import argparse
import os
import queue
import re
import sys
import threading
from contextlib import closing, suppress
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.cores.build import ISA_VAR
from tools.dev import background, bookings, census, engine_cache, ledger, linux_image as _img, spread
from tools.dev.environment import QUIET
from tools.dev.suites import ROOT
from tools.dev.verified import RUN_TESTS

#: The tree's root, the workflow of the gate (its host job the one run here) and the image of its runner.
REPO = ROOT.parent
WORKFLOW, DOCKERFILE = REPO / '.github' / 'workflows' / 'gate.yml', REPO / '.github' / 'runner.Dockerfile'
#: GitHub's standard runner: four logical processors (two cores of two threads), 16 GB, and an 8 GB /dev/shm
#: tmpfs where the robot's loop's rings are mapped (`machine.process.rcu`; 64 MB faulted test_tune with SIGBUS).
PROCESSORS, MEMORY, SHM = 4, '16g', '8g'
#: A container's commit booked in tools.dev.ledger: the reserve a relay keeps while the engine's VM grows.
BOOKED_GB = ledger.RESERVE_GB
#: Physical cores an amd64 or arm64 container takes, and the background memory kept free on host and engine VM.
RUNNER_CORES, ARM_CORES, HEADROOM_HOST_GB, HEADROOM_ENGINE_GB, HEADROOM_SHARE = PROCESSORS // 2, 4, 8.0, 6.0, 0.25
#: The runner's user and its id; the image's name, its tag a release and a Python.
USER, UID, IMAGE = 'runner', 1001, 'coaxial-runner'
#: Where a runner's trees are laid.
WORK = '/home/%s/work' % USER
#: The images' architectures as the engine names them, each as actions/python-versions names its builds: the
#: runner's first.
ARCHS = {'amd64': 'x64', 'arm64': 'arm64'}
#: gate.yml's host job's keys an x86 runner's alone: numpy's x86 sets disabled, the robot's cores' x86 target.
X86_ENV = ('NPY_DISABLE_CPU_FEATURES', ISA_VAR)
#: Where a container is shown its processors online: glibc counts them there, and os.cpu_count with it.
ONLINE = '/sys/devices/system/cpu/online'
#: The workflow job's one stated default of a list, quoted in its expression: PYTHONS: ${{ inputs.pythons || '3.12 3.14' }}.
PLANNED = re.compile(r"'([^']*)'")
#: A value gate.yml gives a Linux runner alone, as it writes one - the matrix holds Windows rows too -: its words.
ON_LINUX = re.compile(r"\$\{\{ runner\.os == 'Linux' && '([^']*)' \|\| '' \}\}")
#: The relay's arguments that ask for this host - a board, a model, a benchmark's priority -: not a container's.
HOSTS = ('--conformance', '--live', '--model', '--sections', '--match', '--tags', '--only', '--bench')
#: In the container, from its workspace: checkout commit and offline editable install.
SETUP = ('set -eo pipefail\n'
         'git init -q\n'
         'git -c user.name=%s -c user.email=%s@localhost commit --allow-empty -qm parent\n'
         'git add -A\n'
         'while read -r sha path; do [ -n "$sha" ] || continue; mkdir -p "$path"\n'
         '  git update-index --add --cacheinfo "160000,$sha,$path"; done <<< "$GITLINKS"\n'
         'git -c user.name=%s -c user.email=%s@localhost commit -qm tree\n'
         'PYTHONWARNINGS="%s" python -m pip install -q --no-deps --no-build-isolation -e "$EDITABLE"\n'
         % (USER, USER, USER, USER, QUIET))
#: In the container: the robot's cores' target as the gate's own step resolves it on its machine (tools/dev/metal.py),
#: `isa=` and it - the one COAXIAL_ISA asks, else the widest the processor runs and its compiler builds for.
HELD = 'cd "$DIRECTORY" && python tools/dev/metal.py ${COAXIAL_ISA:+"$COAXIAL_ISA"}\n'
GATE = SETUP + 'held="$(%s)"\nexport COAXIAL_ISA="${held#isa=}"\nexec python tools/dev/run_tests.py --offline "$@"\n' % HELD.strip()
#: The containers running now: removed at once where the run is stopped.
LIVE = []


def workflow(path=WORKFLOW) -> dict[str, Any]:
    """What the reference runs on and runs, gate.yml's x86-64 matrix: {'release': its runner's Ubuntu ('latest' of
    ubuntu-latest, `spread`'s reference), 'pythons': the workflow job's default Pythons (its PYTHONS line, the one
    place they are stated), 'apt': the packages, 'requirements', 'constraints' (its lock, tools/dev/pinned.py) and
    'editable': what its inputs action is given, 'env': the gate's step's environment as a Linux runner is given it
    (ON_LINUX) - the robot's cores'
    target none of it: the step takes that from its machine, as a container here does (HELD) -, 'directory': where
    that step runs}."""
    import yaml
    with open(path, encoding='utf-8') as f:
        jobs = yaml.safe_load(f)['jobs']
    job, planned = jobs['arch-%s' % spread.X86], PLANNED.search(str(jobs['workflow']['env']['PYTHONS']))
    reference, steps = spread.PLATFORMS[spread.REFERENCE], job['steps']
    if not reference.runner.startswith('ubuntu-'):
        raise SystemExit('linux: gate.yml runs on %s - an image here is of an Ubuntu runner' % reference.runner)
    given = next(step.get('with', {}) for step in steps if step.get('uses') == './.github/actions/inputs')
    gate = next(step for step in steps if RUN_TESTS in step.get('run', ''))
    env = {k: v for k, v in ((k, ON_LINUX.sub(r'\1', str(v))) for k, v in gate.get('env', {}).items()) if '${{' not in v}
    return {'release': reference.runner.split('-', 1)[1], 'pythons': planned.group(1).split() if planned else [],
            'apt': ON_LINUX.sub(r'\1', str(given.get('apt', ''))).split(), 'requirements': given['requirements'],
            'constraints': given.get('constraints') or None, 'editable': given['editable'],
            'env': env, 'directory': gate.get('working-directory', '.')}


def engine():
    """The container engine's client (the docker SDK, host/requirements-linux.txt), once it answers."""
    try:
        import docker
        from docker.errors import DockerException
    except ImportError:
        raise SystemExit('linux: the engine is driven from Python by the docker SDK: '
                         'pip install -r host/requirements-linux.txt (setup.ps1 installs it)') from None
    try:
        client = docker.from_env(timeout=600)
        client.ping()
    except DockerException as e:
        raise SystemExit('linux: no container engine answers (%s) - setup.ps1 installs one; start it' % e) from None
    return client


def tagged(info, minor, arch='amd64'):
    """The tag of the runner's image for Python `minor` on `arch`: the runner's arch unnamed."""
    return '%s:%s-%s%s' % (IMAGE, info['release'], minor, '' if arch == next(iter(ARCHS)) else '-' + arch)


def environment(info, arch='amd64', isa=None, cpu=None):
    """A container's environment: gate.yml's host job's - on another arch than the runner's without its x86 keys
    (X86_ENV) -, the robot's cores' target `isa` where given (COAXIAL_ISA), the emulated processor `cpu`
    (QEMU_CPU)."""
    env = {k: v for k, v in info['env'].items() if arch == next(iter(ARCHS)) or k not in X86_ENV}
    env.update({k: v for k, v in ((ISA_VAR, isa), ('QEMU_CPU', cpu)) if v})
    return env


built = _img.built
kept = _img.kept
cores = _img.cores


def _engine_gb(client):
    """The memory the engine of `client` has, GB: its own machine's, or the host's; None untold. Told the ledger, as the
    most its containers ever take together (`bookings.engine_told`)."""
    with suppress(Exception):
        gb = int((client.info() or {}).get('MemTotal') or 0) / 1024 ** 3
        if gb:
            bookings.engine_told(gb)
            return gb
    return None


def room(width=None, free=None, engine_gb=None, client=None, arch='amd64', *, cores=0, gb=BOOKED_GB):
    """Runner containers (two physical cores on amd64 or `cores` when told, four on arm64, and `gb`) that fit at once
    while leaving the desk's cores and a quarter of host commit and engine memory (8 GB and 6 GB at least) free; at
    least one."""
    if engine_gb is None and client is not None:
        engine_gb = _engine_gb(client)
    width = background.widths()[-1] if width is None else width
    free = census.free_commit_gb() if free is None else free
    per_cpu = ARM_CORES if arch == 'arm64' else (cores or RUNNER_CORES)
    by_cpu = max(1, width // per_cpu)
    by_host = by_cpu if free is None else max(1, int((free - max(HEADROOM_HOST_GB, HEADROOM_SHARE * free)) // gb))
    by_vm = by_cpu if engine_gb is None else max(1, int((engine_gb - max(HEADROOM_ENGINE_GB, HEADROOM_SHARE * engine_gb)) // gb))
    return min(by_cpu, by_host, by_vm)


def busy(client):
    """The processor mask held right now by live gate containers on `client`."""
    from machine.process.placed import listed
    mask = 0
    with suppress(Exception):
        for container in client.containers.list(filters={'label': engine_cache.GATE}):
            cpus = ((container.attrs or {}).get('HostConfig') or {}).get('CpusetCpus') or ''
            if cpus:
                mask |= listed(cpus)
    return mask


def shaped(found, count, processors=PROCESSORS, held=0, cores=0):
    """Up to `count` sets of whole cores of `found` (each its processors, a mask), each of `cores` physical cores
    when `cores > 0` else `processors` logical processors at least, apart from each other, from `held` and from the
    first core (the system's interrupts') where there are enough; none where `found` holds fewer."""
    if count <= 0:
        return []
    order = sorted(found)
    rest = order[1:] + order[:1]
    ordered = [c for c in rest if not (c & held)] + [c for c in rest if c & held]
    sets, mask, taken = [], 0, 0
    for core in ordered:
        mask |= core
        taken += 1
        if not ((taken >= cores) if cores > 0 else (bin(mask).count('1') >= processors)):
            continue
        sets.append(mask)
        if len(sets) == count:
            break
        mask, taken = 0, 0
    return sets


tree = _img.tree
ran = _img.ran
repository = _img.repository


def _relayed(args, words, target):
    """The run as warm container batons on the host's relay (`run_tests.py --container`), `target` where none was named."""
    from tools.dev import run_tests
    forwarded = ['--container', args.target or target]
    for minor in args.python or ():
        forwarded += ['--python', minor]
    for flag, value in (('--arch', args.arch), ('--isa', args.isa), ('--cpu', args.cpu)):
        forwarded += [flag, value] if value else []
    return run_tests.main(forwarded + words)


def _refused(args, words):
    """Why the arguments `args` and the relay's `words` are none a container runs, None where it does."""
    hosts = [arg for arg in words if arg.split('=', 1)[0] in HOSTS]
    if hosts:
        return ('linux: %s asks for this host - a board, a model, a benchmark -: the container runs the '
                'offline gate' % ' '.join(hosts))
    if args.parts < 0:
        return 'linux: --parts is 0 (fit RAM and cores) or at least 1'
    if args.parts != 1 and any(arg == '--part' or arg.startswith('--part=') for arg in words):
        return 'linux: --parts lays --part k/n; pass one or the other'
    return None


def main(argv=None):
    """The gate on Linux: `--relay` feeds jobs through warm `Pool` batons via `run_tests.py --container`, else a
    container per Python/part of `gate.yml`'s matrix; `--build` and `--kept` manage the images alone."""
    from tools.dev.linux_targets import PRESETS, resolved
    raw = list(sys.argv[1:] if argv is None else argv)
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--python', action='append', help="a Python of gate.yml's matrix, it alone (repeatable)")
    parser.add_argument('--build', action='store_true', help='build the images and stop')
    parser.add_argument('--fresh', action='store_true', help='build them from scratch, the base pulled anew')
    parser.add_argument('--kept', action='store_true', help='whether each image stands: 0 where all do')
    parser.add_argument('--target', choices=list(PRESETS), help='preset target (linux, avx, avx2, avx512, arm64, sve2, sme2)')
    parser.add_argument('--relay', action='store_true', help='run as warm container batons on the host relay')
    parser.add_argument('--arch', choices=list(ARCHS), default=None,
                        help="the image's architecture: arm64 emulated by the engine's QEMU")
    parser.add_argument('--isa', help="the robot's cores' target there (COAXIAL_ISA), in place of gate.yml's")
    parser.add_argument('--cpu', help="with --arch arm64: the emulated processor (QEMU_CPU)")
    parser.add_argument('--parts', type=int, default=1,
                        help='runner containers a Python side by side (--part k/n each; 0 fits RAM and cores)')
    args, relayed = parser.parse_known_args(raw)
    arch, isa, cpu = resolved(args.target, args.arch, args.isa, args.cpu)
    if args.relay:
        return _relayed(args, relayed, isa or arch)
    refused = _refused(args, relayed)
    if refused:
        raise SystemExit(refused)
    info = workflow()
    pythons = args.python or info['pythons']
    if not set(pythons) <= set(info['pythons']):
        raise SystemExit("linux: gate.yml's matrix is %s" % ', '.join(info['pythons']))
    with closing(engine()) as client:
        return _run(client, info, pythons, arch, isa, cpu, args, relayed=relayed)


def _of(part, parts):
    """' k/n' of part `part` of `parts`, '' where the suites lie in one."""
    return ' %d/%d' % (part, parts) if part else ''


def _part(client, info, slot, cpus, *, parts, alone, found, words, lock, checkout, name):
    """The gate's `slot` (a Python, its image, its part of `parts`) in a container held to the processors `cpus` of the
    cores `found`, its lines told through `lock` - by its Python and part where not `alone` -: its exit code. Those cores
    are booked in the machine's ledger beside every relay's jobs, any wait told."""
    minor, tag, part = slot
    side = ('' if alone else minor) + _of(part, parts)
    prefix = '%s| ' % side.strip() if side else ''

    def say(line):
        with lock:
            print(prefix + line, flush=True)
    held_cores = sum(1 for core in found if core & cpus)
    say('linux: Python %s%s, %s, processors %s (%d cores, %d threads), %s' % (
        minor, ' part' + _of(part, parts) if part else '', tag,
        ','.join(str(c) for c in range(cpus.bit_length()) if cpus >> c & 1),
        held_cores, bin(cpus).count('1'), MEMORY))
    with ledger.reserved(held_cores, BOOKED_GB, 'linux-%s%s' % (minor, '-%d' % part if part else ''),
                         say=lambda what: say('linux: ' + what)) as booking:
        if booking.waited >= ledger.POLL_S:
            say('linux: waited %.0f s for the machine' % booking.waited)
        extra = ['--part', '%d/%d' % (part, parts)] if part else []
        return ran(client, tag, info, cpus, words + extra, say, checkout, name=name)


def _drained(jobs):
    """The threads `jobs` run to their end; False where the run is stopped, its containers removed."""
    try:
        for job in jobs:
            job.start()
        for job in jobs:
            while job.is_alive():
                job.join(0.5)
    except KeyboardInterrupt:
        for container in LIVE:
            with suppress(Exception):
                container.remove(force=True)
        print('\nlinux: stopped - its containers removed')
        return False
    return True


def _exits(slots, parts, codes):
    """Each of `slots`' exit code told where there are more than one; the first that failed, or never ran, else 0."""
    if len(slots) > 1:
        print('linux: ' + ', '.join('Python %s%s exit %s' % (minor, _of(part, parts), codes.get((minor, part), 'none'))
                                    for minor, _tag, part in slots))
    return next((codes.get((minor, part), 1) for minor, _tag, part in slots if codes.get((minor, part), 1)), 0)


def _images(client, info, pythons, arch):
    """Whether each image stands, told: 0 where all do."""
    stands = kept(client, info, pythons, arch)
    print(', '.join('%s %s' % (minor, ('missing', 'kept')[ok]) for minor in stands if (ok := stands[minor]) is not None))
    return 0 if all(stands.values()) else 1


def _run(client, info, pythons, arch, isa, cpu, args, *, relayed):
    for line in ledger.clean(client=client):
        print('linux: ' + line, flush=True)
    if args.kept:
        return _images(client, info, pythons, arch)
    tags = [built(info, minor, args.fresh, arch) for minor in pythons]
    info = dict(info, env=environment(info, arch, isa, cpu))
    if args.build:
        return 0
    found = cores(client, tags[0])
    cap = room(client=client, arch=arch)
    parts = max(1, cap // len(pythons)) if args.parts == 0 else args.parts
    slots = [(minor, tag, part) for minor, tag in zip(pythons, tags)
             for part in (range(1, parts + 1) if parts > 1 else (None,))]
    sets = shaped(found, min(len(slots), cap), held=busy(client),
                  cores=ARM_CORES if arch == 'arm64' else 0) or [sum(found)]
    name = repository()
    checkout, lock, codes = tree('%s/%s' % (name, name)), threading.Lock(), {}
    todo: queue.SimpleQueue = queue.SimpleQueue()
    pool: queue.SimpleQueue = queue.SimpleQueue()
    for slot in slots:
        todo.put(slot)
    for cpus in sets:
        pool.put(cpus)

    def worker():
        while True:
            try:
                slot = todo.get_nowait()
            except queue.Empty:
                return
            cpus = pool.get()
            try:
                codes[slot[0], slot[2]] = _part(client, info, slot, cpus, parts=parts, alone=len(pythons) == 1, found=found,
                                                words=relayed, lock=lock, checkout=checkout, name=name)
            finally:
                pool.put(cpus)

    whole = _drained([threading.Thread(target=worker, daemon=True) for _ in sets])
    engine_cache.dropped(client, tags[0])
    if not whole:
        return 130                                                          # known(a shell's code for SIGINT, 128 + 2)
    return _exits(slots, parts, codes)


if __name__ == '__main__':
    sys.exit(main())
