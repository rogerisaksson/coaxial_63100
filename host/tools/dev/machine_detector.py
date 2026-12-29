#!/usr/bin/env python3
"""The host a run is on, measured as it starts: its cores, its pace at the relay's width.

    python tools/dev/machine_detector.py           # this host, said
    python tools/dev/machine_detector.py --keep    # tests/work.json laid from this tree's whole runs

A suite's seconds are a host's and a width's: test_wasd's shards sum to 800.8 s here, 32 side by side,
and to 505.0 s on GitHub's runner of two cores - a core beside 31 busy ones runs the same kernel of
python and numpy 1.8 times slower than alone. Seconds written into the tree as numbers (FRESH_S: 900
for that suite, a cut on CI's runner told in its comment) were one host's guesses of another's. So a
run measures the host it is on: the kernel (`work`) on every baton at once, begun as one, its pace
kernels a second (`paced`). What a suite costs is kept as work - its seconds times the pace they were
run at, kernels, no host's - in tests/work.json, the heaviest of its whole runs (`--keep`); a run expects of a
suite its work over this host's pace where the tree's own record holds none, and that record's seconds
by the pace they were run at (`expected`). A suite's shards and its limit follow (`runner.jobs`).
"""
import argparse
import json
import math
import os
import platform
import statistics
import subprocess
import sys
import time
from contextlib import suppress

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import arithmetic, background, counts, metal
from tools.dev.census import physical_cores, threads
from tools.dev.suites import ROOT, SHARDED, alone
from tools.dev.suites_views import WARM_DRAWN

#: A shardable suite heavier than this share of a part's work is cut in slices each at most that heavy, laid in
#: parts apart (`parts`): the gate's test_views_built held its part 16.4 of the gate's 19.5 min; cut at half a part,
#: the parts' walls went by their one large unit - test_views_clothes 573 s 14.6 min, test_views_built's first
#: third 754 s 13.8 min, a part of none 5.0 -, a quarter of one the largest a test of its own.
SLICE_SHARE = 0.25
#: Each suite's work, kernels, by its name: laid by `--keep`, read where a tree has no record of its own.
PATH = ROOT / 'tests' / 'work.json'
#: Each suite's work as the gate's runner last measured it, kernels (`--keep`): the gate's parts are split by it -
#: the table holds each suite's most over every host, its timeouts' measure; by it the runner's parts stood 14 to 61
#: of their mean 31 baton-minutes apart, by the runner's own within one.
RUNNER_PATH = ROOT / 'tests' / 'runner.json'
#: The gate's other machines, each its own table of the suites' work there, by what its host line names (`said`):
#: a suite costs another share of the kernel's pace on another processor and system.
X86, ARM, MAC, WIN, WINARM = 'x86_64 Linux', 'aarch64 Linux', 'arm64 Darwin', 'amd64 Windows', 'arm64 Windows'
TABLES = {X86: RUNNER_PATH, ARM: ROOT / 'tests' / 'runner_arm64.json', MAC: ROOT / 'tests' / 'runner_macos.json',
          WIN: ROOT / 'tests' / 'runner_windows.json', WINARM: ROOT / 'tests' / 'runner_windows_arm64.json'}
#: The runner's row of the batons its parts ran at (`ci.measured`): a suite alone on it holds them all (`held`).
BATONS = 'batons'
#: The runner's row of the robot drawn once before a part's suites that draw it (`run_tests._drawn`, `WARM_DRAWN`), the
#: work its whole machine stood for it: a part pays it once, however many of those suites it holds (`parts`).
DRAWING = 'drawn'
#: Where Linux names its processor.
CPUINFO = '/proc/cpuinfo'

#: The kernel: its turns, the order of the system each solves, the terms python sums in each - a third of
#: a second alone on a core of this year's, a suite's glue and its numpy in the share the robot's law has
#: them.
TURNS, ORDER, TERMS = 12000, 48, 64

#: A baton's process: numpy loaded and the kernel's code run once, 'ready' said, the kernel timed at a word.
BATON = ('import sys\nfrom tools.dev import machine_detector as m\nm.work(%d)\nprint("ready", flush=True)\n'
         'sys.stdin.readline()\nprint(m.work(), flush=True)\n' % (TURNS // 100))


def work(turns=TURNS):
    """s this process takes for `turns` of the kernel: a small solve and a sum in python's own loop each."""
    import numpy as np
    rng = np.random.default_rng(0)
    a, b = rng.standard_normal((ORDER, ORDER)) + ORDER * np.eye(ORDER), rng.standard_normal(ORDER)
    t, total = time.perf_counter(), 0.0
    for k in range(turns):
        total += float(np.linalg.solve(a, b)[k % ORDER]) + sum(0.5 * j for j in range(TERMS))
    return time.perf_counter() - t


def _ended(baton):
    """A baton's process ended where it runs still, its pipes closed."""
    if baton.poll() is None:
        baton.kill()
        with suppress(subprocess.TimeoutExpired):
            baton.wait(timeout=2.0)
    for pipe in (baton.stdin, baton.stdout):
        if pipe is not None:
            with suppress(OSError):
                pipe.close()


def paced(width):
    """Kernels a second a baton does with `width` at once, as the relay's jobs run - a process each on a core of
    its own (`placed.claim`), OpenBLAS on one thread -: every one stood ready before any begins, all begun as one,
    the median's."""
    from machine.process import placed
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(filter(None, [str(ROOT), os.environ.get('PYTHONPATH')])))
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
    going, held = [], []
    try:
        for _ in range(width):
            going.append(subprocess.Popen([sys.executable, '-X', 'utf8', '-c', BATON], stdin=subprocess.PIPE,
                                          stdout=subprocess.PIPE, text=True, env=env, cwd=ROOT))
        for baton in going:
            cored, claim = placed.claim()
            placed.bind(baton.pid, cored)
            held.append(claim)
        for baton in going:
            if baton.stdout is not None:
                baton.stdout.readline()
        for baton in going:
            if baton.stdin is not None:
                baton.stdin.write('\n')
                baton.stdin.flush()
        return 1.0 / statistics.median(float(baton.communicate()[0]) for baton in going)
    finally:
        for baton in going:
            _ended(baton)
        for claim in held:
            placed.free(claim)


def chosen(paces):
    """Of {width: its pace a baton} the width that does most work, the narrower where two do the same."""
    return max(paces, key=lambda width: width * paces[width])


def processor():
    """This host's processor as its system names it: /proc/cpuinfo's model name on Linux - an Arm has none there: its
    machine with its implementer and part (0x41 0xd49: Arm's Neoverse N2) -, the registry's on Windows, its machine
    else - a runner's class read off its log, where its OpenBLAS blocks a long product apart from another's."""
    if sys.platform.startswith('linux'):
        told = {}
        with suppress(OSError), open(CPUINFO, encoding='utf-8') as f:
            for name, _, value in (line.partition(':') for line in f):
                told.setdefault(name.strip().lower(), value.strip())
        return told.get('model name') or ' '.join(filter(None, (platform.machine(), told.get('cpu implementer'),
                                                                 told.get('cpu part'))))
    if sys.platform == 'win32':
        import winreg
        try:
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'HARDWARE\DESCRIPTION\System\CentralProcessor\0') as key:
                return str(winreg.QueryValueEx(key, 'ProcessorNameString')[0]).strip()
        except OSError:
            pass
    return platform.processor() or platform.machine()


def host(width=None):
    """This host as a run finds it: whose it is - a CI runner or a desk (`background.runner`) -, its physical
    cores, its threads, its processor, the machine this process's code runs as and the one beneath (`metal.beneath`),
    its system, and its pace at the relay's width: `width` where told,
    else of the widths its batch may run at (`background.widths`: a desk's share of its threads; a runner's
    cores and its every thread) the one that does most work (`chosen`), each measured (`paces`)."""
    cores = physical_cores()
    paces = {wide: paced(wide) for wide in ((width,) if width else background.widths())}
    width = chosen(paces)
    return {'runner': background.runner(), 'cores': cores, 'threads': threads(), 'processor': processor(),
            'machine': arithmetic.machine(), 'metal': metal.beneath(), 'system': platform.system(), 'width': width,
            'pace': paces[width], 'paces': paces}


def said(here):
    """A host, in a line: the machine its code runs as - and the processor beneath where the system runs that
    translated -, the width its run takes, and any other it measured."""
    others = ''.join(', %.2f at %d' % (pace, wide) for wide, pace in here['paces'].items() if wide != here['width'])
    beneath = here.get('metal', here['machine'])
    translated = ' translated on %s' % beneath if metal.kind(beneath) != metal.kind(here['machine']) else ''
    return 'host: a %s, %d cores, %d threads, %s %s%s (%s); %.2f kernels a second a baton, %d at once%s' % (
        ('desk', 'runner')[here['runner']], here['cores'], here['threads'], here['machine'], here['system'], translated,
        here.get('processor', '?'), here['pace'], here['width'], others)


def table(path=PATH):
    """{suite: its work, kernels} as the table holds it (tests/work.json unless told); none where it holds none."""
    try:
        with open(path, encoding='utf-8') as f:
            got = json.load(f)
    except (OSError, ValueError):
        return {}
    return got if isinstance(got, dict) else {}


def weights():
    """{suite: its work, kernels} the gate's parts are split by: the runner's (RUNNER_PATH); where it has none the most
    another runner took (TABLES), the desk's own (PATH) where none did; and the runner's rows 'suite::test' of a sharded
    suite's tests (`tested`). By the desk's row, 5134 with its Renode, test_baselines was laid as 26 minutes of a runner's
    that has none and skips it in a second: a machine to itself in each gate, and ten more given beside it in vain."""
    others: dict = {}
    for path in TABLES.values():
        others.update({name: max(kernels, others.get(name, 0.0)) for name, kernels in table(path).items() if name.endswith('.py')})
    return {**table(), **others, **table(RUNNER_PATH)}


def tested(suite, work=None):
    """{test: its work, kernels} of `suite`'s tests as the gate's runner measured each (`ci.measured`: the rows
    'suite::test' of RUNNER_PATH, of `work` where told)."""
    head = suite + '::'
    return {name[len(head):]: w for name, w in (table(RUNNER_PATH) if work is None else work).items()
            if name.startswith(head)}


def split(names, n, work):
    """`names` in `n` bins of equal work (`work`; a name it has not weighs the mean of those it has, all alike where
    it has none): the heaviest first into the lightest bin so far, ties by name, the same bins wherever asked; each
    bin its names' places in `names`, in order. test_views_built's slices cut every third test stood 25:15:1."""
    known = [work[name] for name in names if name in work]
    mean = sum(known) / len(known) if known else 1.0
    load, held = [0.0] * n, [[] for _ in range(n)]
    for at in sorted(range(len(names)), key=lambda at: (-work.get(names[at], mean), names[at], at)):
        b = min(range(n), key=lambda i: (load[i], i))
        load[b] += work.get(names[at], mean)
        held[b].append(at)
    return [sorted(b) for b in held]


def portion(suite, cuts, work=None):
    """(the share of `suite`'s work, how many of its tests) its `--shard k/n` cuts, one within another, hold: its
    tests' work (`tested`) in `split`'s bins - alike, and how many none, where none of its tests is weighed."""
    each = tested(suite, work)
    names, total = sorted(each), sum(each.values())
    if total <= 0.0:
        return math.prod(1.0 / n for _k, n in cuts), None
    for k, n in cuts:
        names = [names[at] for at in split(names, n, each)[k - 1]]
    return sum(each[name] for name in names) / total, len(names)


def shares(suite, k, work=None):
    """The share of `suite`'s work each of its `k` slices holds (`portion`)."""
    return [portion(suite, [(i, k)], work)[0] for i in range(1, k + 1)]


def held(suite, i, k, work):
    """The work slice i of k of `suite` holds its part to (`parts`): the suite's, the slice's share (`shares`), times
    the runner's batons where the suite holds it alone (`suites.alone`) - test_views_quad held part 4's four 155 s,
    the part's other suites beside it by their work over four, 12.4 and 13.0 min where the rest stood 7.5 to 9.3."""
    batons = work.get(BATONS, 1.0)
    return work.get(suite, 0.0) * shares(suite, k, work)[i - 1] * (batons if alone(suite, batons) else 1.0)


def parts(names, n, work_of=None, sharded=SHARDED):
    """`names` in `n` parts of equal work (`weights`, `work_of` where told): each part its units `(suite, i, k)` in
    the given order - a suite whole, (suite, 1, 1), or where `sharded` has it and its work passes SLICE_SHARE of a
    part's, its slice i of k (`--shard i/k`, `focus.picked`), k at most `n` and its tests weighed, each the work it
    holds its part to (`held`) -, the heaviest unit first into the part it leaves lightest, so the parts differ by one
    unit's work at most; a suite the table has not weighs none. A part that holds a suite of WARM_DRAWN pays the drawing
    once (`loads`): eleven parts paid it 66 to 112 s each, every part one of those suites. The gate's runners each take
    a part (gate.yml, run_tests.py --part k/n), the same split on every machine."""
    work = weights() if work_of is None else work_of
    cut = SLICE_SHARE * sum(held(s, 1, 1, work) for s in names) / max(1, n)
    units = []
    for name in names:
        w = work.get(name, 0.0)
        k = (min(max(1, n), math.ceil(w / cut), len(tested(name, work)) or n)
             if name in sharded and w > cut > 0.0 else 1)
        units += [((name, i, k), held(name, i, k, work)) for i in range(1, k + 1)]
    load, laid, drawing = [0.0] * n, [[] for _ in range(n)], work.get(DRAWING, 0.0)
    for unit, w in sorted(units, key=lambda u: (-u[1], u[0])):
        drawn = [drawing * (unit[0] in WARM_DRAWN and not any(u[0] in WARM_DRAWN for u in part)) for part in laid]
        p = min(range(n), key=lambda i: (load[i] + drawn[i], i))
        load[p] += w + drawn[p]
        laid[p].append(unit)
    order = {name: i for i, name in enumerate(names)}
    return [sorted(part, key=lambda u: (order[u[0]], u[1])) for part in laid]


def loads(laid, work):
    """Each part's work of `laid` (`parts`): its units' (`held`), and the drawing where it holds a suite of WARM_DRAWN,
    the suites the relay draws the robot before (`run_tests`): charged by fewer, six parts of eight drew unpaid."""
    return [sum(held(name, i, k, work) for name, i, k in part)
            + work.get(DRAWING, 0.0) * any(name in WARM_DRAWN for name, _i, _k in part) for part in laid]


def expected(seconds, paces, pace, work_of=None, suites=()):
    """{suite: s} a run expects on a host of `pace`: the tree's own record `seconds`, each by the pace it was
    run at (`paces`; one with none as it stands), for a suite the record has not, its work (`work_of`,
    the table's unless told) over that pace, and for one of `suites` neither knows the heaviest they know:
    its first whole run is its measure, and expected at 0 s it ran as one job cut at the plain limit."""
    own = {name: s * paces.get(name, pace) / pace for name, s in seconds.items()}
    known = {**{name: kernels / pace for name, kernels in (table() if work_of is None else work_of).items()}, **own}
    return {**dict.fromkeys(suites, max(known.values(), default=0.0)), **known}


def keep(known=None, path=PATH, ran=None):
    """The table laid (tests/work.json unless told): each suite's work, kernels, off this tree's record of
    whole runs (tests/.counts.json unless told: a suite's seconds and the pace they were run at) and what
    GitHub's runner measured (`ran`, kernels: `ci.measured`) - the host the table is for, where a suite can
    cost another share of the work: test_sight renders on this desk's card and on the runner's processor,
    its 131.3 kernels here 663 there at the least (cut at 300 s, 2.21 kernels a second). A row is
    the most a whole run of its suite has been measured to cost, raised and never lowered: a tree's state
    is in a run's seconds - test_layout 20.7 s a fresh tree's first run and 2.2 s its next, 36 of the gate's
    suites past 1.6 times lighter in one tree's gate than in another's - and a limit is to hold on a fresh
    checkout; laid anew where the file is removed first. A suite the record has not keeps its row - read
    before the file is opened to be written: read after, a run of eighteen suites left a table of 109
    those eighteen. What the record told."""
    known = counts.load() if known is None else known
    seconds, paces = known.get('seconds') or {}, known.get('paces') or {}
    laid = {name: round(seconds[name] * paces[name], 1) for name in sorted(seconds) if name in paces}
    for name, kernels in (ran or {}).items():
        laid[name] = max(kernels, laid.get(name, 0.0))
    held = table(path)
    held.update({name: max(kernels, held.get(name, 0.0)) for name, kernels in laid.items()})
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        json.dump(held, f, indent=1, sort_keys=True)
        f.write('\n')
    return laid


def keep_runner(ran, path=RUNNER_PATH):
    """A runner's table laid: each suite `ran` tells (`ci.measured`, kernels) as it last measured it, the rest as
    they were; written sorted. What `ran` told."""
    held = table(path)
    held.update({name: round(kernels, 1) for name, kernels in (ran or {}).items()})
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        json.dump(held, f, indent=1, sort_keys=True)
        f.write('\n')
    return ran or {}


def _kept(got):
    """The tables laid of `got` (a run, its log), None where GitHub was not asked: each machine's own (TABLES), and the
    most of every host (`keep`); what was laid, said."""
    from tools.dev import ci
    most, said = {}, []
    for machine, path in TABLES.items() if got else ():
        ran = ci.measured(got[1], machine)
        if not ran:
            continue
        keep_runner(ran, path)
        # the table a suite's work, its timeouts' measure; a test's row and the batons the runner's alone
        whole = {name: kernels for name, kernels in ran.items() if name.endswith('.py')}
        most.update({name: max(kernels, most.get(name, 0.0)) for name, kernels in whole.items()})
        said.append('%d suites and %d tests on %s in %s' % (len(whole), sum('::' in name for name in ran), machine, path.name))
    return 'machine_detector: the work of %d suites laid in %s; %s' % (
        len(keep(ran=most)), PATH.name, 'GitHub not asked (gh, its login, the network)' if got is None else
        "GitHub's runners in %s: %s" % (got[0][:8], ', '.join(said) or 'nothing measured'))


def main(argv=None):
    """`--keep`: the tables laid - GitHub's last run asked for what it measured -, how many suites said;
    else this host measured and said."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n')[0])
    parser.add_argument('--keep', action='store_true',
                        help="tests/work.json laid from this tree's whole runs and GitHub's last run")
    parser.add_argument('--tail', help="with --keep: a run's log saved (gh run view --log) - a measuring run's "
                                       "(run_tests.py --measure) - read for the runner's work, GitHub not asked")
    parser.add_argument('--jobs', type=int, help='the width measured at: the physical cores unless told')
    args = parser.parse_args(argv)
    if args.keep:
        from tools.dev import ci
        if args.tail:
            with open(args.tail, encoding='utf-8', errors='replace') as f:
                got = (os.path.basename(args.tail), f.read())
        else:
            got = ci.last()
        print(_kept(got))
        return 0
    print(said(host(args.jobs)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
