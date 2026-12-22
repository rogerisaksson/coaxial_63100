#!/usr/bin/env python3
"""The gate's suites over its platforms: the reference whole each run, another run of each in turn.

    python3 tools/dev/spread.py 1087 1088                              # where the suites run at those seeds
    python -X utf8 tools/dev/run_tests.py --offline --on arm64 --seed 1087 --part 2/5    # one machine of it, again

Every run of the gate holds every offline suite on REFERENCE, x86-64 Linux, on one Python, and a second time on the
other Python somewhere else: a second run on the same machines taught little. Where goes by turn (TURNS), never by
dice: the suites that visit the same platforms are cut in as many bins of equal work as their tour has stops, and the
run's seed - the run's number - moves every bin a stop on. So at each seed every platform has its share of the work,
in any tour's length of seeds every suite has met each platform it holds on (TOUR runs at the most), in twice that on
both Pythons, and one seed lays the same machines wherever and whenever asked: a job run again, a run asked by hand
with that seed, a desk. The suites that hold the robot's C to its Python (PARITY) run on the C's other targets every
run (FIXED), turn or not.

Standard library alone: the gate's first job (workflow.py) runs it before anything is installed.
"""
import collections
import functools
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import machine_detector
from tools.dev.spread_left import ARM64, AVX512, MACOS, NOT_YET
from tools.dev.suites import DEFAULT_SUITES, NEEDS_BOARD, SHARDED
from tools.dev.suites_named import (AERO_CORE, BORNE, COMPILED, MPPI_CORE, NATIVE, QP, QUICK, REGISTRY, SE3_CORE,
                                    SE3_GRIP, SYSID, TICK, WBC_CORE, WEAR)

#: A platform: GitHub's runner; the robot's C's target there (COAXIAL_ISA; none: its processor's own sets); s its
#: machine takes before its first suite; its batons and the kernels a second each does (`machine_detector.host`), of
#: the processors GitHub gives there the slowest that comes often - of a run's machines one is that; the most machines
#: it may have in a run; its table of the suites' work.
Platform = collections.namedtuple('Platform', 'runner isa start batons pace most table')
#: The platform every suite is held on every run, what "green" means.
REFERENCE = 'x86-64'
PLATFORMS = {
    REFERENCE: Platform('ubuntu-latest', 'avx2', 30.0, 2, 3.35, None, machine_detector.TABLES[machine_detector.X86]),
    ARM64: Platform('ubuntu-24.04-arm', 'sve2', 30.0, 4, 3.65, None, machine_detector.TABLES[machine_detector.ARM]),
    MACOS: Platform('macos-latest', '', 60.0, 3, 2.4, 2, machine_detector.TABLES[machine_detector.MAC]),
    AVX512: Platform('ubuntu-latest', 'avx512', 30.0, 4, 1.9, None, machine_detector.TABLES[machine_detector.X86])}
#: The stops of a tour: a platform as often as its machines can take of the work, an odd number, so that a suite comes
#: back to a stop on the other Python. macOS's two machines of 3 processors at the slowest pace seen hold a fifth of the
#: suites in the reference's time, 306 to 470 s where it takes 525 (tests/test_spread.py holds them under it).
TURNS = (ARM64, ARM64, MACOS, ARM64, ARM64)
TOUR = len(TURNS)
#: Where a platform's parts run in a run GitHub gives none of its machines (tools/dev/runner_guard.py, the gate's
#: `heat`): the systems that stand in, the nearest first, each one that always answers. macOS runs on its own
#: machines, Apple silicon of 3 processors, and that pool runs short: of 115 jobs 17 never started, dropped after a
#: quarter of an hour in the queue. The reference stands in today; a FreeBSD guest on the reference's runner, the
#: nearer Unix, goes in front of it once the guest holds the relay.
FALLBACK = {MACOS: (REFERENCE,)}
#: The robot's C beside its Python, to the bit: what a change of C breaks on one target alone; and the targets they
#: are held on every run.
PARITY = (AERO_CORE, BORNE, COMPILED, MPPI_CORE, NATIVE, QP, QUICK, REGISTRY, SE3_CORE, SE3_GRIP, SYSID, TICK,
          WBC_CORE, WEAR)
FIXED = (ARM64, AVX512)
#: Where a suite makes a stop of TURNS on a platform it does not hold on yet.
ALSO = AVX512
#: The offline gate's suites.
OFFLINE = tuple(name for name in DEFAULT_SUITES if name not in NEEDS_BOARD)


@functools.cache
def weights(platform):
    """{suite: its work, kernels} on `platform`: its own table's, the reference's where it has none; its batons."""
    its = PLATFORMS[platform]
    return {**machine_detector.weights(), **machine_detector.table(its.table), machine_detector.BATONS: float(its.batons)}


def tour(suite):
    """The stops `suite` makes, a run each: TURNS, a stop on a platform it does not hold on yet (NOT_YET) made on x86-64
    with the robot's C for AVX-512 instead (ALSO) - its second run on the other Python all the same, and the tour as
    long: held off arm64, the suite is not on macOS every run."""
    return tuple(platform if suite not in NOT_YET.get(platform, {}) else ALSO for platform in TURNS)


def visited(suites, seed):
    """{suite: the platforms beside the reference it runs on at `seed`}: its tour's stop, and where it is one of PARITY
    each of FIXED it holds on."""
    out, alike, work = {}, {}, weights(REFERENCE)
    for name in suites:
        alike.setdefault(tour(name), []).append(name)
        out[name] = {p for p in FIXED if name in PARITY and name not in NOT_YET.get(p, {})}
    for stops, names in alike.items():
        for at, held in enumerate(machine_detector.split(names, len(stops), work) if stops else ()):
            for k in held:
                out[names[k]].add(stops[(at + seed) % len(stops)])
    return out


def on(platform, seed, suites=OFFLINE):
    """Those of `suites` that run on `platform` at `seed`, in their order: every one on the reference."""
    if platform == REFERENCE:
        return list(suites)
    visits = visited(suites, seed)
    return [name for name in suites if platform in visits[name]]


def parts(platform, seed, n, suites=OFFLINE, sharded=SHARDED):
    """What runs on `platform` at `seed` in `n` machines' parts of equal work there (`machine_detector.parts`)."""
    return machine_detector.parts(on(platform, seed, suites), n, weights(platform), sharded)


def longest(platform, seed, n, suites=OFFLINE):
    """s the longest of `n` machines of `platform` takes at `seed`: its start, and its part's work at its pace - no
    less than its heaviest suite that goes on as no shards, on its one baton."""
    its, work = PLATFORMS[platform], weights(platform)
    laid = parts(platform, seed, n, suites)
    took = [max(load / its.batons, max((work.get(unit[0], 0.0) for unit in part if unit[0] not in SHARDED), default=0.0))
            for part, load in zip(laid, machine_detector.loads(laid, work))]
    return its.start + max(took) / its.pace


def machines(count, seed, suites=OFFLINE):
    """{platform: how many of `count` machines it has at `seed`}: its most each that has one - a platform of few
    runners, macOS, takes them at once, its turns sized to end before the rest - and one each other that has suites,
    then each further one to the platform whose longest machine is the run's, till none is left or that platform has
    its most."""
    out = {p: min(PLATFORMS[p].most or 1, count) for p in PLATFORMS if on(p, seed, suites)}
    took = {p: longest(p, seed, 1, suites) for p in out}
    while sum(out.values()) < count:
        slowest = max((p for p in out if out[p] < (PLATFORMS[p].most or count)), key=lambda p: took[p])
        out[slowest] += 1
        took[slowest] = longest(slowest, seed, out[slowest], suites)
    return out


def python_of(platform, seed, pythons):
    """The Python of `pythons` `platform` runs at `seed`: the reference each in its turn, the others the next one."""
    return pythons[(seed + (platform != REFERENCE)) % len(pythons)]


def said(seed, count, pythons):
    """The lines that tell a run of `seed` on `count` machines: each one's platform, its Python, its suites."""
    out = []
    for platform, n in machines(count, seed).items():
        for k, part in enumerate(parts(platform, seed, n), 1):
            units = ['%s %d/%d' % unit if unit[2] > 1 else unit[0] for unit in part]
            out.append('seed %d  %s  %s  %d/%d: %s' % (seed, platform, python_of(platform, seed, pythons), k, n,
                                                       ', '.join(units)))
    return out


def main(argv=None):
    """Where each suite runs at the seeds told, a line a machine, as the gate lays them (gate.yml's own numbers)."""
    import argparse
    from tools.dev import pythons
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n')[0])
    parser.add_argument('seeds', type=int, nargs='+', help="gate runs' seeds: their numbers")
    parser.add_argument('--machines', type=int, default=18, help="the host's machines, the firmware's apart")
    args = parser.parse_args(argv)
    for seed in args.seeds:
        print('\n'.join(said(seed, args.machines, ['%d.%d' % minor for minor in pythons.gate()])))
    return 0


if __name__ == '__main__':
    sys.exit(main())
