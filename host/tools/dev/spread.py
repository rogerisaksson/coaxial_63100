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
from tools.dev.spread_left import AGAIN, ARM64, MACOS, NOT_YET, WINARM, WINDOWS
from tools.dev.suites import DEFAULT_SUITES, NEEDS_BOARD, SHARDED
from tools.dev.suites_named import (AERO_CORE, BORNE, COMPILED, MPPI_CORE, NATIVE, QP, QUICK, REGISTRY, SE3_CORE,
                                    SE3_GRIP, SYSID, TICK, WBC_CORE, WEAR)

#: A platform: GitHub's runner; its processor's architecture, the gate's matrix it runs in, and its system, what a
#: job of that matrix is called by with its Python and its part; s its machine takes before its first suite; its batons and the kernels a second
#: each does (`machine_detector.host`), of the processors GitHub gives there the slowest that comes often - of a run's
#: machines one is that; the most machines it may have in a run; its table of the suites' work; and where its OpenGL
#: draws the robot's eyes' frames in software alone and slowly, why (`FRAMES`), else None. No platform names an
#: instruction set: each machine builds the robot's C for the widest its processor runs (tools/dev/metal.py).
Platform = collections.namedtuple('Platform', 'runner arch system start batons pace most table frames', defaults=(None,))
#: The switch the relay passes its suites where its platform's row says why its eyes draw few frames (`Platform.frames`):
#: the eyes' suites keep the checks that prove their pipeline whole, a frame drawn, seen and told, and skip the rest
#: by that reason (tests/sight_opengl_kit.few_frames). GitHub's Linux runners draw through Mesa's software EGL too, at
#: the pace the reference's suites are laid for: no row of theirs names it, and the reference draws every frame.
FRAMES = 'COAXIAL_FRAMES'
#: Linux, the system of most - x86-64's two platforms told apart by their Pythons (asked by hand with one Python and
#: few machines, a job of each can read alike: its step's --on tells them); macOS's platform is named as its system is.
LINUX = 'linux'
#: The platform every suite is held on every run, what "green" means; an architecture, named as its Linux platform is.
REFERENCE = 'x86-64'
X86, ARM = REFERENCE, ARM64
PLATFORMS = {
    REFERENCE: Platform('ubuntu-latest', X86, LINUX, 30.0, 2, 3.35, None, machine_detector.TABLES[machine_detector.X86]),
    ARM64: Platform('ubuntu-24.04-arm', ARM, LINUX, 30.0, 4, 3.65, None, machine_detector.TABLES[machine_detector.ARM]),
    MACOS: Platform('macos-latest', ARM, MACOS, 60.0, 3, 2.4, 1, machine_detector.TABLES[machine_detector.MAC],
                    "its OpenGL is Apple's software renderer alone: the robot's eyes draw a frame of the room in 1.8 s "
                    "there, in 0.7 s on Mesa's on x86-64 Linux"),
    AGAIN: Platform('ubuntu-latest', X86, LINUX, 30.0, 4, 1.9, None, machine_detector.TABLES[machine_detector.X86]),
    WINDOWS: Platform('windows-latest', X86, WINDOWS, 200.0, 4, 1.55, None, machine_detector.TABLES[machine_detector.WIN]),
    WINARM: Platform('windows-11-arm', ARM, WINDOWS, 150.0, 4, 2.4, None, machine_detector.TABLES[machine_detector.WINARM])}
#: The stops of a tour: a platform as often as its machines can take of the work, an odd number, so that a suite comes
#: back to a stop on the other Python. macOS has one machine: the Mac a run asks for first is the one it then needs
#: (tools/dev/given.py), where a second got none a quarter of an hour on. Of 3 processors at the slowest pace seen, it
#: holds a fifteenth of the suites in the reference's time, at most 361 s where that takes 540, by its table as
#: sixteen of its turns measured it (tests/test_spread.py holds it under the run's others; by the table before, 470 s,
#: and a ninth took it to 584). x86-64 Windows has one stop too: a machine of 4 threads on 2 cores, the
#: slowest that comes often an EPYC 7763 at 1.55 kernels a second a baton, 200 s before its first suite (192 at the
#: median: its compiler, Mesa and its environment unpacked) - a reference machine's work in the time left. One or
#: two machines end its fifteenth by 588 s. On thirteen stops it took the reference's ninth machine and its eighth;
#: on eleven as well.
TURNS = (ARM64,) * 5 + (WINDOWS,) + (ARM64,) * 2 + (MACOS,) + (ARM64,) * 6
TOUR = len(TURNS)
#: The platforms GitHub runs short of machines for, each with the nearest whose runners always come - its
#: architecture's own: a run is asked whether a machine is given now before it lays one (tools/dev/given.py), and
#: where none is, the platform's turn is its stand-in's that run (`absent`), under the stand-in's own name. macOS
#: runs on Apple silicon of 3 processors; arm64 Linux stands in.
FALLBACK = {MACOS: ARM64}
#: The robot's C beside its Python, to the bit: what a change of C breaks on one target alone; and the targets they
#: are held on every run.
PARITY = (AERO_CORE, BORNE, COMPILED, MPPI_CORE, NATIVE, QP, QUICK, REGISTRY, SE3_CORE, SE3_GRIP, SYSID, TICK,
          WBC_CORE, WEAR)
FIXED = (ARM64, AGAIN)
#: The platforms that run what they hold of the suites every run, no stop of a tour theirs: arm64 Windows, where
#: half hold yet (`tools.dev.spread_left_windows`) - in as many machines as its table's work there asks of the run's,
#: as any platform's (`machines`), each run on the Python of its turn.
EACH = (WINARM,)
#: Where a suite makes a stop of TURNS on a platform it does not hold on yet.
ALSO = AGAIN
#: The offline gate's suites.
OFFLINE = tuple(name for name in DEFAULT_SUITES if name not in NEEDS_BOARD)


@functools.cache
def weights(platform):
    """{suite: its work, kernels} on `platform`: its own table's, the reference's where it has none; its batons."""
    its = PLATFORMS[platform]
    return {**machine_detector.weights(), **machine_detector.table(its.table), machine_detector.BATONS: float(its.batons)}


def stop(suite, platform, absent=()):
    """Where `suite` makes its stop of `platform`: there; its stand-in's (FALLBACK) where the platform is `absent`;
    and on x86-64 again instead (ALSO) where it does not hold yet (NOT_YET) on the platform or, that absent, on the
    stand-in."""
    if suite in NOT_YET.get(platform, {}):
        return ALSO
    there = FALLBACK[platform] if platform in absent else platform
    return ALSO if suite in NOT_YET.get(there, {}) else there


def tour(suite, absent=()):
    """The stops `suite` makes, a run each: TURNS, each as `stop` lays it - its second run on the other Python all the
    same, and the tour as long: held off arm64, the suite is not on macOS every run."""
    return tuple(stop(suite, platform, absent) for platform in TURNS)


def visited(suites, seed, absent=()):
    """{suite: the platforms beside the reference it runs on at `seed`}: its tour's stop, and where it is one of PARITY
    each of FIXED it holds on; a platform `absent` is none of them, its stops its stand-in's. At a scarce platform's
    stop a suite the stand-in does not hold yet runs on ALSO as well, given a machine or not: what x86-64 runs is laid
    before that is known. The suites are cut in bins by their tours with every platform given, so an absent one
    moves no suite to another seed: cut by the tours without it, two tours it made alike shared their bins, and a
    suite's stop on a third platform came at another run."""
    out, alike, work = {}, {}, weights(REFERENCE)
    for name in suites:
        alike.setdefault(tour(name), []).append(name)
        out[name] = {p for p in FIXED if name in PARITY and name not in NOT_YET.get(p, {})}
        for p in (p for p in EACH if name not in NOT_YET.get(p, {})):
            out[name] |= {stop(name, p, absent)} | ({ALSO} if name in NOT_YET.get(FALLBACK.get(p, ''), {}) else set())
    for stops, names in alike.items():
        for at, held in enumerate(machine_detector.split(names, len(stops), work) if stops else ()):
            turn = (at + seed) % len(stops)
            for k in held:
                out[names[k]] |= ({stop(names[k], TURNS[turn], absent)}
                                  | ({ALSO} if names[k] in NOT_YET.get(FALLBACK.get(stops[turn], ''), {}) else set()))
    return out


def on(platform, seed, suites=OFFLINE, absent=()):
    """Those of `suites` that run on `platform` at `seed`, in their order: every one on the reference; with the
    platforms `absent` none on those, their turn on their stand-ins."""
    if platform == REFERENCE:
        return list(suites)
    visits = visited(suites, seed, absent)
    return [name for name in suites if platform in visits[name]]


def parts(platform, seed, n, suites=OFFLINE, sharded=SHARDED, absent=()):
    """What runs on `platform` at `seed` in `n` machines' parts of equal work there (`machine_detector.parts`)."""
    return machine_detector.parts(on(platform, seed, suites, absent), n, weights(platform), sharded)


def longest(platform, seed, n, suites=OFFLINE):
    """s the longest of `n` machines of `platform` takes at `seed`: its start, and its part's work at its pace - no
    less than its heaviest suite that goes on as no shards, on its one baton."""
    its, work = PLATFORMS[platform], weights(platform)
    laid = parts(platform, seed, n, suites)
    took = [max(load / its.batons, max((work.get(unit[0], 0.0) for unit in part if unit[0] not in SHARDED), default=0.0))
            for part, load in zip(laid, machine_detector.loads(laid, work))]
    return its.start + max(took) / its.pace


def machines(count, seed, suites=OFFLINE, absent=()):
    """{platform: how many of `count` machines it has at `seed`}: its most each that has one - a platform of few
    runners, macOS, takes them at once, its turns sized to end before the rest - and one each other that has suites,
    then each further one to the platform whose longest machine is the run's, till none is left or that platform has
    its most. A platform `absent` has none: its stand-in has its machines with its turn, the others theirs as ever."""
    out = {p: min(PLATFORMS[p].most or 1, count) for p in PLATFORMS if on(p, seed, suites)}
    took = {p: longest(p, seed, 1, suites) for p in out}
    while sum(out.values()) < count:
        slowest = max((p for p in out if out[p] < (PLATFORMS[p].most or count)), key=lambda p: took[p])
        out[slowest] += 1
        took[slowest] = longest(slowest, seed, out[slowest], suites)
    for platform in absent:
        out[FALLBACK[platform]] = out.get(FALLBACK[platform], 0) + out.pop(platform, 0)
    return out


def python_of(platform, seed, pythons):
    """The Python of `pythons` `platform` runs at `seed`: the reference each in its turn, the others the next one."""
    return pythons[(seed + (platform != REFERENCE)) % len(pythons)]


def said(seed, count, pythons, absent=()):
    """The lines that tell a run of `seed` on `count` machines: each one's platform, its Python, its suites."""
    out = []
    for platform, n in machines(count, seed, absent=absent).items():
        for k, part in enumerate(parts(platform, seed, n, absent=absent), 1):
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
