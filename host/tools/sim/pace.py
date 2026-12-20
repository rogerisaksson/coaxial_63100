#!/usr/bin/env python3
"""The robot's loop's pace as its worker runs it, a craft's as its page flies it: flat out, an errand.

    python tools/sim/pace.py                   # the robot's errands and the crafts' flights one at a time on the relay: a line each
    python tools/sim/pace.py walk door         # those named, here (COAXIAL_BENCH=1: above normal priority too)
    python tools/sim/pace.py quad helicopter ornithopter aerobat   # a craft's flight: its card's first FLOWN_S
    python tools/sim/pace.py walk --profile    # and where the robot's main thread spends its time, sampled
    python tools/sim/pace.py door --time machine.law.motion.control tools.cores.bodied.Bound.__call__
    python tools/sim/pace.py door --here --time machine.eyes.registry.seen   # the robot's vision in this process
    python tools/sim/pace.py door --blind      # its eyes not its own: a sha1 over every pass, its bits' oracle
    python tools/sim/pace.py walk --ticks      # and its tail: each hot pass's wall time, the collector's pauses

Laid as `worker.run` lays the robot - this process placed (`placed`), its lodge, its fake camera, the
robot's planner and its vision apart -, its state said each SAY_S of its world's time, run
flat out: a line an errand, each second's pace (its world's seconds a wall second, 1.0 real time), the worst
and what it was doing, the mean, its qpos's hash at its end - the robot's hot pace: its first second,
cold, is its tail's with the robot's laying's time, a cold start to cut apart from a hot pace to raise; a profile's
samples and a clock's calls the hot ones, `--cold` the cold ones (WARM). `--float` leaves the robot's processes where
the system moves them, unplaced. `--profile` samples the robot's main thread's stack every SAMPLE_S from a thread of
its own (cProfile on this interpreter mixes threads): each function's own share of the samples and its share with what
it calls - a sample waits on the interpreter's lock, so a C call holding it is under-counted. `--time` wraps each
function named (a module's, or a class's in it, where the robot's code calls it through its module or its object) in a
wall clock: its calls, its seconds with what it calls, its share of the errand's wall time; `--calls` profiles the
hot passes call by call - each function's calls, its own time (`calls.Calls`); `--split` times functions on the
law's passes and the others apart (`split.Split`); `--here` keeps the robot's
vision in this process (`vision.Here`, a run's), its look's own parts timed so - its bits the same either way.
`--blind` lays the robot with its eyes not its own - its registry on the world's boxes, no camera - and tells a sha1
over every pass's qpos, qvel and ctrl: its bits the same at any pace and on any host's load, as its errands' ends with
its eyes its own are not - the card's multisampling tells its camera's frames by the wall's time
(`machine.eyes.camera`). A craft (CRAFTS) is laid as its page lays it (`terminal.views.quad.flying`: its stand-in
boards, its sky, its law, its card), placed as a loop's as the robot's worker is, each step said as its page hears it;
`--blind` hashes its every step. Every errand runs under the paced loop's collector (`apart.gc_held`), as the
robot's worker and a craft's page run theirs. `--ticks` keeps each hot pass's wall time and the collector's
pauses (`gc.callbacks`, Ticks): the pass's percentiles against its own period, the passes past it (late), the
collector's runs by generation, and the slowest passes, each with what the robot was doing and the collector's
generation that ran in it.
"""
import argparse
import collections
import hashlib
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.sim import ticks  # noqa: E402
from tools.sim import RUN_S  # noqa: E402
from tools.sim.told import LAIN_S, OUT_S, SAT_S  # noqa: E402
from tools.sim.calls import Calls  # noqa: E402 - `tools` before numpy: OpenBLAS held to the relay's kernels (`tools.dev.arithmetic`)

#: W's twist; a sit or a lie held this long once there, s.
WALK, HELD_S = (0.69, 0.0, 0.0), 3.0
#: The sampler's period, s; the functions a profile lists, by own and by inclusive share.
SAMPLE_S, LISTED = 0.0005, 24
#: The interpreter's threads change over this many times a sample.
SWITCHED_X = 5.0
#: Set once an errand's first second has passed (`warmed`). Before it the robot's cold start - its laying, its
#: imports a tenth of a profile's samples, the robot's first looks, its planner's first answer, cold caches -,
#: after it the robot's hot pace: its line tells each apart (its seconds hot, its tail cold: laid in, the
#: first second's pace), and a profile's samples (`sampled`) and a clock's calls (`timed`) are the hot ones, the cold
#: ones where COLD is set (`--cold`). The first second was the worst of every errand, x0.74-1.00.
WARM, WARM_AT, COLD = threading.Event(), [0.0], [False]
#: Set as an errand closes: its processes apart waited out, none of either - 4 % of a walk's hot samples were it.
SHUT = threading.Event()
#: The crafts flown as errands, each its page's flight; how long of its card each is flown, s.
CRAFTS, FLOWN_S = ('quad', 'helicopter', 'ornithopter', 'aerobat'), 20.0
#: The robot as the compile names it among the machines (`tools.sim.warmed`), beside the crafts.
ROBOT = 'robot'
class Run:
    """The robot's session laid as the worker lays it (`worker.run`), stepped flat out a pass at a time as
    `worker.Robot` steps it, each second's wall time kept with what it was doing."""

    def __init__(self, here=False, blind=False):
        from machine.process import placed
        placed.placed(True)
        from machine.process import sprung, worker
        from machine.world import physics
        # the robot's eyes its own, as its page's worker lays it (`worker.run`, since 0808daf1): its registry on its
        # stereo's map
        physics.ROOM, physics.CAMERA, physics.SIGHT = 1.0, float(not blind), float(not blind)
        self.passed = hashlib.sha1() if blind else None
        # the robot's processes apart spawned before its laying, booting beside it, as the robot's
        # worker spawns them
        booting = worker.spawned(here)
        try:
            s = self.s = worker.session(sprung.STACK_EVERY, False, None)
            s['g']['planner'], s['g']['vision'], s['peeker'], s['worn'] = booting
            s['worn'].laid(s['wear'])
            worker.readied(s)
        except BaseException:
            keep = getattr(self, 's', {}).get('g', {}).get('keep')
            if keep is not None:
                keep.close()
            for apart in booting:
                apart.close()
            raise
        self.seconds: list = []
        self.said, self.wall, self.second = 0.0, time.perf_counter(), math.floor(self.t)
        self.ticks: ticks.Ticks | None = None
        self.every = s['every']

    @property
    def t(self):
        return self.s['g']['t']

    @property
    def data(self):
        return self.s['g']['world'].data

    @property
    def ended(self):
        return '' if self.s['fallen_at'] is None else ', fell at %.2f s' % self.s['fallen_at']

    def doing(self):
        from machine.process import sprung
        return sprung.doing(self.s['g'])

    def go(self, seconds, until=None):
        """`seconds` of passes, or to the robot's fall or `until(self)`: the seconds until then, or None."""
        from machine.process import sprung, worker
        from machine.way import peek
        t0 = self.t
        while self.t - t0 < seconds and self.s['fallen_at'] is None:
            began = time.perf_counter_ns()
            worker.stepped(self.s)
            peek.peeked(self.s)
            if self.t - self.said >= sprung.SAY_S:
                self.said = self.t
                worker.told(self.s)
            if self.ticks is not None:
                self.ticks.passed(time.perf_counter_ns() - began, self.t)
            if self.passed is not None:
                d = self.s['g']['world'].data
                for a in (d.qpos, d.qvel, d.ctrl):
                    self.passed.update(a.tobytes())
            if math.floor(self.t) > self.second:
                now = time.perf_counter()
                self.seconds.append((self.doing(), 1.0 / (now - self.wall)))
                self.wall, self.second = now, math.floor(self.t)
                warmed(now)
            if until is not None and until(self):
                return round(self.t - t0, 2)
        return None

    def tell(self, **command):
        from machine.process import worker
        worker.apply(self.s, command)

    def close(self):
        keep = self.s['g'].get('keep')
        if keep is not None:
            keep.close()
            self.s['g']['keep'] = None
        for apart in (self.s['g']['planner'], self.s['peeker'], self.s['g']['vision'], self.s['worn']):
            apart.close()


def _stand(r):
    r.go(8.0)


def _walk(r):
    r.tell(twist=WALK)
    r.go(8.0)


def _door(r):
    from machine.world import room
    r.tell(say='exit_door')
    r.go(OUT_S, lambda q: float(q.s['g']['world'].data.qpos[2]) > room.TO)


def _chair(r):
    from machine.world import room
    r.tell(say='sit_chair', at=room.CHAIR_AT)
    r.go(SAT_S, lambda q: q.doing() == 'seated')
    r.go(HELD_S)


def _bed(r):
    from machine.world import room
    r.tell(say='lie_bed', at=room.BED_AT)
    r.go(LAIN_S, lambda q: q.doing() == 'bed_rest')
    r.go(HELD_S)


class Flown:

    """A craft's flight laid as its page lays it (`terminal.views.quad.flying.run`), stepped flat out a step at a
    time as `apart.paced` steps it - each step said as its page hears it -, each second's wall time kept with its
    card's stage; this process placed as a loop's, as `apart.looped` places its page's."""

    def __init__(self, kind, blind=False):
        import importlib
        from machine.process import placed
        from terminal.views.quad import flying
        placed.placed(True)
        craft = importlib.import_module('machine.aircraft.' + kind)
        flown = importlib.import_module('terminal.views.%s.flight' % kind)
        self.flight = flying.Flight(craft, flown, len(getattr(flown, 'ROTORS', None) or craft.ROTOR_AT))
        self.passed = hashlib.sha1() if blind else None
        self.seconds: list = []
        self.wall, self.second = time.perf_counter(), math.floor(self.t)
        self.ticks: ticks.Ticks | None = None

    t = property(lambda self: self.flight.t)
    data = property(lambda self: self.flight.sky.data)
    ended = property(lambda self: ', wrecked' if self.flight.flight.get('wreck') else '')

    def go(self, seconds):
        """`seconds` of its flight's steps, each said (`Flight.said`) as its page's loop says it."""
        t0 = self.t
        while self.t - t0 < seconds:
            began = time.perf_counter_ns()
            self.flight.step()
            self.flight.said(1.0)
            if self.ticks is not None:
                self.ticks.passed(time.perf_counter_ns() - began, self.t)
            if self.passed is not None:
                for a in (self.data.qpos, self.data.qvel, self.data.xfrc_applied):
                    self.passed.update(a.tobytes())
            if math.floor(self.t) > self.second:
                now = time.perf_counter()
                self.seconds.append((self.doing(), (math.floor(self.t) - self.second) / (now - self.wall)))
                self.wall, self.second = now, math.floor(self.t)
                warmed(now)

    def doing(self):
        return str(self.flight.flight.get('stage'))

    def close(self):
        self.flight.close()


def _flown(r):
    r.go(FLOWN_S)


ERRANDS = dict({'stand': _stand, 'walk': _walk, 'door': _door, 'chair': _chair, 'bed': _bed}, **dict.fromkeys(CRAFTS, _flown))


def warm(names):
    """The machines errands `names` lay compiled first where behind their sources' stamp (`kept.current`), in a
    process of their own (`python -m tools.sim.warmed`, as the robot's page compiles them before laying the robot):
    timed in a tree whose parts are behind, an errand times numpy's own run of them - the robot's bits the same,
    x0.5 of the robot's warm pace. Returns the warm's line, None where each was current."""
    import subprocess
    from tools import REPO
    from tools.cores import kept
    late = [m for m in sorted({(ROBOT, n)[n in CRAFTS] for n in names}) if not kept.current((None, m)[m in CRAFTS])]
    if not late:
        return None
    host, began = os.path.join(REPO, 'host'), time.perf_counter()
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in (host, os.environ.get('PYTHONPATH')) if p))
    done = subprocess.run([sys.executable, '-X', 'utf8', '-m', 'tools.sim.warmed', *late], cwd=host, env=env,
                          stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, encoding='utf-8',
                          errors='replace', check=False)
    kept.stamp.cache_clear()
    still = [m for m in late if not kept.current((None, m)[m in CRAFTS])]
    return 'warmed %s in %.1f s%s' % (' '.join(late), time.perf_counter() - began,
                                      '' if not still else ', still behind: %s (exit %d) %s'
                                      % (' '.join(still), done.returncode, done.stderr.strip()[-200:]))


def hot_now():
    """Whether the errand is hot: its first second past (WARM), not yet closing (SHUT)."""
    return WARM.is_set() and not SHUT.is_set()


def warmed(now):
    """An errand's first second past at wall time `now`: what is timed from here (WARM)."""
    if not WARM.is_set():
        WARM_AT[0] = now
        WARM.set()


def paced(name, here=False, blind=False, ticked=None):
    """Errand `name` run flat out from the robot's laying under the paced loop's collector (`apart.gc_held`), its
    vision in this process where `here`, the robot's eyes not its own and every pass hashed where `blind` - a craft's
    flight (CRAFTS) from its card's start, its every step hashed -: its line, its seconds hot - its first, cold, apart
    (WARM) -, its tail its cold start: laid in, its first second's pace. Each hot pass's wall time onto list `ticked`
    given one, as its Ticks' lines."""
    from machine.process import apart
    WARM.clear()
    SHUT.clear()
    began = time.perf_counter()
    r = Flown(name, blind) if name in CRAFTS else Run(here, blind)
    r.ticks = None if ticked is None else ticks.Ticks(r.doing, getattr(r, 'every', 1), hot_now)
    held = apart.gc_held()
    try:
        r.go(0.5)
        r.seconds.clear()
        WARM.clear()
        laid = time.perf_counter() - began
        ERRANDS[name](r)
    finally:
        SHUT.set()
        apart.gc_let(held)
        if ticked is not None and r.ticks is not None:
            r.ticks.close()
            ticked.extend(r.ticks.lines(name))
        r.close()
    hot = r.seconds[1:]
    xs = [x for _d, x in hot] or [0.0]
    worst = min(hot, key=lambda d: d[1]) if hot else ('-', 0.0)
    h = hashlib.sha1(r.data.qpos.tobytes()).hexdigest()[:12]
    return ('%-6s worst x%.2f (%s) mean x%.2f | %s | qpos %s at t %.2f%s'
            % (name, worst[1], worst[0][:14], sum(xs) / len(xs), ' '.join('%.2f' % x for x in xs), h, r.t,
               r.ended)
            + ('' if r.passed is None else ', passes %s' % r.passed.hexdigest()[:16])
            + ', cold: laid in %.2f s, first second x%.2f' % (laid, r.seconds[0][1] if r.seconds else 0.0))


def sampled(fn):
    """fn() run while a thread samples this thread's stack every SAMPLE_S: (its result, {function:
    own samples}, {function: samples it was on the stack}, samples)."""
    own: collections.Counter = collections.Counter()
    inclusive: collections.Counter = collections.Counter()
    main, done, count = threading.get_ident(), threading.Event(), [0]

    def sample():
        # a sleep's own clock: an Event's wait rounds up to the system's tick (15.6 ms on Windows), a sample 18 ms
        while not done.is_set():
            time.sleep(SAMPLE_S)
            # The one deviation docs/TYPED.md holds: no public read of another thread's stack keeps a sample cheap.
            frame = sys._current_frames().get(main)  # pyright: ignore[reportPrivateUsage]
            if frame is None or SHUT.is_set() or WARM.is_set() == COLD[0]:
                continue
            count[0] += 1
            stack = []
            own[_named(frame)] += 1
            while frame is not None:
                stack.append(_named(frame))
                frame = frame.f_back
            inclusive.update(set(stack))
            ticks.sampled(stack)
    switch = sys.getswitchinterval()
    sys.setswitchinterval(SAMPLE_S / SWITCHED_X)
    sampler = threading.Thread(target=sample, daemon=True)
    sampler.start()
    try:
        got = fn()
    finally:
        done.set()
        sampler.join()
        sys.setswitchinterval(switch)
    return got, own, inclusive, count[0]


def timed(names):
    """Each function of its dotted name in `names` (a module's, or a class's in it) wrapped in a wall
    clock where it is found: {name: [calls, seconds, its longest call's seconds]}, counted as the robot's code calls
    them."""
    kept = {}
    for name in names:
        parts = name.split('.')
        owner, k = _module(parts)
        for part in parts[k:-1]:
            owner = getattr(owner, part)
        tally = kept[name] = [0, 0.0, 0.0]

        def wrapped(*a, _fn=getattr(owner, parts[-1]), _tally=tally, **kw):
            t0 = time.perf_counter()
            try:
                return _fn(*a, **kw)
            finally:
                if not SHUT.is_set() and WARM.is_set() != COLD[0]:
                    took = time.perf_counter() - t0
                    _tally[0] += 1
                    _tally[1] += took
                    _tally[2] = max(_tally[2], took)
        setattr(owner, parts[-1], wrapped)
    return kept


def _split(names):
    """A Split of the functions `names` (dotted: a module's, or a class's in it), or None for none."""
    if not names:
        return None
    from machine.process import sprung
    from tools.sim.split import Split
    codes = {}
    for name in names:
        parts = name.split('.')
        owner, k = _module(parts)
        for part in parts[k:]:
            owner = getattr(owner, part)
        codes[name] = owner.__code__
    return Split(lambda: hot_now() != COLD[0], codes, sprung.passed.__code__, sprung.law_pass.__code__)


def _module(parts):
    """(the longest module `parts` begin with, imported; how many of them it takes)."""
    import importlib
    for k in range(len(parts) - 1, 0, -1):
        try:
            return importlib.import_module('.'.join(parts[:k])), k
        except ModuleNotFoundError:
            continue
    raise ModuleNotFoundError('.'.join(parts))


def _named(frame):
    code = frame.f_code
    path = code.co_filename.replace('\\', '/')
    return '%s:%s' % ('/'.join(path.split('/')[-2:]), code.co_name)


def relayed(names):
    """[(errand, its line)] of `names`, each its own process on the relay's batons at a benchmark's priority
    (`focus.relay`'s bench: the robot's own above normal, the host's other loads under them), alone - the robot's
    pace is wall time, and a job beside it, with its four processes apart, takes its cores -, in order."""
    from tools.dev import focus
    jobs = [focus.Job(name, [sys.executable, '-X', 'utf8', os.path.abspath(__file__), name], 1.5, RUN_S, 'alone')
            for name in names]
    got = {job.name: (text or '').strip().splitlines()[-1:] for job, text, _code, _s in focus.relay(jobs, bench=True)}
    return [(name, (got.get(name) or ['%-6s no line' % name])[0]) for name in names]


def _clocked(name, args, ticked):
    """An errand paced, its line last: the calls profiled, the passes split, the late ticks, the clocked functions' shares."""
    kept, t0 = timed(args.time), time.perf_counter()
    profiled = Calls(lambda: hot_now() != COLD[0]) if args.calls else None
    split = _split(args.split)
    line = paced(name, args.here, args.blind, ticked)
    end = time.perf_counter()
    _printed((profiled.lines() if profiled is not None else []) + (split.lines() if split else []) + list(ticked or ()))
    # a clock's share of the phase it counts: the robot's cold start's wall time to its first second, the
    # robot's hot pace's after
    wall = max((WARM_AT[0] - t0 if COLD[0] else end - WARM_AT[0]) if WARM.is_set() else end - t0, 1e-9)
    for fn, (calls, s, most) in kept.items():
        print('  %5.1f%%  %8.1f us x %6d, longest %8.1f us  %s'
              % (100.0 * s / wall, 1e6 * s / max(calls, 1), calls, 1e6 * most, fn))
    print(line, flush=True)


def _profiled(name, args, ticked):
    """An errand paced under the sampler: the functions by own and by inclusive share, the late ticks, the errand's line."""
    line, own, inclusive, n = sampled(lambda: paced(name, args.here, args.blind, ticked))
    for title, counts in (('own', own), ('inclusive', inclusive)):
        print('%s, %d samples:' % (title, n))
        for fn, k in counts.most_common(LISTED):
            print('  %5.1f%%  %s' % (100.0 * k / max(n, 1), fn))
    _printed(ticked or ())
    print(line, flush=True)


def _printed(lines):
    """Each of `lines` printed."""
    for told in lines:
        print(told)


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('names', nargs='*', help='errands: %s' % ', '.join(ERRANDS))
    p.add_argument('--profile', action='store_true', help='where the robot\'s main thread spends its time, sampled')
    p.add_argument('--time', nargs='+', default=(), help='functions by dotted name, each its wall time')
    p.add_argument('--here', action='store_true', help='its vision in this process, not apart')
    p.add_argument('--blind', action='store_true', help='the robot\'s eyes not its own, no camera: a sha1 over every pass told')
    p.add_argument('--float', action='store_true',
                   help='its processes where the system schedules them, none held to a core or a cache (FLOAT)')
    p.add_argument('--cold', action='store_true',
                   help="--profile's samples and --time's calls the robot's cold start's - its laying, its first second - "
                        'not its hot pace\'s after it (COLD)')
    p.add_argument('--ticks', action='store_true',
                   help="each hot pass's wall time: its percentiles, the late ones, the collector's pauses (Ticks)")
    p.add_argument('--calls', action='store_true',
                   help="the hot passes profiled call by call: each function's calls and own time (calls.Calls)")
    p.add_argument('--split', nargs='+', default=(),
                   help="functions by dotted name, timed on the law's passes and the others apart (split.Split)")
    args = p.parse_args(argv)
    from machine.process.placed import BENCH, FLOAT
    COLD[0] = args.cold
    if args.float:
        os.environ[FLOAT] = '1'
    told = warm(args.names or list(ERRANDS))
    if told is not None:
        print(told, flush=True)
    if not args.names:
        for _name, line in relayed(list(ERRANDS)):
            print(line, flush=True)
        return 0
    from tools.dev import background
    if not background.runner():
        # an errand run here is a benchmark's or a profile's: on a desk the robot's processes above normal
        # priority (`placed.raised`), the user's other loads under what is timed; a runner has none
        os.environ.setdefault(BENCH, '1')
    for name in args.names:
        (_profiled if args.profile else _clocked)(name, args, [] if args.ticks else None)
    return 0


if __name__ == '__main__':
    sys.exit(main())
