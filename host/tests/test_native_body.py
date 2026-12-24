#!/usr/bin/env python3
"""The robot's full body wired to `native://` STM32H753 boards across five extremity buses.

    python -X utf8 tests/test_native_body.py
"""
import contextlib
import os
import statistics
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from coaxial import Coaxial63100
from timed_kit import typical
from machine.senses import edge
from machine.stack import rounds
from tools.cores.build import find_cc
from tools.dev.focus import pick
from tools.dev.job_limit import bounded, watchdog

GCOV = bool(os.environ.get('COAXIAL_GCOV'))
#: An idle limb's exchanges timed one by one, the calls a batch of them holds (`timed_kit.typical`), and the budget of
#: its typical one, ms: the wire paid alone, 9.1 ms on the desk; the bystanders woken to STO substeps would cost more.
IDLE_CALLS, IDLE_BATCH, IDLE_MS = 60, 12, 20.0
#: How long a board's process the test ends is waited for, and a master's run ended without its exit, by hand, s - in
#: a relay's job what is left of its limit (`job_limit.bounded`).
GONE_S, MASTER_S = 5.0, 120.0


class Report:
    def __init__(self):
        self.passed = self.failed = self.skipped = 0

    def skip(self, name, why):
        self.skipped += 1
        print('  SKIP  %-60s %s' % (name, why))

    def check(self, name, ok, detail=''):
        if ok:
            self.passed += 1
            print('  PASS  %-60s %s' % (name, detail))
        else:
            self.failed += 1
            print('  FAIL  %-60s %s' % (name, detail))


def test_an_idle_limb_pays_the_wire(report):
    """Four idle boards on a limb: AFE_ON low and MOE clear keep PA10 quiet during bus frames,
    so bystanders stay asleep and each transaction pays the wire without STO wakeup substeps."""
    url = 'native://?nodes=4&world=humanoid_leg&idle=1'
    r1 = Coaxial63100(port=url, unit=1).open()
    r2 = Coaxial63100(port=url, unit=2).open()
    try:
        k0_1 = r1.board.gate_drivers.state()['keepalive']
        k0_2 = r2.board.gate_drivers.state()['keepalive']
        times_ms = []
        for _ in range(IDLE_CALLS):
            t0 = time.perf_counter()
            r1.board.system.version()
            times_ms.append((time.perf_counter() - t0) * 1e3)
        k1_1 = r1.board.gate_drivers.state()['keepalive']
        k1_2 = r2.board.gate_drivers.state()['keepalive']
    finally:
        r2.close()
        r1.close()
    report.check('idle limb frames keep PA10 quiet on addressed and bystander boards',
                 k1_1 == k0_1 and k1_2 == k0_2,
                 'unit 1 %d -> %d, unit 2 %d -> %d' % (k0_1, k1_1, k0_2, k1_2))
    if GCOV:
        report.skip('idle 4-node limb pays the wire', 'built for gcov, unoptimised')
    else:
        # The limb's typical exchange where the host let it run, the least of its batches' medians: the whole's said.
        least = typical(times_ms, IDLE_BATCH)
        report.check('idle 4-node limb pays the wire', least <= IDLE_MS,
                     '%.2f ms the least of %d batches of %d, the whole %.2f ms, its fastest percent %.2f, max %.2f ms'
                     % (least, len(times_ms) // IDLE_BATCH, IDLE_BATCH, statistics.median(times_ms),
                        sorted(times_ms)[len(times_ms) // 100], max(times_ms)))


def test_the_robots_balance_and_gait_on_native(report):
    """The robot's driven joints, a board each, wired to native:// STM32H753 boards across five extremity
    buses: balance and walking gait over real 50 kHz FOC and CRC-16 Modbus RTU frames, then
    the master STO pilot dropped to trip every hardware break without bypass."""
    from machine.process import sprung, worker
    from machine.stack import rounds
    from machine.world import physics

    n = len(rounds.DRIVEN)
    was_room, was_sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    steps = 1000 if GCOV else 9500
    s = worker.session(walks=True, tier='native')
    g = s['g']
    try:
        for _ in range(steps):
            worker.stepped(s)
            if s['fallen_at'] is not None:
                break
        d = g['world'].data
        z_m, y_m, tilt = float(d.qpos[2]), float(d.qpos[1]), float(sprung.tilt(g))
        fallen = s['fallen_at']
        st = g['world'].native_body.stats()
        g['world'].native_body.pilot(0.0)
        for _ in range(60):
            worker.stepped(s)
        st_cut = g['world'].native_body.stats()
    finally:
        g['world'].close()
        physics.ROOM, physics.SIGHT = was_room, was_sight
    # Every board has its turn each pass, round its limb at the bus's rate: told and answering in one FC23.
    report.check('native:// drives all %d joints across 5 buses with zero comm errors or overruns' % n,
                 st['boards'] == n and st['buses'] == 5 and st['frames'] == steps * n
                 and st['comm_errors'] == 0 and st['armed'] == n and st['faults'] == 0
                 and st['overruns'] == 0,
                 '%d frames, %d errs, %d armed, %d faults, %d overruns, max NTC %.1f C'
                 % (st['frames'], st['comm_errors'], st['armed'], st['faults'], st['overruns'],
                    st['max_ntc_c']))
    walked = (z_m > 0.6) if not GCOV else True
    report.check('the robot holds balance and walks on the native:// SIL',
                 fallen is None and y_m > 0.7 and tilt < 15.0 and walked,
                 'z=%.3f m, y=%.3f m, tilt=%.2f deg, fallen=%s' % (z_m, y_m, tilt, fallen))
    report.check('dropping the STO pilot trips every board break without bypass',
                 st_cut['armed'] == 0 and st_cut['faults'] == n,
                 'armed %d, faults %d' % (st_cut['armed'], st_cut['faults']))


def test_a_board_gone_ends_its_round(report):
    """A board's process gone under the robot: its next pass raises, the joint named, and every board's and bus's
    process ends - the round stood waited for without end, and a world killed left its 26 processes behind."""
    from machine.process import worker
    from machine.world import physics

    was_room, was_sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session(walks=True, tier='native')
    body, said = s['g']['world'].native_body, ''
    try:
        for _ in range(5):
            worker.stepped(s)
        body.procs[0].terminate()
        body.procs[0].join(bounded(GONE_S))
        t0 = time.perf_counter()
        try:
            worker.stepped(s)
        except RuntimeError as e:
            said = str(e)
        took = time.perf_counter() - t0
        left = sum(p.is_alive() for p in body.procs)
    finally:
        s['g']['world'].close()
        physics.ROOM, physics.SIGHT = was_room, was_sight
    report.check('a board gone ends its round: the joint named, no process left waiting',
                 body.rows[0][3] in said and body.closed and left == 0,
                 '%r after %.2f s, %d of %d processes left' % (said, took, left, len(body.procs)))


#: A master on native boards ended without its exit, as a suite's watchdog ends one: its processes' ids said.
_ENDED = '''
import os, sys
sys.path.insert(0, %r)
from machine.process import worker
s = worker.session(walks=True, tier='native')
worker.stepped(s)
print(' '.join(str(p.pid) for p in s['g']['world'].native_body.procs), flush=True)
os._exit(3)
'''


def test_a_master_ended_leaves_no_sil(report):
    """A master ended without its exit - a suite's watchdog's `faulthandler` - takes its boards' and buses'
    processes with it: left waiting, they held the relay's pipe an hour, its job long out of time."""
    import psutil
    from tools.cores import sil_plane
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ran = bounded(MASTER_S)
    try:
        out = subprocess.run([sys.executable, '-X', 'utf8', '-c', _ENDED % host], capture_output=True, text=True,
                             timeout=ran)
    except subprocess.TimeoutExpired as exc:
        report.check('a master ended without its exit leaves none of its SIL processes', False,
                     'the master ran past the %.0f s waited: %s' % (ran, str(exc.stdout or '')[-200:]))
        return
    pids = [int(p) for p in (out.stdout.split() or ['0'])]
    procs = []
    for pid in filter(None, pids):
        with contextlib.suppress(psutil.NoSuchProcess):
            procs.append(psutil.Process(pid))
    def running(proc):
        """Whether `proc` still runs: one ended is gone, its entry as a zombie too - a container's first process
        reaps no orphan, and a zombie holds no pipe."""
        with contextlib.suppress(psutil.NoSuchProcess):
            return proc.status() != psutil.STATUS_ZOMBIE
        return False

    # Each looks each LOOK_S whether its world is gone; forty looks' time on a loaded desk, an hour where none was -
    # in a relay's job what is left of its limit.
    waited = bounded(40 * sil_plane.LOOK_S)
    until, left = time.monotonic() + waited, procs
    while left and time.monotonic() < until:
        time.sleep(sil_plane.LOOK_S)
        left = [proc for proc in left if running(proc)]
    report.check('a master ended without its exit leaves none of its SIL processes',
                 out.returncode == 3 and len(pids) == len(rounds.DRIVEN) + len(edge.LIMBS) and not left,
                 'exit %s, %d processes, %d left after the %.0f s waited' % (out.returncode, len(pids), len(left),
                                                                          waited))


TESTS = (test_an_idle_limb_pays_the_wire, test_the_robots_balance_and_gait_on_native,
         test_a_board_gone_ends_its_round, test_a_master_ended_leaves_no_sil)


def main(argv=None):
    names = list(sys.argv[1:] if argv is None else argv)
    report = Report()
    if find_cc() is None:
        print('no C compiler: the board layer cannot be built for this host')
        print('\n0 passed, 0 failed')
        return 0
    watchdog(240)
    for test in pick(TESTS, names):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
