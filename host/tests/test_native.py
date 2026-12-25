#!/usr/bin/env python3
"""The board layer's drive path on this host, in real time: `native://`.

    python -X utf8 tests/test_native.py                 # the rig's tests
    python -X utf8 tests/test_native.py sto current     # those
    python -X utf8 tests/test_native.py body            # the humanoid's fleet
"""
import ctypes
import math
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from coaxial import EMULATED, Coaxial63100
from coaxial.control.commission import Commissioning
from coaxial.comm.session import standing
from coaxial.devices.angle import IDLE_HZ, STALE_READS
from coaxial.devices.imu import ACCELEROMETER
from coaxial.node import discover
from coaxial.model.inverter import GATE_UVLO_V
from coaxial.model.thermal import HASTE
from coaxial.rig import NATIVE_BODY_URL as BODY
from coaxial.simulated import sto
from coaxial.simulated.sto import PILOT_VOLTS
from native_faults_kit import TESTS as FAULTS
from native_guards_kit import TESTS as GUARDS
from native_imu_kit import TESTS as RESTARTS
from stage_rest_kit import TESTS as AT_REST
from native_page_kit import (test_a_named_port_is_asked_alone, test_a_page_drawing_leaves_the_board_its_time,
                             test_a_port_that_answers_nothing_is_no_board, test_the_board_is_told_green)
from timed_kit import typical
from terminal.ui.demo import stop_motor, turn_motor
from tools.cores import native
from tools.cores.build import find_cc
from tools.dev.focus import pick
from tools.dev.job_limit import bounded, watchdog

WINDOW_S = 1.0
ANGLE_COUNT = 360.0 / 4096
ACCEL_COUNT = 1.0 / 256
THERMOMETER_K = {'ntc': 0.1, 'mcu': 0.2, 'afe': 0.2}
HELD_A = 10.0
SQUARE_SHARE = 0.03
LEG_K = 2.0
STO_SETTLE_S = sto.SETTLE_S
#: The alternate's least periods; how many times the host's time from a write to its first read the next count is
#: laid over, where that read came once the count could have run out; how long the counts are laid by hand, s - in a
#: relay's job what is left of its limit (`job_limit.bounded`).
ALTERNATE_PERIODS, ALTERNATE_ASKS, ALTERNATE_S = 500, 4, 30.0
#: How often the pace's trail is read in the clock's window, s - after a window of the pace alone, where a pace
#: slower than the wall by TRAIL_S a window stands past TRAIL_S at every read -, and the reads a batch of them holds
#: (`timed_kit.typical`): a core withheld a while (165 ms on GitHub's three-core Mac) spoils a batch or two, a pace
#: stopped or slower all.
PACE_READ_S, PACE_BATCH = 0.01, 16
NODES = ('driver_u', 'driver_v', 'driver_w', 'phase_u', 'phase_v', 'phase_w', 'mcu',
         'regulators', 'afe', 'board', 'hotswap', 'patch_u', 'patch_v', 'patch_w',
         'patch_left', 'patch_bottom', 'patch_right', 'winding', 'stator', 'rotor')
GCOV = bool(os.environ.get('COAXIAL_GCOV'))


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


def test_it_stands_as_an_emulated_board(report, rig):
    from coaxial.comm import broker, ports, session as sessionmod
    from machine.rig import links

    info = rig.board.version_info
    was_fb, was_disc, was_serv = sessionmod.FALLBACK, ports.discover, broker.serving
    try:
        sessionmod.FALLBACK = 'emulated'
        ports.discover = lambda *a, **kw: (None, None)
        broker.serving = lambda: None
        sess, origin = sessionmod.open_session('COM99')
        sess.close()
    finally:
        sessionmod.FALLBACK, ports.discover, broker.serving = was_fb, was_disc, was_serv
    bus = 'native://?nodes=2&world=none'
    r1, r2 = Coaxial63100(port=bus, unit=1).open(), Coaxial63100(port=bus, unit=2).open()
    try:
        t = r1.board.transport
        shared = t is r2.board.transport
        r1.close()
        still_up = t.is_open and r2.board.system.version()['device'] == 'coaxial_63100'
    finally:
        r2.close()
    report.check('native:// stands as an emulated board, the firmware answering',
                 standing(rig.origin) == 'emulated' and info['device'] == 'coaxial_63100'
                 and origin.port == links.NATIVE_URL and standing(origin) == 'emulated'
                 and shared and still_up and not t.is_open,
                 '%s, %s' % (rig.origin.label, info['firmware']))


def test_the_clock_keeps_the_wall(report, rig):
    if GCOV:
        return report.skip('the board\'s clock keeps the wall\'s, within TRAIL_S',
                           'built for gcov, unoptimised')
    serial = rig.board.transport.serial
    # each read within its own span: one waits on the lock while the pace runs a burst
    a0, v0, w0 = time.monotonic(), serial.virtual_seconds(), time.monotonic()
    limb = native.limb_for(native.NATIVE_URL)
    time.sleep(WINDOW_S)                       # the pace alone: one slower than the wall falls behind it
    trail = [limb.trailing()]                  # a read runs the boards on to the wall: the pace's own trail apart
    while time.monotonic() < w0 + 2.0 * WINDOW_S:
        time.sleep(PACE_READ_S)
        trail.append(limb.trailing())
    a1, v1, w1 = time.monotonic(), serial.virtual_seconds(), time.monotonic()
    report.check('the board\'s clock keeps the wall\'s, within TRAIL_S',
                 a1 - w0 - native.TRAIL_S <= v1 - v0 <= w1 - a0 + native.TRAIL_S,
                 '%.4f virtual s in %.4f to %.4f wall s' % (v1 - v0, a1 - w0, w1 - a0))
    # The pace's typical trail where the host let it run, the least of its batches' medians: the whole's said, never
    # judged.
    least = typical(trail, PACE_BATCH)
    report.check('and the pace holds it there between reads: its typical trail within TRAIL_S',
                 least <= native.TRAIL_S,
                 '%.4f s the least of %d batches of %d reads, the whole %.4f, its least percent %.4f, the most %.3f'
                 % (least, max(1, len(trail) // PACE_BATCH), PACE_BATCH, statistics.median(trail),
                    sorted(trail)[len(trail) // 100], max(trail)))


def test_the_demo_motor_turns_in_real_time(report, rig):
    b = rig.board
    step = turn_motor(rig, rig.origin)
    if step is None:
        report.check('the demo drives native://', False, 'it took the board for a real one')
        return
    try:
        b.transport.sleep(WINDOW_S / 2)
        step()
        # each count read within its ask's span (a three-core Mac's took tens of ms)
        a0, g0, w0 = time.monotonic(), b.gate_drivers.state(), time.monotonic()
        b.transport.sleep(WINDOW_S)
        step()
        a1, g1, w1 = time.monotonic(), b.gate_drivers.state(), time.monotonic()
        d = b.drive.state()
    finally:
        stop_motor(rig)
    report.check('the drive holds its vector on the injected triple',
                 d['mode'] == 'hold' and g1['sync_armed'] and d['owns_compares'],
                 'mode %s, sync %s' % (d['mode'], g1['sync_armed']))
    updates = g1['updates'] - g0['updates']
    bound = native.TRAIL_S + d['ts']
    report.check('a triple every period of the timer, a wall second\'s worth a wall second',
                 a1 - w0 - bound <= updates * d['ts'] <= w1 - a0 + bound,
                 '%d updates in %.4f to %.4f wall s, a period %.0f us' % (updates, a1 - w0, w1 - a0, d['ts'] * 1e6))
    report.check('and none overran', g1['overruns'] == 0, '%d overruns' % g1['overruns'])


def test_the_parts_answer(report, rig):
    """The A1335 on the shaft the plant turned, then where a script puts it, and the BNO085's
    product id and a reading a SIL pipes, each to a count."""
    b, limb = rig.board, native.limb_for(rig.port)
    b.afe.on()
    try:
        b.transport.sleep(0.05)
        # Read between two looks at the shaft: the bench's flywheel coasts on after a drive. What
        # the loop saw was taken up to STALE_READS + 1 reads before it is asked: the board runs
        # that long past the first look, so the reading follows it.
        with limb.lock:
            before = limb.boards[0].lib.native_shaft_degrees() % 360.0
        b.transport.sleep((STALE_READS + 1) / IDLE_HZ)
        read = b.angle.state().get('degrees')
        with limb.lock:
            shaft = limb.boards[0].lib.native_shaft_degrees() % 360.0
        limb.angle(1, 250.0)
        b.transport.sleep(0.05)
        state = b.angle.state()
        degrees = state.get('degrees')
        with b.imu.configuring():
            ident = b.imu.product_id()
        limb.imu(1, [0.0, 0.0, 3.5] + [0.0] * 9 + [1.0])
        b.imu.configure({ACCELEROMETER: 20000})
        b.transport.sleep(0.2)
        accel = (b.imu.state().get('accelerometer') or {}).get('value') or {}
    finally:
        b.afe.off()
    span = (shaft - before + 180.0) % 360.0 - 180.0
    into = (read - before + 180.0) % 360.0 - 180.0 if read is not None else math.inf
    report.check('the A1335 reads the shaft the plant turned, to a count',
                 min(0.0, span) - ANGLE_COUNT <= into <= max(0.0, span) + ANGLE_COUNT,
                 '%s read, the shaft %.3f to %.3f' % (read, before, shaft))
    report.check('and the angle put, to a count',
                 degrees is not None and abs(degrees - 250.0) <= ANGLE_COUNT, str(degrees))
    report.check('every reply\'s CRC its data\'s (MINOR 28)',
                 state.get('updates') and state.get('crc_errors') == 0,
                 '%s errors in %s' % (state.get('crc_errors'), state.get('updates')))
    report.check('the BNO085 answers its product id', bool(ident.get('sw_version')), str(ident))
    report.check('and reads what is piped, to a count',
                 abs(accel.get('z', 0.0) - 3.5) <= ACCEL_COUNT, str(accel))


def test_the_thermometers_read_the_world(report, rig):
    """The NTC, the MCU's die and the A1335's, a sample a thermal second with the rail held,
    each between two looks at the world's two thermal seconds apart, within what it resolves."""
    b, limb = rig.board, native.limb_for(rig.port)
    b.afe.on()
    b.thermal.configure(sample_every_s=1.0)
    try:
        b.transport.sleep(3.0)
        with limb.lock:
            before = limb.boards[0].temperatures()
        b.transport.sleep(2.0 / HASTE)
        got = b.thermal.state()
        with limb.lock:
            after = limb.boards[0].temperatures()
    finally:
        b.thermal.configure(sample_every_s=30.0)
        b.afe.off()
    for index, name in enumerate(('ntc', 'mcu', 'afe')):
        low = min(before[index], after[index]) - THERMOMETER_K[name]
        high = max(before[index], after[index]) + THERMOMETER_K[name]
        report.check('the board\'s %s reads the world\'s, within what it resolves' % name,
                     got.get(name) is not None and low <= got[name] <= high,
                     '%s read, the world %.3f to %.3f' % (got.get(name), before[index],
                                                          after[index]))


def test_the_current_is_the_worlds(report, rig):
    """A held vector over a second: the world's three mean squares are 1.5 |i|^2 of what the
    drive regulates - the phases spanned and zeroed on the world's front end
    (Coaxial63100._in_its_world) - and the observer's legs the world's."""
    b, limb = rig.board, native.limb_for(rig.port)
    step = turn_motor(rig, rig.origin, HELD_A)
    if step is None:
        report.check('the demo drives native://', False, 'it took the board for a real one')
        return
    regulated = []
    try:
        step()
        b.transport.sleep(0.5)
        with limb.lock:
            limb.boards[0].squares()                  # the window opens
        for _ in range(10):
            d = b.drive.state()
            regulated.append(1.5 * (d['id'] ** 2 + d['iq'] ** 2))
            b.transport.sleep(0.1)
        with limb.lock:
            world = sum(limb.boards[0].squares())
            truth = dict(zip(NODES, limb.boards[0].nodes()))
        seen = b.thermal.state()['nodes']
    finally:
        stop_motor(rig)
    mean = sum(regulated) / len(regulated)
    report.check('the world carries the current the drive regulates, its mean squares 1.5 '
                 '|i|^2 within SQUARE_SHARE',
                 abs(world - mean) <= SQUARE_SHARE * mean,
                 '%.1f A^2 in the world, %.1f regulated' % (world, mean))
    apart = max(abs(seen[leg] - truth[leg]) for leg in NODES[:3])
    report.check('and the observer\'s legs are the world\'s, within LEG_K', apart <= LEG_K,
                 'observer %s, world %s' % (
                     ['%.1f' % seen[leg] for leg in NODES[:3]],
                     ['%.1f' % truth[leg] for leg in NODES[:3]]))


def shaft_rpm(limb):
    """The world's shaft under the limb's first board, rpm."""
    out = (ctypes.c_float * 3)()
    with limb.lock:
        limb.world.lib.emu_plant_state(0, out)
    return out[1] * 60.0 / (2.0 * math.pi)


def test_the_drive_lets_the_rotor_go(report, rig):
    """Sensorless up on commissioning's gains, the stage armed on the pilot, then the drive off
    with the stage still armed: the bridge open, no current in the world, the flywheel turning
    on. Let go on a zero triple the three low sides shorted it - 31 A rms, 865 rpm to rest in a
    second, and from 1 979 rpm the short's first peak tripped the drive."""
    b, limb = rig.board, native.limb_for(rig.port)
    b.afe.on()
    try:
        rig.pilot(PILOT_VOLTS)
        b.transport.sleep(STO_SETTLE_S)
        b.gate_drivers.clear()
        rig.gates.on()
        Commissioning(rig).gains()
        rig.drive.write(id_ref=0.0, iq_ref=5.0)
        rig.drive.on('sensorless')
        b.transport.sleep(2.0)
        was = shaft_rpm(limb)
        rig.drive.off()
        b.transport.sleep(0.05)                   # the current out through the diodes
        with limb.lock:
            limb.boards[0].squares()              # the window opens
        b.transport.sleep(0.3)
        with limb.lock:
            left = max(limb.boards[0].squares())
        now, state = shaft_rpm(limb), b.drive.state()
        armed = b.gate_drivers.state()['pwm_enabled']
    finally:
        stop_motor(rig)                           # the sync too: the next analog read's
        b.afe.off()
    # Shorted, 230 rpm would fall to ~47 in the 0.35 s: tau J R / (1.5 p^2 lambda^2), 0.22 s.
    report.check('the drive off on an armed stage: no current, the flywheel turning on',
                 armed and state['fault'] is None and left < 0.01 and abs(was) > 100.0
                 and now / was > 0.95,
                 '%.0f -> %.0f rpm in 0.35 s, %.3f A rms, stage %s, fault %s'
                 % (was, now, math.sqrt(left), 'armed' if armed else 'down', state['fault']))


def spanned(limbs):
    """{limb: (the wall's before, its clock, the wall's after)}: each limb's clock read within its own span of the
    wall's - five read in a row and the wall once after them, each read stood off it by the reads after it, each of
    which runs its limb's boards on to the wall first and waits on its lock while the pace runs a burst."""
    return {k: (time.monotonic(), limb.seconds(), time.monotonic()) for k, limb in limbs.items()}


def test_the_body_keeps_the_wall(report):
    """The humanoid's twenty boards on five buses, every drive holding: each limb's clock on
    the wall's, each board a triple every period."""
    nodes = discover(port=BODY, execution_mode=EMULATED, units=range(1, 5))
    try:
        report.check('the humanoid\'s twenty boards answer on five buses', len(nodes) == 20,
                     '%d nodes' % len(nodes))
        steps = [turn_motor(n.rig, n.rig.origin) for n in nodes]
        limbs = native.limb_for(BODY) and native.LIMBS[BODY]
        try:
            u0 = [n.rig.board.gate_drivers.state()['updates'] for n in nodes]
            v0 = spanned(limbs)
            time.sleep(WINDOW_S)
            v1 = spanned(limbs)
            g1 = [n.rig.board.gate_drivers.state() for n in nodes]
            ts = nodes[0].rig.board.drive.state()['ts']
            for step in steps:
                if step is not None:
                    step()
        finally:
            for n in nodes:
                stop_motor(n.rig)
        # (its clock's seconds, the wall's least and most between its two reads)
        off = {k: (v1[k][1] - v0[k][1], v1[k][0] - v0[k][2], v1[k][2] - v0[k][0]) for k in v1}
        if GCOV:
            report.skip('each limb\'s clock keeps the wall\'s, within TRAIL_S',
                        'built for gcov, unoptimised')
        else:
            report.check('each limb\'s clock keeps the wall\'s, within TRAIL_S',
                         all(lo - native.TRAIL_S <= v <= hi + native.TRAIL_S for v, lo, hi in off.values()),
                         ' '.join('%s %.4f in %.4f to %.4f' % (k, *off[k]) for k in sorted(off)))
        short = [(n.name, g['updates'] - u) for n, g, u in zip(nodes, g1, u0)
                 if (g['updates'] - u) * ts < WINDOW_S - native.TRAIL_S or g['overruns']]
        report.check('every board a triple every period, none overrun', not short, str(short[:4]))
    finally:
        for n in nodes:
            n.close()


def test_the_sto_chain_follows_the_pilot(report, rig):
    """The master's pilot on the bus and the AFE up: the chain releases - PE15 high, Clevel
    and Cinj over the interlock's, +15V7 over the drivers' UVLO - and the break latch clears;
    the pilot gone, PE15 falls and BIF latches; back, the stage arms on the interlock with
    neither bypass, and the pilot gone again drops MOE through the break."""
    b = rig.board
    b.afe.on()
    try:
        b.transport.sleep(STO_SETTLE_S)
        b.gate_drivers.clear()
        up = sto_seen(b)
        rig.pilot(0.0)
        b.transport.sleep(STO_SETTLE_S)
        down = sto_seen(b)
        rig.pilot(PILOT_VOLTS)
        b.transport.sleep(STO_SETTLE_S)
        rig.gates.on()
        armed = b.gate_drivers.state()
        rig.pilot(0.0)
        b.transport.sleep(STO_SETTLE_S)
        broken = b.gate_drivers.state()
    finally:
        rig.pilot(PILOT_VOLTS)
        rig.gates.off()
        b.afe.off()
    report.check('released on the pilot: PE15 high, the latch cleared, the pins over the interlock',
                 up['pe15'] and not up['fault'] and up['Clevel'] >= 2.0 and up['Cinj'] >= 3.0
                 and up['vgate'] >= GATE_UVLO_V,
                 'Cinj %.2f, Clevel %.2f V, +15V7 %.1f V' % (up['Cinj'], up['Clevel'], up['vgate']))
    report.check('the pilot gone: PE15 low, BIF latched, +15V7 under UVLO',
                 not down['pe15'] and down['fault'] and down['vgate'] < GATE_UVLO_V,
                 'Cinj %.2f, Clevel %.2f V, +15V7 %.1f V' % (down['Cinj'], down['Clevel'],
                                                           down['vgate']))
    report.check('armed on the interlock with neither bypass, the break drops MOE',
                 armed['pwm_enabled'] and not armed['break_bypassed']
                 and not broken['pwm_enabled'] and broken['fault'],
                 'MOE %s then %s' % (armed['pwm_enabled'], broken['pwm_enabled']))


def alternated(b, periods):
    """(the gate drivers' state at the first read after an alternate of `periods` written, the board's seconds from
    before its write to after that read): its clock run on to the wall's at each look (`virtual_seconds`)."""
    serial = b.transport.serial
    before = serial.virtual_seconds()
    b.gate_drivers.write((200, 0, 0), then=(0, 200, 0), periods=periods)
    live = b.gate_drivers.state()
    return live, serial.virtual_seconds() - before


def test_an_alternate_counts_its_periods(report, rig):
    """Gate op 10 counted (MINOR 27): A one period and B the next, as many as asked, then every
    compare zero - board_pwm.c's own countdown under native's TIM1. The count's first read is judged where it came
    within the count on the board's clock: a write, an ask and a slice lost ran 500 out on a 3-core Mac."""
    b = rig.board
    b.afe.on()
    try:
        rig.pilot(PILOT_VOLTS)
        b.transport.sleep(STO_SETTLE_S)
        b.gate_drivers.clear()
        rig.gates.on()
        b.gate_drivers.clear()
        ts = b.drive.state()['ts']
        periods, end = ALTERNATE_PERIODS, time.monotonic() + bounded(ALTERNATE_S)
        live, took = alternated(b, periods)
        while took >= periods * ts and time.monotonic() < end:
            periods = math.ceil(ALTERNATE_ASKS * took / ts)
            live, took = alternated(b, periods)
        b.transport.sleep(periods * ts + took)
        done = b.gate_drivers.state()
    finally:
        rig.gates.off()
        b.afe.off()
    report.check('%d periods: A or B as the last update wrote, its count running, then all zero' % periods,
                 took < periods * ts
                 and tuple(live['duty']) in ((200, 0, 0), (0, 200, 0)) and 0 < live['periods_left'] <= periods
                 and tuple(done['duty']) == (0, 0, 0) and done['periods_left'] == 0,
                 '%s, %s left, read within %.4f board s of the write; then %s, %s left'
                 % (live['duty'], live['periods_left'], took, done['duty'], done['periods_left']))


def sto_seen(board):
    """PE15, BIF and the chain's three pins: Cinj and Clevel at the pin, +15V7 as the gate
    drivers' state reads it through the record's divider."""
    pins = {c['signal']: c['volts_at_pin'] for c in board.analog.read(samples=4)['channels']}
    state = board.gate_drivers.state()
    return {'pe15': board.analog.scan()['pe15'], 'fault': state['fault'],
            'Cinj': pins['Cinj'], 'Clevel': pins['Clevel'], 'vgate': state['vgate_mv'] / 1e3}


#: The rig's tests in their order; the thermometers last: their sample a thermal second winds
#: the observer's leg patches off the world's (the NTC anchor inverts a standing miss through
#: its lag at every sample, docs/TODO.md).
RIG = (test_it_stands_as_an_emulated_board, test_the_clock_keeps_the_wall,
       test_the_demo_motor_turns_in_real_time, test_the_parts_answer,
       test_the_current_is_the_worlds, test_the_drive_lets_the_rotor_go,
       test_the_sto_chain_follows_the_pilot, *RESTARTS, *FAULTS, *GUARDS, *AT_REST,
       test_an_alternate_counts_its_periods, test_a_page_drawing_leaves_the_board_its_time,
       test_the_board_is_told_green, test_a_port_that_answers_nothing_is_no_board, test_a_named_port_is_asked_alone,
       test_the_thermometers_read_the_world)

#: The suite's time, s: the rig's tests ran 20 s; the humanoid's fleet its own.
RIG_S, BODY_S = 120, 300


def main(argv=None):
    names = list(sys.argv[1:] if argv is None else argv)
    body = 'body' in names
    names = [name for name in names if name != 'body']
    report = Report()
    if find_cc() is None:
        print('no C compiler: the board layer cannot be built for this host')
        print('\n0 passed, 0 failed')
        return 0
    tests = pick(RIG, names) if names or not body else []
    watchdog((RIG_S if tests else 0) + (BODY_S if body else 0))
    if tests:
        rig = Coaxial63100(port='native://').open()
        try:
            for test in tests:
                print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
                test(report, rig)
        finally:
            rig.close()
    if body:
        print('\n-- the body keeps the wall --')
        test_the_body_keeps_the_wall(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
