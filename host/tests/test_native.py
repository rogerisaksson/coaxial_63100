#!/usr/bin/env python3
"""The board layer's drive path on this host, in real time: `native://`.

    python -X utf8 tests/test_native.py                 # the rig's tests
    python -X utf8 tests/test_native.py sto current     # those
    python -X utf8 tests/test_native.py body            # the humanoid's fleet
"""
import ctypes
import math
import os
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
from coaxial.simulated.sto import PILOT_VOLTS
from terminal.ui.demo import stop_motor, turn_motor
from terminal.ui.screen import FEED_HZ
from tools.cores import native
from tools.cores.build import find_cc
from tools.dev.focus import pick
from tools.dev.job_limit import watchdog

WINDOW_S = 1.0
ANGLE_COUNT = 360.0 / 4096
ACCEL_COUNT = 1.0 / 256
THERMOMETER_K = {'ntc': 0.1, 'mcu': 0.2, 'afe': 0.2}
HELD_A = 10.0
SQUARE_SHARE = 0.03
LEG_K = 2.0
STO_SETTLE_S = 0.05
#: The alternate's least periods, and how many writes and asks of the host's they outlast.
ALTERNATE_PERIODS, ALTERNATE_ASKS = 500, 4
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
    v0, w0 = serial.virtual_seconds(), time.monotonic()
    time.sleep(WINDOW_S)
    v1, w1 = serial.virtual_seconds(), time.monotonic()
    report.check('the board\'s clock keeps the wall\'s, within TRAIL_S',
                 abs((v1 - v0) - (w1 - w0)) <= native.TRAIL_S,
                 '%.4f virtual s in %.4f wall s' % (v1 - v0, w1 - w0))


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


def test_a_page_drawing_leaves_the_board_its_time(report, _rig):
    """The attitude page on native:// for 80 frames, the board beside its drawing and the front
    page's link probe beside the page, as the terminal runs them in one process: the board
    keeps the wall's time and the page's feed reads the BNO085 on. A ctypes call a millisecond
    of the board's time, each waiting on the drawing for the interpreter, held the board to
    21 % of real time: 3 reads in 80 frames, the attitude frozen; the probe's session and the
    page's took each other's replies, and it stood 5 s at a time."""
    import threading
    from terminal import menu_link
    from terminal.views import show_orientation as view
    from tools.render import page

    port = 'native://?world=none&page=attitude'
    # The front page's watcher, asking every 0.5 s rather than 30, its first answer in before
    # the page opens - as the terminal has it by the time a page is picked.
    was, menu_link.PROBE_EVERY = menu_link.PROBE_EVERY, 0.5
    menu_link.BROKER.pop('identity', None)
    threading.Thread(target=menu_link.watch_link, args=(port,), daemon=True).start()
    began = time.monotonic()
    while menu_link.BROKER.get('identity') is None and time.monotonic() - began < 30.0:
        time.sleep(0.1)
    drawn, clock, real = [], [], view.boxes

    def boxes(part, pid, record, q, rate):
        drawn.append((time.monotonic(), tuple(round(x, 4) for x in q)))
        clock.append((time.monotonic(), native.limb_for(port).seconds()))
        return real(part, pid, record, q, rate)

    view.boxes = boxes
    try:
        page.frame('orientation', 150, 44, frames=80, port=port)
    finally:
        view.boxes = real
        menu_link.PROBE_EVERY = was
    (w0, b0), (w1, b1) = clock[0], clock[-1]
    share = (b1 - b0) / max(1e-9, w1 - w0)
    report.check('a page drawing beside it, the board keeps the wall\'s time: 90 % or more',
                 share >= 0.9, '%.2f board s in %.2f wall s' % (b1 - b0, w1 - w0))
    # A freeze is an attitude drawn on while the part moves: the longest it stood, wall s. Not
    # a count a frame - on CI's two batons, beside the other suites, the feed read slower and
    # 8 attitudes in 80 frames moved throughout (b75844a); frozen, 3 stood 5 s.
    changes = [t for (t, q), (_, was) in zip(drawn[1:], drawn) if q != was]
    marks = [drawn[0][0]] + changes + [drawn[-1][0]]
    stood = max(b - a for a, b in zip(marks, marks[1:]))
    said = ('%d attitudes in %d frames over %.1f s, the longest standing %.2f s'
            % (len({q for _, q in drawn}), len(drawn), drawn[-1][0] - drawn[0][0], stood))
    # Judged where the host let the page draw a third of its feed's reads: squeezed to two
    # cores beside four busy loops it drew 80 frames in 31 s, reading slower with them - 1.86 s
    # standing, the board at 100 % - and CI's runner stood it 4.7-6.1 s (78a1038). Both
    # freezes drew at the full rate standing still.
    if (len(drawn) - 1) / max(1e-9, drawn[-1][0] - drawn[0][0]) < FEED_HZ / 3.0:
        report.skip('the page\'s attitude moving with the part',
                    'the host held the page under a third of its feed\'s rate: ' + said)
    elif (os.cpu_count() or 1) <= 4:
        # The page draws on a crew of processes, one a core: on CI's four the feed stood 4.5 s
        # at 9 frames a second, the host itself alone on the relay (e5ca56d).
        report.skip('the page\'s attitude moving with the part',
                    '%d cores, all the page\'s crew\'s: %s' % (os.cpu_count() or 1, said))
    else:
        report.check('and the page\'s attitude moves with the part: none stands 2 s',
                     stood < 2.0, said)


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
            v0, w0 = {k: limb.seconds() for k, limb in limbs.items()}, time.monotonic()
            time.sleep(WINDOW_S)
            v1, w1 = {k: limb.seconds() for k, limb in limbs.items()}, time.monotonic()
            g1 = [n.rig.board.gate_drivers.state() for n in nodes]
            ts = nodes[0].rig.board.drive.state()['ts']
            for step in steps:
                if step is not None:
                    step()
        finally:
            for n in nodes:
                stop_motor(n.rig)
        off = {k: (v1[k] - v0[k]) - (w1 - w0) for k in v1}
        if GCOV:
            report.skip('each limb\'s clock keeps the wall\'s, within TRAIL_S',
                        'built for gcov, unoptimised')
        else:
            report.check('each limb\'s clock keeps the wall\'s, within TRAIL_S',
                         all(abs(e) <= native.TRAIL_S for e in off.values()),
                         ' '.join('%s %+.4f' % kv for kv in sorted(off.items())))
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


def test_an_alternate_counts_its_periods(report, rig):
    """Gate op 10 counted (MINOR 27): A one period and B the next, as many as asked, then every
    compare zero - board_pwm.c's own countdown under native's TIM1."""
    b = rig.board
    b.afe.on()
    try:
        rig.pilot(PILOT_VOLTS)
        b.transport.sleep(STO_SETTLE_S)
        b.gate_drivers.clear()
        rig.gates.on()
        # a write, an ask, a slice lost (TRAIL_S): 500 ran out on a 3-core Mac
        began = time.monotonic()
        b.gate_drivers.clear()
        ts = b.drive.state()['ts']
        asked = time.monotonic() - began
        periods = max(ALTERNATE_PERIODS, math.ceil((ALTERNATE_ASKS * asked + native.TRAIL_S) / ts))
        b.gate_drivers.write((200, 0, 0), then=(0, 200, 0), periods=periods)
        live = b.gate_drivers.state()
        b.transport.sleep(periods * ts + ALTERNATE_ASKS * asked)
        done = b.gate_drivers.state()
    finally:
        rig.gates.off()
        b.afe.off()
    report.check('%d periods: A or B as the last update wrote, its count running, then all zero' % periods,
                 tuple(live['duty']) in ((200, 0, 0), (0, 200, 0)) and 0 < live['periods_left'] <= periods
                 and tuple(done['duty']) == (0, 0, 0) and done['periods_left'] == 0,
                 '%s, %s left; then %s, %s left' % (live['duty'], live['periods_left'],
                                                    done['duty'], done['periods_left']))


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
       test_the_sto_chain_follows_the_pilot, test_an_alternate_counts_its_periods,
       test_a_page_drawing_leaves_the_board_its_time,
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
