"""Gate-driver arming, dead time, headless views, virtual rotor, STO probe and session-close checks."""
import os
import sys
import time

from coaxial.devices.gates import GateStage
from coaxial.simulated import SimulatedSession
from coaxial.simulated.sto import PILOT_VOLTS
from machine.rig.modes import SIMULATED

REPO = os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))


def test_gate_driver_arming(report):
    """Arming a power stage is asked for by name, or it does not happen."""
    from coaxial import Coaxial63100
    from coaxial.errors import RigError

    # power_afe passed, not inherited: the interlock refusal under test reports
    # the volts it read, and with the rail down it refuses for the rail instead
    # and never reads them.
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    try:
        report.check('nothing is armed on the way in',
                     rig.gates.is_on() is False, rig.gates.is_on())

        try:
            rig.write(analog={'Phase U': 0.25})
            refused = None
        except RigError as exc:
            refused = str(exc)
        report.check('a duty write is refused while the gate drivers are not armed '
                     '- writing a level must not be what arms a power stage',
                     refused is not None, refused)
        report.check('and the refusal names the call that would arm it, '
                     'rather than leaving the caller to guess',
                     refused and 'gates.on()' in refused, refused)

        # The schematic wants the charge pump up and the level detector tripped
        # first: the master's pilot gone, the chain is down.
        rig.pilot(0.0)
        time.sleep(0.01)
        try:
            rig.gates.on(bypass_sto=True)
            held = None
        except RigError as exc:
            held = str(exc)
        report.check('the interlock refuses while the charge pump is down',
                     held is not None, held)
        report.check('and the refusal carries the volts it read, not just '
                     'the fact that it refused',
                     held and 'Cinj' in held and 'V' in held, held)
        rig.pilot(PILOT_VOLTS)
        time.sleep(0.01)
        rig.gates.on(bypass_sto=True)
        report.check('the pilot back, the interlock passes and the stage arms',
                     rig.gates.is_on(), rig.gates.interlock())
        rig.gates.off()

        rig.gates.on(bypass_sto=True, ignore_interlock=True)
        report.check('after gates.on(), MOE is set', rig.gates.is_on(), True)
        report.check('and the same write goes through',
                     rig.write(analog={'Phase U': 0.25})['Phase U'] > 0,
                     rig.board.gate_drivers.state()['duty'])

        # The counted hold, MINOR 8: the virtual interrupt zeroes the compares
        # when the count runs out, and state() is where that is seen - 250
        # periods is 5 ms at the stand-in's 50 kHz.
        gd = rig.board.gate_drivers
        gd.write((100, 0, 0), periods=250)
        live = gd.state()
        report.check('a counted duty holds and reports its count',
                     live['duty'][0] == 100 and live['periods_left'] > 0,
                     '%s left %s' % (live['duty'], live['periods_left']))
        time.sleep(0.02)
        done = gd.state()
        report.check('and the compares are zero when the count runs out',
                     done['duty'] == (0, 0, 0) and done['periods_left'] == 0,
                     '%s left %s' % (done['duty'], done['periods_left']))
        gd.write((0, 0, 0))

        rig.gates.off()
        report.check('gates.off() clears it again',
                     rig.gates.is_on() is False, rig.gates.is_on())

        # The check reads BDTR every time rather than trusting one reading: a
        # .ioc regeneration and a CubeMX mode name bound to the wrong channel
        # have both moved TIM1 in this repository without saying so.
        state = dict(rig.board.gate_drivers.state(), deadtime=0)
        setattr(rig.board.gate_drivers, 'state', lambda: state)
        try:
            rig.gates.on(ignore_interlock=True)
            stopped = None
        except RigError as exc:
            stopped = str(exc)
        report.check('a gate driver stage reporting no dead time will not arm',
                     stopped is not None, stopped)
        report.check('and the refusal says what to look at',
                     stopped and 'DTG' in stopped and '.ioc' in stopped,
                     stopped)
        report.check('the dead time is checked before the interlock, because '
                     'no interlock makes a gate driver stage with none safe to arm',
                     'DTG' in (stopped or ''), None)
    finally:
        rig.close()


#: High side and low side of each leg, which must never be on together.
PAIRS = (('UH', 'UL'), ('VH', 'VL'), ('WH', 'WL'))


def test_gate_snapshot(report):
    """The six gate signals, and the one state they must never show."""
    from terminal.views import show_gate_drivers

    session = SimulatedSession()
    gate_drivers = session.board.gate_drivers

    state = gate_drivers.state()
    report.check('every gate is named, low side and high side per leg',
                 set(state['pins']) == {'UL', 'UH', 'VL', 'VH', 'WL', 'WH'},
                 sorted(state['pins']))
    report.check('and the counter is reported beside them, so a reader knows '
                 'where in the period the snapshot landed',
                 0 <= state['pins_at'] < state['period'], state['pins_at'])

    report.check('with the outputs disabled every gate is low - both FETs '
                 'of every leg off, which is what MOE clear means',
                 not any(state['pins'].values()), state['pins'])

    gate_drivers.configure(bypass_break=True)
    gate_drivers.on()
    gate_drivers.write((0, 0, 0))
    seen = [gate_drivers.state()['pins'] for _ in range(40)]
    report.check('armed at zero duty, the low sides carry it',
                 all(p['UL'] and not p['UH'] for p in seen), seen[0])

    period = gate_drivers.state()['period']
    gate_drivers.write((period // 2, period // 2, period // 2))
    seen = [gate_drivers.state()['pins'] for _ in range(60)]
    report.check('at half duty both halves of the period show up',
                 any(p['UH'] for p in seen) and any(p['UL'] for p in seen),
                 [sum(p['UH'] for p in seen), sum(p['UL'] for p in seen)])
    conducting = [p for p in seen
                  if any(p[h] and p[l] for h, l in PAIRS)]
    report.check('and no sample ever has both FETs of a leg on',
                 not conducting, 'checked %d samples' % len(seen))

    drawn = '\n'.join(show_gate_drivers.gate_rows(gate_drivers.state(), 100))
    report.check('the view draws one row per leg', drawn.count('phase') == 3,
                 drawn.splitlines()[0])
    both_on = dict(gate_drivers.state())
    both_on['pins'] = dict(both_on['pins'], UH=True, UL=True)
    report.check('and says so in words when a leg shows both on, rather '
                 'than leaving it to be spotted in a row of ones',
                 'BOTH ON' in '\n'.join(show_gate_drivers.gate_rows(both_on, 100)),
                 None)
    gate_drivers.off()
    gate_drivers.configure(bypass_break=False)


def test_dead_time(report):
    """Settable, floored at 20 ns, and skewable - all refused in words."""
    from coaxial import Coaxial63100
    from coaxial.errors import RigError

    # power_afe passed, not inherited: the interlock refusal under test reports
    # the volts it read, and with the rail down it refuses for the rail instead
    # and never reads them.
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    try:
        gates = rig.board.gate_drivers
        at_rest = gates.dead_time()
        report.check('it reads a dead time, a skew and the floor',
                     set(at_rest) == {'nanoseconds', 'skew', 'floor'},
                     at_rest)

        low = gates.configure(dead_time_ns=1)['dead_time']
        report.check('asking for less than the floor gets the floor, not a '
                     'refusal - a bridge still switches, just not that fast',
                     low['nanoseconds'] > 0
                     and low['nanoseconds'] <= at_rest['nanoseconds'],
                     low['nanoseconds'])

        wide = gates.configure(dead_time_ns=200)['dead_time']
        report.check('a bigger ask lands on a bigger DTG count',
                     wide['nanoseconds'] > low['nanoseconds'],
                     '%d -> %d ns' % (low['nanoseconds'], wide['nanoseconds']))

        skewed = gates.configure(dead_time_ns=200, skew=8)['dead_time']
        report.check('the skew is carried and reported back',
                     skewed['skew'] == 8, skewed['skew'])
        report.check('and the dead time it was set against is unchanged - '
                     'the pair still averages what was asked for',
                     skewed['nanoseconds'] == wide['nanoseconds'],
                     skewed['nanoseconds'])

        gates.configure(dead_time_ns=21)
        try:
            gates.configure(dead_time_ns=21, skew=40)
            refused = None
        except RigError as exc:
            refused = str(exc)
        report.check('a skew that would take either half under the floor is '
                     'refused', refused is not None, refused)
        report.check('and the refusal says what to do about it',
                     refused and 'raise the dead time' in refused, refused)
    finally:
        rig.close()


#: Every live view, run headless against the stand-in. The flag exists on
#: all of them so a frame count can end one.
VIEWS = ('show_angle', 'show_capture', 'show_desk', 'show_gate_drivers',
         'show_orientation', 'show_thermal_observer', 'show_rotor_observer')


def test_views(report):
    """Each view draws three frames against the stand-in without raising."""
    import subprocess

    views = os.path.join(REPO, 'host', 'terminal', 'views')
    for view in VIEWS:
        done = subprocess.run(
            [sys.executable, os.path.join(views, view + '.py'),
             '--simulated', '--frames', '3'],
            capture_output=True, text=True, timeout=120,
            stdin=subprocess.DEVNULL)
        tail = (done.stderr or done.stdout or '').strip().splitlines()
        report.check('%s draws simulated' % view,
                     done.returncode == 0, tail[-1] if tail else '')


def test_virtual_rotor(report):
    """The law turns its model's rotor, told its seconds (on the wall's, loaded, -9427 rad/s
    read): torque, the estimate's lag, a held vector."""
    from coaxial.simulated import SimulatedDrive

    still = SimulatedDrive()
    still.paced(0.02)
    still = still.model.read()
    report.check('a rotor nothing drives stands still',
                 still['theta'] == 0.0 and still['omega'] == 0.0, still)

    def spin(iq, l2, seconds=0.02):
        # The sensorless mode is the torque path: iq commutated on the rotor - from a frame
        # held onto it first, the law's estimate starting off it.
        drive = SimulatedDrive()
        drive.configure(source='model')
        drive.configure(drv_l2=l2)
        drive.write(id_ref=1.0, theta=0.0)
        drive.hold()
        drive.paced(seconds)
        drive.write(id_ref=0.0, iq_ref=iq)
        drive.on('sensorless')
        drive.paced(seconds)
        drive.model.read()
        drive.paced(seconds)
        return drive.model.read()

    fast = spin(2.0, 100.0)
    report.check('torque turns the virtual rotor', fast['omega'] > 100.0,
                 fast['omega'])
    report.check('and the estimate comes with it, the truth beside it',
                 abs(fast['error']) < 0.03 and fast['omega_hat'] > 100.0,
                 (fast['error'], fast['omega_hat']))

    # The estimate's lag under the same acceleration is alpha ts / l2: 0.007 rad at the
    # record's 100, 0.18 at 4 (0.001-0.008 and 0.13-0.14 here).
    loose = spin(2.0, 4.0)
    report.check('a looser PLL lags by its gain',
                 0.05 < abs(loose['error']) < 0.4, loose['error'])

    turning = SimulatedDrive()
    turning.configure(source='model')
    turning.write(id_ref=2.0, omega_target=300.0, accel=3000.0)
    turning.hold()
    turning.paced(0.15)
    report.check('a held vector turned takes the rotor with it',
                 turning.model.read()['omega'] > 100.0, turning.model.read()['omega'])
    turning.off()
    turning.model.reset()
    report.check('model.reset() puts the rotor back at rest',
                 abs(turning.model.read()['omega']) < 1.0,
                 turning.model.read()['omega'])


def test_sto_probe(report):
    """`tools/bench/sto_probe.py` reads the STO chain the way the bench day will:
    the interlock's two channels beside their want, the gate state's
    chain fields, the keepalive pulses a second - and judges nothing."""
    from tools.bench import sto_probe
    from coaxial import Coaxial63100
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    try:
        first = sto_probe.probe(rig)
        second = sto_probe.probe(rig, first)
    finally:
        rig.close()
    want = dict(GateStage.INTERLOCK)
    report.check("the probe reads Cinj and Clevel beside the interlock's want",
                 all(name in first['channels'] for name in ('Cinj', 'Clevel'))
                 and all(first['channels'][name][1] == want[name]
                         for name in ('Cinj', 'Clevel')),
                 first['channels'])
    report.check("and the pump's pulses a second come off the keepalive "
                 'count, absent on the first read and a number after',
                 first['pulses_per_s'] is None
                 and second['pulses_per_s'] is not None
                 and second['pulses_per_s'] > 0
                 and 'keepalive' in first['fields'],
                 second['pulses_per_s'])
    row = sto_probe.line(dict(second, t=1.0), first=True)
    report.check('the table names every column it prints',
                 'Cinj' in row and 'pulses/s' in row and 'pilot ok' in row
                 and row.count(chr(10)) == 1, row[:80])


def test_closing_leaves_another_session_armed(report):
    """A session that did not arm the stage must not disarm it on the way
    out.
    """
    from coaxial import Coaxial63100

    def rig_that_thinks(others):
        rig = Coaxial63100(execution_mode=SIMULATED, power_afe=False).open()
        rig._others_here = lambda: others
        return rig

    rig = rig_that_thinks(True)
    rig.gates.on(bypass_sto=True, ignore_interlock=True)
    report.check('a session that armed the stage says so',
                 rig.gates.armed_here is True)
    board = rig.board
    rig.close()
    report.check('and disarms it on the way out, peers or not',
                 board.gate_drivers.state()['pwm_enabled'] is False)

    # The one that matters: this session never armed anything.
    rig = rig_that_thinks(True)
    rig.gates.on(bypass_sto=True, ignore_interlock=True)
    board = rig.board
    rig.gates._armed_here = False          # as if a peer had armed it
    rig.close()
    report.check('a session that did NOT arm it leaves it alone '
                 'while another session is on the board',
                 board.gate_drivers.state()['pwm_enabled'] is True)

    # ...and the net still catches the last one out.
    rig = rig_that_thinks(False)
    rig.gates.on(bypass_sto=True, ignore_interlock=True)
    board = rig.board
    rig.gates._armed_here = False
    rig.close()
    report.check('the last session out disarms it even so',
                 board.gate_drivers.state()['pwm_enabled'] is False)


def _spent(gd, span, step, every):
    """`step` every `every` s for `span` s of the wall's; the stand-in's gate state then."""
    until = time.perf_counter() + span
    while time.perf_counter() < until:
        step()
        time.sleep(every)
    return gd.state()


def test_the_lease_holds_the_stage_to_motion(report):
    """The stand-in's lease, the board's twin (gate op 11): stated, reads alone let it lapse - MOE down, the bypass
    back, `lapsed` held through a write after -; each motion write keeps it, a duty, the drive's setpoint, the
    loop's rows; a counted hold, and committed rows the loop plays, keep it while they play; armed again, the lapse
    is forgotten."""
    from coaxial import Coaxial63100
    from coaxial.devices.gates import LEASE_S
    from coaxial.errors import RigError
    from machine.rig.parts import PI
    # The wall's lease, a write each tenth of it: a thread withheld its core 165 ms on GitHub's Mac.
    lease, every, leases = 0.5, 0.05, 3
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    gd, board = rig.board.gate_drivers, rig.board
    try:
        try:
            gd.lease(0)
            zero = None
        except RigError as exc:
            zero = str(exc)
        rig.gates.on(bypass_sto=True)
        gd.lease(lease)
        read = _spent(gd, leases * lease, gd.state, every)
        board.drive.write(id_ref=0.0)
        after = gd.state()
        kept = {}
        for name, renew in (('a duty', lambda: gd.write((0, 0, 0))),
                            ('the drive\'s setpoint', lambda: board.drive.write(id_ref=0.0)),
                            ('the loop\'s rows', lambda: board.ctrl.rows([(0.0, 0.0)]))):
            rig.gates.on(bypass_sto=True)
            gd.lease(lease)
            done = _spent(gd, leases * lease, renew, every)
            kept[name] = done['pwm_enabled'] and not done['lapsed']
        gd.lease(lease)
        gd.write((0, 0, 0), periods=int(leases * lease * gd.PWM_HZ))
        held = _spent(gd, (leases - 0.5) * lease, lambda: None, every)
        ran = _spent(gd, 2 * lease, lambda: None, every)
        rig.gates.on(bypass_sto=True)
        gd.lease(lease)
        board.ctrl.wire('angle', 'iq_ref', 1000)
        board.ctrl.slot('regulator', PI(kp=0.0, ki=0.0, limit=0.5))
        board.ctrl.drop()
        board.ctrl.rows([(leases * lease, 0.0)])
        gd.configure(sync=True)             # a row is played by the samples' ticks: none, and nothing plays to keep a lease
        board.ctrl.on()
        rowed = _spent(gd, (leases - 0.5) * lease, board.drive.state, every)
        rowed_out = _spent(gd, 2 * lease, board.drive.state, every)
        board.ctrl.off()
        rig.gates.on(bypass_sto=True)
        again = gd.state()
    finally:
        gd.lease(LEASE_S)
        rig.close()
    report.check('a lease of none is refused in words', zero is not None and 'lease' in zero, zero)
    report.check('stated, the lease lapses on reads alone: MOE down, the bypass back, lapsed through a write after',
                 not read['pwm_enabled'] and read['lapsed'] and not read['break_bypassed'] and after['lapsed'],
                 'MOE %s, bypassed %s, lapsed %s then %s' % (read['pwm_enabled'], read['break_bypassed'],
                                                            read['lapsed'], after['lapsed']))
    report.check('each motion write keeps the lease alone', all(kept.values()), kept)
    report.check('a counted hold keeps it while it plays; run out, the lease lapses; armed again, forgotten',
                 held['pwm_enabled'] and held['periods_left'] > 0 and not ran['pwm_enabled'] and ran['lapsed']
                 and again['pwm_enabled'] and not again['lapsed'],
                 'playing %s, %s left; run out %s, lapsed %s; again %s, lapsed %s'
                 % (held['pwm_enabled'], held['periods_left'], ran['pwm_enabled'], ran['lapsed'],
                    again['pwm_enabled'], again['lapsed']))
    report.check('committed rows keep it while the loop plays them, the drive only read; played out, it lapses',
                 rowed['pwm_enabled'] and not rowed['lapsed'] and not rowed_out['pwm_enabled'] and rowed_out['lapsed'],
                 'playing %s; played out %s, lapsed %s' % (rowed['pwm_enabled'], rowed_out['pwm_enabled'],
                                                          rowed_out['lapsed']))


def test_a_held_main_drops_the_stage(report):
    """The stand-in's stall, the board's twin (gate op 12): main() held under the keepalive's burst keeps MOE; past
    it the chain goes unpumped and the break drops MOE, BIF latched - with neither bypass. Each hold is the board's
    own time, told it (`Told`), no wall waited: judged on the wall, a starved processor's yield inside the 1 ms hold
    read as main() unpumped and dropped MOE."""
    from coaxial import Coaxial63100
    from coaxial.comm.hostclock import Told
    from coaxial.simulated import sto
    kept_ms = int(1e3 * sto.BURST_REARM / sto.BURST_HZ / 2)
    lapsed_ms = int(1e3 * 2 * sto.BURST_EDGES / sto.BURST_HZ) + 1
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    gd = rig.board.gate_drivers
    try:
        time.sleep(sto.SETTLE_S)
        gd.clear()
        rig.gates.on()
        rig.board.host_clock = Told(rig.board.drive.paced)
        gd.stall(kept_ms)
        kept = gd.state()
        gd.stall(lapsed_ms)
        dropped = gd.state()
    finally:
        rig.close()
    report.check('main() held under the burst keeps MOE; past it the break drops MOE and latches BIF',
                 kept['pwm_enabled'] and not kept['fault'] and not dropped['pwm_enabled'] and dropped['fault'],
                 '%d ms: MOE %s, BIF %s; %d ms: MOE %s, BIF %s' % (kept_ms, kept['pwm_enabled'], kept['fault'],
                                                                 lapsed_ms, dropped['pwm_enabled'], dropped['fault']))


def test_a_page_holding_its_duty_keeps_its_stage(report):
    """The gate drivers page's stage armed at zero duty on a stated lease, its duty asked again as `gates.hold_s`
    bounds it for the stand-in's answer in place (`show_gate_drivers._held`): four leases on, armed and not lapsed -
    asked once, it dropped at the first; asked no more, it lapses. Page and lease go by the board's own seconds, told
    it (`Told`), no wall waited: a runner that held the process past the lease's rest dropped the stage, armed in 9 of
    35 looks."""
    from coaxial import Coaxial63100
    from coaxial.comm.hostclock import Told
    from coaxial.devices import gates
    from terminal.views import show_gate_drivers as page
    lease_s, look_s, leases = 0.3, 0.02, 4
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    gd = rig.board.gate_drivers
    try:
        clock = rig.board.host_clock = Told(rig.board.drive.paced)
        rig.gates.on(bypass_sto=True, ignore_interlock=True)
        rig.gates.lease(lease_s)
        view, armed, until = {'duty': 0.0, 'asked_at': clock.at}, [], clock.at + leases * lease_s
        while clock.at < until:
            got = gd.state()
            page._held(rig, view, got, every_s=gates.hold_s(look_s, lease_s=lease_s, budget_s=0.0))
            armed.append(got['pwm_enabled'] and not got['lapsed'])
            clock.sleep(look_s)
        clock.sleep(2 * lease_s)
        left = gd.state()
    finally:
        rig.close()
    report.check('a page holding its duty keeps its stage four leases; left, the stage lapses',
                 len(armed) > 0 and all(armed) and not left['pwm_enabled'] and left['lapsed'],
                 'armed in %d of %d looks; left: MOE %s, lapsed %s' % (sum(armed), len(armed), left['pwm_enabled'],
                                                                        left['lapsed']))
