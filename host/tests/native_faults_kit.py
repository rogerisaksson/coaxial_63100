"""Faults on `native://` for `test_native`: main() stalled, the A1335 unread, long frames, a lease out."""
import struct

from coaxial.comm import protocol
from coaxial.comm.hostclock import clock_of
from coaxial.devices import gates
from coaxial.model.inverter import FSW
from coaxial.node import arm_stage
from coaxial.simulated import sto
from machine.rig import rtu
from machine.rig.parts import PI
from tools.cores import native, sil_master

#: A stalled loop's holds, us: half the least burst a pass leaves (BURST_REARM), which every board's keepalive
#: outlasts; twice the most it leaves (BURST_EDGES), the chain's drop and the stalled chain's millisecond step inside.
KEPT_US = int(1e6 * sto.BURST_REARM / sto.BURST_HZ / 2)
LAPSED_US = int(1e6 * 2 * sto.BURST_EDGES / sto.BURST_HZ)

#: The board's loop on the angle: its rate, Hz, its regulator's gain, A/deg, and the most it asks, A - a setpoint a
#: half turn from the shaft asks the most; how long each stage of a check runs, s of the board's, and its echoes.
LOOP_HZ, LOOP_KP, LOOP_A = 1000, 0.01, 0.5
RUN_S, ECHOES = 0.05, 8

#: The lease the renewals' checks state, s of the board's - a host's thread withheld its core 165 ms on GitHub's
#: Mac, and a native board's clock runs on without it -, a renewal or a read every fifth of it, and the leases each
#: check runs: three, a renewal's last a lease past its first; a stage read past the default lease by one.
LEASE_S, EVERY_S, LEASES = 0.5, 0.1, 3
UNLEASED_S = gates.LEASE_S + 1.0


def _armed(rig):
    """The stage armed by the node's own arming (`arm_stage`: the pilot, a past drive's sync freed off the meter),
    the chain released and a latch an earlier check left cleared first."""
    b = rig.board
    b.afe.on()
    b.transport.sleep(sto.SETTLE_S)
    b.gate_drivers.clear()
    arm_stage(rig)
    return b.gate_drivers.state()


def _disarmed(rig):
    """The board's loop, drive, gates and front end off, as a check leaves them: the drive's sync freed off the meter
    too, or the next check's interlock reads a chain its channels cannot see."""
    b = rig.board
    b.ctrl.off()
    b.drive.off()
    rig.gates.off()
    b.gate_drivers.configure(sync=False)
    b.afe.off()


def test_a_stalled_loop_drops_the_stage(report, rig):
    """The stage armed on the pilot, main() held as a loop that stalls: a hold the keepalive's burst outlasts keeps
    MOE; one past the burst lets PA10 go quiet, Clevel falls, FAULTOUT with it, and the break drops MOE and latches
    BIF - the stage off by the chain alone, and held off once main() turns again: no pass renews a latch."""
    b, limb = rig.board, native.limb_for(rig.port)
    try:
        armed = _armed(rig)
        limb.boards[0].stall(KEPT_US)
        kept = b.gate_drivers.state()
        limb.boards[0].stall(LAPSED_US)
        lapsed = b.gate_drivers.state()
        b.transport.sleep(sto.SETTLE_S)
        after = b.gate_drivers.state()
    finally:
        _disarmed(rig)
    report.check('main() held under the keepalive burst keeps MOE',
                 armed['pwm_enabled'] and kept['pwm_enabled'] and not kept['fault'],
                 'held %.2f ms: MOE %s, BIF %s' % (KEPT_US / 1e3, kept['pwm_enabled'], kept['fault']))
    report.check('main() held past the burst: the break drops MOE, BIF latched, and the stage stays off',
                 not lapsed['pwm_enabled'] and lapsed['fault'] and not after['pwm_enabled'] and after['fault'],
                 'held %.2f ms: MOE %s, BIF %s; %.0f ms on MOE %s, BIF %s'
                 % (LAPSED_US / 1e3, lapsed['pwm_enabled'], lapsed['fault'], sto.SETTLE_S * 1e3,
                    after['pwm_enabled'], after['fault']))


def _closed(rig):
    """The board's loop closed on the A1335's angle, asking the drive's iq_ref, a setpoint a half turn off."""
    b = rig.board
    b.drive.on('sensorless')
    b.ctrl.off()
    b.ctrl.wire('angle', 'iq_ref', LOOP_HZ)
    b.ctrl.slot('regulator', PI(kp=LOOP_KP, ki=0.0, limit=LOOP_A))
    shaft = b.angle.state().get('degrees', 0.0)
    b.ctrl.write((shaft + 180.0) % 360.0)
    b.ctrl.on()
    b.transport.sleep(RUN_S)


def _seen(rig):
    """(the drive's iq_ref, A; the loop's ticks blind) as the board holds them."""
    b = rig.board
    return b.drive.setpoints()['iq_ref'], b.ctrl.state()['blind']


def test_a_blind_loop_asks_no_torque(report, rig):
    """The board's loop on the A1335's angle asking iq_ref, the stage armed: the host's hold stops the part's reads,
    and the loop, no reading newer than ANGLE_STALE_S, asks zero and counts its ticks blind - it stood its
    last ask, closed on a shaft no longer seen; resumed, it closes again."""
    b = rig.board
    try:
        _armed(rig)
        _closed(rig)
        closed = _seen(rig)
        b.angle.hold()
        b.transport.sleep(RUN_S)
        blind = _seen(rig)
        b.angle.resume()
        b.transport.sleep(RUN_S)
        back = _seen(rig)
    finally:
        _disarmed(rig)
    report.check('the A1335 held: the loop asks no torque and counts its ticks blind; resumed, it asks again',
                 abs(closed[0]) > 0.0 and blind[0] == 0.0 and blind[1] > closed[1]
                 and abs(back[0]) > 0.0 and back[1] - blind[1] < blind[1] - closed[1],
                 'iq_ref %.3f, %.3f, %.3f A; blind %d, %d, %d' % (closed[0], blind[0], back[0], closed[1],
                                                                 blind[1], back[1]))


def test_a_long_frame_leaves_the_loop_its_angle(report, rig):
    """The board's loop on the A1335's angle, the link's longest frames back to back: the part is read through
    them, and the loop sees no tick blind - a frame held the poll off and left the loop the angle of its start."""
    b = rig.board
    try:
        _armed(rig)
        _closed(rig)
        before = _seen(rig)
        for _ in range(ECHOES):
            b.link.echo(bytes(protocol.MAX_PAYLOAD))
        after = _seen(rig)
    finally:
        _disarmed(rig)
    report.check('the longest frames back to back leave the loop no tick blind',
                 after[1] == before[1] and abs(after[0]) > 0.0,
                 '%d echoes of %d bytes: blind %d then %d, iq_ref %.3f A'
                 % (ECHOES, protocol.MAX_PAYLOAD, before[1], after[1], after[0]))


def _read(rig):
    """A read of each kind a lease takes no motion from: the gate drivers', the drive's, the loop's, and the
    broker's keepalive - the version (`broker.tick`)."""
    b = rig.board
    b.gate_drivers.state()
    b.drive.state()
    b.ctrl.state()
    b.system.version()


def _spent(rig, span, step):
    """`step` every EVERY_S for `span` s of the board's; the gate drivers' state then."""
    clock = clock_of(rig)
    until = clock.now() + span
    while clock.now() < until:
        step()
        clock.sleep(EVERY_S)
    return rig.board.gate_drivers.state()


def test_a_stage_held_on_reads_lapses(report, rig):
    """The stage armed and then only read - its gate, its drive, its loop, the broker's keepalive - past the
    default lease: the board drops the session, MOE and the bypass with it, and holds `lapsed` through a motion
    write after; armed again, the lapse is forgotten."""
    b = rig.board
    try:
        armed = _armed(rig)
        lapsed = _spent(rig, UNLEASED_S, lambda: _read(rig))
        b.drive.write(id_ref=0.0)
        after = b.gate_drivers.state()
        again = _armed(rig)
    finally:
        _disarmed(rig)
    report.check('held on reads and the keepalive past the default lease, the session drops and stays lapsed',
                 armed['pwm_enabled'] and not lapsed['pwm_enabled'] and lapsed.get('lapsed') is True
                 and not lapsed['break_bypassed'] and not after['pwm_enabled'] and after.get('lapsed') is True,
                 '%.1f s of reads: MOE %s, lapsed %s; a write after: MOE %s, lapsed %s'
                 % (UNLEASED_S, lapsed['pwm_enabled'], lapsed.get('lapsed'), after['pwm_enabled'],
                    after.get('lapsed')))
    report.check('armed again, the lapse is forgotten', again['pwm_enabled'] and again.get('lapsed') is False,
                 'MOE %s, lapsed %s' % (again['pwm_enabled'], again.get('lapsed')))


def _joint(rig, address, words):
    """The joint's registers from `address` written (FC16) for this board: a motion write the onboard computer's."""
    data = struct.pack('>%di' % len(words), *words)
    rig.board.request(rtu.WRITE, struct.pack('>HHB', address, 2 * len(words), len(data)) + data)


def _turn(rig):
    """The board's turn round its limb (FC23): its own block written - nothing asked -, its state read back."""
    data = struct.pack('>5i', 0, 0, 0, 0, 0)
    rig.board.request(sil_master.READ_WRITE, struct.pack('>HHHHB', sil_master.STATE, sil_master.STATE_WORDS,
                                                         sil_master.TURN, len(data) // 2, len(data)) + data)


def _renewals(rig):
    """(name, a motion write taken) of every kind the lease renews on, the stage still and nothing driven."""
    b, g = rig.board, rig.board.gate_drivers
    return (('gate op 1 on', g.on), ('gate op 2 duty', lambda: g.write((0, 0, 0))),
            ('gate op 8 dutyq', lambda: g.write(fractions=(0.0, 0.0, 0.0))),
            ('gate op 10 alternate', lambda: g.write((0, 0, 0), then=(0, 0, 0))),
            ('drive op 1 mode', b.drive.off), ('drive op 2 setpoint', lambda: b.drive.write(id_ref=0.0)),
            ('drive op 4 theta', lambda: b.drive.set_theta(0.0)),
            ('ctrl op 3 rows', lambda: b.ctrl.rows([(0.0, 0.0)])), ('ctrl op 5 run', b.ctrl.off),
            ('the setpoint bank', lambda: _joint(rig, sil_master.SETPOINT, (0,))), ('the TURN block', lambda: _turn(rig)))


def _rows_played(rig):
    """The stage armed again under a lease of LEASE_S, the drive sampling and the loop asking it nothing - a gain
    of none -, one row of LEASES leases committed and the loop run: the gate drivers' state as the row plays, and
    once the row has played out."""
    b, g = rig.board, rig.board.gate_drivers
    _armed(rig)
    g.lease(LEASE_S)
    b.drive.on('sensorless')
    b.ctrl.wire('angle', 'iq_ref', LOOP_HZ)
    b.ctrl.slot('regulator', PI(kp=0.0, ki=0.0, limit=LOOP_A))
    b.ctrl.rows([(LEASES * LEASE_S, 0.0)])
    b.ctrl.on()
    return (_spent(rig, (LEASES - 0.5) * LEASE_S, lambda: None),
            _spent(rig, 2 * LEASE_S, lambda: None))


def test_a_stated_lease_lapses_on_reads_and_each_renewal_keeps_it(report, rig):
    """A lease of LEASE_S stated on the armed stage: reads alone - the keepalive's among them - let it lapse
    within the lease's time, not the default's; each kind of motion write keeps it three leases, alone; a counted
    hold, and committed rows the loop plays, keep it as long as they play; and stopped, the lease runs out."""
    b, g = rig.board, rig.board.gate_drivers
    kept = {}
    try:
        _armed(rig)
        g.lease(LEASE_S)
        read = _spent(rig, LEASES * LEASE_S, lambda: _read(rig))
        for name, renew in _renewals(rig):
            if not g.state()['pwm_enabled']:
                _armed(rig)
            g.lease(LEASE_S)
            done = _spent(rig, LEASES * LEASE_S, renew)
            kept[name] = done['pwm_enabled'] and done.get('lapsed') is False
        b.ctrl.drop()
        g.lease(LEASE_S)
        g.write((0, 0, 0), periods=int(LEASES * LEASE_S * FSW))
        held = _spent(rig, (LEASES - 0.5) * LEASE_S, lambda: None)
        ran = _spent(rig, 2 * LEASE_S, lambda: None)
        rowed, rowed_out = _rows_played(rig)
    finally:
        g.lease(gates.LEASE_S)
        _disarmed(rig)
    report.check('stated, the lease lapses on reads and the keepalive alone, the session dropped',
                 not read['pwm_enabled'] and read.get('lapsed') is True,
                 'lease %.2f s, %.2f s of reads: MOE %s, lapsed %s'
                 % (LEASE_S, LEASES * LEASE_S, read['pwm_enabled'], read.get('lapsed')))
    report.check('each motion write keeps the lease alone', all(kept.values()),
                 ', '.join('%s %s' % (name, 'kept' if ok else 'LAPSED') for name, ok in kept.items()))
    report.check('a counted hold keeps it while it plays; run out, the lease lapses',
                 held['pwm_enabled'] and held['periods_left'] > 0 and not ran['pwm_enabled']
                 and ran.get('lapsed') is True,
                 'playing: MOE %s, %s periods left; run out: MOE %s, lapsed %s'
                 % (held['pwm_enabled'], held['periods_left'], ran['pwm_enabled'], ran.get('lapsed')))
    report.check('committed rows keep it while the loop plays them; played out, the lease lapses',
                 rowed['pwm_enabled'] and not rowed_out['pwm_enabled'] and rowed_out.get('lapsed') is True,
                 'playing: MOE %s; played out: MOE %s, lapsed %s'
                 % (rowed['pwm_enabled'], rowed_out['pwm_enabled'], rowed_out.get('lapsed')))


TESTS = (test_a_stalled_loop_drops_the_stage, test_a_blind_loop_asks_no_torque,
         test_a_long_frame_leaves_the_loop_its_angle, test_a_stage_held_on_reads_lapses,
         test_a_stated_lease_lapses_on_reads_and_each_renewal_keeps_it)
