"""Faults on `native://` for `test_native`: main() stalled, the A1335 unread, a long frame."""
from coaxial.comm import protocol
from coaxial.node import arm_stage
from coaxial.simulated import sto
from machine.rig.parts import PI
from tools.cores import native

#: A stalled loop's holds, us: half the least burst a pass leaves (BURST_REARM), which every board's keepalive
#: outlasts; twice the most it leaves (BURST_EDGES), the chain's drop and the stalled chain's millisecond step inside.
KEPT_US = int(1e6 * sto.BURST_REARM / sto.BURST_HZ / 2)
LAPSED_US = int(1e6 * 2 * sto.BURST_EDGES / sto.BURST_HZ)

#: The board's loop on the angle: its rate, Hz, its regulator's gain, A/deg, and the most it asks, A - a setpoint a
#: half turn from the shaft asks the most; how long each stage of a check runs, s of the board's, and its echoes.
LOOP_HZ, LOOP_KP, LOOP_A = 1000, 0.01, 0.5
RUN_S, ECHOES = 0.05, 8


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


TESTS = (test_a_stalled_loop_drops_the_stage, test_a_blind_loop_asks_no_torque,
         test_a_long_frame_leaves_the_loop_its_angle)
