"""Faults injected on `native://` for `test_native`: main() stalled."""
from coaxial.simulated import sto
from tools.cores import native

#: A stalled loop's holds, us: half the least burst a pass leaves (BURST_REARM), which every board's keepalive
#: outlasts; twice the most it leaves (BURST_EDGES), the chain's drop and the stalled chain's millisecond step inside.
KEPT_US = int(1e6 * sto.BURST_REARM / sto.BURST_HZ / 2)
LAPSED_US = int(1e6 * 2 * sto.BURST_EDGES / sto.BURST_HZ)


def _armed(rig):
    """The stage armed on the pilot from rest, the chain released and its latch cleared."""
    b = rig.board
    b.afe.on()
    b.transport.sleep(sto.SETTLE_S)
    b.gate_drivers.clear()
    rig.gates.on()
    return b.gate_drivers.state()


def _disarmed(rig):
    """The board's loop, drive, gates and front end off, as a check leaves them."""
    b = rig.board
    b.ctrl.off()
    b.drive.off()
    rig.gates.off()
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


TESTS = (test_a_stalled_loop_drops_the_stage,)
