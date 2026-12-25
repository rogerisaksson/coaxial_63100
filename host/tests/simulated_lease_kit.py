"""The stand-in's lease on its board's own seconds, and its stage once off, for test_simulated."""
import time

from machine.rig.modes import SIMULATED

#: The lease stated, s, and the leases the wall, then the board, is let run.
LEASE_S, LEASES = 0.1, 3


def test_the_lease_counts_its_boards_own_seconds(report):
    """The stand-in's lease (gate op 11) on a board told its seconds (`hostclock.Told`): kept through leases of the wall's
    with none told it, lapsed once they are told - as a board counts its own milliseconds, whatever its host does."""
    from coaxial import Coaxial63100
    from coaxial.comm.hostclock import Told
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    gd = rig.board.gate_drivers
    try:
        rig.gates.on(bypass_sto=True)
        clock = rig.board.host_clock = Told(rig.board.drive.paced)
        gd.lease(LEASE_S)
        time.sleep(LEASES * LEASE_S)
        kept = gd.state()
        clock.sleep(LEASES * LEASE_S)
        out = gd.state()
    finally:
        rig.close()
    report.check("a lease counts the board's own seconds, not the wall's",
                 kept['pwm_enabled'] and not kept['lapsed'] and not out['pwm_enabled'] and out['lapsed'],
                 '%.1f s of the wall: MOE %s, lapsed %s; as long told: MOE %s, lapsed %s' % (
                     LEASES * LEASE_S, kept['pwm_enabled'], kept['lapsed'], out['pwm_enabled'], out['lapsed']))


def test_nothing_is_left_of_a_stage_once_it_is_off(report):
    """The native board's own checks (`stage_rest_kit`) of the stand-in, on a board told its seconds."""
    from coaxial import Coaxial63100
    from coaxial.comm.hostclock import Told
    from stage_rest_kit import TESTS
    rig = Coaxial63100(execution_mode=SIMULATED).open()
    rig.board.host_clock = Told(rig.board.drive.paced)
    try:
        for test in TESTS:
            test(report, rig)
    finally:
        rig.close()
