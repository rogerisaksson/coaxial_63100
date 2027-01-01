"""Every craft's rotor from rest to its idle on its stand-in board: an even run up, no jerk."""
import importlib

#: The crafts that fly.
KINDS = ('quad', 'heliquad', 'helicopter', 'heli700', 'ornithopter', 'aerobat')
#: How long a start may take, s; how long it is watched at its idle, s; how far its speed may fall back, a share of that; what may brake it, A.
LONGEST_S, WATCHED_S, FALLS, BRAKES_A = 4.0, 1.0, 0.02, 1.0


def _started(kind):
    """(how far a start's speed falls back, a share of its idle; its loop's least and most A; how long it took, s)."""
    from coaxial import Coaxial63100
    from machine.aircraft import pull
    from machine.rig.modes import SIMULATED
    from terminal.views.quad import drives, flight
    craft = importlib.import_module('machine.aircraft.%s' % kind)
    rig = Coaxial63100(execution_mode=SIMULATED).open()
    try:
        rotor = importlib.import_module('terminal.views.%s.flight' % kind).arm(rig)
        drives.put(rotor)
        top, back, amps, t, took = 0.0, 0.0, [0.0], 0.0, LONGEST_S
        while t < min(took, LONGEST_S) + WATCHED_S:
            drives.spooled(rotor, pull.FULL_VOLTS, flight.TICK_S, craft.IDLE_RAD_S)
            t, top = t + flight.TICK_S, max(top, rotor['w'])
            back = max(back, top - rotor['w'])
            amps.append(rotor['iq'])
            took = min(took, t) if rotor['run'] == drives.DRIVEN else took
        return back / craft.IDLE_RAD_S, min(amps), max(amps), took
    finally:
        rig.board.drive.off()
        rig.gates.off()
        rig.close()


def test_every_craft_starts_evenly(report):
    """A start's speed never falls back as the loop takes the rotor over, and no current flows past the start's own."""
    from terminal.views.quad import drives
    for kind in KINDS:
        back, least, most, took = _started(kind)
        report.check("the %s's rotor is run up evenly" % kind, back < FALLS and -BRAKES_A < least and most < drives.START_A and took < LONGEST_S,
                     'falls back %.1f %%, %.1f to %.1f A, %.1f s' % (100.0 * back, least, most, took))
