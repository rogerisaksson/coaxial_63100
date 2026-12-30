"""How the crafts' motors start: run up softly on the floor, and heard from their first turn."""
import importlib
import math

#: How long each start is flown, s; how much faster than told a drive may run up, a share: its loop's own ripple; how far under its flight a start may be at the
#: most, dB, and the motor's speeds it is told at, a share of the governed.
FLOWN_S, OVER, UNDER_DB, STARTS = 9.0, 1.3, 30.0, (0.02, 0.04)
#: Whose drives are run up softly.
SOFT = ('ornithopter', 'aerobat')
WINDOW = 10


def test_a_craft_is_run_up_softly(report):
    """The page's flight of each from its pad: while its skids or its wheels bear it no drive gathers speed faster than it says, and it leaves them all the same."""
    from terminal.views.quad import flying
    for kind in SOFT:
        craft, page = (importlib.import_module(name % kind) for name in ('machine.aircraft.%s', 'terminal.views.%s.flight'))
        f, rows = flying.Flight(craft, page, len(page.ROTORS)), []
        try:
            while f.t < FLOWN_S and f.flight['wreck'] is None:
                f.step()
                rows.append((f.t, f.rotors[0]['w'], f.sky.state(False)['h'], f.flight['stage']))
        finally:
            f.close()
        stands = craft.SKID_M + craft.FOOT_M
        up = [(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(rows, rows[WINDOW:]) if b[2] < stands + 0.04 and a[1] > 1.2 * craft.IDLE_RAD_S]
        report.check('%s: run up no faster than it is told while the floor bears it' % kind, bool(up) and max(up) < OVER * craft.RUNS_UP_RAD_S2,
                     '%.0f rad/s2 at the most, told %.0f' % (max(up, default=math.nan), craft.RUNS_UP_RAD_S2))
        report.check('%s: and it is off it by then, nothing struck' % kind, rows[-1][2] > 2.0 * stands and f.flight['wreck'] is None, '%.2f m up' % rows[-1][2])


def test_a_motor_is_heard_from_its_first_turn(report):
    """`cogging.cogs`: a motor's cogging is as loud at a crawl as it comes to be, falls past the Hz its can is a wave round, and lifts a start to within reach of
    its flight, where the force wave alone, that goes by its rate, is far under."""
    from coaxial.audio import acoustics, loads
    from machine.aircraft import heli700
    motor = loads.Motor('outrunner_4530_5p')
    rows = [motor.tones(share * heli700.GOV_RAD_S, 15.0) for share in STARTS]
    report.check('its cogging is as loud at each of its first speeds', max(row[-1] for row in rows) < 1.25 * min(row[-1] for row in rows), [round(1e3 * row[-1], 2) for row in rows])
    flown = acoustics.level(math.hypot(*motor.tones(heli700.GOV_RAD_S, 40.0)))
    whole, waves = (acoustics.level(math.hypot(*rows[0][:to])) for to in (None, -1))
    report.check('and a start is within %.0f dB of its flight by it alone' % UNDER_DB, flown - whole < UNDER_DB < flown - waves, '%.0f dB under, %.0f without' % (flown - whole, flown - waves))

