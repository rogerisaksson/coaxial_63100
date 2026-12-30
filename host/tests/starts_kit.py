"""How the crafts' motors start: run up softly on the floor, and heard from their first turn."""
import importlib
import math

import numpy as np

from coaxial.audio import acoustics, loads
from tools.cores import sound
from tools.sim import soundbench as bench

#: How long each start is flown, s; how much faster than told a drive may run up, a share: its loop's own ripple; how far under its flight a start may be at the
#: most, dB, and the motor's speeds it is told at, a share of the governed.
FLOWN_S, OVER, UNDER_DB, STARTS = 9.0, 1.3, 30.0, (0.02, 0.04)
#: Whose drives are run up softly.
SOFT = ('ornithopter', 'aerobat')
WINDOW = 10


def _still(load):
    return lambda _t: bench.Told([load])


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
    from machine.aircraft import heli700
    motor = loads.Motor('outrunner_4530_5p')
    rows = [motor.tones(share * heli700.GOV_RAD_S, 15.0) for share in STARTS]
    report.check('its cogging is as loud at each of its first speeds', max(row[-1] for row in rows) < 1.25 * min(row[-1] for row in rows), [round(1e3 * row[-1], 2) for row in rows])
    flown = acoustics.level(math.hypot(*motor.tones(heli700.GOV_RAD_S, 40.0)))
    whole, waves = (acoustics.level(math.hypot(*rows[0][:to])) for to in (None, -1))
    report.check('and a start is within %.0f dB of its flight by it alone' % UNDER_DB, flown - whole < UNDER_DB < flown - waves, '%.0f dB under, %.0f without' % (flown - whole, flown - waves))


def test_a_motor_on_a_silent_brake(r):
    """No propeller: a tone at twice its electrical frequency, to the line, louder by its speed and by its load as its winding's flux grows beside its magnets',
    its cogging's at twelve times that is there at a crawl, louder than the other, and nothing heard but the two, on a gear of no whole ratio either."""
    of, hub = bench.motor()
    x = bench.Rig([hub]).recorded(bench.braked(bench.steps(bench.SPEEDS), lambda _t: bench.BRAKE_NM), bench.STEP_S * 4)
    levels = [bench.level_db(bench.step_of(x, k)) for k in range(4)]
    lines = [bench.line_db(bench.step_of(x, k), 2.0 * of.pairs * w / math.tau) for k, w in enumerate(bench.SPEEDS)]
    off = max(abs(at - 2.0 * of.pairs * w / math.tau) for (_db_, at), w in zip(lines, bench.SPEEDS))
    cogs = [bench.line_db(bench.step_of(x, k), 12.0 * of.pairs * w / math.tau)[0] for k, w in enumerate(bench.SPEEDS)]
    both = [10.0 * math.log10(10.0 ** (0.1 * line[0]) + 10.0 ** (0.1 * cog)) for line, cog in zip(lines, cogs)]
    r.check('its tones are at 14 a turn and at 84, whatever its speed', off < 1.0 and all(whole - two < 0.5 for whole, two in zip(levels, both)),
            '%.2f Hz off at the most, %s dB, %s at 14' % (off, ' '.join('%.1f' % v for v in levels), ' '.join('%.1f' % line[0] for line in lines)))
    r.check('at a crawl it cogs, at speed it whines', cogs[0] > lines[0][0] + 3.0 and cogs[-1] < lines[-1][0] - 3.0, ' '.join('%.1f' % cog for cog in cogs))
    x = bench.Rig([hub]).recorded(bench.braked(lambda _t: bench.BRAKE_RAD_S, bench.steps(bench.LOADS)), bench.STEP_S * 5)
    levels = [bench.level_db(bench.step_of(x, k)) for k in range(5)]
    want = [20.0 * math.log10(math.hypot(1.0, acoustics.ARMATURE * of.flux * bench.amps_of(bench.BRAKE_RAD_S, nm))) for nm in bench.LOADS]
    r.check('... louder by its load, its winding beside its magnets',
            all(abs((a - levels[0]) - (b - want[0])) < 0.3 for a, b in zip(levels, want)) and levels[-1] - levels[0] > 8.0,
            ' '.join('%.1f' % v for v in levels))
    f, p = bench.spectrum(bench.step_of(x, 4))
    tones = [k * of.pairs * bench.BRAKE_RAD_S / math.tau for k, _share in acoustics.MOTOR_ORDERS]
    apart = np.all([np.abs(f - hz) > 40.0 for hz in tones], axis=0) & (f > 100.0) & (f < 20000.0)
    r.check('... and nothing between its tones', p[apart].sum() < 1e-5 * p.sum(), '%.1f dB under' % (10.0 * math.log10(p[apart].sum() / p.sum())))
    x = bench.Rig([hub._replace(orders=(2 * of.pairs * bench.UNEVEN,))]).recorded(_still(sound.Load(bench.GEARED_RAD_S, 0.0, 0.0, tones=(0.1,))), 1.0)
    f, p = bench.spectrum(x[4800:])
    apart = np.abs(f - 2 * of.pairs * bench.UNEVEN * bench.GEARED_RAD_S / math.tau) > 20.0
    r.check('... geared 10.1 to 1 it is as whole', p[apart].sum() < 1e-5 * p.sum(), '%.1f dB under' % (10.0 * math.log10(p[apart].sum() / p.sum())))
