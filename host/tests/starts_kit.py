"""How the crafts' motors start: run up softly on the floor, and heard from their first turn."""
import importlib
import math

import numpy as np

from coaxial.audio import acoustics, loads
from tools.cores import sound
from tools.sim import soundbench as bench

#: How long each start is flown, s; how much faster than told a drive may run up, a share; how far under its flight a start may be, dB; the speeds it is told at, a share of the governed.
FLOWN_S, OVER, UNDER_DB, STARTS = 9.0, 1.3, 30.0, (0.02, 0.04)
#: Whose drive is run up on its wheels, held there and then let go.
SOFT = ('aerobat',)
WINDOW = 10
#: The governed heads, how long each has till it lifts, s, and how much of the drive's clamp one may take till then.
HEADS, TAKES = {'helicopter': 12.0, 'heliquad': 15.0, 'heli700': 17.0, 'ornithopter': 9.0}, 0.6
#: A 700 filmed as it starts: its motor's turns a second by the seconds from where it did so many, till its drive had locked; how near ours comes, a share.
FILMED, FILMED_FROM, NEAR = {0.5: 24.0, 1.0: 30.0, 1.4: 34.0, 1.7: 37.0, 2.0: 39.0, 2.3: 43.0}, 20.0, 0.1


def _still(load):
    return lambda _t: bench.Told([load])


def test_a_craft_is_run_up_softly(report):
    """The page's flight of each from its pad."""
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
        held = [(t, w) for t, w, _h, stage in rows if stage == 'spool' and w > 1.05 * craft.IDLE_RAD_S]
        quick = max((b[1] - a[1]) / (b[0] - a[0]) / max(craft.BRAKED.quick(a[1]), craft.BRAKED.quick(b[1])) for a, b in zip(held, held[WINDOW:]))
        report.check('%s: held on its wheels first, by its own curve' % kind, quick < OVER and held[-1][1] > 0.95 * craft.BRAKED.lifts(math.inf), '%.2f of that at the most, to %.0f rad/s' % (quick, held[-1][1]))
        opens = [w for _t, w, h, stage in rows if stage != 'spool' and w > 0.0 and h < 0.01]
        report.check('%s: and no slower as it is let go' % kind, min(opens) > 0.95 * held[-1][1], '%.0f rad/s at the least' % min(opens))
        report.check('%s: and it is off it by then, nothing struck' % kind, rows[-1][2] > 2.0 * stands and f.flight['wreck'] is None, '%.2f m up' % rows[-1][2])


def test_the_quad_is_run_up_softly(report):
    """The quad's page's flight from its pad: its propellers up by their curve, and only then off it."""
    from machine.aircraft import quad
    from terminal.views.quad import flight as page, flying
    f, rows, up = flying.Flight(quad, page, len(quad.ROTOR_AT)), [], page.run_up()
    try:
        while f.t < FLOWN_S and f.sky.state(False)['h'] < quad.SKID_M + quad.FOOT_M:
            f.step()
            rows.append((f.t, [r['w'] for r in f.rotors], f.sky.state(False)['h'], f.flight['stage']))
    finally:
        f.close()
    spooled = [(t, max(w), min(w), h) for t, w, h, stage in rows if stage == 'spool']
    on = [(a, b) for a, b in zip(spooled, spooled[WINDOW:]) if a[1] > 1.05 * up.idle]
    over = max((b[1] - a[1]) / (b[0] - a[0]) / max(up.quick(a[1]), up.quick(b[1])) for a, b in on)
    report.check("the quad's propellers are run up by their curve", over < OVER, '%.2f of that at the most' % over)
    report.check('... all alike, and it stands there', max(a[1] - a[2] for a in spooled) < 1.0 and max(abs(a[3]) for a in spooled) < 1e-3, '%.1f mm up' % (1e3 * max(a[3] for a in spooled)))
    since = next(t for t, w, _h, _stage in rows if max(w) > 0.0)
    report.check('... and then it lifts', rows[-1][3] != 'spool' and page.RUNS_UP_S < rows[-1][0] - since < 2.0 * page.RUNS_UP_S, '%.1f s after they began to turn' % (rows[-1][0] - since))


def test_a_head_is_run_up_on_a_curve(report):
    """Each governed head from its pad: soft off its idle, soft onto its speed, and off the pad at that."""
    from machine.aircraft import pull, repertoire, runup
    from terminal.views.quad import flying
    for kind, lifts_by in HEADS.items():
        craft, page = (importlib.import_module(name % kind) for name in ('machine.aircraft.%s', 'terminal.views.%s.flight'))
        f, rows = flying.Flight(craft, page, len(page.ROTORS)), []
        try:
            while f.t < lifts_by and f.sky.state(False)['h'] < craft.SKID_M + craft.FOOT_M:
                f.step()
                rows.append((f.t, f.rotors[0]['w'], max(r['amps'] for r in f.rotors), f.flight['stage']))
        finally:
            f.close()
        up, head = [(a, b) for a, b in zip(rows, rows[WINDOW:]) if a[1] > 1.05 * craft.RUN_UP.idle and b[1] < runup.SPUN * craft.RUN_UP.top], craft.RUN_UP
        over = max((b[1] - a[1]) / (b[0] - a[0]) / max(head.quick(w) for w in (a[1], 0.5 * (a[1] + b[1]), b[1])) for a, b in up)
        report.check('%s: its head is run up by its curve' % kind, over < OVER, '%.2f of that at the most' % over)
        report.check('... and lifts at its speed', rows[-1][0] < lifts_by and rows[-1][1] > runup.SPUN * head.top, '%.2f of it after %.1f s' % (rows[-1][1] / head.top, rows[-1][0]))
        most = max(amps for _t, _w, amps, _stage in rows)
        report.check('... on no more of its drive than it flies on', most < TAKES * pull.I_WEP, '%.0f A of %.0f' % (most, pull.I_WEP))
        if hasattr(craft, 'LIFTS_S'):
            off = rows[-1][0] - next(t for t, _w, _amps, stage in rows if stage == repertoire.LIFT)
            report.check('... and its pitch is let in by and by', 0.2 * craft.LIFTS_S < off < craft.LIFTS_S, 'off its skids after %.2f s of %.1f' % (off, craft.LIFTS_S))


def test_a_run_up_takes_as_long_as_it_is_given(report):
    """`runup.within` alone."""
    from machine.aircraft import runup
    for idle, top, seconds in ((87.0, 631.0, 5.0), (87.0, 2660.0, 11.5)):
        head = runup.within(idle, top, seconds)
        w, t, was, steepest, told, since = idle, 0.0, head.quick(idle), 0.0, {}, 0.0
        while w < head.lifts(math.inf) and t < 2.0 * seconds:
            now = head.quick(w)
            steepest, was = max(steepest, abs(now - was)), now
            w, t = w + now * 1e-3, t + 1e-3
            since += 1e-3 * (w > FILMED_FROM * math.tau)
            told.update({at: w / math.tau for at in FILMED if abs(at - since) < 5e-4})
        report.check('%g to %g rad/s in %g s' % (idle, top, seconds), abs(t - seconds) < 0.02 * seconds, '%.2f s' % t)
        report.check('... with no jerk on the way', steepest < 0.02 * head.most, '%.3f of the most in a millisecond' % (steepest / head.most))
        report.check('... and as a filmed one till its drive has locked', all(abs(told[at] / turns - 1.0) < NEAR for at, turns in FILMED.items()),
                     ' '.join('%.0f for %.0f' % (told[at], turns) for at, turns in FILMED.items()) + ' turns a second')


def test_a_motor_is_heard_from_its_first_turn(report):
    """`cogging.cogs`."""
    from machine.aircraft import heli700
    motor = loads.Motor('outrunner_4530_5p')
    rows = [motor.tones(share * heli700.GOV_RAD_S, 15.0) for share in STARTS]
    report.check('its cogging is as loud at each of its first speeds', max(row[-1] for row in rows) < 1.25 * min(row[-1] for row in rows), [round(1e3 * row[-1], 2) for row in rows])
    flown = acoustics.level(math.hypot(*motor.tones(heli700.GOV_RAD_S, 40.0)))
    whole, waves = (acoustics.level(math.hypot(*rows[0][:to])) for to in (None, -1))
    report.check('and a start is within %.0f dB of its flight by it alone' % UNDER_DB, flown - whole < UNDER_DB < flown - waves, '%.0f dB under, %.0f without' % (flown - whole, flown - waves))


def test_a_motor_on_a_silent_brake(r):
    """No propeller."""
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
