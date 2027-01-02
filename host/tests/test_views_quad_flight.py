"""The QUAD page's flight on four stand-in boards, no page: its late passes, a wreck, its shell."""
import math
import sys

from drive_start_kit import test_every_craft_starts_evenly
from tools.dev.focus import chosen
from views_kit import Report


def flown(seconds, until, things=(), dt=0.05):
    """The page's card on four stand-in boards among `things`, a pass of `dt` s at a time,
    `seconds` at the most or until `until(the flight's own)`: ([(the stage,
    the clock, the share of the clamp's pull its rows have, the rotors' most amps, the frame's
    height)] a step, the flight's own)."""
    from coaxial import Coaxial63100
    from machine.aircraft import aerobatics, aerokin, quad
    from machine.rig.modes import SIMULATED
    from terminal.views.quad import flight as view
    rotors = [view.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in range(4)]
    rows, clock = [], 0.0
    try:
        sky, route = quad.Sky(things), aerobatics.routine(view.CARD)
        law, flight = aerokin.stood(sky, view.CARD[0][1]), view.fresh()
        while clock < seconds and not until(flight):
            for clock, frame in view.passed(rotors, sky, route, law, flight, clock, dt):
                rows.append((flight['stage'], clock, flight['share'],
                             max(r['amps'] for r in rotors), frame['h']))
    finally:
        for rotor in rotors:
            rotor['rig'].board.drive.off()
            rotor['rig'].gates.off()
            rotor['rig'].close()
    return rows, flight


#: The most a flight's state may weigh on its way to its page, a frame's fiftieth of a second, KB.
STATE_KB = 40.0


def test_a_state_is_light(report):
    """What a flight tells its page each pass leaves the line laid ahead of its law at home: it weighed a hundred times the rest."""
    import pickle
    from coaxial.model.blocks import numpy as np
    from machine.aircraft import heliquad
    from terminal.views.heliquad import flight as view
    from terminal.views.quad import flying
    flight = flying.Flight(heliquad, view, len(heliquad.DRIVES))
    try:
        flight.step()
        line = {'rows': np.zeros((20000, 23)), 't': 0.0}
        flight.flight['row'] = dict(flight.flight['row'], told=line)
        said = flight.said(None)
        weighs = len(pickle.dumps(said, -1)) / 1024.0
        report.check('a state on a laid line weighs no more than one without', weighs < STATE_KB and 'told' not in said['flight']['row'], '%.1f KB' % weighs)
        report.check('... and its law keeps it', flight.flight['row']['told'] is line)
    finally:
        flight.close()


def test_a_pace_is_the_worlds_not_a_passs(report):
    """A world that runs two passes at once and rests as long between is told at the wall's own pace."""
    import queue
    import types
    from machine.process import apart
    passes, said = 120, queue.Queue()
    world = types.SimpleNamespace(t=0.0, epoch=0, said=lambda _ratio, _headroom: {})
    pace = apart._Pace(world, said, None, lead_s=0.15, realtime=True, say_s=0.0, slice_s=0.05)       # pyright: ignore[reportPrivateUsage]
    pace.wall_said, told = 0.0, []
    for k in range(passes):
        world.t += 0.02
        pace.ran, pace.spent, pace.passes = pace.ran + 0.02, pace.spent + 0.005, pace.passes + 1
        pace.say(0.04 * (k // 2 + 1) + 0.001 * (k % 2))
        told.append(said.get()['mj'])
    hz, ratios, most = zip(*told[passes // 2:])
    report.check('its pace is steady however its passes fall', min(ratios) > 0.95 and max(hz) - min(hz) < 2.5 and max(most) - min(most) < 0.01,
                 'x%.2f to x%.2f, %.0f to %.0f passes a second' % (min(ratios), max(ratios), min(hz), max(hz)))


def test_the_boards_air_is_the_rotors(report):
    """A stand-in board armed and stepped as the page does, its 63100 at a hover's speed: the
    rpm its thermal network's air sees is the rotor's own."""
    from coaxial import Coaxial63100
    from machine.aircraft import flightpack, quad
    from machine.rig.modes import SIMULATED
    from terminal.views.quad import flight as view
    rig = Coaxial63100(execution_mode=SIMULATED).open()
    try:
        rotor = view.arm(rig)
        drive, w = rig.board.drive, 0.0
        hover = quad.speed_for(quad.MASS_KG * quad.GRAVITY / 4.0)
        rig.board.ctrl.write(hover)
        for _ in range(300):
            drive.paced(0.01)
            w = drive.model.read()['omega'] / rotor['pairs']
            drive.model.configure(load=quad.K_DRAG * w * abs(w))
            rig.board.thermal.fast_forward(0.01 * rig.board.thermal.haste, live=True)
        air = rig.board.thermal.state().get('speed_rpm') or 0.0
        link = drive.state().get('vdc')
    finally:
        rig.board.drive.off()
        rig.gates.off()
        rig.close()
    rpm = w * 60.0 / math.tau
    report.check('the air sees the rotor\'s own rpm at a hover, within 3 %',
                 rpm > 1000.0 and abs(air - rpm) <= 0.03 * rpm,
                 'the rotor %.0f rpm, the air %.0f' % (rpm, air))
    report.check('the board\'s link is the pack\'s, 63 V full, and its drive says so',
                 link is not None and abs(link - flightpack.open_volts(1.0)) < 0.01, '%s V' % link)


def test_a_rotor_turns_by_its_pass(report):
    """A stand-in drive paced by its page (`SimulatedDrive.paced`): spun up over the same
    passes it comes to the same speed however long the wall's clock stood between them."""
    import time

    from coaxial import Coaxial63100
    from machine.rig.modes import SIMULATED
    from terminal.views.quad import flight as view
    came = []
    for stall in (0.0, 0.12):
        rig = Coaxial63100(execution_mode=SIMULATED).open()
        try:
            view.arm(rig)
            drive = rig.board.drive
            rig.board.ctrl.off()
            drive.write(iq_ref=8.0)
            for k in range(20):
                drive.paced(0.01)
                speed = drive.model.read()['omega']
                if k in (5, 12):
                    time.sleep(stall)
            came.append(speed)
        finally:
            rig.board.drive.off()
            rig.gates.off()
            rig.close()
    report.check('twenty passes of 10 ms at 8 A, two of them 0.12 s late: the same speed',
                 came[0] > 50.0 and abs(came[1] - came[0]) <= 1e-6 * came[0],
                 '%.3f and %.3f rad/s electrical' % tuple(came))


def test_an_ask_is_rows_a_tick_of_its_loop(report):
    """A rotor on its board asked down 300 rad/s^2, an ask a pass of the core: the current its
    loop asks, a tick to the next - as the flight asks it (`flight.asked`), and written whole,
    where each ask is a spool to the loop's feed-forward and the tick after its end."""
    from coaxial import Coaxial63100
    from machine.aircraft import pull, quad
    from machine.rig.modes import SIMULATED
    from terminal.views.quad import drives, flight as view
    apart, ticks = {}, round(view.TICK_S * drives.LOOP_HZ)
    for rows in (True, False):
        rig = Coaxial63100(execution_mode=SIMULATED).open()
        try:
            rotor = view.arm(rig)
            drive, loop, asks = rig.board.drive, rig.board.ctrl, []
            for k in range(700):
                drive.model.configure(b=pull.ROTOR.b + 2.0 * quad.K_DRAG * abs(rotor['w']),
                                      load=-quad.K_DRAG * rotor['w'] * abs(rotor['w']))
                ask = 450.0 - 300.0 * max(0.0, k * view.TICK_S - 1.2)
                view.asked(rotor, ask) if rows else loop.write(ask)
                for _ in range(ticks):
                    drives.turned(rotor, 1.0 / drives.LOOP_HZ)
                    asks.append(loop.state()['out'])
            apart[rows] = max(abs(b - a) for a, b in zip(asks[-100:], asks[-99:]))
        finally:
            rig.board.drive.off()
            rig.gates.off()
            rig.close()
    report.check('an ask as rows a tick of its loop long: the current asked a tick to the next '
                 'a tenth of what an ask written whole leaves it',
                 ticks > 1 and apart[True] < 0.1 * apart[False],
                 '%.2f A apart at the most, %.2f written whole' % (apart[True], apart[False]))


def test_a_late_pass_is_its_steps(report):
    """Every pass the page's longest (flight.passed): taken in steps of STEP_S, the rest owed,
    its figures are flown on most of the rotors' pull, in their line's own seconds, to the landing. Stepped
    whole, the frame rang on its rotors: 30 A, 22 % of their pull."""
    from machine.aircraft import planned
    from terminal.views.quad import flight as view
    count, owed = view.steps(0.05)
    report.check('a pass of 50 ms is two steps of 20 and 10 ms owed, one of 19 none',
                 count == 2 and abs(owed - 0.01) < 1e-12 and view.steps(0.019)[0] == 0,
                 '%d and %.3f s owed, %d' % (count, owed, view.steps(0.019)[0]))
    plan = planned.kept('figures')
    rows, flight = flown(48.0, lambda flight: flight['stage'] == 'land')
    hard = [r for r in rows if r[0] in dict(plan['stages'])]
    lasted = hard[-1][1] - hard[0][1] if hard else math.nan
    report.check('passes of 50 ms: the figures on three fifths of the rotors\' pull and more, in their line\'s %.1f s and a '
                 'half more, nothing struck' % plan['seconds'],
                 flight['stage'] == 'land' and lasted <= plan['seconds'] + 0.5 and not flight['crashes']
                 and min(r[2] for r in hard) >= 0.6,
                 '%s after %.1f s; %.0f %% of their pull at the least, %.1f A at the most' % (
                     flight['stage'], lasted, 100.0 * min((r[2] for r in hard), default=math.nan),
                     max((r[3] for r in hard), default=math.nan)))


def test_struck_it_is_begun_again(report):
    """A slab over the pad in the way of the quad's first figure: struck, the flight is CRASHED and says
    what it struck, its rotors stopped and the wreck on the floor; CRASH_S on the frame is on
    its spot again and the flight at its card's first row - and struck again."""
    from machine.aircraft import quad, runway
    from terminal.views.quad import flight as view, said
    up = view.CARD[2][0]
    slab = [('box', 'house', (runway.PAD[0], 0.4, runway.PAD[1]), (0.6, 0.05, 0.6), 0.0)]
    words = []

    def twice(flight):
        if flight['wreck']:
            words.append(said.struck(flight))
        return flight['crashes'] >= 2
    rows, flight = flown(40.0, twice, slab)
    stages = [row[0] for row in rows]
    first = stages.index(view.CRASHED) if view.CRASHED in stages else len(stages)
    again = next((k for k in range(first, len(rows)) if rows[k][0] != view.CRASHED), len(rows))
    wreck = rows[first:max(first + 1, again - 1)]
    report.check('the slab struck on the way up: crashed into a house, %.0f s a wreck, the quad\'s '
                 'rotors stopped' % view.CRASH_S,
                 first < len(rows) and rows[first - 1][0] == up and 0.0 < rows[first][4] < quad.HOVER_M
                 and set(words) == {'into a house'} and again < len(rows)
                 and abs(rows[again][1] - rows[first][1] - view.CRASH_S) <= 0.1
                 and wreck[-1][3] < 1.0,
                 'struck at %.2f m in the %s, %s; a wreck %.1f s, %.1f A at its end' % (
                     rows[first][4], rows[first - 1][0], sorted(set(words)),
                     rows[again][1] - rows[first][1] if again < len(rows) else math.nan,
                     wreck[-1][3]) if first < len(rows) else 'never struck')
    report.check('the quad on its spot again, its flight begun over from its card\'s first row - and '
                 'struck a second time',
                 again < len(rows) and abs(rows[again][4]) <= 0.02
                 and rows[again][0] in (view.CARD[0][0], 'cool', 'swap')
                 and up in stages[again:] and flight['crashes'] == 2,
                 '%s at %.3f m; %d crashes' % (
                     rows[again][0], rows[again][4], flight['crashes'])
                 if again < len(rows) else 'never put back')


def test_a_board_holds_its_clamp(report):
    """A board asked its rotor's top from a hover: it carries what its envelope leaves
    (`hold_amps`) and no more, its legs come to their throttle's point and none past it, the
    three of them alike - their mean squares counted, not sampled -; it says its clamp is
    held, and trips nothing. A bare board: its heatsink on, it holds that top."""
    from coaxial import Coaxial63100
    from coaxial.devices.thermal import THROTTLE_AT
    from machine.aircraft import pull, quad
    from machine.rig.modes import SIMULATED
    from terminal.views.quad import flight as view
    rig = Coaxial63100(execution_mode=SIMULATED).open()
    try:
        rotor = view.arm(rig, clock=10, warm_s=0.0)
        drive, loop, heat = rig.board.drive, rig.board.ctrl, rig.board.thermal
        heat.configure(application='airstream')
        rows, t = [], 0.0
        while t < 13.5:
            loop.write(211.0 if t < 12.0 else pull.held(pull.I_MAX))
            drive.paced(view.STEP_S)
            w = drive.model.read()['omega'] / rotor['pairs']
            drive.model.configure(load=quad.K_DRAG * w * abs(w))
            heat.fast_forward(view.STEP_S * heat.haste, live=True)
            t += view.STEP_S
            if t >= 12.0:
                rows.append((drive.state()['iq'], heat.budget()))
        squares, legs = drive.sample()['squares'], heat.state()['nodes']
    finally:
        rig.board.drive.off()
        rig.gates.off()
        rig.close()
    first, last = rows[0][1]['hold_amps'], rows[-1][1]['hold_amps']
    # against the clamp it was given, the step before
    over = max(iq - was['hold_amps'] for (iq, _b), (_iq, was) in zip(rows[1:], rows))
    report.check('from a hover it may carry its clamp; at its top what its legs balance on',
                 first >= pull.I_MAX > last > 0.5 * pull.I_MAX,
                 '%.1f A at the hover, %.1f A 1.5 s into its top' % (first, last))
    report.check('the board carries what it may and no more', over < 0.05 * pull.I_MAX,
                 '%.1f A over at the most, %.1f A at its end' % (over, rows[-1][0]))
    worst = max(b['worst'] for _iq, b in rows)
    report.check('the board\'s legs come to their throttle\'s point and none past it; its clamp held, '
                 'it says so, and trips nothing',
                 THROTTLE_AT - 0.05 < worst <= THROTTLE_AT + 1.0 / 255.0
                 and rows[-1][1]['throttling'] and not rows[0][1]['throttling']
                 and not any(b['tripped'] for _iq, b in rows),
                 'envelope %.3f at the most, of %.2f' % (worst, THROTTLE_AT))
    warm = [legs[n] for n in ('driver_u', 'driver_v', 'driver_w')]
    amps = rows[-1][0]
    report.check('the three legs alike: each phase\'s mean square half its amplitude\'s',
                 max(warm) - min(warm) < 0.1 * (min(warm) - 25.0)
                 and all(abs(sq - 0.5 * amps * amps) < 0.05 * amps * amps for sq in squares),
                 'legs %s C; mean squares %s of %.0f A^2' % (
                     ' '.join('%.0f' % c for c in warm), ' '.join('%.0f' % sq for sq in squares),
                     0.5 * amps * amps))


def test_its_figures_cut_no_rotor_alone(report):
    """The page's figures to their stand on four boards: none past its throttle's point or
    tripped, and the quad as near its line as on ideal rotors - one rotor throttled by itself in a full tilt put
    the frame over to 83 degrees."""
    from coaxial import Coaxial63100
    from coaxial.devices.thermal import THROTTLE_AT
    from machine.aircraft import aerobatics, aerokin, planned, pull, quad
    from machine.rig.modes import SIMULATED
    from terminal.views.quad import flight as view
    rotors = [view.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in range(4)]
    rows, clock, plan = [], 0.0, planned.kept('figures')
    try:
        sky, route = quad.Sky(()), aerobatics.routine(view.CARD)
        law, flight = aerokin.stood(sky, view.CARD[0][1]), view.fresh()
        while clock < 40.0 and flight['stage'] != 'land':
            for clock, frame in view.passed(rotors, sky, route, law, flight, clock, 0.05):
                if flight['stage'] in dict(plan['stages']):
                    at, k = (float(frame['at'][0]), frame['h'], float(frame['at'][2])), int(route['run']['t'] / planned.STEP_S)
                    rows.append((clock, max(r['amps'] for r in rotors), [dict(r['budget'] or {}) for r in rotors],
                                 min(math.dist(at, p) for p in plan['at'][max(0, k - 30):k + 30])))
    finally:
        for rotor in rotors:
            rotor['rig'].board.drive.off()
            rotor['rig'].gates.off()
            rotor['rig'].close()
    cut = [(t, k) for t, _a, budgets, _off in rows for k, b in enumerate(budgets)
           if b.get('tripped') or (b.get('worst') or 0.0) > THROTTLE_AT + 1.0 / 255.0]
    report.check('the figures flown, no board of the four past its throttle\'s point or tripped in them',
                 flight['stage'] == 'land' and len(rows) * view.STEP_S >= plan['seconds'] - 0.1 and not cut,
                 '%d steps, %s' % (len(rows), cut[:3] or 'none past it'))
    most, off = max(a for _t, a, _b, _off in rows), max(off for _t, _a, _b, off in rows)
    report.check('on 0.6 of their clamp and more at the most, the quad within 0.8 m of its line all the way',
                 most > 0.6 * pull.I_MAX and off <= 0.8, '%.1f A the most, %.2f m off at the most' % (most, off))


def test_its_rows_are_inside_the_shell(report):
    """flight.shell, the action space as the flight is in it: a row's pull the rotors' on the
    clamp the board with the least in it holds, the flight's at the most, and on the pack's
    charge; spent where that is under what the frame is sped up on or the pack at its
    reserve; fit with a charged pack and every board holding the flight's clamp."""
    from machine.aircraft import aerokin, flightpack, pull, quad
    from terminal.views.quad import flight as view

    def shell(left, *amps):
        flight = {'cells': {'left': left}}
        return view.shell(flight, [{'budget': {} if a is None else {'hold_amps': a}}
                                   for a in amps])

    def have(left, amps):
        return aerokin.HEADROOM * pull.thrust(pull.top(left, amps)) / quad.MASS_KG
    whole, wep = pull.I_MAX, pull.I_WEP
    full, unsaid, warm = shell(1.0, wep, whole, wep, wep), shell(1.0, *[None] * 4), shell(
        1.0, wep, 0.5 * whole, wep, whole)
    report.check('every board holding the flight\'s clamp or more, or none having said: the '
                 'four\'s top on the pack, fit; one holding half of it: the pull that leaves, '
                 'not spent, not fit',
                 full == unsaid == (have(1.0, whole), False, True)
                 and warm == (have(1.0, 0.5 * whole), False, False) and warm[0] < full[0],
                 '%.1f m/s^2 a kg on all of it, %.1f on half' % (full[0], warm[0]))
    low, shut = shell(0.5, wep, wep, wep, wep), shell(1.0, wep, wep, 8.0, wep)
    flat = shell(flightpack.RESERVE, wep, wep, wep, wep)
    report.check('on half its charge less; a board holding 8 A: under what the frame is sped '
                 'up on, spent; its pack at its reserve: spent with all its pull, not fit',
                 low[0] < full[0] and low[1:] == (False, True)
                 and shut[0] < aerokin.LEAST * quad.GRAVITY and shut[1:] == (True, False)
                 and flat[0] > aerokin.LEAST * quad.GRAVITY and flat[1:] == (True, False),
                 '%.1f on half its charge; %.1f on 8 A, %.1f the least; %.1f at its reserve' % (
                     low[0], shut[0], aerokin.LEAST * quad.GRAVITY, flat[0]))


def test_wep_past_the_soa(report):
    """Thermal op 14 on the stand-in: the clamp's thermal derate held at one for the seconds
    asked, given back after them, the trip on the record's ceiling standing; 2 s at most."""
    from coaxial.errors import RigError
    from coaxial.simulated.thermal.observer import SimulatedThermal
    th = SimulatedThermal(situation='bench')
    th.fast_forward(0.0)
    clamp, trips = [], []
    th.derate_to, th.gate = clamp.append, lambda: trips.append(1) or True
    th.sample = lambda: {'amps': (0.0, 0.0, 0.0), 'switching': True}
    top = th.limits['driver_u']
    hot = th.state()['ambient'] + 0.97 * (top - th.state()['ambient'])
    th._place('driver_u', hot)
    th._judge()
    held = clamp[-1]
    th.wep(0.5)
    th._judge()
    on = clamp[-1]
    th.fast_forward(0.6 * th.haste)
    th._place('driver_u', hot)
    th._judge()
    report.check('a leg at 97 % of its span: its clamp shut, WEP opens it for 0.5 s, then shut',
                 held == 0.0 and on == 1.0 and clamp[-1] == 0.0,
                 '%.2f, %.2f, %.2f' % (held, on, clamp[-1]))
    th._place('driver_u', top + 1.0)
    th.wep(0.5)
    th._judge()
    try:
        th.wep(3.0)
        refused = False
    except RigError:
        refused = True
    report.check('on WEP the trip stands at the record\'s ceiling, and 3 s is refused',
                 len(trips) == 1 and refused, '%d trips, refused %s' % (len(trips), refused))


def test_the_cockpit_reads_the_drives_power_and_the_speeds(report):
    """The craft's VU: its drives' stages off the pack against their top on I_MAX (redline) and I_WEP, a drag pointer
    at its peak; over it Garmin's GS and VS, retro, in seven-segment Braille; the frames' words centred."""
    from coaxial.graphics import craft_view, retro_meters as rm
    from machine.aircraft import pull
    from terminal.views.quad import cockpit
    rotors = [{'rotor': pull.ROTOR}] * 4
    watts, rated, top = cockpit.drawn({'cells': {'watts': 1450.0}}, rotors)
    said = [rm.watts_said(w, 8000.0) for w in (845.0, 1450.0, 9800.0, -300.0)]
    report.check("the drives' watts off the pack, rated on I_MAX below I_WEP; W, KW, WEP, REGEN",
                 watts == 1450.0 and rated == 4 * cockpit.stage_top(pull.I_MAX) and 0.0 < rated < top
                 and cockpit.drawn({}, rotors)[0] == 0.0 and said == ['845W', '1.45KW', 'WEP 9.80KW', 'REGEN 300W'],
                 (round(rated), round(top), said))
    rm.reset_meters()
    held = [rm.held_peak('t', p, t) for p, t in ((0.8, 0.0), (0.3, 1.0), (0.3, rm.VU_PEAK_HOLD_S + 1.0), (0.9, 9.0))]
    report.check('the drag pointer holds the peak VU_PEAK_HOLD_S, is let down, pushed up again',
                 held[:2] == [0.8, 0.8] and abs(held[2] - (0.8 - rm.VU_PEAK_FALL)) < 1e-9 and held[3] == 0.9, held)
    ground = [tuple(round(x, 9) for x in rm.over_ground(v, a)) for v, a in (((3, 4), (0.6, 0.8)), ((0, 0), (0, 2)))]
    report.check('ground speed km/h, its trend the acceleration along it over TREND_S',
                 ground == [(18.0, 21.6), (0.0, 43.2)], ground)
    box, lows = rm.ground_speed(84.0, 21.6, 150, 44, above=30), rm.ground_speed(84.0, -21.6, 150, 44, above=30)
    vs, sink = rm.vertical_speed(2.4, 150, 44, above=26), rm.vertical_speed(-0.04, 150, 44, above=26)

    def slots(laid, row, ats):
        return [[laid[(row + i // 2, 2 + at + i % 2)][0] for i in range(4)] for at in ats]

    def bits(four):
        return [ch - rm.BRAILLE if ch > 32 else 0 for ch in four]
    digits = [rm.GS_AT + rm.GS_STEP * k for k in range(rm.GS_DIGITS)]
    bar = 2 + rm.GS_AT + rm.GS_STEP * rm.GS_DIGITS
    report.check("84, a ghosted 8 before it, the trend's bar up, braking down",
                 [bits(f) for f in slots(box, 27, digits)] == [list(rm.DIGIT_CELLS[d]) for d in (8, 8, 4)]
                 and box[(27, 2 + rm.GS_AT)][1] != box[(27, 2 + digits[1])][1]
                 and box[(27, bar)][0] != ord(' ') == box[(28, bar)][0]
                 and lows[(28, bar)][0] != ord(' ') == lows[(27, bar)][0] and rm.ground_speed(84.0, 0.0, 60, 20) == {},
                 sorted({r for r, _c in box}))
    point = 2 + digits[-1] - 1
    report.check('2.4 up: a ghosted tens, a point, an arrow; a sink under a tenth 0.0',
                 [bits(f) for f in slots(vs, 23, digits)] == [list(rm.DIGIT_CELLS[d]) for d in (8, 2, 4)]
                 and bits(slots(vs, 23, [bar - 2])[0]) == list(rm.ARROW_CELLS[0]) and vs[(24, point)][0] != ord(' ')
                 and [bits(f) for f in slots(sink, 23, digits[1:])] == [list(rm.DIGIT_CELLS[0])] * 2
                 and sink[(23, bar)][0] == ord(' '), sorted({r for r, _c in vs}))
    pose = {'vel': (21.5, 2.4, 9.0), 'acc': (1.2, 0.0, 0.4)}
    head = ((0.0, 0.0, 0.0), False, False, False, False, [(0.1, 300.0, 18.0)] * 4, ('M',) * 4,
            pull.I_MAX, pull.I_WEP, {}, (0, False), True, False, False, 58.0, 60.0, 60.0, 0.3, False, None)
    laid = [craft_view.resolve_inset({'_craft_inset': spec}, pose, 0.0, 0.0, 150, 44, 0,
                                     line_=None, field=None, clock=0.0)[0]
            for spec in (head + (watts, rated, top), head)]
    rows = {}
    for (r, c), (ch, _ink) in sorted(laid[0].items()):
        rows[r] = rows.get(r, '') + chr(ch)
    titled = [row for row in rows.values() if 'SPD' in row or 'PWR' in row]
    report.check("the drives' power, the speeds over it, words centred; no power, none",
                 titled == ['\u256d%s\u256e' % (' %s ' % w).center(rm.VU_W, '\u2500')
                            for w in ('VERT SPD', 'GND SPD', 'VU PWR')] and not laid[1], titled)


ROSTER = (test_a_state_is_light, test_a_pace_is_the_worlds_not_a_passs, test_the_boards_air_is_the_rotors, test_a_rotor_turns_by_its_pass,
          test_an_ask_is_rows_a_tick_of_its_loop, test_every_craft_starts_evenly,
          test_a_board_holds_its_clamp, test_its_figures_cut_no_rotor_alone,
          test_a_late_pass_is_its_steps, test_struck_it_is_begun_again,
          test_its_rows_are_inside_the_shell, test_wep_past_the_soa,
          test_the_cockpit_reads_the_drives_power_and_the_speeds)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
