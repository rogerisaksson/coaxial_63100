"""The quad's flight: its routine on ideal rotors, its pack, its air.

The routine: machine.aircraft.aerobatics' card, its line's rows (machine.aircraft.planned), machine.aircraft.aerokin's
payloads on aero/."""
import math
import sys

from tools.dev.focus import chosen
import quad_course_kit as kit
from quad_freestyle_kit import test_a_line_ends_itself, test_its_figures_keep_the_floor
from quad_lines_kit import (FLOOR_S, began, flown, off_pad, off_stand, spans, test_a_line_goes_at_the_pace_its_pull_leaves,
                            test_a_told_turn_goes_its_own_way_round, test_its_lines_hold_their_bounds,
                            test_too_weak_for_its_line_it_comes_home)
from views_kit import Report

#: How far off its line the quad is flown in still air, m rms and at the most, and how near its line's own a figure's
#: seconds are.
OFF_RMS_M, OFF_M, OFF_S = 0.12, 0.45, 0.10


def test_the_flight_is_its_line(report):
    """The figures one line from the runway to a stand over it: every one in its order and its own seconds, none waited for,
    the quad off the line by less than a hand; full tilt and the fall burned to the stand, never under it; off its pad onto
    the line and back, down on the pad where it rose, still. And the same on little over half of the rotors' pull, slower
    through the same places."""
    from machine.aircraft import aerobatics, planned
    flight, plan = spans(flown()), planned.kept('figures')
    names, laid, began = [name for name, _rows in flight], {}, 0.0
    for name, end in plan['stages']:
        laid[name], began = end - began, end
    late = {name: 0.01 * len(rows) - laid[name] for name, rows in flight if name in laid}
    report.check("every figure of the card in its order, each in its line's own seconds within %.1f: nothing waited for"
                 % OFF_S, names == [row[0] for row in aerobatics.CARD]
                 and max(abs(s) for name, s in late.items() if name != plan['stages'][-1][0]) <= OFF_S,
                 '%d figures in %.1f s, %s' % (len(laid), plan['seconds'], {k: round(v, 2) for k, v in late.items() if abs(v) > 0.05}))
    off = [r['off'] for r in flown() if r['off'] is not None]
    rms = math.sqrt(sum(m * m for m in off) / len(off))
    report.check('the quad off its line %.2f m rms and %.2f at the most, nothing struck' % (OFF_RMS_M, OFF_M),
                 rms <= OFF_RMS_M and max(off) <= OFF_M and not any(r['hit'] for r in flown()),
                 '%.3f m rms, %.2f m at the most' % (rms, max(off)))
    seen, stand = dict(flight), plan['at'][-1][1]
    burn, last = seen['burn'], seen['burn'][-1]
    leant = max(r['tilt'] for r in seen['land'][50:])
    report.check('full tilt past 18 m and the fall burned to the stand, %.1f m up over the runway: never 8 cm under it, still '
                 'there, level within 2 degrees from half a second on' % stand,
                 max(r['h'] for r in seen['full tilt'] + burn) >= 18.0 and min(r['h'] for r in burn) >= stand - 0.08
                 and abs(last['h'] - stand) <= 0.05 and off_stand(last) <= 0.10 and last['fast'] <= 0.25
                 and leant <= 2.0,
                 'to %.1f m, lowest %.3f, ends %.3f m up, %.3f m off, %.2f m/s; then %.2f degrees at the most' % (
                     max(r['h'] for r in seen['full tilt'] + burn), min(r['h'] for r in burn), last['h'],
                     off_stand(last), last['fast'], leant))
    down, rose, set_down, over = seen['land'][-1], off_pad(flown()[0]), seen['touch'][-1], seen['descend'][-1]
    report.check('the landing ends on the pad where it rose, still',
                 abs(down['h']) <= 0.005 and abs(down['v']) <= 0.05 and off_pad(down) <= 0.10 and rose <= 0.01,
                 '%.3f m at %+.2f m/s, %.3f m off' % (down['h'], down['v'], off_pad(down)))
    hops = [0.01 * len(seen['hop'] + seen['touch']), 0.01 * len(seen['descend'])]
    report.check("5 m off its pad onto the runway in under 4 s, down there within 5 cm of its line's begin and still before it is "
                 'begun; and held over the pad after it, not on the way there',
                 off_pad(set_down) >= 4.9 and hops[0] <= 4.0 and off_stand(set_down) <= 0.05 and abs(set_down['h']) <= 0.01
                 and set_down['fast'] <= 0.15 and off_pad(over) <= 0.15 and over['fast'] <= 0.35 and hops[1] <= 3.0,
                 '%.2f s, %.3f m off it at %.2f m/s; back in %.2f s, %.2f m off the pad at %.2f m/s' % (
                     hops[0], off_stand(set_down), set_down['fast'], hops[1], off_pad(over), over['fast']))
    weak = flown(share=0.55)
    slow = [r['off'] for r in weak if r['off'] is not None]
    pace = [r['pace'] for r in weak if r['pace'] is not None]
    report.check("on 0.55 of their pull: every figure's place at under 0.8 of the pace, as near the line, and landed",
                 [name for name, _rows in spans(weak)] == names and plan['slowest'] <= min(pace) and max(pace) <= 0.8
                 and max(slow) <= OFF_M and not any(r['hit'] for r in weak) and abs(weak[-1]['h']) <= 0.005,
                 'pace %.2f, %.2f m off at the most, %.1f s' % (max(pace), max(slow), weak[-1]['t']))


def test_its_figures_are_flown(report):
    """What each figure is, by its name: the flip, the roll, the cube, the flick and the double flip over the quad's back; the
    orbits round their circle at speed, banked; the corkscrew climbed; the loops upright, pulled to their middle at the
    top; all of it before the spectator, clear of the pole."""
    from coaxial.graphics import scenery
    from machine.aircraft import planned, quad
    from terminal.views import show_quad
    from tools.sim import quad_figures
    seen, plan = dict(spans(flown())), planned.kept('figures')

    def turned(ups):
        """How far an axis `ups` turned, whole turns."""
        return sum(math.acos(max(-1.0, min(1.0, planned.dot(p, q)))) for p, q in zip(ups, ups[1:])) / math.tau

    def its(name):
        """The rotors' axis of the line's own figure `name`, a row of its plan each."""
        ends = [0.0] + [end for _part, end in plan['stages']]
        k = [part for part, _end in plan['stages']].index(name)
        pulls = [(x, y + quad.GRAVITY, z) for x, y, z in plan['pull'][round(ends[k] / planned.STEP_S):round(ends[k + 1] / planned.STEP_S) + 1]]
        return [planned.scaled(f, 1.0 / math.sqrt(planned.dot(f, f))) for f in pulls]
    asked = {f.name: turned(its(f.name)) for f in quad_figures.FIGURES if isinstance(f, quad_figures.Turned)}
    over = {name: (max(r['tilt'] for r in seen[name]), turned([r['up'] for r in seen[name]])) for name in asked}
    report.check("each figure over the quad's back, turned as its line is within 0.12 of a turn, 0.2 of two",
                 all(tilt >= 160.0 and abs(n - asked[name]) <= (0.12, 0.2)[int(asked[name] > 1.5)] for name, (tilt, n) in over.items()),
                 {name: '%.0f deg over, %.2f of %.2f turns' % (tilt, n, asked[name]) for name, (tilt, n) in over.items()})
    circles = {}
    for f in (f for f in quad_figures.FIGURES if isinstance(f, quad_figures.Circled)):
        about = [(r['along'] - f.middle[0], r['across'] - f.middle[1], r) for r in seen[f.name]]
        on = [row for row in about if abs(math.hypot(*row[:2]) - f.radius) <= 0.75]
        ways = [math.atan2(a, c) for a, c, _r in on]
        circles[f.name] = (abs(sum(math.remainder(q - p, math.tau) for p, q in zip(ways, ways[1:]))) / math.tau,
                           min(r['fast'] for _a, _c, r in on), min(r['tilt'] for _a, _c, r in on))
    report.check('the orbit and its corkscrew a turn and a half round one middle, the orbit the other way a whole one: within '
                 '0.75 m of their circle, at 11 m/s and more, banked 70 degrees and more',
                 circles['orbit'][0] + circles['corkscrew'][0] >= 1.5 and circles['unwind'][0] >= 0.95
                 and all(fast >= 11.0 and bank >= 70.0 for _round, fast, bank in circles.values()),
                 {name: '%.2f round, %.1f m/s, %.0f deg' % row for name, row in circles.items()})
    screw, loops = seen['corkscrew'], seen['power loops']
    tops = [r for r in loops if r['h'] >= max(q['h'] for q in loops) - 0.3]
    report.check('the corkscrew climbed 1.5 m and more; the loops 4 m high, inverted at their tops',
                 max(r['h'] for r in screw) - screw[0]['h'] >= 1.5 and max(r['h'] for r in loops) - min(r['h'] for r in loops) >= 4.0
                 and max(r['tilt'] for r in tops) >= 150.0,
                 'climbed %.1f m; loops %.1f m high, %.0f degrees over' % (
                     max(r['h'] for r in screw) - screw[0]['h'], max(r['h'] for r in loops) - min(r['h'] for r in loops),
                     max(r['tilt'] for r in tops)))
    line = [r for r in flown() if r['off'] is not None]
    far = sorted(math.dist((r['along'], r['h'], r['across']), (show_quad.SPOT_ALONG, show_quad.SPOT_Y, show_quad.SPOT_ACROSS)) for r in line)
    pole = min(math.hypot(r['x'] - scenery.POLE_AT[0], r['z'] - scenery.POLE_AT[1]) for r in line)
    hard = sorted(math.sqrt(p[0] ** 2 + (p[1] + quad.GRAVITY) ** 2 + p[2] ** 2) / quad.GRAVITY for p in (r['pull'] for r in line))
    report.check('before the spectator: half of it within 15 m, none past 30, none nearer than 5; the pole 1.5 m off at the '
                 'least; half of it flown on 3 g and more, 6 at the most of it',
                 far[len(far) // 2] <= 15.0 and far[-1] <= 30.0 and far[0] >= 5.0 and pole >= 1.5
                 and hard[len(hard) // 2] >= 3.0 and hard[int(0.99 * len(hard))] >= 5.5,
                 'half within %.1f m, %.1f to %.1f; the pole %.2f m off; %.1f g at the median, %.1f at the most' % (
                     far[len(far) // 2], far[0], far[-1], pole, hard[len(hard) // 2], hard[int(0.99 * len(hard))]))


def test_spent_it_comes_down(report):
    """The quad's pack spent in the corkscrew, metres up and going round: the line is flown to its stand - what stands
    about it is under every other way down -, then the way down, the landing, still, and the wait on the floor until it is
    fit; fit, it rises again."""
    from machine.aircraft import aerobatics, planned, quad
    flight = flown(spent_at=began() + kit.midway(planned.kept('figures')['stages'], 'corkscrew'))
    names = [name for name, _rows in spans(flight)]
    at = next((i for i, r in enumerate(flight) if r['flat']), len(flight))
    down = [r for r in flight[at:] if r['name'] in ('descend', 'land')]
    floor = [r for r in flight[at:] if r['name'] == aerobatics.CARD[0][0]]
    report.check('spent at %.1f m in the %s: its line to the stand, the way down, the landing, the floor, the lift' % (
        flight[at]['h'] if at < len(flight) else math.nan,
        flight[at - 1]['name'] if 0 < at < len(flight) else '?'),
        flight[at - 1]['name'] == 'corkscrew'
        and names[names.index('burn'):] == ['burn', 'descend', 'land', aerobatics.CARD[0][0], 'spool'],
        ' '.join(names[-6:]))
    report.check('down at its pace, never 2 cm under the mark, on the floor still',
                 bool(down) and min(r['v'] for r in down) >= -1.25 * aerobatics.OVER['pace']
                 and min(r['h'] for r in down if r['name'] == 'descend') >= quad.FLOOR_M - 0.02
                 and abs(down[-1]['h']) <= 0.005 and abs(down[-1]['v']) <= 0.05,
                 '%.2f m/s at its fastest, lowest %.3f m, ends %.3f m at %+.2f m/s' % (
                     -min((r['v'] for r in down), default=math.nan),
                     min((r['h'] for r in down if r['name'] == 'descend'), default=math.nan),
                     down[-1]['h'] if down else math.nan, down[-1]['v'] if down else math.nan))
    report.check('the quad waits on the floor while it is not fit, its rotors run down to their idle',
                 bool(floor) and sum(r['flat'] for r in floor) >= 100.0 * FLOOR_S - 5
                 and floor[-1]['least'] <= 1.01 * quad.IDLE_RAD_S,
                 '%d passes spent on the floor, %.1f N at their end, the slowest rotor %.1f rad/s' % (
                     sum(r['flat'] for r in floor), floor[-1]['thrust'] if floor else math.nan,
                     floor[-1]['least'] if floor else math.nan))


def test_its_pack(report):
    """machine.aircraft.quad's pack: 63 V full, its bus drooping its resistance a link amp, its charge
    counted down by those amps and up by what is braked into it, spent at its reserve."""
    from machine.aircraft import flightpack
    cells = flightpack.pack()
    full = cells['volts']
    loaded = flightpack.drawn(cells, 1500.0, 1.0)
    amps, left = cells['amps'], cells['left']
    report.check('63 V full; 1.5 kW droops it its ohms a link amp and takes those amps\' charge',
                 abs(full - 63.0) < 1e-6 and abs(full - loaded - flightpack.PACK_OHM * amps) < 0.05
                 and abs(loaded * amps - 1500.0) < 1.0
                 and abs((1.0 - left) - amps / (3600.0 * flightpack.PACK_AH)) < 1e-9,
                 '%.1f V full, %.2f V at %.1f A, %.5f of it left' % (full, loaded, amps, left))
    raised = flightpack.drawn(cells, -300.0, 1.0)
    report.check('braked into, its bus rises over its open volts and its charge with it',
                 raised > flightpack.open_volts(left) and cells['left'] > left and cells['amps'] < 0.0,
                 '%.2f V over %.2f open, %.5f left' % (raised, flightpack.open_volts(left), cells['left']))
    seconds = 0
    while cells['left'] > flightpack.RESERVE and seconds < 3600:
        flightpack.drawn(cells, 250.0, 1.0)
        seconds += 1
    report.check('a hover and its figures\' 250 W spend it to its reserve in minutes, its volts '
                 'down the cells\' curve',
                 120 <= seconds <= 900 and flightpack.open_volts(flightpack.RESERVE) < cells['volts'] + 1.0 < 60.0,
                 '%d s, %.1f V under it' % (seconds, cells['volts']))


def test_its_air(report):
    """machine.aircraft.quad's air, a kind kept a minute: the wind its kind's, gusts over it where the
    kind has them, its way swung in a changing one and kept in a constant, its eddies their
    size; the same from the same seed; sheared along the floor and rising nowhere at it; its
    kinds toured in turn, and stepped by hand."""
    from machine.aircraft import weather

    def minute(kind, seed=3):
        air, rows = weather.air(seed, kind), []
        for _ in range(3000):
            wind = weather.blown(air, 0.02)
            rows.append((math.hypot(wind[0], wind[2]), math.atan2(wind[0], wind[2]),
                         air['blows'], air['eddy'][0], air['eddy'][1]))
        return rows[500:]
    seen = {kind: minute(kind) for kind in weather.AIR}
    mean = {kind: sum(r[0] for r in rows) / len(rows) for kind, rows in seen.items()}
    gust = {kind: max(r[2] for r in rows) for kind, rows in seen.items()}
    swing = {kind: math.degrees(max(r[1] for r in rows) - min(r[1] for r in rows))
             for kind, rows in seen.items()}
    report.check('a constant wind its 4 m/s on one way, a calm under 1; gusts in the gusty one '
                 'alone of the two, 2 m/s and more; a changing one\'s way swung 100 degrees',
                 abs(mean['constant'] - weather.AIR['constant'][0]) <= 0.3 and mean['calm'] < 1.0
                 and gust['constant'] == 0.0 and gust['gusty'] >= 2.0
                 and swing['constant'] <= 20.0 and swing['changing'] >= 100.0,
                 'means %s m/s; gusts %.1f and %.1f; ways swung %.0f and %.0f degrees' % (
                     ' '.join('%.1f' % mean[k] for k in weather.AIR), gust['constant'], gust['gusty'],
                     swing['constant'], swing['changing']))
    rough = [math.sqrt(sum(r[k] ** 2 for r in seen['turbulent']) / len(seen['turbulent']))
             for k in (3, 4)]
    size = weather.AIR['turbulent'][5]
    report.check('a turbulent one\'s eddies their size along the floor, %.1f of it up' % weather.EDDY_UP,
                 0.6 * size <= rough[0] <= 1.4 * size
                 and 0.6 * weather.EDDY_UP * size <= rough[1] <= 1.4 * weather.EDDY_UP * size
                 and (weather.EDDY_M, weather.EDDY_DISC_M, weather.RISE_M) == (15.0, 2.0, 1.0),
                 '%.2f and %.2f m/s rms of %.1f' % (rough[0], rough[1], size))
    report.check('the same air from the same seed, another from another',
                 minute('gusty') == seen['gusty'] and minute('gusty', 4) != seen['gusty'],
                 '%d passes alike' % len(seen['gusty']))
    low, ref, high = (weather.wind_at((5.0, 1.0, 0.0), h, (4.0, 0.0, 0.0))
                      for h in (0.0, weather.REF_M, 100.0))
    report.check('sheared along the floor - under half of it at the floor, %.1f of it at the most '
                 '-, its gusts and its rise none at the floor' % weather.SHEAR_MOST,
                 abs(low[0] - 4.0 * (weather.SHEAR_M / weather.REF_M) ** weather.SHEAR) < 1e-9
                 and low[0] < 2.0 and low[1] == 0.0 and ref == (5.0, 1.0, 0.0)
                 and abs(high[0] - weather.SHEAR_MOST * 5.0) < 1e-9,
                 '%.2f m/s at the floor, %.2f up there; %.1f at %g m' % (
                     low[0], low[1], high[0], 100.0))
    air, kinds = weather.air(), []
    for _ in range(len(weather.TOUR)):
        kinds.append(air['kind'])
        weather.blown(air, weather.KIND_S)
    by_hand = []
    for _ in range(len(weather.TOUR) + 1):
        weather.kept(air)
        by_hand.append((air['kind'], air['kept']))
    report.check('the air\'s kinds toured in turn, %.0f s each; by hand each kept in turn, then the tour '
                 'again' % weather.KIND_S,
                 tuple(kinds) == weather.TOUR
                 and by_hand == [(kind, True) for kind in weather.TOUR] + [(weather.TOUR[0], False)],
                 '%s; %s' % (' '.join(kinds), ' '.join(k for k, _kept in by_hand)))


def test_it_holds_in_wind(report):
    """A hover's row at 5 m in the air, the wind told to nothing: in a constant wind the quad is held
    on its spot, the wind the core's observer holds the wind on it - with no observer of its
    speed, ten times as far off: what the wind pulls over the hold's stiffness; in gusts within half a metre."""
    from machine.aircraft import aerobatics, aerokin, planned, weather
    from tools.cores import aero
    from tools.sim import streams

    def hover(kind, observed=True):
        """(the furthest off the quad's spot, m, the share of the passes held, how far the wind the
        core holds was off the wind on the frame, m/s rms, how far off the most of the wind's pull holds
        it, m) over 20 s of the air, 12 s into it."""
        kept, aero.WO_PULL = aero.WO_PULL, aero.WO_PULL if observed else 0.0
        try:
            flight = streams.Flight()
        finally:
            aero.WO_PULL = kept
        air = weather.air(3, kind)
        route = aerobatics.routine((('hover', dict(aerobatics.HOVER, height=5.0), 1e9, 0.0, ''),))
        law, t, rows = aerokin.fresh(), 0.0, []
        while t < 40.0:
            flight.air = air if t >= 8.0 else None
            _name, row = streams.asked(flight, route, law, t)
            streams.flew(flight, route, law, row)
            t += streams.PASS_S
            if t >= 20.0:
                s = flight.sky.state()
                wind, held = weather.wind_at(air['wind'], s['h'], air['steady']), flight.core.out.wind
                rows.append((math.hypot(float(s['at'][0]) - law['spot'][0],
                                        float(s['at'][2]) - law['spot'][1]), law['held'],
                             math.hypot(held[0] - wind[0], held[2] - wind[2]),
                             math.hypot(*planned.dragged(wind)[::2]) / aerokin.LQR_KP))
        return (max(r[0] for r in rows), sum(r[1] for r in rows) / len(rows),
                math.sqrt(sum(r[2] ** 2 for r in rows) / len(rows)), max(r[3] for r in rows))
    steady, blind, gusty = hover('constant'), hover('constant', False), hover('gusty')
    report.check("a wind of 4 m/s: the quad on its spot within 1 cm and held nine passes of ten, the wind held within 0.3 m/s "
                 "of it; unobserved, ten times as far off: as far as the wind's pull holds it",
                 steady[0] <= 0.01 and steady[1] >= 0.9 and steady[2] <= 0.3
                 and blind[0] >= 10.0 * steady[0] and 0.9 * blind[3] <= blind[0] <= 1.1 * blind[3],
                 '%.4f m off, held %.0f %%, its wind %.2f m/s off; unobserved %.3f m off for %.3f' % (
                     steady[0], 100.0 * steady[1], steady[2], blind[0], blind[3]))
    report.check('in gusts to 7 m/s the quad within half a metre of its spot',
                 gusty[0] <= 0.5, '%.2f m off at the most, held %.0f %% of it' % (
                     gusty[0], 100.0 * gusty[1]))


ROSTER = (test_the_flight_is_its_line, test_too_weak_for_its_line_it_comes_home, test_its_figures_are_flown, test_spent_it_comes_down,
          test_a_line_ends_itself, test_a_line_goes_at_the_pace_its_pull_leaves, test_its_lines_hold_their_bounds,
          test_a_told_turn_goes_its_own_way_round,
          test_its_figures_keep_the_floor, test_its_pack, test_its_air, test_it_holds_in_wind)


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
