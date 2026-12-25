"""The rotorcraft's sweep past the spectator (`machine.aircraft.sweep`). The quad on its core and ideal
rotors, the helicopter and the ornithopter in MuJoCo, each through its sweep and home; their
routines on the airfield (`grounds.world`); a figure's thrust as its row keeps it."""
import math
import random
import sys

from tools.dev.focus import chosen
from views_kit import Report


def _swept(name, rows, report):
    """`rows` (stage, along, across, m up, m/s, struck) checked: past the runway's middle - the
    spectator beside it - fast and low on the sweep's line, home for its figures."""
    from machine.aircraft import sweep
    low = sweep.ACROSS_M - 2.0 * sweep.TURN_M
    past = [r for r in rows if r[0] == 'sweep' and abs(r[1] + 2.0) < 1.0 and abs(r[2] - low) < 1.0]
    home = [r for r in rows if r[0] == 'hover']
    report.check('%s sweeps past the runway\'s middle fast and low on its line, then home' % name,
                 bool(past) and min(r[4] for r in past) > 8.0 and max(r[3] for r in past) < 2.0
                 and bool(home) and math.hypot(home[-1][1], home[-1][2]) < 0.5
                 and not any(r[5] for r in rows),
                 'past %s, home %s, struck %s' % (['%.1f m/s %.1f m' % (r[4], r[3]) for r in past[:3]],
                                                  home[-1][1:3] if home else None,
                                                  next((r[5] for r in rows if r[5]), None)))


def _row(stage, state, hit):
    from machine.aircraft import airfield
    s, c = math.sin(airfield.RUNWAY_RAD), math.cos(airfield.RUNWAY_RAD)
    x, z = float(state['at'][0]), float(state['at'][2])
    return (stage, x * s + z * c, x * c - z * s, state['h'],
            math.hypot(float(state['vel'][0]), float(state['vel'][2])), hit)


def test_the_quad_sweeps(report):
    """The quad's routine opened by the sweep, on its core and ideal rotors among what stands."""
    from machine.aircraft import aerobatics, aerokin, grounds, sweep
    from tools.sim import streams
    dice, flight = random.Random(1), streams.Flight(None, things=grounds.solids())
    sky, route, law = flight.sky, aerobatics.routine(sweep.opened(aerobatics.CARD, *aerobatics.SWEEP)), aerokin.fresh()
    sky.stand(False)
    t, rows = 0.0, []
    while t < 60.0 and (not rows or rows[-1][0] != 'pirouette'):
        dt = dice.choice((0.01, 0.014, 0.02, 0.03))
        name, row = streams.asked(flight, route, law, t, dt, ('fit',), 1.0)
        streams.flew(flight, route, law, row, dt, 1.0)
        rows.append(_row(name, sky.state(), sky.state()['hit']))
        t += dt
    _swept('the quad', rows, report)


def test_the_helicopter_and_the_ornithopter_sweep(report):
    """Their routines opened by the quad's sweep, on their course's sphere, in MuJoCo."""
    from machine.aircraft import aerobatics, aerokin, grounds, helicopter, ornithopter, pull, sweep
    dt, tick = 0.02, 0.002
    for craft in (helicopter, ornithopter):
        sky, core, law = craft.Sky(grounds.solids()), craft.Core(), aerokin.fresh()
        sky.stand(False)
        route, rows = aerobatics.routine(sweep.opened(craft.CARD, *craft.SWEEP)), []
        top, have = craft.K_THRUST * pull.held(pull.I_MAX) ** 2 / craft.MASS_KG, craft.COURSE_SPHERE
        whole = aerokin.HEADROOM * craft.PULL_MAX
        for k in range(int(60.0 / dt)):
            st = sky.state()
            route['seen'] = dict(aerokin.seen(law, st, dt, have, top), spent=False)
            stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
            along = core.plan(law, row, st, dt, whole)
            for _ in range(10):
                ans = core.step(law, row, sky.state(), tick, whole, None, along)
                sky.step(ans.speeds + ans.controls, tick)
            rows.append(_row(stage, sky.state(), sky.hit))
            if sky.hit is not None or stage == 'pirouette':
                break
        _swept('the ' + craft.__name__.rpartition('.')[2], rows, report)


def test_the_routines_fly_the_airfield(report):
    """The rotorcraft's world (`grounds.world`): the course's grounds standing for its flights
    alone, the airfield's runway and what stands by it for the routines, as the aerobat's."""
    from machine.aircraft import airfield, grounds, quad
    sky = quad.Sky(grounds.world())

    def struck(x, y, z):
        sky.reset()
        sky.data.qpos[0:3] = (x, y, z)
        sky._mj.mj_forward(sky.model, sky.data)
        return sky._struck(sky.data)
    tree, hangar = grounds.TREES[9], airfield.HOUSES[0]
    seen = []
    for course in (False, True):
        sky.stand(course)
        seen.append((struck(tree[0], 1.0, tree[1]), struck(hangar[0], 1.5, hangar[1])))
    report.check("a routine flies among the airfield's things, the course among its own",
                 seen == [(None, 'house'), ('tree', None)], seen)


def test_ornithopter_dive_and_governor(report):
    """Banked dives tilt past level instead of floating over gate 7, and governor boost holds under vertical load."""
    from machine.aircraft import aerobatics, aerokin, course, grounds, helicopter, ornithopter, pull, weather
    from machine.aircraft.helicopter import kit
    g = ornithopter.GRAVITY
    ay_v, use_v = kit.dive_vertical(-15.0, 0.0, 0.5, True, g, speed=20.0)
    ay_b, use_b = kit.dive_vertical(-30.0, 16.0, 0.5, True, g, speed=20.0)
    w_climb = kit.gov_speed(370.0, 1.14, False, 0.0, 0.0, 1.0, (0.0, 0.0), f_des=2.0 * 2.0 * g, weight=2.0 * g, gravity=g)
    w_mid = kit.gov_speed(370.0, 1.14, False, 0.0, 0.0, 1.0, (0.55 * g, 0.0), f_des=2.0 * g, weight=2.0 * g, gravity=g)
    w_y0 = kit.gov_speed(370.0, 1.14, False, 0.0, 0.0, 1.0, (0.0, 0.0), f_des=2.0 * g, weight=2.0 * g, gravity=g)
    w_ym = kit.gov_speed(370.0, 1.14, False, 0.0, 0.72, 1.0, (0.0, 0.0), f_des=2.0 * g, weight=2.0 * g, gravity=g)
    w_yf = kit.gov_speed(370.0, 1.14, False, 0.0, 1.0, 1.0, (0.0, 0.0), f_des=2.0 * g, weight=2.0 * g, gravity=g)
    cr_dt, cr_lim = 0.01, kit.SO3['head_kp'] * kit.SO3['head_rate_max'] * 0.01
    _r_cr, g_cr = kit.course_rate((0.0, 1.0), {'height': 1.0, 'turn': 0.0, 'slide': 0.0, 'nose': 1.0}, 0.0, cr_dt)
    j0 = kit.jerked(None, (300.0, 0.0, 0.0), (6000.0, 6000.0, 6000.0), 0.01)
    osc_u, osc_i = kit._osc_ang(0.0, 1.0, 0.9), kit._osc_ang(0.0, -1.0, 0.9)
    report.check('dive vector stays upright in vertical fall, tilts past level in banked dive, governor holds on thrust',
                 ay_v > 0.0 and use_v == 0.0 and ay_b < 0.0 and use_b == ay_b
                 and abs(w_climb - 370.0 * 1.14) < 1e-6 and 370.0 < w_mid < 370.0 * 1.14
                 and w_y0 < w_ym < w_yf and abs(g_cr) <= cr_lim + 1e-12
                 and j0 == (60.0, 0.0, 0.0) and osc_u == 0.0 and osc_i == math.pi,
                 'vert=(%.2f,%.2f) bank=(%.2f,%.2f) w=(%.1f,%.1f) yaw=(%.1f,%.1f,%.1f) g_cr=%.4f j0=%s osc=(%.2f,%.2f)' % (
                     ay_v, use_v, ay_b, use_b, w_climb, w_mid, w_y0, w_ym, w_yf, g_cr, j0, osc_u, osc_i))

    solids, dt, tick, bad = grounds.solids(), 0.02, 0.002, []
    for c, kind, seed in ((ornithopter, 'gusty', 4), (ornithopter, 'turbulent', 6), (helicopter, 'turbulent', 6)):
        sky, core, law = c.Sky(solids), c.Core(), aerokin.fresh()
        route, air = aerobatics.routine(c.COURSE_CARD), weather.air(seed, kind)
        w_top = pull.held(pull.I_MAX, c.ROTOR)
        top, whole = c.K_THRUST * w_top * w_top / c.MASS_KG, aerokin.HEADROOM * c.PULL_MAX
        max_g7_err = 0.0
        for k in range(int(40.0 / dt)):
            st = sky.state()
            route['seen'] = dict(aerokin.seen(law, st, dt, c.COURSE_SPHERE, top), spent=False)
            stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
            along = core.plan(law, row, st, dt, whole)
            for _ in range(10):
                ans = core.step(law, row, sky.state(), tick, whole, None, along)
                weather.blown(air, tick)
                sky.step(ans.speeds + ans.controls, tick, air)
            if stage == 'lap' and (route.get('lap') or {}).get('gate') == 7:
                max_g7_err = max(max_g7_err, sky.state()['h'] - row.get('height', sky.state()['h']))
            if sky.hit is not None or ((route.get('lap') or {}).get('laps', 0) >= 1 and (route.get('lap') or {}).get('gate') == 9):
                break
        if sky.hit is not None or max_g7_err > 0.50:
            bad.append((c.__name__.rpartition('.')[2], kind, seed, sky.hit, round(max_g7_err, 3)))
    report.check('ornithopter and helicopter clear gate 7 dive in gusty and turbulent wind with < 0.50 m altitude error',
                 not bad, str(bad))


def test_a_figure_flies_on_the_thrust_its_row_keeps(report):
    """A figure's row tells the share of the thrust that keeps its height through its turns (`kept`): the
    route hands the law that share of `kept_up`, and the helicopter's law asks no thrust of a figure kept at 0."""
    from machine.aircraft import aerobatics
    from machine.aircraft.helicopter import Core, kit
    card = tuple(('flip', dict(aerobatics.HOVER, flip=1.0, kept=kept), 1.0, 0.0, '') for kept in (1.0, 0.5, 0.0))
    route = aerobatics.routine(card)
    kappa = [aerobatics.fly(route, 0.5 + k, ())[1]['kappa'] for k in range(len(card))]
    level = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    asked = kit.stunt_step(Core(), 1.0, 0.0, 1.0, 0.0, 0.0, level, yaw=0.0, rate=0.0, acc_des=(0.0, 9.81, 0.0),
                           dt=0.002, through=0.5, kappa=kappa[2])[2]
    whole = aerobatics.kept_up(1.0)
    report.check('a figure kept at 1, 0.5 and 0 is handed that share of the turn that keeps its height; at 0 no thrust',
                 abs(kappa[0] - whole) < 1e-12 and abs(kappa[1] - 0.5 * whole) < 1e-12 and kappa[2] == 0.0
                 and asked == 0.0, 'kappa %s, asked %.3f N' % ([round(k, 4) for k in kappa], asked))


def test_a_rows_mode_is_taken_at_once(report):
    """A row eased from a side-on tic-toc (nose -2) into a hover (1) is the hover's at once, never the inverted
    code between; a nose's weight from 1 to 0 eases."""
    from machine.aircraft import aerobatics
    toc, free = dict(aerobatics.HOVER, nose=-2.0), dict(aerobatics.HOVER, nose=0.0)
    out = [aerobatics.eased(toc, aerobatics.HOVER, into, 1.0)['nose'] for into in (0.1, 0.5, 0.9)]
    into = [aerobatics.eased(aerobatics.HOVER, toc, x, 1.0)['nose'] for x in (0.1, 0.5)]
    half = aerobatics.eased(aerobatics.HOVER, free, 0.5, 1.0)['nose']
    report.check("a mode's nose is the next row's at once both ways; a weight eases",
                 out == [1.0, 1.0, 1.0] and into == [-2.0, -2.0] and abs(half - 0.5) < 1e-12,
                 'out %s, into %s, half %.3f' % (out, into, half))


def _hovered(tail):
    """The helicopter's cyclic 3 s into a hover at 2 m, its last step told the tail pushes `tail` N (None: as it does)."""
    from machine.aircraft import aerokin, helicopter
    sky, core, law, dt = helicopter.Sky(), helicopter.Core(), aerokin.fresh(), 1.0 / 240.0
    row = dict(helicopter.STUNTS['hover'], height=2.0)
    for _ in range(int(3.0 / dt)):
        ans = core.step(law, row, sky.state(), dt, helicopter.PULL_MAX)
        sky.step(ans.speeds + ans.controls, dt)
    st = sky.state()
    return core.step(law, row, dict(st, tail=st['tail'] if tail is None else tail), dt, helicopter.PULL_MAX).controls[1:3]


def test_a_nose_stop_tilts_nothing(report):
    """The helicopter's tail pushes the frame aside as it stops a pirouette: the law leans against the push that holds
    the rotor's drag only - leant into the stop's own (8.6 N at 170 rad/s^2), it tipped 17 deg after the push was gone."""
    cyclic = (_hovered(None), _hovered(8.6))
    report.check("a stop's push on the tail asks no tilt of the hover", cyclic[0] == cyclic[1],
                 'cyclic %s and %s' % cyclic)


def _faced(facing):
    """The helicopter's heading, deg, 5 s into a free row at 4 m/s told to face 90 deg by `facing`, from a hover facing 0."""
    from machine.aircraft import aerokin, helicopter
    sky, core, law, dt = helicopter.Sky(), helicopter.Core(), aerokin.fresh(), 1.0 / 240.0
    hover = dict(helicopter.STUNTS['hover'], height=3.0)
    free = dict(hover, home=0.0, lined=0.0, speed=4.0, face=math.radians(90.0), facing=facing)
    for k in range(int(9.0 / dt)):
        ans = core.step(law, hover if k * dt < 4.0 else free, sky.state(), dt, helicopter.PULL_MAX)
        sky.step(ans.speeds + ans.controls, dt)
    return math.degrees(math.atan2(law['heading'][1], law['heading'][0]))


def test_a_row_comes_round_to_its_heading(report):
    """A row told a world heading (`face`, by its share `facing`) comes round to it however the craft was turned before -
    the aerobat's box turn left the next dash 60-90 deg off the runway; told none, a free row keeps its own."""
    from machine.aircraft import aerobat, aerokin
    told, kept = _faced(1.0), _faced(0.0)
    core, law = aerobat.Core(), aerokin.fresh()
    core.airborne = True
    st = {'vel': (0.0, 0.0, 0.0), 'at': (0.0, 10.0, 0.0), 'h': 10.0}
    asked = [core.yawed(law, dict(aerobat.STUNTS['high'], face=math.radians(90.0), facing=f), st)[0] for f in (1.0, 0.0)]
    report.check('the helicopter comes round to the heading its row tells and keeps its own told none; the aerobat asks it',
                 abs(told - 90.0) < 1.0 and abs(kept) < 1.0 and asked[0] > 0.0 and asked[1] == 0.0,
                 'helicopter %.1f and %.1f deg, the aerobat asked %.2f and %.2f rad/s' % (told, kept, *asked))


def test_a_quad_figure_flies_to_its_reference(report):
    """The quad's figure flown to its reference (`figured`): a half roll then a flip back to back go on from the roll's
    reference, a hover between starts anew; a flip asks the roll a frame lies off its reference back; a row asking its
    way flips across it whatever the frame's yaw, one not about the frame's wing; no floor's pull upside down."""
    from machine.aircraft import aerobatics, figured
    law, level, dt, still = {}, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], 0.01, (0.0, 0.0, 0.0)
    told = {'loop': (228.8, 26.2), 'least': 2.0}
    figured.asked(law, dict(aerobatics.HOVER, roll=2.5, through=0.5), level, still, dt, **told)
    kept = law['figure']
    figured.asked(law, dict(aerobatics.HOVER, flip=-2.5, through=0.0), level, still, dt, **told)
    chained = (law['figure'] is not None and abs(law['figure'][0][0] - kept[0][0]) < 1e-12
               and abs(kept[0][0] - 1.0) > 1e-3)
    figured.asked(law, dict(aerobatics.HOVER), level, still, dt, **told)
    reset = law['figure'] is None
    rolled = figured._spun(level, (0.0, 0.0, 1.0), 0.2)
    nose = figured.asked({'figure': level}, dict(aerobatics.HOVER, flip=-2.5, through=0.0), rolled, still, dt, **told)[1]
    yawed, fast = figured._spun(level, (0.0, 1.0, 0.0), 0.5 * math.pi), (0.0, 0.0, 10.0)
    way, own = (figured.asked({}, dict(aerobatics.HOVER, flip=-1.0, through=0.5, way=w), yawed, fast, dt, **told)
                for w in (1.0, 0.0))
    over = figured.floor((0.0, 0.0, 0.0), (30.0, 0.0), (26.2, 26.2), 100.0, -1.0)
    report.check("a quad's figures chain, drain the other axis, flip across a way asked and about the wing else",
                 chained and reset and nose > 1.0 and abs(way[0]) < 1e-9 and abs(way[1]) > 1.0
                 and abs(own[1]) < 1e-9 and abs(own[0]) > 1.0 and over == 0.0,
                 'chained %s, reset %s, nose asked %.2f rad/s, way (%.2f, %.2f), own (%.2f, %.2f), floor inverted %.1f' % (
                     chained, reset, nose, way[0], way[1], own[0], own[1], over))

def test_helicopter_home_stays_upright(report):
    """The helicopter entering a stationary home catch from cruise stays upright under 90 deg, on its page's steps
    (`flights.stepped`)."""
    from machine.aircraft import aerobatics, aerokin, helicopter
    from tools.sim import flights
    sky, core, law = helicopter.Sky(), helicopter.Core(), aerokin.fresh()
    hover = dict(aerobatics.HOVER, height=2.5, pace=4.0, lean=12.0)
    for _ in range(round(2.5 / flights.STEP_S)):
        for _pass in flights.stepped(sky, core, law, hover, helicopter.PULL_MAX):
            pass
    cruise = dict(aerobatics.HOVER, height=2.5, pace=10.0, speed=9.0, home=0.0, lean=30.0)
    for _ in range(round(1.2 / flights.STEP_S)):
        for _pass in flights.stepped(sky, core, law, cruise, helicopter.PULL_MAX):
            pass
    peak_tilt = 0.0
    catch = dict(helicopter.STUNTS['catch'], height=2.5, x=0.0, z=0.0, home=1.0)
    for _ in range(round(2.0 / flights.STEP_S)):
        for _pass in flights.stepped(sky, core, law, catch, helicopter.PULL_MAX):
            r11 = float(sky.state()['turn'][1][1])
            peak_tilt = max(peak_tilt, math.degrees(math.acos(max(-1.0, min(1.0, r11)))))
    report.check('stationary home return keeps the helicopter upright (< 90 deg)',
                 peak_tilt < 90.0, 'peak %.1f deg' % peak_tilt)


ROSTER = (test_the_quad_sweeps, test_the_helicopter_and_the_ornithopter_sweep,
          test_the_routines_fly_the_airfield, test_ornithopter_dive_and_governor,
          test_a_figure_flies_on_the_thrust_its_row_keeps, test_a_rows_mode_is_taken_at_once,
          test_a_nose_stop_tilts_nothing, test_a_row_comes_round_to_its_heading,
          test_a_quad_figure_flies_to_its_reference, test_helicopter_home_stays_upright)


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
