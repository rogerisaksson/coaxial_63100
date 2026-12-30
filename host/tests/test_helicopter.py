"""The 3D helicopter and the ornithopter in MuJoCo, and with the aerobat their boards and views."""
import math
import os
import sys

from tools.dev.focus import chosen
from machine.aircraft import aerobat, aerobatics, aerokin, aerolisp, course, grounds, helicopter, ornithopter, pull, quad, senses, weather
from views_kit import Report
from rotary_kit import test_rotary_lqr_step_and_gust, test_rotary_overshoot_and_speed, test_the_cards_keep_their_decks
from helicopter_boards_kit import test_a_flight_hosts_its_boards, test_helicopter_boards_and_view


def test_helicopter_stunt_routine(report):
    """`helicopter` and `ornithopter` fly their cards in MuJoCo on their page's steps (`flights.stepped`; the aerobat:
    `test_aerobat`)."""
    from cores_kit import transition_violations
    from tools.sim import flights
    runs = {}
    for craft in (helicopter, ornithopter):
        sky, core, law = craft.Sky(), craft.Core(), aerokin.fresh()
        route = aerobatics.routine(craft.CARD)
        pull_max = craft.PULL_MAX
        by_stage, stages, recs, prev_c, prev_w = {}, [], [], None, None
        for step_idx in range(round(115.0 / flights.STEP_S)):
            stage, row = aerobatics.fly(route, step_idx * flights.STEP_S, ('held', 'fit') if law['held'] else ('fit',))
            for state, ans in flights.stepped(sky, core, law, row, pull_max):
                shown = aerokin.FALL if stage == 'burn' and law['doing'] == aerokin.FALL else stage
                if not stages or stages[-1] != shown:
                    stages.append(shown)
                ctrl, spin = ans.controls, tuple(float(x) for x in state['spin'])
                dc = 0.0 if prev_c is None else max(abs(a - b) for a, b in zip(ctrl, prev_c))
                aa = 0.0 if prev_w is None else max(abs(a - b) / 0.002 for a, b in zip(spin, prev_w))
                recs.append((stage, dc, aa))
                prev_c, prev_w = ctrl, spin
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(state['turn'][1][1])))))
                by_stage.setdefault(stage, []).append({
                    'h': state['h'], 'v': state['v'], 'tilt': tilt, 'r11': float(state['turn'][1][1]),
                    'lift': state['lift'], 'coll': ans.controls[0], 'cyc_p': abs(ans.controls[1]),
                    'cyc_r': abs(ans.controls[2]), 'held': law['held'], 'z': float(state['at'][2]),
                    'vz': float(state['vel'][2]), 'hdg': law['heading'][0],
                    'r': math.hypot(float(state['at'][0]), float(state['at'][2])),
                    'borne': -state['lift'] * sky.ground(ans.controls[0])})
            if stages[-2:] == ['land', 'idle']:
                break
        runs[craft] = (sky, by_stage, stages, transition_violations(recs))

    sky, by_stage, stages, heli_v = runs[helicopter]
    hover, funnel, spiral = by_stage['hover'], by_stage['funnel'], by_stage['spiral']
    low, up, high = (helicopter.STUNTS[k]['height'] for k in ('hover', 'spiral', 'high'))
    report.check('upright hover holds %.2f m on positive collective' % low,
                 abs(hover[-1]['h'] - low) < 0.05 and hover[-1]['lift'] > 18.0 and hover[-1]['held'])
    report.check('funnel banks > 22 deg on the orbit and spiral climbs to %.1f m' % up,
                 max(p['tilt'] for p in funnel) > 22.0 and max(p['r'] for p in funnel) > 2.0
                 and abs(spiral[-1]['h'] - up) < 0.1)
    inv, piro_inv, tictoc = by_stage['inverted'], by_stage['piro-inv'], by_stage['tic-toc']
    low = -0.5 * helicopter.GRAVITY / helicopter.PULL_MAX      # negative collective: past half a hover's share
    report.check('inverted hover and inverted pirouette fly upside-down on negative collective, '
                 'the floor bearing its share',
                 inv[-1]['tilt'] > 170.0 and inv[-1]['r11'] < -0.98 and inv[-1]['borne'] > 18.0
                 and inv[-1]['coll'] < low and inv[-1]['held'] and inv[-1]['r'] < aerokin.HELD_SPOT_M
                 and min(p['tilt'] for p in piro_inv) > 165.0 and max(p['coll'] for p in piro_inv) < low)
    report.check('elevator tic-tocs rock across 90 deg vertical snapping collective + and -',
                 min(p['tilt'] for p in tictoc) < 60.0 and max(p['tilt'] for p in tictoc) > 120.0
                 and max(p['lift'] for p in tictoc) > 25.0 and min(p['lift'] for p in tictoc) < -20.0
                 and min(p['h'] for p in tictoc) > helicopter.STUNTS['tictoc']['height'] - 0.2)
    pflip, roll = by_stage['piro-flip'], by_stage['roll']
    report.check('3D piro-flip stirs pitch/roll cyclic while flipping and axial roll recovers at %.2f m'
                 % high,
                 min(p['r11'] for p in pflip) < -0.85 and max(p['cyc_p'] for p in pflip) > 0.25
                 and max(p['cyc_r'] for p in pflip) > 0.25 and min(p['r11'] for p in roll) < -0.85
                 and min(p['h'] for p in pflip + roll) > high - 0.2)
    full_tilt, burn, hold, land = (by_stage[k] for k in ('full tilt', 'burn', 'hold', 'land'))
    report.check('full tilt climbs past 12 m on the governed head and the burn arrests at 10 cm',
                 max(p['v'] for p in full_tilt) > 9.0 and max(p['h'] for p in burn) > 12.0
                 and min(p['lift'] for p in burn if p['r11'] > 0.5) < 2.0
                 and stages.count('fall') == 1 and stages.count('burn') == 1
                 and abs(hold[-1]['h'] - helicopter.FLOOR_M) < 0.04 and hold[-1]['held']
                 and land[-1]['h'] < 0.02 and land[-1]['hdg'] > 0.99 and sky.hit is None)

    c_sky, c_by, c_st, orni_v = runs[ornithopter]
    hov, orb, inv, cpg, tum = (c_by[k] for k in ('hover', 'spiral', 'dive', 'wing-rock', 'slash'))
    ft, burn, hold, land = (c_by[k] for k in ('full tilt', 'burn', 'hold', 'land'))
    report.check('aircraft.ornithopter flies its routine and arrests over the floor',
                 abs(hov[-1]['h'] - ornithopter.STUNTS['hover']['height']) < 0.06 and hov[-1]['held']
                 and abs(orb[-1]['h'] - ornithopter.STUNTS['thermal_spiral']['height']) < 0.1
                 and inv[-1]['r11'] < -0.97 and inv[-1]['lift'] < -17.0
                 and min(p['tilt'] for p in cpg) < 65.0 and max(p['tilt'] for p in cpg) > 115.0
                 and min(p['r11'] for p in tum) < -0.80 and max(p['v'] for p in ft) > 9.0
                 and max(p['h'] for p in burn) > 12.0 and min(p['lift'] for p in burn if p['r11'] > 0.5) < 2.0
                 and c_st.count('fall') == 1 and abs(hold[-1]['h'] - ornithopter.FLOOR_M) < 0.05
                 and land[-1]['h'] < 0.02 and land[-1]['hdg'] > 0.99 and c_sky.hit is None)
    report.check('helicopter and ornithopter stage changes stay within adjacent control and angular-acceleration maxima',
                 not heli_v[0] and not heli_v[1] and not orni_v[0] and not orni_v[1],
                 'heli=%s orni=%s' % (heli_v, orni_v))


def test_helicopter_wind_observer_and_inverted_hold(report):
    """The three flip from `high` to their inverted rows once their air has come to its kind
    (`weather.EASE_S`) and track its gusts: flipped at 5 s, the ornithopter had read none of a
    wind come over 8 s. The helicopter and the ornithopter on their page's steps (`flights.stepped`), the aerobat a
    pass of 1/120 s."""
    from tools.sim import flights
    flip = weather.EASE_S + 2.0
    for c, inv_row in ((helicopter, helicopter.INVERTED),
                       (ornithopter, ornithopter.SANDSTORM_DIVE),
                       (aerobat, aerobat.STUNTS['high'])):
        sky, core, law, air = c.Sky(), c.Core(), aerokin.fresh(), weather.air(7, 'gusty')
        if c is aerobat:
            dt = 1.0 / 120.0
            for k in range(int((flip + 5.0) / dt)):
                weather.blown(air, dt)
                ans = core.step(law, c.STUNTS['high'] if k * dt < flip else inv_row, sky.state(), dt, c.PULL_MAX)
                sky.step(ans.speeds + ans.controls, dt, air)
        else:
            for k in range(round((flip + 5.0) / flights.STEP_S)):
                row = c.STUNTS['high'] if k * flights.STEP_S < flip else inv_row
                for _state, ans in flights.stepped(sky, core, law, row, c.PULL_MAX, air):
                    pass
        st = sky.state()
        act, est = weather.wind_at(air['wind'], st['h'], air['steady']), ans.wind
        # Gusty, the aerobat's figures higher by its law's margin.
        aim = inv_row['height'] + (core.margin(inv_row) if c is aerobat else 0.0)
        report.check('%s wind observer tracks gusty wind while holding its hover' % c.__name__,
                     abs(st['h'] - aim) < 0.1
                     and float(st['turn'][1][1]) * (-1.0 if c is aerobat else 1.0) < -0.90
                     and (act[0] * est[0] + act[2] * est[2]) > 0.5 and sky.hit is None)


def test_helicopter_course_laps(report):
    """The helicopter and the ornithopter fly the 16-gate course in wind on their own derived
    spheres and dedicated lines, and land on gate 0's heading (the aerobat its airfield's:
    `test_aerobat`)."""
    g = quad.GRAVITY
    h_sp, o_sp = helicopter.COURSE_SPHERE, ornithopter.COURSE_SPHERE
    h_half, o_half = helicopter.course_sphere(2.0 * g), ornithopter.course_sphere(2.0 * g)
    report.check('helicopter and ornithopter derive distinct headroom spheres and race lines',
                 h_sp > 2.5 * g and o_sp > 2.8 * g and h_sp != o_sp
                 and h_sp < aerokin.HEADROOM * helicopter.PULL_MAX
                 and o_sp < aerokin.HEADROOM * ornithopter.PULL_MAX
                 and course.FLOOR * g <= h_half < h_sp and course.FLOOR * g <= o_half < o_sp
                 and course.HELI_WAYS != course.ORNI_WAYS,
                 'heli %.2f g, orni %.2f g, derated %.2f / %.2f g' % (
                     h_sp / g, o_sp / g, h_half / g, o_half / g))
    solids, dt, tick = grounds.solids(), 0.02, 0.002
    for c in (helicopter, ornithopter):
        sky, core, law = c.Sky(solids), c.Core(), aerokin.fresh()
        route, air, eyes = aerobatics.routine(c.COURSE_CARD), weather.air(7, 'gusty'), senses.eyes(7)
        w_top = pull.held(pull.I_MAX, c.ROTOR)
        top, whole = c.K_THRUST * w_top * w_top / c.MASS_KG, aerokin.HEADROOM * c.PULL_MAX
        have, stages, max_dc, sum_dc, n_lap, prev_c, end_l = c.COURSE_SPHERE, [], 0.0, 0.0, 0, (0.0, 0.0), None
        for k in range(int(100.0 / dt)):
            st = senses.told(eyes, sky.state(False))
            route['seen'] = dict(aerokin.seen(law, st, dt, have, top), spent=False)
            stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
            if not stages or stages[-1] != stage:
                stages.append(stage)
            along = core.plan(law, row, st, dt, whole)
            for _ in range(10):
                ans = core.step(law, row, senses.told(eyes, sky.state(False), tick), tick, whole, None, along)
                weather.blown(air, tick)
                sky.step(ans.speeds + ans.controls, tick, air)
            if stage == 'lap':
                cyc = ans.controls[1:3]
                dc = max(abs(cyc[0] - prev_c[0]), abs(cyc[1] - prev_c[1]))
                max_dc, sum_dc, n_lap, prev_c = max(max_dc, dc), sum_dc + dc, n_lap + 1, cyc
            elif stage == 'land':
                end_l = (sky.state()['h'], abs(sky.state()['vel'][2]), law['heading'][0])
            if sky.hit is not None or (len(stages) > 6 and stage == 'idle'):
                break
        report.check('%s laps the 16-gate course in gusty wind and lands' % c.__name__,
                     sky.hit is None and (route.get('lap') or {}).get('laps', 0) >= 1
                     and stages[-2:] == ['land', 'idle'] and end_l is not None
                     and end_l[0] < 0.025 and end_l[1] < 0.03 and end_l[2] > 0.99
                     and sum_dc / max(1, n_lap) < 0.14 and max_dc < 2.0,
                     'hit %s, laps %s, %s, landed %s' % (
                         sky.hit, (route.get('lap') or {}).get('laps'), stages[-3:], end_l))


def test_lisp_manifests_and_validation(report):
    """Shared Lisp blocks compile alone and into the four crafts' files; cooling and errors check."""
    from machine.body import heat
    hm, qm, om, am = helicopter.MANIFEST, quad.MANIFEST, ornithopter.MANIFEST, aerobat.MANIFEST
    mdir = os.path.dirname(os.path.abspath(helicopter.LISP_PATH))
    shared_files = ('aerodynamics.lisp', 'dynamics.lisp', 'kinematics.lisp')
    shared = []
    for name in shared_files:
        with open(os.path.join(mdir, name), encoding='utf-8') as fh:
            shared.append(aerolisp.compile_manifest(fh.read()))
    report.check('shared Lisp files compile and puzzle into helicopter, quadcopter, ornithopter, and aerobat',
                 shared[0]['aerodynamics']['name'] == 'shared' and shared[1]['dynamics']['name'] == 'shared'
                 and shared[2]['kinematics']['name'] == 'shared' and len(shared[2]['stunts']) == 17
                 and all(m['includes'] == shared_files + (own + '.lisp',)
                         for m, own in zip((hm, qm, om, am), ('helicopter', 'quadcopter', 'ornithopter', 'aerobat')))
                 and (hm['vehicle'], qm['vehicle'], om['vehicle'], am['vehicle']) == (
                     'helicopter_3d', 'quadcopter', 'ornithopter_dune', 'aerobat_3d')
                 and [s.sequence_id for s in hm['streams']] == [301, 302, 303, 304, 305, 306]
                 and [s.sequence_id for s in om['streams']] == [401, 402, 403, 404, 405, 406]
                 and [s.sequence_id for s in am['streams']] == [501, 502, 503, 504, 505, 506]
                 and len(helicopter.CARD) == 44 and len(ornithopter.CARD) == 27 and len(aerobat.CARD) == 39)

    told = [row for row in qm['routines']['quadcopter'] if row[1] is not None]        # its line's figures between them
    flown = [row for row in aerobatics.CARD if isinstance(row[1], dict)]
    try:
        quad.sized(0.75)
        aerobatics.sized()
        aerokin.sized()
        scaled_h = next(row for row in aerobatics.CARD if row[0] == 'descend')[1]['height']
    finally:
        quad.sized(1.0)
        aerobatics.sized()
        aerokin.sized()
    report.check('quadcopter.lisp drives quad, aerobatics, and aerokin and resizes under quad.sized',
                 qm is helicopter.QUAD_MANIFEST and qm['aerodynamics']['name'] == 'quadcopter'
                 and [s.sequence_id for s in qm['streams']] == [101, 102, 103, 104]
                 and [row[0] for row in told] == ['idle', 'spool', 'descend', 'land'] == [row[0] for row in flown]
                 and all(a[1] == dict(b[1], x=a[1]['x'], z=a[1]['z']) for a, b in zip(flown, told))
                 and abs(scaled_h - quad.STUNTS['stand']['height'] * 0.75) < 1e-9 and abs(aerobatics.HOVER['height'] - 0.3) < 1e-9)

    sf, nf = heat.cooling_state(25.0, quad.COOLING), dict(quad.COOLING, fan_temp_on=500.0, fan_temp_full=600.0)
    sn = heat.cooling_state(25.0, nf)
    for _ in range(400):
        heat.step_cooling(sf, 85.0, 25.0, 1.0, 0.0, quad.COOLING)
        heat.step_cooling(sn, 85.0, 25.0, 1.0, 0.0, nf)
    s_on, s_cut = (heat.step_board_cooling(heat.cooling_state(25.0, quad.COOLING), 0.0, 63.0, 1.0, 0.0, quad.COOLING, switching=sw)
                   for sw in (True, False))
    report.check('finned aluminium heatsink + fan cooling model is stable and tracks switching loss',
                 quad.COOLING == helicopter.COOLING == ornithopter.COOLING == aerobat.COOLING
                 and sf['switches_c'] > sf['sink_c'] > 25.0 and sf['fan_duty'] > 0.3
                 and sf['sink_c'] + 25.0 < sn['sink_c'] and s_on['switches_c'] > s_cut['switches_c'] + 0.5)

    bad_cases = (
        ('(defunknown x)', 'unknown'), ('(include "no_such.lisp")', 'no_such.lisp'),
        ('(defaerodynamics h (warp_drive (x 1.0)))', 'warp_drive'),
        ('(defaerodynamics h (main_rotor (disc_height 0.1m)))', 'missing fields'),
        ('(defdynamics h (rigid_body (mass 2.0kg)))', 'missing fields'),
        ('(defdynamics h (impedance (stiffness warp_axis 1.0)))', 'warp_axis'),
        ('(defkinematics h (envelope (floor_height 1.0knots)))', '1.0knots'),
        ('(defstunt s (base no_such_stunt) (height 1.0m))', 'no_such_stunt'),
        ('(defroutine r (stage p (stunt no_stunt) (duration 1.0s)))', 'no_stunt'),
        ('(defroutine empty_routine)', 'defroutine requires'),
        ('(stream_inject (sequence_id not_an_int))', 'integer'),
        ('(defblock unknown_kind b (x 1.0))', 'no block kind'),
        ('(defaerodynamics h (use no_such_block))', 'unknown aerodynamics block'),
        ('(defvehicle empty_v)', 'defvehicle requires'),
    )
    refused = 0
    for src, clue in bad_cases:
        try:
            aerolisp.compile_manifest(src)
        except SyntaxError as exc:
            refused += int(clue in str(exc))
    report.check('aerolisp.compile_manifest refuses malformed forms with SyntaxError',
                 refused == len(bad_cases), '%d/%d refused' % (refused, len(bad_cases)))


def test_helicopter_streams(report):
    """Compiled `stream_inject` payloads translate to stunt rows."""
    rows, orows, arows = ([c.row_from_payload(p) for p in c.STREAMS] for c in (helicopter, ornithopter, aerobat))
    rcpg = helicopter.row_from_payload(aerolisp.compiled(
        '(stream_inject (cpg_config (enable true) (frequency 1.25Hz) (amplitude mode_attitude_roll 52.0deg)))')[0])
    report.check('compiled stream_inject payloads #301..#506 and roll CPG translate to stunt rows',
                 rows[0]['height'] == 1.5 == orows[0]['height'] == arows[0]['height']
                 and rows[2]['nose'] == -1.0 == orows[2]['nose'] == arows[2]['nose']
                 and rows[3]['nose'] == -2.0 == orows[3]['nose'] == arows[3]['nose']
                 and rcpg['nose'] == -3.0 and rows[5]['pace'] == 100.0)


ROSTER = (
    test_lisp_manifests_and_validation,
    test_helicopter_stunt_routine,
    test_helicopter_streams,
    test_helicopter_wind_observer_and_inverted_hold,
    test_helicopter_course_laps,
    test_rotary_overshoot_and_speed,
    test_rotary_lqr_step_and_gust,
    test_the_cards_keep_their_decks,
    test_helicopter_boards_and_view, test_a_flight_hosts_its_boards,
)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
