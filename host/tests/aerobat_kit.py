"""Aerobat two-board wind, torque-roll tail-fin stability and tightened obstacle-course checks."""
import math

#: The constant winds' seeds a wind's clause is flown in: held where most of them hold it, none struck - one
#: flight of a low figure is one sample of a knife edge.
WINDS = (1, 2, 3)
#: The states of its rolling harrier, 0.02 s each, its tail is on the runway in at the least: at 0.515 m and 7.6 m/s, 5.
SCRAPED = 15
#: The card's figures flown off the floor, the seeds an air is flown from, and the least a point of the frame
#: keeps off the floor in them, m: its scraping figures - the passes, the hangs, the landing - are the floor's own.
AIRBORNE = ('rifle-roll', 'wall', 'lomcevak', 'hang', 'pop-up', 'pop-top', 'top', 'box-turn', 'inverted-harrier',
            'dash-back', 'wall-back', 'catch', 'harrier', 'home', 'waterfall', 'snap-roll')
DECK_SEEDS, CLEAR_M = (2, 4), 0.10


def _check_home_and_jerk(report):
    """Aerobat exports `solved.jerk` and keeps `dash -> home` elevator steps below 0.15 at 120 Hz."""
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, solved
    from machine.aircraft.aerobat import airframe
    want = solved.jerk(airframe.AERO, airframe.DYNAMICS)
    card = (('idle', aerobatics.DOWN, 0.2, 0.0, 'fit'), ('spool', aerobatics.PRESSED, 0.5, 0.5, ''),
            ('lift', aerobat.STUNTS['takeoff'], 3.6, 1.0, ''), ('dash', aerobat.STUNTS['dash'], 2.5, 0.5, ''),
            ('home', aerobat.STUNTS['high'], 3.0, 1.2, 'held'))
    dt = 1.0 / 120.0
    sky, core, law, route = aerobat.Sky(airfield.solids()), aerobat.Core(), aerokin.fresh(), aerobatics.routine(card)
    sky.stand(False)
    prev_e, max_de = None, 0.0
    for k in range(int(10.5 / dt)):
        stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
        ans = core.step(law, row, sky.state(), dt, aerobat.PULL_MAX)
        sky.step(ans.speeds + ans.controls, dt)
        if prev_e is not None and stage == 'home':
            max_de = max(max_de, abs(ans.controls[1] - prev_e))
        prev_e = ans.controls[1]
    report.check('aerobat exports solved.jerk and keeps dash-to-home elevator step under 0.15',
                 airframe.JERK == want and sky.hit is None and max_de < 0.15,
                 'jerk=%s max_de=%.3f hit=%s' % (tuple(round(x, 1) for x in airframe.JERK), max_de, sky.hit))


def test_aerobat_keeps_its_deck(report):
    """The card in every air from DECK_SEEDS (`tools.sim.decked`), a process a flight - the seeds an inverted harrier
    asked a metre struck the floor from in gusts: nothing struck, every flight landed, no point of the frame within
    CLEAR_M of the floor in a figure flown off it."""
    from machine.aircraft import weather
    from tools.sim import decked
    _check_home_and_jerk(report)
    got = decked.flights([('aerobat', air, seed) for air in weather.AIR for seed in DECK_SEEDS])
    bad = [(f['air'], f['seed'], f['hit'] or 'not landed') for f in got if f['hit'] or not f['landed']]
    low = min((row['low'] for f in got for row in f['rows'] if row['name'] in AIRBORNE), default=math.nan)
    report.check('%d flights in %d airs: nothing struck, every one landed; no point of the frame within %.2f m of '
                 'the floor in a figure flown off it' % (len(got), len(weather.AIR), CLEAR_M),
                 not bad and low >= CLEAR_M, '%s; the lowest %.3f m' % (bad[:3] or 'all landed', low))


def check_aerobat_page_in_wind(report):
    """The aerobat's live two-board page flies its opening and course in calm, gusty and turbulent air with no strike."""
    from coaxial import Coaxial63100, SIMULATED
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, weather
    from terminal.views.aerobat import flight as af
    rows = []
    for kind, seed in (('calm', 1), ('gusty', 3), ('turbulent', 1)):
        rotors = [af.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in af.ROTORS]
        try:
            sky, route, law, fl = aerobat.Sky(airfield.solids()), aerobatics.routine(af.CARD), aerokin.fresh(), af.fresh()
            fl['air'] = weather.air(seed, kind=kind)
            clock, seen = 0.0, set()
            for _ in range(int(75.0 / 0.02)):
                for clock, _fr in af.passed(rotors, sky, route, law, fl, clock, 0.02):
                    seen.add(fl['stage'])
                if fl['crashes'] > 0:
                    break
            rows.append((kind, seed, fl['crashes'], 'prop-hang' in seen and 'knife pass' in seen))
        finally:
            for r in rotors:
                r['rig'].board.drive.off()
                r['rig'].gates.off()
                r['rig'].close()
    report.check('aerobat live two-board page flies calm, gusty and turbulent winds with zero strikes',
                 all(c == 0 and ok for _k, _s, c, ok in rows), str(rows))


def check_aerobat_torque_roll_and_course(report):
    """Knife pass, tail-skimming rolling harrier and torque-roll span the full runway cleanly;
    tightened course pushes 3.2+ g cleanly."""
    from coaxial import Coaxial63100, SIMULATED
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, weather
    from machine.aircraft.aerobat.observer import tail_kinematics
    from terminal.views.aerobat import flight as af
    rc, rs = math.cos(airfield.RUNWAY_RAD), math.sin(airfield.RUNWAY_RAD)
    lo_a, hi_a = airfield.RUNWAY_ALONG
    rotors = [af.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in af.ROTORS]
    try:
        tr_rows, short = {}, []
        for kind, sd in (('still', 0),) + tuple(('constant', sd) for sd in WINDS):
            sky, route, law, fl = aerobat.Sky(airfield.solids()), aerobatics.routine(af.CARD), aerokin.fresh(), af.fresh()
            sky.stand(False)
            fl['air'] = None if kind == 'still' else weather.air(sd, kind=kind)
            fl['eyes'] = None
            vfin_id, hstab_id = sky.model.geom('vfin').id, sky.model.geom('hstab').id
            clock, ke, rh, pts = 0.0, [], [], []
            rh_dmin, tr_dmin, rh_touches, tr_touches, max_werr = 9.0, 9.0, 0, 0, 0.0
            for _ in range(int(75.0 / 0.02)):
                for clock, fr in af.passed(rotors, sky, route, law, fl, clock, 0.02):
                    at, t = [float(x) for x in fr['at']], fr['turn']
                    d_tail = tail_kinematics(fr['h'], t, fr['vel'], fr['spin'])[0]
                    tail_hit = any(
                        c.dist <= 0.0 and (c.geom1 in (vfin_id, hstab_id) or c.geom2 in (vfin_id, hstab_id))
                        for c in sky.data.contact[:sky.data.ncon])
                    if fl['stage'] == 'knife pass' and abs(fl['row'].get('knife', 0.0)) > 0.99:
                        ke.append((at[0] * rs + at[2] * rc, abs(float(t[1][0])), abs(float(t[1][2])), clock))
                    elif fl['stage'] == 'rolling harrier' and fl['row'].get('roll', 0.0) > 0.0:
                        tx = at[0] - aerobat.TAIL_PIN_M * float(t[0][1])
                        ty = at[1] - aerobat.TAIL_PIN_M * float(t[1][1])
                        tz = at[2] - aerobat.TAIL_PIN_M * float(t[2][1])
                        rh.append((at[0] * rs + at[2] * rc, tx * rc - tz * rs, ty,
                                   math.degrees(math.asin(max(-1.0, min(1.0, float(t[1][1])))))))
                        rh_dmin, rh_touches = min(rh_dmin, d_tail), rh_touches + int(tail_hit)
                    elif fl['stage'] == 'torque-roll':
                        tx = at[0] - aerobat.TAIL_PIN_M * float(t[0][1])
                        ty = at[1] - aerobat.TAIL_PIN_M * float(t[1][1])
                        tz = at[2] - aerobat.TAIL_PIN_M * float(t[2][1])
                        pts.append((tx * rs + tz * rc, tx * rc - tz * rs, ty,
                                    math.degrees(math.acos(max(-1.0, min(1.0, float(t[1][1]))))),
                                    math.degrees(float(fr['spin'][1]))))
                        tr_dmin, tr_touches = min(tr_dmin, d_tail), tr_touches + int(tail_hit)
                    if kind == 'still' and fl['stage'] == 'torque-roll':
                        max_werr = max(max_werr, math.hypot(fl['core'].wind[0], fl['core'].wind[2]))
                if fl['crashes'] > 0 or (pts and fl['stage'] != 'torque-roll'):
                    break
            mid = [p for p in pts if -10.0 <= p[0] <= 20.0]
            # the knife where the line and the law both say knife: the row's knife is read LEAD_S[1] s ahead,
            # so the aerobat's own place on the line is knife from LEAD_S[1] s into the row's
            ke = [p for p in ke if p[3] >= ke[0][3] + airfield.LEAD_S[1]]
            rh_m = [p for p in rh if -14.0 <= p[0] <= 26.0]
            if not (ke and mid and rh_m):       # a card never flown through: a rotor not started, a strike
                short.append((kind, sd, fl['stage'], fl['crashes'], rotors[0]['fault']))
                continue
            tr_rows[kind if kind == 'still' else sd] = (
                fl['crashes'], (min(p[0] for p in ke), max(p[0] for p in ke),
                                min(p[1] for p in ke), max(p[2] for p in ke)),
                (min(p[0] for p in pts), max(p[0] for p in pts)),
                max(p[1] for p in mid) - min(p[1] for p in mid),
                max(p[1] for p in pts) - min(p[1] for p in pts),
                max(p[2] for p in pts) - min(p[2] for p in pts),
                max(p[3] for p in mid) - min(p[3] for p in mid),
                max(p[4] for p in pts),
                (min(p[0] for p in rh), max(p[0] for p in rh),
                 max(p[1] for p in rh_m) - min(p[1] for p in rh_m),
                 max(p[2] for p in rh_m) - min(p[2] for p in rh_m),
                 max(p[3] for p in rh_m) - min(p[3] for p in rh_m)),
                (rh_dmin, rh_touches, tr_dmin, tr_touches, max_werr))
        sky, route, law, fl = aerobat.Sky(airfield.solids()), aerobatics.routine(airfield.CARD), aerokin.fresh(), af.fresh()
        fl['air'] = None
        fl['eyes'] = None
        clock, lap_t0, laps, prev, vs, gs = 0.0, None, [], 0, [], []
        for _ in range(int(90.0 / 0.02)):
            for clock, fr in af.passed(rotors, sky, route, law, fl, clock, 0.02):
                lapping = fl['stage'] == 'lap'
                lap_t0 = clock if lapping and lap_t0 is None else lap_t0
                cl = (route.get('lap') or {}).get('laps', 0) if lapping else prev
                if cl > prev:
                    laps.append(clock - lap_t0)
                    lap_t0, prev = clock, cl
                if lapping:
                    vs.append(math.hypot(*fr['vel']))
                    gs.append(math.hypot(*aerobat.WING.lift(fr['vel'], fr['turn'])) / (aerobat.MASS_KG * aerobat.GRAVITY))
                if fl['crashes'] > 0 or (fl['stage'] == 'idle' and clock > 25.0):
                    break
            if fl['crashes'] > 0 or (fl['stage'] == 'idle' and clock > 25.0):
                break
        for title in short and (
                'knife pass and torque-roll span the full runway with tail fin pinned still and in 4 m/s wind',
                'rolling harrier spans the full runway with steady tail fin and pitch still and in 4 m/s wind',
                'rolling harrier and torque-roll skim and scrape the asphalt with disturbances rejected cleanly',
        ):
            report.check(title, False, 'not flown through: %s' % short)
        if not short:
            st, winds = tr_rows['still'], [tr_rows[sd] for sd in WINDS]
            cw, whole = winds[0], all(w[0] == 0 for w in winds)

            def most(held):
                return whole and 2 * sum(1 for w in winds if held(w)) > len(winds)
            report.check('knife pass and torque-roll span the full runway with tail fin pinned still and in 4 m/s wind',
                         st[0] == 0 and st[1][0] <= lo_a and st[1][1] >= hi_a and st[1][2] >= 0.94 and st[1][3] <= 0.35
                         and st[2][0] <= lo_a + 0.5 and st[2][1] >= hi_a - 0.5
                         and st[3] <= 0.020 and st[4] <= 0.080 and st[5] <= 0.025 and st[6] <= 1.5 and st[7] >= 200.0
                         and most(lambda w: w[1][0] <= lo_a and w[1][1] >= hi_a
                                  and w[2][0] <= lo_a + 0.5 and w[2][1] >= hi_a - 0.5
                                  and w[3] <= 0.060 and w[4] <= 0.130 and w[5] <= 0.030 and w[6] <= 2.5),
                         'still ke=[%.1f..%.1f] tr=[%.1f..%.1f] mid %.3f full %.3f h %.3f m %.2f deg %.0f deg/s; '
                         'wind tr=[%.1f..%.1f] mid %.3f full %.3f h %.3f m %.2f deg' % (
                             st[1][0], st[1][1], st[2][0], st[2][1], st[3], st[4], st[5], st[6], st[7],
                             cw[2][0], cw[2][1], cw[3], cw[4], cw[5], cw[6]))
            report.check('rolling harrier spans the full runway with steady tail fin and pitch still and in 4 m/s wind',
                         st[8][0] <= lo_a + 4.0 and st[8][1] >= hi_a and st[8][2] <= 0.35
                         and st[8][3] <= 0.40 and st[8][4] <= 6.0
                         and most(lambda w: w[8][0] <= lo_a + 4.0 and w[8][1] >= hi_a and w[8][2] <= 0.35
                                  and w[8][3] <= 0.35 and w[8][4] <= 6.0),
                         'still rh=[%.1f..%.1f] ac %.3f y %.3f pit %.1f deg; wind rh=[%.1f..%.1f] ac %.3f y %.3f pit %.1f deg' % (
                             st[8][0], st[8][1], st[8][2], st[8][3], st[8][4],
                             cw[8][0], cw[8][1], cw[8][2], cw[8][3], cw[8][4]))
            report.check('rolling harrier and torque-roll skim and scrape the asphalt with disturbances rejected cleanly',
                         st[9][0] <= 0.005 and st[9][1] >= SCRAPED and st[9][2] <= 0.005 and st[9][3] > 0
                         and most(lambda w: w[9][0] <= 0.005 and w[9][1] >= SCRAPED and w[9][2] <= 0.005 and w[9][3] > 0)
                         and st[9][4] < 0.25,
                         'still rh(d=%.4f, n=%d) tr(d=%.4f, n=%d, werr=%.2f); wind rh(d=%.4f, n=%d) tr(d=%.4f, n=%d)' % (
                             st[9][0], st[9][1], st[9][2], st[9][3], st[9][4],
                             cw[9][0], cw[9][1], cw[9][2], cw[9][3]))
        report.check('tightened obstacle course laps under 25 s past 19.5 m/s and 3.2 g with zero strikes',
                     fl['crashes'] == 0 and len(laps) == airfield.LAPS and max(laps) < 25.0
                     and max(vs) >= 19.5 and max(gs) >= 3.2,
                     'laps %s s, v %.2f m/s, g %.2f, crashes %d' % (
                         [round(x, 2) for x in laps], max(vs, default=0.0), max(gs, default=0.0), fl['crashes']))
    finally:
        for r in rotors:
            r['rig'].board.drive.off()
            r['rig'].gates.off()
            r['rig'].close()
