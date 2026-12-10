"""Aerobat two-board wind, torque-roll tail-fin stability and tightened obstacle-course checks."""
import math


def check_aerobat_page_in_wind(report):
    """The aerobat's live two-board page flies its opening and course in calm, gusty and turbulent air with no strike."""
    from coaxial import Coaxial63100, SIMULATED
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, weather
    from terminal.views.aerobat import flight as af
    rows = []
    for kind, seed in (('calm', 1), ('gusty', 3), ('turbulent', 1)):
        rotors = [af.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in range(2)]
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
    """Torque-roll holds the tail fin steady still and in 4 m/s wind; tightened course pushes 3.2+ g cleanly."""
    from coaxial import Coaxial63100, SIMULATED
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, weather
    from terminal.views.aerobat import flight as af
    rotors = [af.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in range(2)]
    try:
        tr_rows = {}
        for kind, sd in (('still', 0), ('constant', 1)):
            sky, route, law, fl = aerobat.Sky(airfield.solids()), aerobatics.routine(af.CARD), aerokin.fresh(), af.fresh()
            sky.stand(False)
            fl['air'] = None if kind == 'still' else weather.air(sd, kind=kind)
            clock, pts = 0.0, []
            for _ in range(int(55.0 / 0.02)):
                for clock, fr in af.passed(rotors, sky, route, law, fl, clock, 0.02):
                    if fl['stage'] == 'torque-roll':
                        at, t = [float(x) for x in fr['at']], fr['turn']
                        pts.append((at[0] - aerobat.TAIL_PIN_M * float(t[0][1]),
                                    at[1] - aerobat.TAIL_PIN_M * float(t[1][1]),
                                    at[2] - aerobat.TAIL_PIN_M * float(t[2][1]),
                                    math.degrees(math.acos(max(-1.0, min(1.0, float(t[1][1]))))),
                                    math.degrees(float(fr['spin'][1]))))
                if fl['crashes'] > 0 or (pts and fl['stage'] != 'torque-roll'):
                    break
            tr_rows[kind] = (fl['crashes'], max(max(p[0] for p in pts) - min(p[0] for p in pts),
                                                max(p[2] for p in pts) - min(p[2] for p in pts)),
                             max(p[1] for p in pts) - min(p[1] for p in pts),
                             max(p[3] for p in pts) - min(p[3] for p in pts), max(p[4] for p in pts))
        sky, route, law, fl = aerobat.Sky(airfield.solids()), aerobatics.routine(airfield.CARD), aerokin.fresh(), af.fresh()
        fl['air'] = None
        clock, lap_t0, laps, prev, vs, gs = 0.0, None, [], 0, [], []
        for _ in range(int(90.0 / 0.02)):
            for clock, fr in af.passed(rotors, sky, route, law, fl, clock, 0.02):
                if fl['stage'] == 'lap':
                    lap_t0 = clock if lap_t0 is None else lap_t0
                    cl = (route.get('lap') or {}).get('laps', 0)
                    if cl > prev:
                        laps.append(clock - lap_t0)
                        lap_t0, prev = clock, cl
                    vs.append(math.hypot(*fr['vel']))
                    gs.append(math.hypot(*aerobat.WING.lift(fr['vel'], fr['turn'])) / (aerobat.MASS_KG * aerobat.GRAVITY))
                if fl['crashes'] > 0 or (fl['stage'] == 'idle' and clock > 25.0):
                    break
            if fl['crashes'] > 0 or (fl['stage'] == 'idle' and clock > 25.0):
                break
        st, cw = tr_rows['still'], tr_rows['constant']
        report.check('torque-roll holds tail fin steady in still air and 4 m/s wind',
                     st[0] == 0 and st[1] <= 0.025 and st[2] <= 0.010 and st[3] <= 1.0 and st[4] >= 200.0
                     and cw[0] == 0 and cw[1] <= 0.065 and cw[2] <= 0.015 and cw[3] <= 2.5,
                     'still (%.3f m, %.3f m, %.2f deg, %.0f deg/s), wind (%.3f m, %.3f m, %.2f deg)' % (
                         st[1], st[2], st[3], st[4], cw[1], cw[2], cw[3]))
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
