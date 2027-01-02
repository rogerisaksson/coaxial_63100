"""The aerobat off its runway for its laps and down on it again, by what its instruments tell it."""
import math

#: The airs its page flies its laps in, by their seeds, and how long it may take, s.
AIRS, WITHIN_S = (0, 3, 5), 100.0
#: How far along the runway its take-off is looked at, m, and how far off the line it may be till there.
LOOKED_M, OFF_M = 20.0, 0.6
#: How much too high it is told it is, m: more than a wheel's leg gives.
TOLD_M = 0.03
#: The most wind it may find on its nose that is its wheels', m/s, how fast its tail may come down, m/s, and how far it may roll, m.
WHEELS_M_S, TAIL_M_S, ROLLS_M = 1.0, 1.1, 22.0


def test_its_page_flies_the_laps(r):
    """Told its course: off along the runway's line, round its laps, and down."""
    from machine.aircraft import aerobat, runway, weather
    from terminal.views.aerobat import flight as page
    from terminal.views.quad import flying
    rc, rs = math.cos(runway.RUNWAY_RAD), math.sin(runway.RUNWAY_RAD)
    for seed in AIRS:
        f, off, gone, stages = flying.Flight(aerobat, page, len(page.ROTORS)), 0.0, False, []
        if seed:
            f.flight['air'] = weather.air(seed, 'gusty')
        f.apply({'told': 'course'})
        try:
            while f.t < WITHIN_S and f.flight['wreck'] is None and stages[-2:] != ['land', 'idle']:
                f.step()
                stages += [f.flight['stage']] * (f.flight['stage'] not in stages[-1:])
                x, _y, z = map(float, f.sky.state(False)['at'])
                gone = gone or x * rs + z * rc > LOOKED_M
                off = off if gone else max(off, abs(x * rc - z * rs))
        finally:
            f.close()
        r.check('air %d: off along the runway, its laps flown and it stands on it again' % seed,
                f.flight['wreck'] is None and stages[-2:] == ['land', 'idle'] and off < OFF_M, '%s, %.2f m off the line, %s' % (f.flight['wreck'] or 'nothing struck', off, stages))


def test_it_knows_its_wheels_bear_it(r):
    """Told it is TOLD_M too high, as its satellites are lost: its wheels' drag is no wind, and its tail is let down."""
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, runway
    dt, tick = 0.02, 0.002
    rc, rs = math.cos(runway.RUNWAY_RAD), math.sin(runway.RUNWAY_RAD)
    card = (('idle', aerobatics.DOWN, 1.0, 0.0, 'fit'), ('spool', aerobatics.PRESSED, 2.0, 2.0, ''), ('circuit', airfield.circuit, 0.0, 0.0, 'circled'),
            ('final', airfield.approach, 0.0, 0.0, 'flared'), ('land', aerobatics.PRESSED, 12.0, 0.0, ''))
    sky, core, law, route = aerobat.Sky(airfield.solids()), aerobat.Core(), aerokin.fresh(), aerobatics.routine(card)
    sky.stand(False)
    t, stage, blows, falls, touched, rolled = 0.0, '', 0.0, 0.0, None, None

    def told():
        """What its instruments tell it."""
        now = sky.state()
        return dict(now, h=now['h'] + TOLD_M * float(stage == 'land'))
    while t < WITHIN_S and sky.hit is None and rolled is None:
        route['seen'] = dict(aerokin.seen(law, told(), dt, aerobat.COURSE_SPHERE, aerobat.PULL_MAX), spent=False)
        stage, row = aerobatics.fly(route, t, ('held', 'fit') if law['held'] else ('fit',))
        along = core.plan(law, row, told(), dt, aerobat.COURSE_SPHERE)
        for _ in range(round(dt / tick)):
            out = core.step(law, row, told(), tick, aerobat.COURSE_SPHERE, None, along)
            sky.step(out.speeds + out.controls, tick)
        t, now = t + dt, sky.state()
        x, _y, z = map(float, now['at'])
        if stage != 'land' or now['touched'][2] <= 0.0 and touched is None:
            continue
        touched = x * rs + z * rc if touched is None else touched
        blows = max(blows, abs(core.wind[0] * rs + core.wind[2] * rc))
        tail = now['vel'][1] + abs(aerobat.STRUT_Z[0]) * float(now['spin'][0])          # its tail's own way up
        falls = max(falls, -float(tail))
        rolled = x * rs + z * rc - touched if math.hypot(*map(float, now['vel'])) < 0.05 else None
    r.check('told %.0f cm too high its wheels are no wind to it' % (100.0 * TOLD_M), blows < WHEELS_M_S, '%.1f m/s on its nose in still air' % blows)
    r.check('... its tail is let down, and it stands', sky.hit is None and rolled is not None and falls < TAIL_M_S and rolled < ROLLS_M,
            '%s, its tail down at %.2f m/s, rolled %s m' % (sky.hit or 'nothing struck', falls, rolled))


TESTS = (test_its_page_flies_the_laps, test_it_knows_its_wheels_bear_it)
