"""The aerobat with half its wing torn off: home on its side, its motor cut and scraped in on that."""
import math
from typing import NamedTuple

from machine.aircraft.aerobat import lame, torn
from machine.aircraft.runway import RUNWAY_ALONG

#: Where a wing goes on the plant alone: how high, m, how fast along its nose, m/s, how far that is over the horizon and how far it is rolled, deg.
STARTS = ((3.0, 0.0, 90.0, 0.0), (4.0, 15.0, 10.0, 0.0), (2.5, 14.0, 5.0, 90.0), (6.0, 12.0, 0.0, 180.0), (14.0, 14.0, -60.0, 30.0), (30.0, 22.0, 0.0, -60.0))
#: A pass of its law, s, how long after the loss it has the aerobat, and how long that may take, s.
PASS_S, LATE_S, WITHIN_S = 1.0 / 120.0, 0.08, 70.0
#: How hard its tail's tip may come down, m/s; how long before that its motor is cut, s, and how long after that its propeller may meet the ground, s.
TIPS_M_S, BEFORE_S, MEETS_S = 1.0, (0.02, 0.5), 1.2
#: On its side: its span so far up, a share of upright, as it goes so fast, m/s, for so long at the least, s; rubbing the runway for so long, s, so much off, W.
EDGED, EDGED_M_S, EDGED_S, SCRAPED_S, RUBS_W = 0.8, 8.0, 2.0, 2.0, 0.3
#: So far up its span is as it lies, a share, and within how far of the runway's line, m.
LIES, BESIDE_M = 0.9, 6.0
#: The airs its page loses a wing in, and when after its take-off, s; how soon it is to know that.
SHOWN, KNOWS_S = (('calm', 1, 4.0), ('gusty', 3, 30.0), ('turbulent', 2, 50.0)), 1.5
#: How long a whole one is watched in rough air, s, and how near being told of it may come, a share.
WATCHED_S, NEAR = 150.0, 0.6


class Flown(NamedTuple):

    """What became of it: what it struck, whether it lies, after how long, s; how long it flew on its side, s; when its motor was cut, its tip came down
    and its propeller met the ground, s; how hard that tip did, m/s; how long it rubbed the runway, s; how far up that and beside it lies, m, and how far
    up its span points then."""

    hit: str | None
    lies: bool
    took: float
    edged: float
    cut: float
    tipped: float
    jammed: float
    fell: float
    scraped: float
    along: float
    across: float
    up: float


def _began(sky, high, fast, nose, roll):
    """`sky`'s aerobat put in the air and its propeller turned as it hangs on that; that speed."""
    import numpy as np
    from machine.aircraft import aerobat
    from machine.aircraft.helicopter.kit import mat_mul, rot_x, rot_y
    sky.reset()
    turn = np.array(mat_mul(mat_mul(rot_y(0.7), rot_x(math.radians(90.0 - nose))), rot_y(math.radians(roll))))
    quat = np.empty(4)
    sky.mj.mju_mat2Quat(quat, turn.ravel())
    sky.data.qpos[:3], sky.data.qpos[3:7], sky.data.qvel[:3] = (-20.0, high + sky.rest, 9.0), quat, fast * turn[:, 1]
    sky.mj.mj_forward(sky.model, sky.data)
    w = math.sqrt(aerobat.MASS_KG * aerobat.GRAVITY / aerobat.K_THRUST)
    sky.speeds = w, w
    return w


def _down(high, fast, nose, roll, side):
    """What becomes of the aerobat whose half out along `side` goes there."""
    from machine.aircraft import aerobat, quad
    sky, t, law, fell, edged, scraped = aerobat.Sky(), 0.0, None, math.inf, 0.0, 0.0
    at: dict[str, float] = {'cut': math.inf, 'tipped': math.inf, 'jammed': math.inf}
    asks, controls = (_began(sky, high, fast, nose, roll),) * 2, (1.0, 0.0, 0.0, 0.0)
    sky.lose(torn.WING, side)
    while t < WITHIN_S and sky.hit is None and not (law and law.done):
        state = sky.state(False)
        if t >= LATE_S:
            law = law or lame.Lame(state)
            out = law.step(state, PASS_S)
            asks, controls = out.speeds, out.controls
        sinks, (u, _v, w) = -float(sky.data.qvel[1]), state['vel']
        for _ in range(round(PASS_S / quad.STEP_S)):
            sky.step(asks + tuple(controls), quad.STEP_S)
        t += PASS_S
        edged += PASS_S * float(float(state['turn'][1][0]) * -side > EDGED and math.hypot(u, w) > EDGED_M_S)
        rubs = law is not None and law.cut and sky.bore.told(sky.data.time)[0] > RUBS_W
        fell, scraped = sinks if rubs and at['tipped'] == math.inf else fell, scraped + PASS_S * float(rubs)
        for name, now in (('cut', law is not None and law.cut), ('tipped', rubs), ('jammed', sky.jammed)):
            at[name] = t if now and at[name] == math.inf else at[name]
    along, across = law.way.place(sky.data.qpos[:3]) if law else (math.inf, math.inf)
    return Flown(sky.hit, bool(law and law.done), t, edged, at['cut'], at['tipped'], at['jammed'], fell, scraped, along, across, float(sky.state(False)['turn'][1][0]) * -side)


def test_it_comes_home_on_its_side(r):
    """Hung, level, on its side, on its back and dived, its wing torn off at either side."""
    for start in STARTS:
        for side in (1.0, -1.0):
            got = _down(*start, side)
            gone = 'off %g m at %g m/s, its nose %g deg up, rolled %g, its %s half gone' % (*start, 'left' if side > 0.0 else 'right')
            r.check('%s: home on its side, the wing it has up' % gone, got.hit is None and got.edged > EDGED_S, '%s, %.1f s on its side' % (got.hit or 'nothing struck', got.edged))
            r.check('... its motor is cut just before its tail\'s tip is down, and its propeller stops as its nose is',
                    BEFORE_S[0] < got.tipped - got.cut < BEFORE_S[1] and got.fell < TIPS_M_S and 0.0 < got.jammed - got.tipped < MEETS_S,
                    'cut %.2f s before, down at %.2f m/s, stopped %.2f s after' % (got.tipped - got.cut, got.fell, got.jammed - got.tipped))
            r.check('... it scrapes along the runway and lies there on its side', got.lies and got.scraped > SCRAPED_S and got.up > LIES and RUNWAY_ALONG[0] < got.along < RUNWAY_ALONG[1]
                    and abs(got.across) < BESIDE_M, '%.1f s of that, %.0f m along and %.1f beside after %.1f s, its span %.2f up' % (got.scraped, got.along, got.across, got.took, got.up))


def test_its_motor_stops_against_the_ground(r):
    """The propeller met by the ground: at once, and the blade that met it has its tip there."""
    from machine.aircraft import aerobat
    sky, law, turned, least = aerobat.Sky(), None, 0.0, math.inf
    asks = (_began(sky, *STARTS[0]),) * 2
    sky.lose(torn.WING, 1.0)
    while not sky.jammed and sky.hit is None and sky.data.time < WITHIN_S:
        law = law or lame.Lame(sky.state(False))
        out = law.step(sky.state(False), PASS_S)
        turned = sky.speeds[0]
        sky.step(out.speeds + tuple(out.controls), PASS_S)
    struck = sky.state()['knocked']
    for _ in range(round(1.5 / PASS_S)):
        sky.step(asks + (1.0, 0.0, 0.0, 0.0), PASS_S)
        state = sky.state()
        (_sx, _nx, _bx), (sy, ny, by), _row = state['turn']
        low = float(state['at'][1]) + aerobat.PROP_Z * ny - aerobat.PROP_R * abs(math.cos(state['jammed']) * sy - math.sin(state['jammed']) * by)
        least = min(least, low)
    r.check('a propeller the ground has met stands, whatever it is asked', turned > 0.0 and struck > 0.0 and sky.lift == 0.0, '%.0f rad/s before, %.2f N s' % (turned, struck))
    r.check('... and a blade of it has its tip there', abs(low) < 0.02 and least > -0.02, '%.0f mm off it, %.0f at the least' % (1e3 * low, 1e3 * least))


def test_its_page_loses_a_wing(r):
    """On the page's flight and its instruments: told by its gyro alone, and whole again after."""
    from machine.aircraft import aerobat, weather
    from terminal.views.aerobat import flight as page
    from terminal.views.quad import flying
    for kind, seed, at in SHOWN:
        f, off, told = flying.Flight(aerobat, page, len(page.ROTORS)), None, None
        f.flight['air'] = weather.air(seed, kind)
        try:
            while off is None or f.t < off + at:
                f.step()
                off = f.t if off is None and f.sky.state(False)['h'] > page.OFF_M else off
            f.apply({'breaks': torn.WING})
            while f.sky.stands is None and f.t < off + at + WITHIN_S:
                f.step()
            lost = f.t
            while f.t < lost + WITHIN_S and f.flight['wreck'] is None and f.flight['stage'] != page.WAY.down:
                f.step()
                told = told or (f.t - lost if f.flight['core'].watch.down else None)
            stands = f.flight['stage'] == page.WAY.down and f.flight['wreck'] is None
            while stands and f.sky.stands is not None and f.t < lost + 2.0 * WITHIN_S:
                f.step()
            whole = f.sky.stands is None and f.flight['core'].watch.down is None
        finally:
            f.close()
        r.check('%s air: half its wing gone %.0f s off its runway is told' % (kind, at), told is not None and told < KNOWS_S, '%s s' % told)
        r.check('... it is scraped in, and is whole again after', stands and whole, (f.flight['wreck'] or f.flight['stage'], whole))


def test_a_whole_wing_is_not_taken_for_torn(r):
    """The aerobat's show in rough air, its tumbles and its turns."""
    from machine.aircraft import aerobat, weather
    from terminal.views.aerobat import flight as page
    from terminal.views.quad import flying
    f, most = flying.Flight(aerobat, page, len(page.ROTORS)), 0.0
    f.flight['air'] = weather.air(2, 'turbulent')
    try:
        while f.t < WATCHED_S and f.flight['core'].watch.down is None and f.flight['wreck'] is None:
            f.step()
            most = max(most, abs(f.flight['core'].watch.odd))
    finally:
        f.close()
    r.check('a show on a whole wing is flown as it was', f.flight['core'].watch.down is None and most < NEAR * lame.ODD_RAD_S,
            '%.2f rad/s it does not account for at the most, %.2f is told' % (most, lame.ODD_RAD_S))


def test_the_half_torn_off_flutters_down(r):
    """As fast as a card so heavy, still turned as a body is, and it lies then."""
    half, t, fastest = torn.Fallen(1.0, (0.0, 9.0, 0.0), ((1.0, 0.0, 0.0), (0.0, 0.2, -0.98), (0.0, 0.98, 0.2)), (12.0, 0.0, 0.0), (0.0, 0.0, 0.0)), 0.0, 0.0
    while not half.lies and t < 9.0:
        half.step(0.002)
        t += 0.002
        fastest = max(fastest, -half.vel[1])
    square = max(abs(sum(a * b for a, b in zip(p, q)) - float(i == j)) for i, p in enumerate(half.turn) for j, q in enumerate(half.turn))
    r.check('it flutters down and lies', half.lies and 2.0 < t < 8.0 and fastest < 5.0 and square < 1e-9, '%.1f s, %.1f m/s at the most, %.0e off square' % (t, fastest, square))


TESTS = (test_it_comes_home_on_its_side, test_its_motor_stops_against_the_ground, test_its_page_loses_a_wing, test_a_whole_wing_is_not_taken_for_torn, test_the_half_torn_off_flutters_down)
