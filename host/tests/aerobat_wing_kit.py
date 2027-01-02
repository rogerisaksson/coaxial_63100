"""The aerobat with half its wing torn off: told by its gyro, flown home and laid on its wheels."""
import math

from machine.aircraft.aerobat import lame, torn

#: Where a wing goes on the plant alone: how high, m, how fast along its nose, m/s, how far that is over the horizon and how far it is rolled, deg.
STARTS = ((3.0, 0.0, 90.0, 0.0), (4.0, 15.0, 10.0, 0.0), (2.5, 14.0, 5.0, 90.0), (6.0, 12.0, 0.0, 180.0), (14.0, 14.0, -60.0, 30.0), (30.0, 22.0, 0.0, -60.0))
#: A pass of its law, s, how long after the loss it has the aerobat, and how long that may take, s.
PASS_S, LATE_S, WITHIN_S = 1.0 / 120.0, 0.08, 70.0
#: How hard its wheels may come down, m/s: its legs bear 1.9 and its propeller clears the floor to 2.
SETS_M_S = 1.95
#: The airs its page loses a wing in, and when after its take-off, s; how soon it is to know that.
SHOWN, KNOWS_S = (('calm', 1, 4.0), ('gusty', 3, 30.0), ('turbulent', 2, 50.0)), 1.5
#: How long a whole one is watched in rough air, s, and how near being told of it may come, a share.
WATCHED_S, NEAR = 150.0, 0.6


def _down(high, fast, nose, roll, side):
    """(what it struck, whether it stands, how hard its wheels came down, m/s, after how long, s)."""
    import mujoco
    import numpy as np
    from machine.aircraft import aerobat, quad
    from machine.aircraft.helicopter.kit import mat_mul, rot_x, rot_y
    sky, t, law, met = aerobat.Sky(), 0.0, None, None
    sky.reset()
    turn = np.array(mat_mul(mat_mul(rot_y(0.7), rot_x(math.radians(90.0 - nose))), rot_y(math.radians(roll))))
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, turn.ravel())
    sky.data.qpos[:3], sky.data.qpos[3:7], sky.data.qvel[:3] = (-20.0, high + sky.rest, 9.0), quat, fast * turn[:, 1]
    mujoco.mj_forward(sky.model, sky.data)
    w = math.sqrt(aerobat.MASS_KG * aerobat.GRAVITY / aerobat.K_THRUST)
    sky.speeds, asks, controls = (w, w), (w, w), (1.0, 0.0, 0.0, 0.0)
    sky.lose(torn.WING, side)
    while t < WITHIN_S and sky.hit is None and not (law and law.done):
        state = sky.state(False)
        if t >= LATE_S:
            law = law or lame.Lame(state)
            out = law.step(state, PASS_S)
            asks, controls = out.speeds, out.controls
        sinks = -float(sky.data.qvel[1])
        for _ in range(round(PASS_S / quad.STEP_S)):
            sky.step(asks + tuple(controls), quad.STEP_S)
        t += PASS_S
        met = sinks if met is None and law and law.laid and sky.state(False)['h'] < lame.DOWN_M else met
    return sky.hit, bool(law and law.done), met, t


def test_it_stands_again_on_one_wing(r):
    """Hung, level, on its side, on its back and dived, its wing torn off at either side."""
    for start in STARTS:
        for side in (1.0, -1.0):
            hit, stands, met, t = _down(*start, side)
            r.check('off %g m at %g m/s, its nose %g deg up, rolled %g, its %s half gone: it stands again' % (*start, 'left' if side > 0.0 else 'right'),
                    hit is None and stands and met is not None and met < SETS_M_S, '%s after %.1f s, its wheels down at %.2f m/s' % (hit or 'nothing struck', t, -1.0 if met is None else met))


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
        r.check('... it is laid on its wheels, and is whole again after', stands and whole, (f.flight['wreck'] or f.flight['stage'], whole))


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


TESTS = (test_it_stands_again_on_one_wing, test_its_page_loses_a_wing, test_a_whole_wing_is_not_taken_for_torn, test_the_half_torn_off_flutters_down)
