"""The 700 with its tail rotor gone: told by its gyro, and brought down standing."""
import math

from machine.aircraft import quad
from machine.aircraft.heli700 import airframe as heli, lame
from machine.aircraft.heli700.sky import TAIL, Sky

#: Where a tail goes on the plant alone: how high, m, and how fast, m/s.
STARTS = ((1.5, 0.0), (3.0, 0.0), (6.0, 0.0), (10.0, 0.0), (20.0, 0.0), (2.0, 8.0), (4.0, 14.0), (8.0, 12.0), (15.0, 18.0), (30.0, 20.0))
#: So high its skids are off its pad, m.
SKIDS_M = 0.05
#: A pass of the law, s, how long after the tail's loss it has the helicopter, and how long that may take, s.
PASS_S, LATE_S, WITHIN_S = 0.02, 0.1, 16.0
#: How hard it may set down, m/s, and go along then, and how far over it may lean as it stands.
SETS_M_S, SLIDES_M_S, LEANS = 0.6, 2.0, 0.995
#: When in its show the tail goes, s after it has left its pad; a show without that is watched so long, s.
SHOWN, WATCHED_S = (1.5, 6.0, 12.0), 60.0


def _down(high, fast):
    """(what it struck, how fast it sank and went as it first stood, how upright it ends, how much turn its head has left) from `high` m at `fast` m/s."""
    import mujoco
    sky, w, lost = Sky(), heli.GOV_RAD_S, None
    sky.reset()
    sky.data.qpos[1] += high
    sky.data.qvel[2] = fast
    mujoco.mj_forward(sky.model, sky.data)
    hover = heli.MASS_KG * heli.GRAVITY / (heli.K_THRUST * w * w)
    sky.w_was, controls, torque, t, met = w, (hover, 0.0, 0.0, 0.0), heli.rotor_drag(hover, 0.0, 0.0, w) / heli.MAIN_GEAR, 0.0, None
    sky.lose(TAIL)
    while t < WITHIN_S and sky.hit is None and not (lost and lost.done):
        sky.turning((w, w))
        state = sky.state(False)
        if t >= LATE_S:
            lost = lost or lame.Lame(state)
            controls = lost.step(state, PASS_S).controls
            torque = lost.torque
        for _ in range(round(PASS_S / quad.STEP_S)):
            w = max(heli.IDLE_RAD_S, w + (torque - sky.loads()[0] * heli.K_DRAG * w * w - heli.ROTOR.b * w) / heli.ROTOR.j * quad.STEP_S)
            sky.step((w, w) + controls, quad.STEP_S, None, driven=True)
        t += PASS_S
        now = sky.state(False)
        if met is None and now['h'] < lame.DOWN_M:
            met = -float(now['vel'][1]), math.hypot(float(now['vel'][0]), float(now['vel'][2])), w / heli.GOV_RAD_S
    return sky.hit, met, float(sky.state(False)['turn'][1][1]), t


def test_it_comes_down_with_no_tail(r):
    """On the air its head meets, its motor's torque its rudder, from wherever its tail went."""
    for high, fast in STARTS:
        hit, met, up, t = _down(high, fast)
        r.check('from %g m at %g m/s it stands again' % (high, fast), hit is None and met is not None and met[0] < SETS_M_S and met[1] < SLIDES_M_S and up > LEANS,
                '%s after %.1f s, %s' % (hit or 'nothing struck', t, met and '%.2f m/s down, %.2f along, its head at %.2f' % met))


def test_its_show_loses_a_tail(r):
    """On the page's flight: told by its gyro alone, and whole again after."""
    from terminal.views.heli700 import flight as page
    from terminal.views.quad import flying
    from machine.aircraft import heli700
    for at in SHOWN:
        f, told, stands = flying.Flight(heli700, page, len(page.ROTORS)), None, None
        try:
            off = None
            while off is None or f.t < off + at:
                f.step()
                off = f.t if off is None and f.sky.state(False)['h'] > SKIDS_M else off
            f.apply({'breaks': TAIL})
            while f.sky.lost is None and f.t < off + at + WITHIN_S:
                f.step()
            lost = f.t
            while f.t < lost + WITHIN_S and f.flight['wreck'] is None and f.flight['stage'] != page.WAY.down:
                f.step()
                told = told or (f.t - lost if f.flight['core'].watch.down else None)
            stands = f.flight['stage'] == page.WAY.down and f.flight['wreck'] is None
            while stands and f.sky.lost and f.t < lost + 2.0 * WITHIN_S:
                f.step()
            whole = f.sky.lost is None and f.flight['core'].watch.down is None
        finally:
            f.close()
        r.check('its tail lost %.1f s off its pad is told' % at, told is not None and told < 0.3, '%s s' % told)
        r.check('... it stands on its skids, and is whole again after', bool(stands) and whole, (stands, whole))


def test_a_whole_tail_is_not_taken_for_dead(r):
    """The 700's sweep, its tic-tocs and its blades on the runway."""
    from terminal.views.heli700 import flight as page
    from terminal.views.quad import flying
    from machine.aircraft import heli700
    f, most = flying.Flight(heli700, page, len(page.ROTORS)), 0.0
    f.apply({'wind': True})
    try:
        while f.t < WATCHED_S and f.flight['core'].watch.down is None:
            f.step()
            most = max(most, f.flight['core'].watch.behind)
    finally:
        f.close()
    r.check('a show with a whole tail is flown as it was', f.flight['core'].watch.down is None and f.flight['wreck'] is None and most < 0.5 * lame.BEHIND_RAD_S, 'its nose %.2f rad/s behind at the most, %.2f is told' % (most, lame.BEHIND_RAD_S))
