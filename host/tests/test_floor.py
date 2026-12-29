#!/usr/bin/env python3
"""The robot's floor and what the robot does on it. The plane under its soles, its grip as the robot feels it, the
situations that cap the robot's rhythm, a flight climbed a step at a time."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report
from placing_kit import TESTS as PLACING
from slick_kit import test_a_slick_floors_reach_holds_the_pace
from machine import sown

#: The robot's trunk's pitch this far off its scoot's lean, deg, has tipped it over (its fall goes unflagged on the
#: floor).
TIPPED = 50.0


def test_the_floor_runs_on_under_the_robots_soles(report):
    """Level, the floor under each sole is the floor's height to the bit; pitched as the robot's standing
    soles stand, a sole 0.3 m on along its way stands on it 0.3 tan(pitch) higher."""
    import numpy as np
    from machine.law import modal
    fr, y = np.zeros(modal.FRAME), np.zeros(modal.SENSED)
    fr[modal.ROT] = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float).ravel()
    fr[modal.FLOOR], fr[modal.FLOOR_AT] = 0.0123, (0.0, 0.0)
    y[modal.SOLE] = (0.1, 0.0, 0.0, -0.1, 0.0, 0.3)
    fr[modal.GROUND] = (0.004, -0.006)
    level, rise = modal.under(y, fr, np.array([1.0, 0.0]))
    report.check('a level floor (soft soles read it 0.004 rad) is its height under both soles',
                 (level == fr[modal.FLOOR]).all() and rise == 0.0, str(level))
    fr[modal.GROUND] = (-0.17, -0.17)
    up, rise = modal.under(y, fr, np.array([1.0, 0.0]))
    report.check('up a 10 deg ramp a sole 0.3 m ahead stands 0.3 tan(0.17) higher',
                 abs(up[1] - up[0] - 0.3 * math.tan(0.17)) < 1e-9 and abs(rise - math.tan(0.17)) < 1e-12,
                 '%.4f m' % (up[1] - up[0]))


def test_a_grown_prop_bears_where_it_has_grown(report):
    """A prop grown past its compiled size has its bounds grown with it: a 6 m top bears 2 m from its
    middle, where MuJoCo's cull by its compiled ones left it nothing."""
    import numpy as np
    from machine.world import floor, physics
    world = physics.World()
    floor.place(world, 'slope', z=0.25, top=6.0)
    m, d = world.model, world.data
    b = m.body('slope_top').id
    g = m.body_geomadr[b]
    world._mj.mj_forward(m, d)
    half = m.geom_size[g][:3]
    report.check('its geom\'s box, its sphere and its body\'s box are its size',
                 np.allclose(m.geom_aabb[g][3:], half) and np.allclose(m.bvh_aabb[m.body_bvhadr[b]][3:], half)
                 and abs(m.geom_rbound[g] - np.linalg.norm(half)) < 1e-9, '%s, %.3f' % (half, m.geom_rbound[g]))


def test_the_robots_grip_bounds_its_rhythm(report):
    """The robot's text's slippery situation caps its rhythm under its grip, its targets kept, and over its
    blend lowers the robot and widens its track to its floors; at the robot's law's own grip nothing moves; a
    sliding sole's grip is what it used, a holding one's at least that, a landing one's once it has settled."""
    import numpy as np
    from machine.senses import grip, situation
    from machine.law import latent, modal
    from machine.texts import ortho
    from machine.stack.wbc import MU
    table = situation.text()
    k = table['names'].index('slippery')
    report.check('its text has the slippery floor under a quarter of a sole\'s load',
                 table['hi'][k, situation.READINGS.index('grip')] == 0.25, str(table['hi'][k]))
    rng = np.random.default_rng(1)
    out = np.zeros(latent.OUT)
    out[latent.REF], out[latent.RATE], out[latent.ACC] = rng.normal(size=(3, ortho.N))
    out[latent.SWAY], out[latent.PSI], out[latent.TURNS] = 0.6, sown.uniform(rng, 0, 6, ortho.N), 5.9
    stance, level = np.ones(2), np.array([MU, 0.0, 0.0, 1.0, 0.0, 0.0])
    held, eased = out.copy(), np.zeros((2, ortho.N))
    floored = (table['floors'], table['period'])
    situation.gripped(held, np.full(2, MU), stance, table['caps'], situation.read(table, level), *floored, eased, 0.01)
    report.check('at the robot\'s law\'s own grip its rhythm is the same to the bit', (held == out).all())
    iced, on_ice = out.copy(), level.copy()
    on_ice[0] = 0.1
    into = situation.read(table, on_ice)
    situation.gripped(iced, np.full(2, 0.1), stance, table['caps'], into, *floored, eased, 0.0)
    target = lambda o: o[latent.REF] - o[latent.SWAY] * np.sin(o[latent.PSI])
    report.check('on ice (0.1) the robot\'s drive sways 0.20 at most, its soles rock none, its targets kept',
                 iced[latent.SWAY][modal.DRIVE] <= 0.2 + 1e-12 and iced[latent.SWAY][modal.ROCK] == 0.0
                 and np.allclose(target(iced), target(out)),
                 'drive %.3f, rock %.3f' % (iced[latent.SWAY][modal.DRIVE], iced[latent.SWAY][modal.ROCK]))
    walked = out.copy()
    walked[latent.REF][[modal.AXIAL, modal.WIDTH]] = 0.03, 0.0      # the walk's own crouch and track
    capped = walked.copy()
    situation.gripped(capped, np.full(2, 0.1), stance, table['caps'], into, *floored, np.zeros((2, ortho.N)), 0.0)
    want, eased = into @ np.maximum(table['floors'] - capped[latent.REF], 0.0), np.zeros((2, ortho.N))
    for _ in range(int(round(table['period'] / 1e-3))):
        lifted = walked.copy()
        situation.gripped(lifted, np.full(2, 0.1), stance, table['caps'], into, *floored, eased, 1e-3)
    rise = lifted[latent.REF] - capped[latent.REF]
    report.check("over the slippery floor's blend on ice the robot's crouch and track rise to its floors, 98 % there, "
                 "its other modes kept", want[[modal.AXIAL, modal.WIDTH]].min() > 0.0
                 and np.allclose(rise, want, rtol=0.02, atol=0.0) and (rise[want == 0.0] == 0.0).all(),
                 'risen %s of %s' % (np.round(rise[[modal.AXIAL, modal.WIDTH]], 4), np.round(want[[modal.AXIAL, modal.WIDTH]], 4)))
    frames = np.broadcast_to(np.eye(3), (2, 2, 3, 3))
    touch = np.zeros((len(grip.edge.SKIN), 3))
    touch[grip.SOLES[:, 0]] = (8.0, 300.0, 0.0)
    touch[grip.SOLES[:, 0]] = (-8.0, 300.0, 0.0)
    seen, slid = np.zeros((2, grip.SEEN)), np.full(2, MU)
    for _ in range(grip.SEEN):
        slid = grip.felt(slid, seen, np.zeros(2), frames, touch, np.array([0.5, 0.0, 0.0]), 550.0, 1.0)
    held_on = grip.felt(np.full(2, 0.01), np.zeros((2, grip.SEEN)), np.zeros(2), frames, touch, np.zeros(3), 550.0,
                        grip.TRUST_S)
    report.check('a sole sliding at one share its last passes has that grip, a holding one at least it',
                 np.allclose(slid, 8.0 / 300.0) and (held_on >= 8.0 / 300.0).all(), '%s, %s' % (slid, held_on))
    landing, seen, settled, early = np.full(2, MU), np.full((2, grip.SEEN), -1.0), np.zeros(2), []
    for k in range(10):
        landing = grip.felt(landing, seen, settled, frames, touch, np.array([0.5, 0.0, 0.0]), 550.0, grip.SETTLE_S / 8.0)
        early += [float(landing.min())] if k < 7 else []
    report.check('a sole sliding since it landed reads that share once it has settled, its settle not before',
                 min(early) == MU and np.allclose(landing, 8.0 / 300.0), '%s, %s' % (min(early), landing))
    from machine.way import dock
    grades = []
    for name, idx, val in (('uphill', 1, 0.17), ('downhill', 1, -0.17), ('held', 4, 0.05), ('stepping', 5, 0.04)):
        probe, sample, buf = walked.copy(), level.copy(), np.zeros((2, ortho.N))
        sample[idx] = val
        into_s = situation.read(table, sample)
        situation.gripped(probe, np.full(2, MU), stance, table['caps'], into_s, *floored, buf, 0.05)
        grades.append((situation.told(table, into_s) == name, probe[latent.REF][modal.AXIAL] > walked[latent.REF][modal.AXIAL],
                       probe[latent.REF][modal.WIDTH] > walked[latent.REF][modal.WIDTH]))
    dock.standoff_at.cache_clear()
    s0, s1 = dock.standoff('sit_chair', 0.50), dock.standoff('sit_chair', 0.50)
    report.check('uphill, downhill, held and stepping situations raise crouch and track; chair standoff caches cleanly',
                 all(ok and ax and wd for ok, ax, wd in grades) and s0 == s1 and dock.standoff_at.cache_info().hits == 1,
                 '%s, standoff %.4f m' % (grades, s0))


def test_told_to_lie_on_the_floor_the_robot_lies_where_it_stands(report):
    """Said lie_floor on the flat floor: the robot crouches, lets itself down (floor_entry_kit) and lies - pelvis under
    0.25 m, doing floor_rest, its drives limp (se2.LIMP, clamps zero over the bus) - quiet (joints under 30
    deg/s, no contact past 300 N after the settle), no fall reset for 14 s (se2.GROUNDED)."""
    import numpy as np
    from machine.world import physics
    from machine.process import sprung, worker
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g, d = s['g'], s['g']['world'].data
    worker.apply(s, {'scenario': 'flat'})
    for _ in range(int(round(0.5 / worker.DT))):
        worker.stepped(s)
    worker.apply(s, {'say': 'lie_floor'})
    t0, worst_v, worst_f = g['t'], 0.0, 0.0
    import mujoco
    contact_force = getattr(mujoco, 'mj_contactForce')
    m, f6 = g['world'].model, np.zeros(6)
    while g['t'] < t0 + 14.0 and s.get('epoch', 0) == 0:
        worker.stepped(s)
        if g['t'] - t0 > 11.0:
            worst_v = max(worst_v, float(np.abs(d.qvel[6:]).max()))
            for i in range(d.ncon):
                contact_force(m, d, i, f6)
                worst_f = max(worst_f, abs(float(f6[0])))
    report.check('it lies where the robot stood: pelvis under 0.25, floor_rest, quiet, no reset',
                 s.get('epoch', 0) == 0 and float(d.qpos[1]) < 0.25 and sprung.doing(g) == 'floor_rest'
                 and math.degrees(worst_v) < 30.0 and worst_f < 300.0,
                 'pelvis %.3f doing %s worst %d deg/s %d N epoch %s' % (
                     d.qpos[1], sprung.doing(g), math.degrees(worst_v), worst_f, s.get('epoch', 0)))


def test_told_to_scoot_on_the_floor_the_robot_sits_on_its_fists_and_its_keys_scoot_it(report):
    """Said scoot_floor on the flat floor: the robot sits (pelvis under 0.25 m) and its scoot
    (`machine.moves.scoot`, bound to its floor rest) holds it on its fists, its trunk
    within its band of the crawl take's lean and the robot's pelvis within 2 cm over the last 3 s of 12 without a fall;
    then S held 8 s scoots it back and W held 8 s forward, 0.2 m each at least, and A held 8 s turns the robot's
    left and D right, 2 deg each at least, its trunk never TIPPED off its lean (the robot's law's own rest
    crept on bent elbows and laid it down 4.6 s on; on the floor its fall goes unflagged)."""
    import numpy as np
    from machine.law import latent, modal
    from machine.moves import scoot
    from machine.world import physics
    from machine.process import worker
    from terminal.views import humanoid_keys
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g, d = s['g'], s['g']['world'].data
    worker.apply(s, {'scenario': 'flat'})
    for _ in range(int(round(0.5 / worker.DT))):
        worker.stepped(s)
    worker.apply(s, {'say': 'scoot_floor'})
    t0, sat, still, lean, need = g['t'], False, None, 0.0, 0.0
    while g['t'] < t0 + 12.0 and s['fallen_at'] is None:
        worker.stepped(s)
        sat, need = sat or float(d.qpos[1]) < 0.25, max(need, float(g['a'][modal.NEED]) * (g['out'][latent.HELD_TO] <= 0.0))
        if g['t'] >= t0 + 9.0:
            still = d.qpos[[0, 2]].copy() if still is None else still
            pitch = float(np.degrees(modal.pitched(g['y'], g['fr'][modal.ROT].reshape(3, 3))[1]))
            lean = max(lean, abs(pitch - scoot.TRUNK))
    played = (g.get('played') or {}).get('name')
    drift = float(np.hypot(*(d.qpos[[0, 2]] - still))) if still is not None else math.nan
    report.check('it sits on the floor, held on the robot\'s fists by its scoot, still and at its lean, 12 s without a fall',
                 sat and s['fallen_at'] is None and played == 'scoot' and drift < 0.02 and lean <= scoot.LEANT,
                 'sat %s fallen %s playing %s drift %.3f m lean off %.1f deg' % (sat, s['fallen_at'], played, drift, lean))
    report.check('its support told let go as it tips onto its seat, no step is asked of it', need == 0.0, 'need %.2f' % need)
    yaw = 2.0 * math.atan2(float(d.qpos[5]), float(d.qpos[3]))
    way, went, turned, off = np.array([math.sin(yaw), 0.0, math.cos(yaw)]), {}, {}, 0.0
    for key in ('s', 'w', 'a', 'd'):
        keys = dict.fromkeys(('w', 's', 'a', 'd', 'q', 'e', 'shift'), False)
        keys[key] = True
        at, was, t1 = d.qpos[0:3].copy(), 2.0 * math.atan2(float(d.qpos[5]), float(d.qpos[3])), g['t']
        worker.apply(s, {'twist': humanoid_keys.twist(keys)})
        while g['t'] < t1 + 8.0 and s['fallen_at'] is None:
            worker.stepped(s)
            pitch = float(np.degrees(modal.pitched(g['y'], g['fr'][modal.ROT].reshape(3, 3))[1]))
            off = max(off, abs(pitch - scoot.TRUNK))
        went[key] = float((d.qpos[0:3] - at) @ way)
        now = 2.0 * math.atan2(float(d.qpos[5]), float(d.qpos[3]))
        turned[key] = math.degrees((now - was + math.pi) % (2.0 * math.pi) - math.pi)
    report.check('S held scoots the robot back and W forward, 0.2 m each at least, its trunk never tipped',
                 went['s'] <= -0.2 and went['w'] >= 0.2 and off < TIPPED and s['fallen_at'] is None,
                 'S %+.2f m W %+.2f m trunk off its lean %.1f deg at most' % (went['s'], went['w'], off))
    report.check('A held turns the robot\'s left and D right, its trunk never tipped',
                 turned['a'] >= 0.5 and turned['d'] <= -0.1 and off < TIPPED and s['fallen_at'] is None,
                 'A %+.1f deg D %+.1f deg trunk off its lean %.1f deg at most' % (turned['a'], turned['d'], off))


def test_the_robots_legs_are_released_only_where_the_rest_of_what_bears_its_holds_it(report):
    """The robot's legs' release (intentional_limb_emancipation.lisp): asked where its soles are told nothing
    and something else is; allowed where its capture point lies inside what bears it besides them by
    the text's margin - 0.2 m inside a seat's and hands' square, open; outside it, or on the robot's soles alone,
    shut; at its walk's 0.7 m/s its Froude number holds it to exp(-(Fr/0.045)^2)."""
    import math
    import numpy as np
    from machine.moves import cascade, emancipation as em
    from machine.law import latent
    from machine.texts import ortho
    weight, told, out = 305.5, np.array([0.0, 0.64, 0.0, 0.0, 0.36]), np.zeros(latent.OUT)
    report.check('its text asks the robot\'s legs released where it tells the robot\'s soles nothing and its seat and hands bear',
                 (cascade.intent(told, out) == 1.0).all() and (cascade.intent(np.array([1.0, 0, 0, 0, 0]), out) == 0.0).all()
                 and (cascade.intent(np.zeros(len(ortho.MANIFOLDS)), out) == 0.0).all(), str(cascade.intent(told, out)))
    square = np.array([(x, z) for x in (-0.2, 0.2) for z in (-0.2, 0.2)])
    soles = np.array([(0.1, 0.4), (-0.1, 0.4)])
    pts, room = np.concatenate([square, soles]), np.zeros(6)
    own = np.array([[0, 0, 0, 0, 1, 1], [0, 0, 0, 0, 1, 1]], float)
    loads, still = np.array([10.0, 10.0]), np.zeros(3)
    inside, parts = em.gate(np.zeros(2), pts, room, own, still, told, loads, weight=weight)
    outside, far = em.gate(np.array([0.3, 0.0]), pts, room, own, still, told, loads, weight=weight)
    soled, _ = em.gate(np.zeros(2), pts, room, np.ones((2, 6)), still, told, loads, weight=weight)
    walking, going = em.gate(np.zeros(2), pts, room, own, np.array([0.0, 0.0, 0.7]), told, loads, weight=weight)
    froude = 0.7 * 0.7 / (9.81 * cascade.LEG_M)
    report.check('0.2 m inside the robot\'s seat and hands it may let its legs go; 0.1 m outside, or on its soles alone, not',
                 (inside == 1.0).all() and np.allclose(parts[3], 0.2 * weight, atol=1e-3 * weight)
                 and (outside == 0.0).all() and np.allclose(far[3], -0.1 * weight, atol=1e-3 * weight)
                 and (soled == 0.0).all(), '%s N m in, %s out' % (parts[3], far[3]))
    report.check("at the robot's walk's 0.7 m/s its Froude number holds its gate to exp(-(Fr/0.045)^2)",
                 abs(going[0] - math.exp(-(froude / cascade.FROUDE) ** 2)) < 2e-3 and (walking < 0.2).all(), '%.3f' % going[0])


def test_the_robots_release_lets_it_estimator_go_first_then_its_step_then_its_leg(report):
    """Released over the text's 160 ms (its cascade's windows): the robot's estimator lets the sole go as an anchor by
    0.25 of it, the robot's step lets the leg go then sheds its foot's push to nothing by 0.75, the leg moves after -
    and back within the relock's 25 ms once the gate shuts."""
    import numpy as np
    from machine.moves import cascade as em
    from machine.law import modal
    gammas = np.linspace(0.0, 1.0, 101)
    unanchored = 1.0 - em.window(gammas, em.UNANCHOR)
    shed = em.window(gammas, em.SHED)
    let = em.window(gammas, (0.0, em.SHED[0]))
    free = em.window(gammas, em.FREE)
    first = lambda x: float(gammas[np.argmax(x)])
    report.check('anchor let go by 0.25, the leg let go by 0.15, its push shed from 0.15 to 0.75, free past it',
                 first(unanchored == 0.0) == 0.25 and first(let >= 1.0) == 0.15 and first(shed > 0.0) > 0.15
                 and first(shed >= 1.0) == 0.75 and first(free > 0.0) > 0.75,
                 '%.2f %.2f %.2f %.2f' % (first(unanchored == 0.0), first(let >= 1.0), first(shed >= 1.0), first(free > 0.0)))
    report.check('released within the slew, relocked within the relock', em.SLEW_S == 0.16 and em.RELOCK_S == 0.025
                 and modal.LET_GO.stop - modal.LET_GO.start == 2, '%g %g' % (em.SLEW_S, em.RELOCK_S))


def _run_tour_seat(step_idx, rise_verb, seat_doing):
    """Run one `HouseTour` seat step across three initial headings, returning `(ok, details)`."""
    import types
    from machine.law import modal
    from machine.process import sprung, worker
    from machine.way import tour
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    dt = 0.05
    n_sub = int(round(dt / worker.DT))
    rows, ok = [], True
    for yaw0 in (-1e-4, 0.0, 1e-4):
        s = worker.session()
        rise_state = []

        def send(**cmd):
            if cmd.get('say') == rise_verb:
                g0 = s['g']
                rise_state.append((sprung.doing(g0), g0.get('played') is None, float(g0['y'][modal.PROP])))
            worker.apply(s, cmd)
            if 'scenario' in cmd and yaw0 != 0.0:
                sprung.relaid(s['g'], (0.0, 0.0), yaw0)

        tr = tour.HouseTour(steps=[tour.STEPS[step_idx]], loop=False)
        st = {'body': types.SimpleNamespace(send=send), 'now': worker.told(s), 'scenario': 'flat'}
        for _ in range(int(95.0 / dt)):
            st['now'] = worker.told(s)
            tr.step(st, dt)
            for _ in range(n_sub):
                worker.stepped(s)
            if tr.done or s['fallen_at'] is not None:
                break
        g = s['g']
        wt = float(g['fr'][modal.WEIGHT])
        soles = sum(g['loads']) / wt
        sat_ok = len(rise_state) == 1 and rise_state[0][0] == seat_doing and rise_state[0][1] and rise_state[0][2] > 0.0
        one_ok = (tr.done and sat_ok and sprung.doing(g) in ('stand', 'rest')
                  and soles >= 0.85 and s['fallen_at'] is None and s['refused'] is None)
        ok = ok and one_ok
        rows.append((yaw0, tr.done, rise_state, sprung.doing(g), round(soles, 2), s['fallen_at'], s['refused']))
    return ok, rows


def test_tour_chair_rises_from_reached_seat(report):
    """The tour's chair step holds `rise_chair` until seated on the lodge chair and rises cleanly 3 of 3."""
    ok, rows = _run_tour_seat(1, 'rise_chair', 'seated')
    report.check('tour chair step rises from the reached seat 3 of 3 without falling or refusal', ok, rows)


def test_tour_bed_rises_from_reached_seat(report):
    """The tour's bed step holds `rise_bed` until lain on the lodge bed and rises cleanly 3 of 3."""
    ok, rows = _run_tour_seat(2, 'rise_bed', 'bed_rest')
    report.check('tour bed step rises from the reached bed 3 of 3 without falling or refusal', ok, rows)


def test_an_errand_said_lying_on_the_floor_rises_first(report):
    """Lying on the lodge's floor, told a twist the robot sits up to scoot; told a chair it rises instead, told a bed as it
    rises it goes on rising, and once it stands it goes for the bed."""
    from machine.process import sprung, worker
    from machine.way import tour
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    s = worker.session()
    g = s['g']

    def ran(seconds, until=lambda: False):
        end = g['t'] + seconds
        while g['t'] < end and s['fallen_at'] is None and not until():
            worker.stepped(s)

    worker.apply(s, {'scenario': 'flat'})
    ran(0.5)
    worker.apply(s, {'say': 'lie_floor'})
    ran(12.0, lambda: sprung.doing(g) == 'floor_rest')
    ran(1.0)
    worker.apply(s, {'twist': tour.WALK})
    ran(0.5)
    scoots = (g.get('played') or {}).get('name')
    seen = []
    for verb in ('sit_chair', 'lie_bed'):
        worker.apply(s, {'say': verb})
        ran(3.0)
        seen.append((g['_errand']['said']['say'], sprung.doing(g), (g['played'] or {}).get('at')))
    ran(16.0, lambda: g['_errand'] is None or g['_errand']['kind'] != 'leave')
    er, high = g['_errand'] or {}, float(g['world'].data.qpos[1])
    report.check('lying on the floor a twist sits the robot up to scoot, an errand has it rise first and begins once it stands',
                 scoots == 'floor_sit' and [x[:2] for x in seen] == [('sit_chair', 'get_up'), ('lie_bed', 'get_up')]
                 and seen[1][2] == seen[0][2] is not None and er.get('kind') == 'lie_bed' and high > 0.86
                 and s['refused'] is None and s['fallen_at'] is None and s['epoch'] == 0,
                 (scoots, seen, er.get('kind'), er.get('phase'), round(high, 2), s['refused'], s['fallen_at']))


ROSTER = [test_the_floor_runs_on_under_the_robots_soles, test_a_grown_prop_bears_where_it_has_grown,
          test_the_robots_grip_bounds_its_rhythm, test_a_slick_floors_reach_holds_the_pace, *PLACING,
          test_told_to_lie_on_the_floor_the_robot_lies_where_it_stands,
          test_told_to_scoot_on_the_floor_the_robot_sits_on_its_fists_and_its_keys_scoot_it,
          test_the_robots_legs_are_released_only_where_the_rest_of_what_bears_its_holds_it,
          test_the_robots_release_lets_it_estimator_go_first_then_its_step_then_its_leg,
          test_tour_chair_rises_from_reached_seat,
          test_tour_bed_rises_from_reached_seat,
          test_an_errand_said_lying_on_the_floor_rises_first]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
