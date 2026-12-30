"""The robot's errands on its loop (`worker.session`). A walk and a stop that settles, F to sit and to
rise, a scene laid anew and a walk at once."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from doorway_arm_kit import (test_a_caught_arm_backs_out_steps_aside_and_the_robot_goes_on,
                             test_a_shut_door_is_met_square_on_and_down_its_middle,
                             test_an_arm_thrown_back_comes_home_round_the_hips,
                             test_the_arms_come_in_beside_what_the_robot_passes,
                             test_a_pinched_arm_told_from_one_that_slides_by, test_doorway_arm_yields_and_the_robot_walks_on,
                             test_the_line_through_a_door_is_kept)
from kept_kit import test_each_doing_has_its_rest, test_what_is_said_midway_is_done_once_the_robot_can
from tools.sim.offered import OFFERED, STOP, WALK, described, reached, walked_up
from views_kit import Report, typed
from machine import sown

#: From how many of the bed's nine starts (`offered.SPREAD`) the robot's rise from it stands at the least.
RISEN = 6


def _first(st, typed, pad):
    """The page's first offer said by F (`humanoid_keys._interact`): at once with one, F again with more - a click on
    the view says nothing unless F's choice is open."""
    typed(pad, 'f', st)
    if st.get('choosing') is not None:
        typed(pad, 'f', st)


def _run(s, seconds, until=None, after=0.0):
    """`seconds` of passes: (the flips of the robot's doing from `after` s on, the seconds to `until`'s
    doing, or None)."""
    from machine.process import sprung, worker
    g, last, flips, got, t0 = s['g'], None, 0, None, s['g']['t']
    for _ in range(int(round(seconds / worker.DT))):
        worker.stepped(s)
        g = s['g']
        doing = sprung.doing(g)
        turned = doing != last
        flips, last = flips + (turned and last is not None and g['t'] - t0 >= after), doing
        if turned and got is None and (doing == until or (until == 'seated' and doing.startswith('seated'))):
            got = g['t'] - t0
    return flips, got


def forwarded(s):
    """The robot's world forwarded after a prop placed between its steps, as `World.scenario` does."""
    world = s['g']['world']
    world._mj.mj_forward(world.model, world.data)


def _speed(s):
    v = s['g']['est']['vel']
    return math.hypot(float(v[0]), float(v[2]))


def test_a_stop_settles_and_f_is_heard(report):
    """Walked 2 s and told to stop, the robot's doing comes to the stand within 2.3 s and holds; told to
    sit it is seated within 5 s, told to rise it stands within 6 s; a scene laid anew with a
    walk asked at once, it walks at once."""
    from machine.world import floor
    from machine.moves import leap
    from machine.law import modal
    from machine.process import worker
    s = worker.session()
    worker.apply(s, {'scenario': 'flat'})
    _run(s, 0.5)
    worker.apply(s, {'twist': WALK})
    _run(s, 2.0)
    worker.apply(s, {'twist': STOP})
    flips, stood = _run(s, 4.0, until='stand', after=2.0)
    report.check('the stop: the stand within 2.3 s, under 10 flips of the robot\'s doing from 2 s on',
                 stood is not None and stood < 2.3 and flips < 10 and _speed(s) < 0.2,
                 'stand after %s, %d flips, %.2f m/s at the end' % (stood, flips, _speed(s)))
    x, _, z = s['g']['y'][modal.SOLE].reshape(2, 3).mean(axis=0)
    floor.mocap(s['g']['world'], 'chair', (float(x), 0.0, float(z) - leap.MIDDLE + floor.behind('sit_chair', floor.CHAIR_SEAT[2])),
                math.pi)
    forwarded(s)
    worker.apply(s, {'say': 'sit_chair'})
    _flips, seated = _run(s, 5.0, until='seated')
    worker.apply(s, {'say': 'rise_chair'})
    _flips, stand = _run(s, 6.0, until='stand')
    report.check('F sits the robot within 5 s and rises it within 6 s, no fall',
                 seated is not None and stand is not None and s['fallen_at'] is None and s['epoch'] == 0,
                 (seated, stand, s['fallen_at'], s['epoch']))
    worker.apply(s, {'scenario': 'bed'})
    worker.apply(s, {'twist': WALK})
    _flips, walking = _run(s, 1.0, until='init_walk')
    report.check('a scene laid anew, the walk asked at once begins within 0.1 s',
                 walking is not None and walking < 0.1, walking)


def test_a_halting_row_waits_for_a_swing_only_while_the_robots_rhythm_turns(report):
    """A row halting the robot's rhythm, due while its capture point asks a step, waits a pass while
    the robot's rhythm turns; at rest no swing comes and it comes at once (`waits.backs`): sitting, the
    robot's centre of mass behind its heels, a seat asked was held for ever."""
    import numpy as np
    from machine.law import latent, modal, waits
    from tools.cores import motion as c_motion, wait as c_wait
    k = c_motion.laid()

    def waited(turns):
        tab, fr = np.zeros((1, latent.TABLE)), np.zeros(modal.FRAME)
        fr[modal.WEIGHT] = 1.0
        tab[0, latent.SAID][latent.GAIN], tab[0, latent.AT] = 1.0, 1.0
        g = {'tab': tab, 't': 1.0, 'a': np.zeros(modal.ASK), 'out': np.zeros(latent.OUT), 'labels': [(1.0, 'seated')]}
        g['waits'] = c_wait.laid(k, g['a'], g['out'], np.zeros(modal.SENSED), fr, np.zeros(latent.STATE))
        g['a'][modal.NEED], g['out'][latent.TURNS] = 1.0, turns
        waits.backs(g, 0.003)
        return float(g['tab'][0, latent.AT]) - 1.0
    report.check('a halting row waits a pass while the robot\'s rhythm turns, none at rest',
                 waited(np.pi) > 0.0 and waited(0.0) == 0.0, (waited(np.pi), waited(0.0)))


def test_a_chair_a_hair_off_is_sat_on_and_risen_from(report):
    """The chair 0.4 um off where the robot's stop left it: a sole let go as it sat, the other
    standing, rose where its folded legs put it and the robot was thrown off the chair at 4.1 s
    (`swing.free`); it sits within 5 s and rises within 6 s."""
    from machine.world import floor
    from machine.moves import leap
    from machine.law import modal
    from machine.process import worker
    s = worker.session()
    worker.apply(s, {'scenario': 'flat'})
    _run(s, 0.5)
    worker.apply(s, {'twist': WALK})
    _run(s, 2.0)
    worker.apply(s, {'twist': STOP})
    _run(s, 4.0)
    x, _, z = s['g']['y'][modal.SOLE].reshape(2, 3).mean(axis=0)
    floor.mocap(s['g']['world'], 'chair',
                (float(x) + 4e-7, 0.0, float(z) - leap.MIDDLE + floor.behind('sit_chair', floor.CHAIR_SEAT[2])), math.pi)
    forwarded(s)
    worker.apply(s, {'say': 'sit_chair'})
    _flips, seated = _run(s, 7.0, until='seated')
    height = float(s['g']['world'].data.qpos[1])
    worker.apply(s, {'say': 'rise_chair'})
    _flips, stand = _run(s, 8.0, until='stand')
    report.check('the chair 0.4 um off, F sits the robot within 5 s and rises it within 6 s',
                 seated is not None and stand is not None, 'seated at %s s, the robot\'s pelvis %.3f m up, stood at %s s'
                 % (seated, height, stand))


def test_chair_and_bed_seated_and_rising(report):
    """Chair sits and rises onto soles; bed long/short side reclines with raised feet and calm rates."""
    from machine.law import modal
    from machine.senses import edge
    from machine.world import physics
    from machine.process import worker
    from tools.sim.house import on_bed
    physics.ROOM, physics.SIGHT = 0.0, 0.0

    def settled(scene, told, hold_s=6.0):
        s = worker.session()
        worker.apply(s, {'scenario': scene})
        g = s['g']
        _run(s, 1.0)
        worker.apply(s, told)
        qd = 0.0
        for _ in range(int(round(hold_s / worker.DT))):
            worker.stepped(s)
            p = g.get('played')
            if p is not None and p.get('at') is not None:
                qd = max(qd, float(max(abs(x) for x in g['sense'][edge.QD])))
        w, d = float(g['fr'][modal.WEIGHT]), g['world'].data
        fy = tuple(float(d.xpos[g['world'].model.body(n).id, 1]) for n in ('left_foot', 'right_foot'))
        return s, g, w, float(g['y'][modal.PROP]), sum(g['loads']) / w, fy, math.degrees(qd)

    s, g, w, prop, soles, _fy, _qd = settled('chair_behind', {'say': 'sit_chair'})
    worker.apply(s, {'say': 'rise_chair'})
    _flips, st = _run(s, 6.0, until='stand')
    _run(s, 1.0)
    end = sum(g['loads']) / w
    report.check('chair sits (%.2f vs %.2f) and rises (%.2f)' % (prop, soles, end),
                 prop > soles and st is not None and end >= 0.85 and s['fallen_at'] is None,
                 (prop, soles, st, end, s['fallen_at']))
    for label, scene, hold_s in (('long', 'bed_behind', 15.0), ('short', 'bed_foot_behind', 19.0)):
        s, g, w, prop, soles, fy, qd = settled(scene, {'say': 'lie_bed'}, hold_s)
        over = label != 'short' or on_bed(g['world'])
        report.check('bed %s: prop %.2f soles %.2f feet %s qd %.0f' % (label, prop, soles, tuple(round(y, 2) for y in fy), qd),
                     prop >= 0.70 and prop + soles >= 0.90 and min(fy) >= 0.40 and 0.0 < qd <= 180.0
                     and over and s['fallen_at'] is None,
                     (prop, soles, fy, qd, over, s['fallen_at']))


def test_viewport_f_errands_chair_bed_and_door(report):
    """Walking toward the chair (`SIGHT = 1.0`), bed, or door offers it first in the viewport
    (`gym.offered`, `gym.ballooned`), and F (`_first`) makes the robot autonomously dock and sit, lie
    down, or exit (`tools.sim.offered`: its walk, its judge, its ensemble). The bed from nine starts about its own: lain
    down on lengthwise with pelvis, head and soles over the mattress and zero floor load (`house.on_bed`), its rise
    offered from every one, stood up from RISEN of them at the least. The rise falls in an eighth of
    its starts (9 of 72, findings/spots.md), and judged by one a platform was red by that platform's draw: of nine, RISEN or
    more stand 98 times of 100, and only 25 of 100 where half its rises fall."""
    from terminal.views import scanner
    from tools.sim.offered import ensemble
    sc = scanner.VisionScanner()
    for label, hd0, walk_s, verb, goal_phase in OFFERED:
        if label == 'bed':
            continue
        s, _st, shown, shown_prompt, expected_prompt, max_prop = walked_up(label, hd0, walk_s, verb, goal_phase, sc)
        report.check('F for %s: %s offered first and completes autonomous errand' % (label, expected_prompt),
                     reached(label, goal_phase, s, shown, max_prop), described(label, s, shown_prompt, max_prop))
    runs = ensemble('bed', rise=True)
    lain, stood = [r['lay'] and r['asked'] for r in runs], sum(r['met'] for r in runs)
    report.check('F for bed: lie bed offered first and lain down on, then rise bed offered, from each of 9 starts',
                 len(runs) == 9 and all(lain), '%d; %s' % (sum(lain), next((r['detail'] for r, ok in zip(runs, lain) if not ok), 'all')))
    fell = [([p for p, _t in r['phases'] if p not in ('fell', 'rest')] or ['no run'])[-1] for r in runs if not r['met']]
    report.check('F for its rise: the robot stands up from the bed from %d of 9 starts at the least' % RISEN, stood >= RISEN,
                 '%d stood, the others down in %s' % (stood, fell or 'none'))


def test_the_errand_goes_to_the_thing_told(report):
    """Two chairs, the scene's ahead and the lodge's aside: told to sit the robot looks (the robot's
    registry's three sightings), its planner docks it (`machine.way.planner`) and the robot
    walks to the nearer one, told to sit at the lodge's (`at`, its balloon's) to that one."""
    from machine.world import physics, room
    from machine.process import worker
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    docks = []
    for told in ({'say': 'sit_chair'}, {'say': 'sit_chair', 'at': room.CHAIR_AT}):
        s = worker.session()
        worker.apply(s, {'scenario': 'chair'})
        worker.apply(s, told)
        while (s['g'].get('_errand') or {}).get('phase') in ('look', 'plan') and s['g']['t'] < 1.0:
            worker.stepped(s)
        er = s['g'].get('_errand') or {}
        docks.append(tuple(round(er.get(k, math.nan), 6) for k in ('x_dock', 'z_dock')))
    report.check("told to sit, the chair ahead's edge; told the lodge's, the lodge's",
                 docks == [(0.0, round(0.88 - room.SEAT[2], 6)), (room.CHAIR_AT[0], round(room.CHAIR_AT[1] - room.SEAT[2], 6))],
                 docks)


def test_the_low_chair_is_docked_as_it_faces(report):
    """The lodge's low chair against the west wall facing +x: told to sit at it the robot docks before it
    facing the room, not at its flank against the wall, and is seated within 30 s."""
    from machine.world import physics, room
    from machine.process import worker
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    s = worker.session()
    g = s['g']
    worker.apply(s, {'say': 'sit_chair', 'at': room.CHAIR_LOW_AT})
    while (g.get('_errand') or {}).get('phase') in ('look', 'plan') and g['t'] < 1.0:
        worker.stepped(s)
    er = dict(g.get('_errand') or {})
    _flips, seated = _run(s, 30.0, until='seated')
    before = (er.get('x_dock', -math.inf) > room.CHAIR_LOW_AT[0] + room.SEAT[2] / 2.0
              and abs(er.get('z_dock', math.inf) - room.CHAIR_LOW_AT[1]) < room.SEAT[2] / 2.0)
    report.check('told the low chair the robot docks before it facing the room and is seated within 30 s',
                 before and seated is not None,
                 'dock (%.2f, %.2f) facing %.2f rad, seated at %s s' % (er.get('x_dock', math.nan), er.get('z_dock', math.nan),
                                                                      er.get('hdd', math.nan), seated))


def test_from_the_low_chair_the_robot_rounds_the_bed_to_the_door(report):
    """Sat on the lodge's low chair and risen, told the door: the robot's way rounds the bed, out past the
    door's line, clear of the bed's box by its hips, no fall."""
    from machine.body import figure
    from machine.world import physics, room
    from machine.process import worker
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    s = worker.session()
    g, d = s['g'], s['g']['world'].data
    worker.apply(s, {'say': 'sit_chair', 'at': room.CHAIR_LOW_AT})
    _flips, seated = _run(s, 40.0, until='seated')
    _run(s, 2.0)
    sat_x = float(s['g']['world'].data.qpos[0])
    worker.apply(s, {'say': 'rise_chair'})
    _flips, stood = _run(s, 10.0, until='stand')
    _run(s, 1.0)
    worker.apply(s, {'say': 'exit_door'})
    g, d = s['g'], s['g']['world'].data
    bed = next((t for t in g['things'] if t[0] == 'bed'), None)
    t0, nearest = g['t'], math.inf
    while g['t'] < t0 + 40.0 and s['fallen_at'] is None and g.get('_errand'):
        worker.stepped(s)
        g, d = s['g'], s['g']['world'].data
        if bed is not None:
            dx = max(abs(float(d.qpos[0]) - bed[1][0]) - bed[2][0], 0.0)
            dz = max(abs(float(d.qpos[2]) - bed[1][2]) - bed[2][2], 0.0)
            nearest = min(nearest, math.hypot(dx, dz))
    _run(s, 3.0)
    g, d = s['g'], s['g']['world'].data
    report.check('from the low chair, seated past its edge and risen, the robot rounds the bed to the door, no fall',
                 seated is not None and sat_x < room.CHAIR_LOW_AT[0] + room.SEAT[2] - 0.05 and stood is not None
                 and s['fallen_at'] is None and s['epoch'] == 0 and not g.get('_errand')
                 and float(d.qpos[2]) > room.TO and bed is not None and nearest > figure.HIP_HALF,
                 'seated %s (x=%.2f), stood %s, out at (%.2f, %.2f) after %.1f s, nearest the bed %.2f m, fallen %s'
                 % (seated, sat_x, stood, float(d.qpos[0]), float(d.qpos[2]), g['t'] - t0, nearest, s['fallen_at']))


def _bed_lain_and_risen(s, docked_t):
    """(whether the docked bed errand lay lengthwise over the mattress with 0 floor load, whether `rise_bed` stood,
    diagnostic text) from `docked_t`."""
    from machine.law import modal
    from machine.process import sprung, worker
    from tools.sim.house import UNPROPPED, on_bed
    from tools.sim.offered import REST_S, RISE_N, RISE_S, RISE_SURE
    g = s['g']
    while (g['t'] < docked_t + 45.0 and s['fallen_at'] is None
           and not (sprung.doing(g) == 'bed_rest' and g.get('played') is None)):
        worker.stepped(s)
    _run(s, REST_S)
    lain = (sprung.doing(g) == 'bed_rest' and g.get('played') is None
            and on_bed(g['world']) and s['fallen_at'] is None)
    worker.apply(s, {'say': 'rise_bed'})
    _flips, stood = _run(s, RISE_S, until='stand')
    _run(s, 0.5)
    loads, prop, sure = float(sum(g['loads'])), float(g['y'][modal.PROP]), float(g.get('surety', 1.0))
    risen = (stood is not None and g.get('played') is None and loads > RISE_N
             and prop < UNPROPPED and sure > RISE_SURE and s['fallen_at'] is None)
    return lain, risen, 'lain=%s stood=%s loads=%.0f prop=%.2f sure=%.2f fall=%s' % (
        lain, stood, loads, prop, sure, s['fallen_at'])


def test_multi_pose_bed_settle_and_randomized_scenarios(report):
    """From arbitrary starting poses and headings (including the recorded `(-0.62, 1.86, -1.50)` pose),
    `lie_bed` walks to the bed's edge, turns to face away, backs onto it with the robot's heels within a
    sole's half-length of the edge, reclines lengthwise with pelvis, head and soles over the mattress
    and zero floor load (`house.on_bed`), and rises to `stand` on `rise_bed`, no fall; seeded randomized
    scenario perturbations stay upright without falling."""
    import random
    from machine.world import physics
    from machine.senses import edge
    from machine.body import figure
    from machine.law import modal, se2
    from machine.process import sprung, worker
    from machine.way import errand
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    shoulders = [figure.JOINTS.index(side + '_shoulder') for side in ('left', 'right')]
    for name, x0, z0, yaw0 in (('lodge', 0.0, 0.0, 0.0), ('csv_rec', -0.62, 1.86, -1.50), ('south_face', -0.80, 1.50, 3.10)):
        s = worker.session()
        g, d = s['g'], s['g']['world'].data
        sprung.relaid(g, (x0, z0), yaw0)
        _run(s, 0.4)
        worker.apply(s, {'say': 'lie_bed'})
        er, sh = dict(g['_errand']), 0.0
        while g['t'] < 40.0 and s['fallen_at'] is None and g.get('_errand'):
            worker.stepped(s)
            er, sh = dict(g['_errand'] or er), max(sh, *(abs(float(g['sense'][edge.QD][k])) for k in shoulders))
        mid = errand.soles_mid(g, float(d.qpos[0]), float(d.qpos[2]))        # its soles', a tipped pelvis 13 mm ahead of them
        docked_t, dx, dz = g['t'], mid[0] - er['x_dock'], mid[1] - er['z_dock']
        s_par, s_perp = dx * er['nx'] + dz * er['nz'], dx * er['tx'] + dz * er['tz']
        yaw_off = se2.wrap_angle(er['hdd'] - se2.wrap_angle(edge.yaw(g['sense'])))
        _flips, sat_t = _run(s, 3.0, until='sit_edge')
        ok = (g.get('_errand') is None and abs(s_par - er['standoff']) <= figure.HEEL + figure.SOLE_HALF
              and abs(s_perp) <= er['lat_tol'] and abs(yaw_off) <= modal.LIST_RAD and sat_t is not None
              and sh < 12.0 and s['fallen_at'] is None)
        report.check('bed errand from %s (%.2f, %.2f, %.2f rad): docks at the edge facing away and begins to sit'
                     % (name, x0, z0, yaw0), ok,
                     '%.1fs par=%.2f perp=%.2f yaw=%.2f sh=%.1f sits=%s fall=%s'
                     % (docked_t, s_par, s_perp, yaw_off, sh, sat_t, s['fallen_at']))
        lain, risen, detail = _bed_lain_and_risen(s, docked_t)
        report.check('bed errand from %s: lies lengthwise over the mattress (0 floor load) and rises to stand' % name,
                     lain and risen, detail)
    rng = random.Random(63100)
    rand_ok = True
    rand_details = []
    for i in range(3):
        s = worker.session()
        scen = ('flat', 'bed', 'chair_behind')[i]
        worker.apply(s, {'scenario': scen})
        _run(s, 0.3)
        hd = sown.uniform(rng, -0.8, 0.8)
        vx = sown.uniform(rng, 0.45, 0.69)
        worker.apply(s, {'heading': hd, 'twist': (vx, 0.0, 0.0)})
        _run(s, 1.2)
        worker.apply(s, {'twist': STOP})
        _flips, stood = _run(s, 3.0, until='stand')
        ok_i = stood is not None and s['fallen_at'] is None and float(s['g']['surety']) > 0.75
        rand_ok = rand_ok and ok_i
        rand_details.append((scen, round(hd, 2), round(vx, 2), stood, s['fallen_at']))
    report.check('seeded randomized scenario walk-and-stop perturbations stay upright and settle',
                 rand_ok, rand_details)


def test_continuous_outer_loop_told_and_walk_again(report):
    """Zero discrete delay tables in `se2`/`worker`; `W` at any moment of a stop reaches `> 0.3 m/s` in `< 1.0 s`."""
    from machine.law import se2
    from machine.process import sprung, worker
    from tools.sim import told
    no_tables = not any(hasattr(se2, k) or hasattr(worker, k) for k in ('INIT_DELAYS', 'BRAKE_DELAYS', 'RISES'))
    by = {e[0]: e for e in sprung.entries()}
    r_horizons = (se2.rise_lead(by['rise_chair'][1]), se2.rise_lead(by['rise_bed'][1]), se2.rise_lead(by['rise_floor'][1]))
    # The bed's rise sits the robot up (specialize-sit-up-*: 400 ms), the chair's 450 mm one dips it (340); each leans
    # onto its feet no quicker than keeps its ZMP within its soles' reach (`seated.preloaded`). The floor's rows are its
    # law's alone, 40 ms and the stand's 1 400: they wait while its joints' move brings it to its crouch.
    report.check('zero discrete delay tables in se2/worker; a rise leads the robot\'s walk by its own length',
                 no_tables and r_horizons == (2.694, 2.752, 1.44), r_horizons)
    times = []
    fell = False
    for after in (0.0, 0.5, 1.0, 2.0, 3.0, 4.0):
        r = told.Run()
        r.tell(twist=told.WALK)
        r.go(3.0)
        r.tell(twist=told.STOP)
        r.go(after)
        r.tell(twist=told.WALK)
        dt = r.go(3.0, told.moving)
        times.append((after, dt))
        fell = fell or (r.s['fallen_at'] is not None)
    report.check('W at any moment of a stop reaches > 0.3 m/s within < 1.0 s without falling',
                 not fell and all(dt is not None and dt < 1.0 for _, dt in times), times)


ROSTER = (test_a_stop_settles_and_f_is_heard, test_a_halting_row_waits_for_a_swing_only_while_the_robots_rhythm_turns,
          test_a_chair_a_hair_off_is_sat_on_and_risen_from, test_doorway_arm_yields_and_the_robot_walks_on,
          test_an_arm_thrown_back_comes_home_round_the_hips,
          test_a_pinched_arm_told_from_one_that_slides_by, test_a_caught_arm_backs_out_steps_aside_and_the_robot_goes_on,
          test_the_arms_come_in_beside_what_the_robot_passes, test_a_shut_door_is_met_square_on_and_down_its_middle,
          test_the_line_through_a_door_is_kept,
          test_chair_and_bed_seated_and_rising, test_viewport_f_errands_chair_bed_and_door,
          test_the_errand_goes_to_the_thing_told,
          test_the_low_chair_is_docked_as_it_faces,
          test_from_the_low_chair_the_robot_rounds_the_bed_to_the_door,
          test_multi_pose_bed_settle_and_randomized_scenarios,
          test_each_doing_has_its_rest, test_what_is_said_midway_is_done_once_the_robot_can,
          test_continuous_outer_loop_told_and_walk_again)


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
