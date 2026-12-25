"""The robot's gait and its turn in place, each held while nothing asks another of it."""
import itertools
import math


def _said(g, gym, err, passes, **asked):
    """How often in `passes` the robot is told to begin or end a turn in place, nothing moved between them."""
    from machine.law import se2
    from machine.way import steer
    was = []
    for _ in range(passes):
        steer.steer(g, gym, lambda *_: None, err, math.copysign(1.0, err), se2.WALK_SPEED, asked.pop('off', err), **asked)
        was.append(bool(g['_steer_spin']))
    return sum(a != b for a, b in zip(was, was[1:]))


def test_a_turn_in_place_ends_by_what_it_began_by(report):
    """Told where to go again and again as it stands still in its stride, the robot is told one thing: a turn in place, or an
    arc. A turn in place began by its aim off the heading it holds and ended by its aim off its body, the two up to 0.4 rad
    apart: walking, it was told a turn on the spot and an arc by turns, a pass each, at up to 1.2 m/s."""
    from machine.law import latent
    from machine.process import worker
    from machine.senses import edge
    s = worker.session()
    for _ in range(30):
        worker.stepped(s)
    g, flips, tried = s['g'], [], 0
    py = float(edge.yaw(g['sense']))
    g['st'][latent.NOW][latent.GAIN] = 1.0
    errs = [math.copysign(0.05 + 0.13 * k, side) for k in range(24) for side in (1.0, -1.0)]
    for err, held, aim_m, slack, rate in itertools.product(errs, (-0.4, -0.2, 0.0, 0.2, 0.4), (0.3, 0.6, 1.6), (0.0, 0.4), (-0.7, 0.0, 0.7)):
        g.update(asked=None, has_heading=1.0, _steer_spin=False, _steer_arc=False, heading=py + held, active_entry='walk')
        g['sense'][edge.GYRO][1] = rate
        tried += 1
        if _said(g, s['gym'], err, 5, aim_m=aim_m, corridor_m=slack, pyaw=py) > 0:
            flips.append((round(err, 2), held, aim_m, slack, rate))
    report.check('of %d places a robot walks past, none has it told a turn in place and an arc by turns' % tried, not flips,
                 '%d: %s' % (len(flips), flips[:4]))


def test_a_turns_gait_is_let_go_after_a_step(report):
    """The gait a twist asks: a turn's begun within the last step is kept on its side with no turn asked, a turn on the spot too,
    and let go for a walk after; a walk's is let go at once for a turn; and what a twist asks once, it asks again."""
    from machine.law import rhythm, se2
    from machine.process import governed
    still, pace = rhythm.R['still_rad_s'], 0.5 * se2.WALK_SPEED
    asked = lambda ae, twist, az, fresh: governed.gait_for(ae, twist, az, still, se2, fresh=fresh) or ae
    kept = [asked(ae, (pace, 0.0, 0.0), 0.0, fresh) for ae in ('turn_left', 'turn_right', 'walk') for fresh in (True, False)]
    spun = [asked(ae, (0.0, 0.0, 0.0), 0.0, True) for ae in ('spin_left', 'spin_right')]
    begun = [asked('walk', (pace, 0.0, 1.5 * wz), wz, fresh) for wz in (still, -still) for fresh in (True, False)]
    report.check("a turn's gait kept a step with none asked, a walk's not", kept == ['turn_left', 'walk', 'turn_right', 'walk', 'walk', 'walk']
                 and spun == ['spin_left', 'spin_right'] and begun == ['turn_left'] * 2 + ['turn_right'] * 2, (kept, spun, begun))
    turns = [side * w for w in (0.0, 0.5 * still, 0.98 * still, 1.02 * still, 2.0 * still, se2.YAW_RATE) for side in (1.0, -1.0)]
    astray = [(ae, vx, wz, az, fresh) for ae, vx, wz, az, fresh in itertools.product(
        se2.SE2_GAITS, (0.0, 0.3, pace, se2.WALK_SPEED, 1.4 * se2.WALK_SPEED), turns, turns, (True, False))
              for first in (asked(ae, (vx, 0.0, wz), az, fresh),) if asked(first, (vx, 0.0, wz), az, fresh) != first]
    report.check('every gait a twist asks is the one it asks again', not astray, '%d: %s' % (len(astray), astray[:3]))


def test_a_turns_gait_lasts_a_step(report):
    """Told a turn that trembles about the border of its walk and its turn, as the pursuit of an aim tells it, the robot keeps
    each turn's gait a step at least and stands: with no such rule it let it go as often as the turn told crossed that
    border."""
    from machine.law import rhythm, se2
    from machine.process import worker
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g, begun, step_s, off_s = s['g'], [], 0.5 / se2.WALK_HZ, 2.0
    pace, still, every = 0.4 * se2.WALK_SPEED, rhythm.R['still_rad_s'], round(0.01 / worker.DT)
    for k in range(round((off_s + 8.0 * step_s) / worker.DT)):
        t = k * worker.DT - off_s
        if k % every == 0:
            wz = still * (1.0 + math.sin(math.tau * 3.0 * se2.WALK_HZ * t)) if t > 0.0 else 0.0
            worker.apply(s, {'twist': (pace, 0.0, wz), '_errand_cmd': True})
        worker.stepped(s)
        if t > 0.0 and (not begun or begun[-1][0] != g.get('active_entry')):
            begun.append((g.get('active_entry'), t))
    lasted = [round(b - a, 3) for (n, a), (_m, b) in zip(begun, begun[1:]) if n == 'turn_left']
    report.check("told a turn that crosses the border 24 times, each turn's gait lasts a step, %.2f s" % step_s,
                 s['fallen_at'] is None and {n for n, _t in begun} == {'walk', 'turn_left'} and len(lasted) > 2
                 and min(lasted) >= step_s - 0.01, '%s, fell %s' % ([(n, round(t, 2)) for n, t in begun], s['fallen_at']))


def _round_a_corner(x_m, z_m):
    """`(cells, curve)` of a way 2 m ahead and 2.2 m to the left, round a block whose corner stands at (`x_m`, `z_m`)."""
    import numpy as np
    from machine.way import route
    cells = np.zeros(route.grid()[1], bool)
    for x, z in itertools.product(np.arange(x_m, 2.4, 0.05), np.arange(0.4, z_m, 0.05)):
        cells[route.cell(float(x), float(z))] = True
    return cells, route.rounded(cells, [(0.0, 0.0), (0.0, 2.0), (2.2, 2.0)])[0]


def test_no_turn_in_place_for_a_far_aim_where_a_near_one_is_ahead(report):
    """Round a corner, from places beside its way and off its heading: where its way's own aim is within the robot's cone, it is
    told no aim that it would have to stop and turn in place for. A far aim past the corner and the near one straight ahead
    by turns, it began a turn in place and ended it, a tenth of a second each."""
    from machine.law import se2, stride
    from machine.process import worker
    from machine.way import corridor, corridor_funnel, free_floor, route, steer
    g, needless, tried = worker.session()['g'], [], 0
    dock = {'x_dock': 3.0, 'z_dock': 2.0, 'nx': -1.0, 'nz': 0.0, 'tx': 0.0, 'tz': 1.0, 'hdd': 0.0, 'd_stage': 0.8, 'd_most': 0.8,
            'lat_tol': 0.17, 'through': False, 'way': [(2.2, 2.0), (2.3, 2.0)], 'slot': -1}
    for corner in ((0.35, 1.2), (0.5, 1.4), (0.5, 1.6), (0.7, 1.6)):
        cells, curve = _round_a_corner(*corner)
        held = free_floor.built(cells)
        for k, off, turn in itertools.product(range(0, len(curve), 3), (-0.15, 0.0, 0.15), (-0.3, -0.15, 0.0, 0.15, 0.3)):
            along = corridor_funnel.heads(curve[:, 0].tolist(), curve[:, 1].tolist(), k, len(curve))
            yaw = along + turn
            x, z = float(curve[k, 0]) + off * math.cos(along), float(curve[k, 1]) - off * math.sin(along)
            g['est']['vel'][:] = (0.5 * math.sin(yaw), 0.0, 0.5 * math.cos(yaw))
            e, ctx = dict(dock, curve=curve, k=k, held=held), {}
            corridor.step_walk(g, e, ctx, 'walk', x, z, yaw, s_par=3.0 - x, s_perp=z - 2.0, err_yaw=0.0, stride_m=stride.STRIDE_M,
                               route=route, steer_m=steer, turn_way_fn=lambda *_: 0.0)
            _k, (ax, az), *_ = route.ahead(curve, e['k'], (x, z))
            near = se2.wrap_angle(math.atan2(ax - x, az - z) - yaw)
            tried += 1
            if not ctx['clear'] and abs(ctx['err_w']) > route.CONE >= abs(near):
                needless.append((corner, round(x, 2), round(z, 2), round(yaw, 2), round(ctx['err_w'], 2), round(near, 2)))
    report.check('of %d places round a corner, none has the robot turn in place for a far aim, a near one ahead of it' % tried,
                 not needless, '%d: %s' % (len(needless), needless[:3]))
