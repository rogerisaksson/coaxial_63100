"""The robot's way out of what it stands too near to, and its turn in place ended for good."""
import itertools
import math


def _through(cells, pts, lead):
    """How far, m, the way through `pts` runs on blocked cells further than `lead` m from its start, but at its end."""
    from machine.eyes import voxels
    from machine.way import route
    on, gone, n = 0.0, 0.0, 200
    for a, b in itertools.pairwise(pts):
        step = math.dist(a, b) / n
        for i in range(n):
            x, z = a[0] + (b[0] - a[0]) * (i + 0.5) / n, a[1] + (b[1] - a[1]) * (i + 0.5) / n
            on += step * float(bool(cells[route.cell(x, z)]) and gone > lead and math.dist((x, z), pts[-1]) > voxels.CELL_M)
            gone += step
    return on


def test_a_way_begun_beside_a_bed_goes_round_it(report):
    """Begun in a thing's own margin the robot's way is let out of there, and no further: a line begun beside a bed and
    through it had been free, and the cheapest, and told to bed the robot walked over the bed's corner and fell."""
    import numpy as np
    from machine.eyes import grids, voxels
    from machine.way import route
    size = [int(round((hi - lo) / voxels.CELL_M)) for lo, hi in (voxels.X_M, voxels.Z_M)]
    cost = np.ones(size)
    (i0, j0), (i1, j1) = route.cell(-0.9, -1.2), route.cell(0.9, 1.2)
    cost[i0:i1 + 1, j0:j1 + 1] = np.inf
    cells, worst, ways, longest = np.isinf(cost), 0.0, 0, 0.0
    places = [(side * x, z) for side in (-1.0, 1.0) for x in (0.6, 0.75, 0.88) for z in np.linspace(-1.1, 1.1, 8)]
    goals = [(-1.6, 0.0), (1.6, 0.0), (0.0, -1.7), (0.0, 1.7), (1.5, 1.6), (-1.5, -1.6)]
    for at, to in itertools.product(places, goals):
        out = grids.nearest_free(cells, route.cell(*at))
        lead = math.dist(at, route.centre(int(out[0]), int(out[1]))) + 2.0 * voxels.CELL_M
        way = [at, *route.way(at, to, cost)]
        ways, worst = ways + 1, max(worst, _through(cells, way, lead))
        longest = max(longest, sum(math.dist(a, b) for a, b in itertools.pairwise(way)))
    report.check('%d ways begun in a bed\'s margin leave it by the nearest side and go round: none runs on through it' % ways,
                 worst <= voxels.CELL_M and longest > 3.0, 'through it %.2f m at most, the longest %.1f m' % (worst, longest))


def test_a_turn_ended_is_not_begun_again(report):
    """A turn in place ended by its own rule is not begun by the walk's in the next pass, whatever the robot's pelvis lags the
    heading told it: ended by the pelvis and begun by that heading, each pass told an arc and a spin by turns, 0.1 s of
    which felled the robot beside its bed."""
    from machine.law import modal
    from machine.way import steer
    angles = [math.radians(v) for v in range(-175, 180, 10)]
    ended, again = 0, []
    for aim, led, way in itertools.product(angles, [math.radians(v) for v in range(-40, 41, 5)], angles):
        for w, wzp, aim_m, pushing in itertools.product((0.0, 0.5, 1.0), (-0.7, 0.0, 0.7), (0.2, 0.8), (False, True)):
            told = dict(speed=0.8, w=w, slack=0.0, aim_m=aim_m, pushing=pushing, clear=False)
            over = not steer.turning(aim, aim - led, way - led, wzp, spinning=True, **told)
            ended += over
            if over and steer.turning(aim, aim - led, way - led, wzp, spinning=False, **told):
                again.append((aim, led, way, w, wzp, aim_m, pushing))
    report.check('%d turns in place ended, none begun again by the walk that follows' % ended, ended > 1000 and not again,
                 '%d begun again, within %.0f deg' % (len(again), math.degrees(modal.LIST_RAD)))


def test_the_planner_and_errand_rows_do_not_toggle(report):
    """`route.planned` within `passed` next to grown cells returns empty stops instead of detouring out and back;
    and `errand.step_errand` in `'settle'` and `'done'` reads the robot's position `s_perp` within `lat_tol`, not its
    standing sway's velocity, waiting for `still` before re-settling from `'done'`; `'place'` holds till its soles
    stand about the point told it."""
    import numpy as np
    from machine.law import latent
    from machine.process import worker
    from machine.way import errand, route
    cost = np.ones(route.grid()[1])
    ic, jc = route.cell(0.0, 0.0)
    cost[ic - 1:ic + 5, jc - 2:jc + 3] = np.inf
    stops, curve, _ = route.planned((-0.30, 0.0), 0.0, True, (0.0, 0.0), cost, passed=0.45)
    report.check('route.planned within passed of a dock inside grown cells returns [] without detour loop',
                 stops == [] and len(curve) == 0, stops)
    s = worker.session()
    g = s['g']
    for _ in range(300):
        worker.stepped(s)
    worker.apply(s, {'say': 'sit_chair'})
    while (g.get('_errand') or {}).get('phase') in ('look', 'plan') and g['t'] < 1.0:
        worker.stepped(s)
    er = g['_errand']
    er.update(phase='settle', way=[], curve=(), x_dock=float(g['est']['pos'][0]) - 0.17 * er['nx'],
              z_dock=float(g['est']['pos'][2]) - 0.17 * er['nz'], d_stage=0.70, lat_tol=0.06,
              hdd=float(g['heading']))
    g['st'][latent.NOW][latent.GAIN] = 0.05
    g['est']['vel'][0], g['est']['vel'][2] = 0.25 * er['tx'], 0.25 * er['tz']
    errand.step_errand(g, s['gym'], worker.heard, lambda *_a: None)
    kept_settle = er['phase']
    er.update(phase='settle', through=True, x_dock=float(g['est']['pos'][0]) - 1.20 * er['nx'],
              z_dock=float(g['est']['pos'][2]) - 1.20 * er['nz'])
    errand.step_errand(g, s['gym'], worker.heard, lambda *_a: None)
    kept_out = er['phase']
    was_loads = g['loads']
    g['st'][latent.NOW][latent.GAIN], g['loads'] = 0.0, (240.0, 70.0)
    er.pop('alike_at', None)
    er.pop('split_was', None)
    errand.step_errand(g, s['gym'], worker.heard, lambda *_a: None)
    kept_uneven = er['phase']
    g['st'][latent.NOW][latent.GAIN], g['loads'] = 0.05, was_loads
    er.update(phase='done', through=False, x_dock=float(g['est']['pos'][0]) - 0.17 * er['nx'],
              z_dock=float(g['est']['pos'][2]) - 0.17 * er['nz'])
    errand.step_errand(g, s['gym'], worker.heard, lambda *_a: None)
    kept_done = g.get('_errand') is not None and er['phase']
    report.check('settle, out and done ignore sway lead s_perp_side within lat_tol and wait for still and even',
                 kept_settle == 'settle' and kept_out == 'settle' and kept_uneven == 'settle' and kept_done == 'done',
                 (kept_settle, kept_out, kept_uneven, kept_done))
    from machine.senses import edge
    from machine.way import steer
    told_tw = []
    g['asked'], g['has_heading'], g['st'][latent.NOW][latent.GAIN] = None, 1.0, 1.0
    g['heading'] = float(edge.yaw(g['sense'])) + 0.38
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: told_tw.append(cmd['twist']), 0.38, 1.0, 0.8, 0.38)
    d = g['world'].data
    was_q0, was_q2, was_hd = float(d.qpos[0]), float(d.qpos[2]), g['heading']
    er.update(phase='door', through=True, hdd=0.0, nx=0.0, nz=-1.0, tx=-1.0, tz=0.0, d_stage=1.2,
              x_dock=0.74, z_dock=3.48, way=[(0.74, 4.68)], curve=())
    d.qpos[0], d.qpos[2], g['heading'] = 0.50, 2.60, 0.0
    errand.step_errand(g, s['gym'], lambda *_a: None, lambda *_a: None)
    in_hd = float(g['target_heading'])
    d.qpos[0], d.qpos[2], g['heading'] = 0.92, 3.80, 0.0
    errand.step_errand(g, s['gym'], lambda *_a: None, lambda *_a: None)
    out_hd = float(g['target_heading'])
    d.qpos[0], d.qpos[2], g['heading'] = was_q0, was_q2, was_hd
    report.check('steer measures CONE from held walking heading, and door aims in before threshold and holds hdd past',
                 told_tw == [(0.8, 0.0, 0.0)] and in_hd > 0.10 and abs(out_hd) < 1e-6, (told_tw, in_hd, out_hd))
    from machine.way import furniture
    q, est, soles = furniture.where(g), g['est']['pos'], g['s']['feet']
    mid = [float(q[i]) + sum(float(f['sole'][i]) - float(est[i]) for f in soles) / len(soles) for i in (0, 2)]
    er.update(phase='place', lat_tol=0.06, along=0.0, within=0.0,
              x_dock=mid[0] + 0.12 * er['tx'], z_dock=mid[1] + 0.12 * er['tz'])
    errand.step_errand(g, s['gym'], worker.heard, lambda *_a: None)
    off_rest = er['phase']
    er.update(phase='place', x_dock=mid[0], z_dock=mid[1])
    errand.step_errand(g, s['gym'], worker.heard, lambda *_a: None)
    curve, _last = route.rounded(np.ones(route.grid()[1], bool), [(0.0, 0.0), (0.0, 1.5), (1.5, 1.5)])
    speeds = np.asarray(curve)[:, 3]
    report.check('place holds 0.12 m off the point told it and is done as its soles stand about it, and rounded '
                 'corner pace stays above spin threshold',
                 off_rest == 'place' and er['phase'] == 'done' and float(speeds.min()) >= route.CORNER_SPEED > route.SLOWEST,
                 (off_rest, er['phase'], float(speeds.min())))
    from machine.texts import maneuver
    from machine.way import dock, furniture, words
    from machine.world import room
    ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    boxes = [('stool', (0.0, 0.35, -0.30), (0.25, 0.05, 0.20), ident, 97),
             ('chair', (3.5, 0.40, 0.0), (0.25, 0.05, 0.20), ident, 8),
             ('wall', (3.8, 0.80, 0.0), (0.05, 0.80, 0.30), ident, 9)]
    held_edge = furniture.nearest(g, 'sit_chair', (0.0, -0.10), things=boxes, thing=97)
    report.check('nearest with a held slot keeps the docked stool over a distant backed chair',
                 held_edge[4] == 97 and held_edge[0] < 0.5, (held_edge[4], round(held_edge[0], 3)))
    eye = np.eye(3)
    g['eyes'], g['inekf']['p'][:] = 1, (room.CHAIR_LOW_AT[0] + 0.35, 0.85, room.CHAIR_LOW_AT[1])
    g['things'] = [('seat', np.array([room.CHAIR_LOW_AT[0], 0.18, room.CHAIR_LOW_AT[1]]), np.array([0.22, 0.18, 0.22]), eye, 3, 1.0),
                   ('chair', np.array([room.CHAIR_AT[0], 0.22, room.CHAIR_AT[1]]), np.array([0.22, 0.22, 0.22]), eye, 9, 1.0),
                   ('prop', np.array([room.CHAIR_AT[0] + 0.20, 0.62, room.CHAIR_AT[1]]), np.array([0.03, 0.20, 0.22]), eye, 10, 1.0)]
    stale = {'kind': 'sit_chair', 'through': False, 'thing': 3, 'nx': 1.0, 'nz': 0.0, 'tx': 0.0, 'tz': -1.0,
             'x_dock': -2.34, 'z_dock': room.CHAIR_LOW_AT[1]}
    words.refreshed(g, stale)
    by = {e[0]: e for e in s['gym']}
    maneuver.said(g, by['sit_chair'], room.CHAIR_LOW_AT, thing=3)
    risen = maneuver.said(g, by['rise_chair'])
    report.check('arrival refreshes stale sight dock to live slot and rise keeps sat_thing across room',
                 abs(stale['x_dock'] - (room.CHAIR_LOW_AT[0] + 0.22)) < 1e-6 and risen[0] == 'rise_chair',
                 (stale['x_dock'], risen[0]))
    tall = [('platform', np.array([stale['x_dock'], 0.365, stale['z_dock']]), np.array([0.4, 0.365, 0.4]), eye, 17, 1.0)]
    guarded = dict(stale, top=0.36)
    g['things'] = tall
    words.refreshed(g, guarded)
    report.check('over-popliteal seat keeps base heel standoff, a low one more, and refresh ignores taller platforms',
                 dock.standoff('sit_chair', 0.39) > dock.standoff('sit_chair', 0.47) == maneuver.standoff('sit_chair')
                 and guarded['top'] == 0.36, (round(dock.standoff('sit_chair', 0.47), 3), guarded['top']))
