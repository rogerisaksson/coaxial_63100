#!/usr/bin/env python3
"""Foreseen docks on the lodge page (`machine.way.peek`). The bed's long side and foot, on world boxes and stereo eyes."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report
from machine import sown

#: The seconds the robot stands as it wakes, its peeks asked anew each round.
WAKE_S = 30.0


def _faces():
    """{name: (a point on the face's line (x, z), its outward normal (x, z), its half length)} of the lodge's bed:
    its long side to the room (+x, the west wall behind its other) and its foot (-z, the gable behind its head)."""
    from machine.world import room
    (x, z), (hx, _hy, hz) = room.BED_AT, room.BED
    return {'long side': ((x + hx, z), (1.0, 0.0), hz), 'foot': ((x, z - hz), (0.0, -1.0), hx)}


def _woke(sight):
    """[(x, z)] bed docks drawn WAKE_S s after waking in the lodge on world boxes or stereo `sight`."""
    from machine.world import physics
    from machine.process import worker
    from machine.way import peek, planner
    from machine.eyes import vision
    physics.ROOM, physics.CAMERA, physics.SIGHT = 1.0, float(sight), float(sight)
    s = worker.session()
    g = s['g']
    g['planner'], s['peeker'] = planner.Planner(), planner.Planner()
    if sight:
        g['vision'] = vision.Apart()
    parts = [g['planner'], s['peeker']] + ([g['vision']] if sight else [])
    try:
        for part in parts:
            part.start()
        while g['t'] < WAKE_S and s['fallen_at'] is None:
            worker.stepped(s)
            peek.peeked(s)
        return [(float(p[0]), float(p[2])) for d in peek.told(s) if d['kind'] == 'lie_bed' for p in d['at']]
    finally:
        for part in parts + [g.get('keep')]:
            if part is not None and hasattr(part, 'close'):
                part.close()
        physics.ROOM, physics.CAMERA, physics.SIGHT = 0.0, 0.0, 0.0


def _on(docks):
    """{face: the docks lying on it}: within a cell (`voxels.CELL_M`) of its line, along it within its length."""
    from machine.eyes.voxels import CELL_M
    out = {}
    for name, ((px, pz), (nx, nz), half) in _faces().items():
        out[name] = [(x, z) for x, z in docks
                     if abs((x - px) * nx + (z - pz) * nz) <= CELL_M and abs((x - px) * nz - (z - pz) * nx) <= half]
    return out


def _check(report, sight, label):
    docks = _woke(sight)
    on = _on(docks)
    report.check("the bed offers its long side to the room and its foot %s, %.0f s awake" % (label, WAKE_S),
                 all(on.values()), 'long side %s, foot %s; all its docks %s' % (
                     on['long side'], on['foot'], [(round(x, 2), round(z, 2)) for x, z in docks]))


def test_the_bed_offers_its_long_side_and_its_foot_on_the_worlds_boxes(report, _c=None):
    """The robot's registry told the world's boxes (`physics.SIGHT` 0): the bed's long side and its foot both
    offered."""
    _check(report, False, "on the world's boxes")


def test_the_bed_offers_its_long_side_and_its_foot_on_the_robots_eyes(report, _c=None):
    """The robot's registry told by its own eyes as its page's worker runs them: the bed's
    long side and its foot both offered, as on the world's boxes."""
    _check(report, True, 'on the robot\'s eyes')


def test_the_robots_floor_mosaic_holds_gain_and_descent(report, _c=None):
    """Floor mosaic pose recovery, negative-gain rejection, and uncorrelated-edge overlap guard."""
    import math
    import numpy as np
    from machine.eyes import ground
    rng = np.random.default_rng(63100)
    mosaic = ground.Mosaic(0.01)
    gx, gz = np.meshgrid(np.linspace(-0.8, 0.8, 120), np.linspace(0.6, 2.2, 120))
    pts = np.column_stack([gx.ravel(), np.zeros(gx.size), gz.ravel()])
    base = 0.5 + 0.25 * np.sin(9.0 * pts[:, 0]) * np.cos(7.0 * pts[:, 2]) + 0.15 * np.cos(13.0 * pts[:, 0] + 5.0 * pts[:, 2])
    for _ in range(ground.HITS):
        mosaic.add(pts, base)
    eye = np.array([0.0, 1.5, 0.0])
    want = np.array([0.03, -0.025, 0.0, 0.02])
    moved = ground.laid(pts, eye, -want)
    fix, info, fit = mosaic.fixed(moved, 1.1 * base + 0.05, eye)
    err = np.abs(fix - want)
    report.check('a shifted and turned speckled look recovers its pose on the mosaic',
                 err[0] < 0.005 and err[1] < 0.005 and err[3] < 0.005 and fit > 0.9,
                 'fix %s want %s fit %.3f' % (np.round(fix, 4).tolist(), want.tolist(), fit))
    inv_fix, inv_info, inv_fit = mosaic.fixed(pts, 1.0 - base, eye)
    report.check('an inverted-grey look (negative gain) returns zero fix and zero information',
                 np.all(inv_fix == 0.0) and np.all(inv_info == 0.0) and math.isnan(inv_fit),
                 'fix %s fit %s' % (inv_fix.tolist(), inv_fit))
    edge = np.column_stack([np.linspace(0.45, 0.95, 400), np.zeros(400), np.linspace(1.7, 2.3, 400)])
    noise = sown.uniform(rng, 0.1, 0.9, len(edge))
    efix, _einfo, efit = mosaic.fixed(edge, noise, eye)
    kept = mosaic._kept()[-1]
    e_ok0 = mosaic._fit(kept[0], kept[1], edge[:, [0, 2]] - eye[[0, 2]], noise, eye, np.zeros(3))
    e_ok1 = mosaic._fit(kept[0], kept[1], edge[:, [0, 2]] - eye[[0, 2]], noise, eye, efix[[0, 1, 3]])
    report.check('an edge uncorrelated look never steps into worse fit or below half overlap',
                 (math.isnan(efit) and np.all(efix == 0.0))
                 or (e_ok0 is not None and e_ok1 is not None and e_ok1[4] >= max(4, e_ok0[4] // 2) and e_ok1[5] > 0.0 and e_ok1[7] >= e_ok0[7] - 1e-12),
                 'fix %s fit %s' % (np.round(efix, 4).tolist(), efit))


def test_peek_slot_migration_and_steer_spin_hysteresis(report, _c=None):
    """Foreseen docks migrate across slot renumbering, `steer` holds spin hysteresis, step-over pre-lifts RAISE,
    skin bump triggers watch replan, walled docks exit fast, and floor trails draw."""
    import time
    from typing import Any
    import numpy as np
    from coaxial.graphics import balloons
    from machine.law import latent, modal, se2
    from machine.process import worker
    from machine.senses import edge
    from machine.way import dock, peek, planner, steer, wayfinder
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g = s['g']
    spin_tw = []
    g['asked'], g['has_heading'], g['_steer_spin'], g['_steer_arc'] = None, 0.0, True, False
    g['st'][latent.NOW][latent.GAIN] = 1.0
    py0 = float(edge.yaw(g['sense']))
    g['heading'] = py0
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: spin_tw.append(cmd['twist']), 0.30, 1.0, 1.0, 0.30, pyaw=py0)
    g['asked'] = None
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: spin_tw.append(cmd['twist']), 0.10, 1.0, 1.0, 0.10, pyaw=py0)
    g['asked'] = None
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: spin_tw.append(cmd['twist']), 0.03, 1.0, 1.0, 0.03, pyaw=py0)
    report.check('steer holds spin past GAIN=1 until within LIST_RAD and deadbands small straight-leg sway to wz=0',
                 len(spin_tw) == 3 and spin_tw[0] == (0.0, 0.0, se2.YAW_RATE)
                 and spin_tw[1][0] == 1.0 and spin_tw[2] == (1.0, 0.0, 0.0) and modal.LIST_RAD < 0.30,
                 spin_tw)
    ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    g_sp: dict = dict(g, eyes=1, t=1.0, _afforded={},
                      things=[('chair', (0.85, 0.45, -0.80), (0.24, 0.02, 0.24), ident, 127, 1.0, 0.0)])
    sp: dict = {'epoch': 0, 'peeker': planner.Here(), 'g': g_sp}
    for _ in range(11):
        peek.peeked(sp)
    docks_127 = peek.told(sp)
    sp['g'] = dict(g_sp, t=2.0, _afforded={},
                   things=[('chair', (0.86, 0.45, -0.79), (0.24, 0.02, 0.24), ident, 185, 1.0, 0.0)])
    sp['peek']['todo'] = []
    sp['peek']['poll'] = 10
    peek.peeked(sp)
    docks_185 = peek.told(sp)
    report.check('peek migrates foreseen docks across stereo slot renumbering without dropping rings',
                 len(docks_127) == 1 and docks_127[0]['slot'] == 127
                 and len(docks_185) == 1 and docks_185[0]['slot'] == 185,
                 (docks_127, docks_185))
    g['asked'] = (0.0, 0.0, 0.0)
    for _ in range(30):
        worker.stepped(s)
    p, fy, hd = g['est']['pos'], min(float(f['sole'][1]) for f in g['s']['feet']), float(g['heading'])
    g['things'] = [('step', (float(p[0]) + 0.30 * float(np.sin(hd)), fy + 0.06, float(p[2]) + 0.30 * float(np.cos(hd))),
                    (0.18, 0.06, 0.08), ident, 12, 1.0, 0.0)]
    g['_errand'] = {'phase': 'walk', 'hdd': hd, 'x_dock': float(p[0]) + 2.0, 'z_dock': float(p[2]) + 2.0,
                    'nx': 0.0, 'nz': 1.0, 'docks': ((0.0, 1.0, 2.0),), 'top': 0.45, 'kind': 'sit_chair', 'slot': 1,
                    'way': [(1.0, 2.0)], 'curve': np.array([[0.0, 0.0, 0.0, 1.0, 0.0], [1.0, 2.0, 2.2, 1.0, 0.0]]), 'k': 0}
    g['twist'], g['a'][modal.RAISE] = (0.8, 0.0, 0.0), 0.0
    t_seg = wayfinder.poise_mods()[4][0]
    g['sense'][edge.TOUCH].reshape(-1, 3)[t_seg] = (-3.0 * edge.TOUCHED_N, 0.0, 0.0)
    wayfinder.poised(g, g['s'], 0.02)
    g['sense'][edge.TOUCH].reshape(-1, 3)[t_seg] = (0.0, 0.0, 0.0)
    raised, cr = float(g['a'][modal.RAISE]), wayfinder.crowded(g)
    w_ans: dict[str, Any] = planner.answered({
        'kind': 'watch', 'at': (0.0, 0.0), 'yaw': 0.0, 'still': False, 'things': [], 'floor': 0.0,
        'seen': None, 'slot': -1, 'face': None, 'crowd': cr, 'crowd_dirty': True,
        'to': (0.0, 1.5), 'dock': None, 'warm': (), 'passed': 0.0, 'way': [(0.0, 0.0), (0.0, 1.5)]})
    sh_d = dock.shown(g['_errand'], g)
    drawn_t = balloons.docked([(12, 20), (14, 20)], [('F1', 'sit_chair', 'sit')],
                              [{'at': [(1.0, 0.45, 2.0)], 'chosen': 0, 'kind': 'sit_chair', 'for': 0}],
                              60, 24, trail=[(18, 10), (15, 18)])
    g['_errand'] = None
    ch = ('chair', (2.0, 0.45, 2.0), (0.24, 0.22, 0.24), ident, 3, 1.0, 0.0)
    walls = [ch, ('wall', (2.0, 1.0, 1.1), (1.1, 1.0, 0.15), ident, 4, 1.0, 0.0),
             ('wall', (2.0, 1.0, 2.9), (1.1, 1.0, 0.15), ident, 5, 1.0, 0.0),
             ('wall', (1.1, 1.0, 2.0), (0.15, 1.0, 1.1), ident, 6, 1.0, 0.0),
             ('wall', (2.9, 1.0, 2.0), (0.15, 1.0, 1.1), ident, 7, 1.0, 0.0)]
    t0 = time.perf_counter()
    walled = dock.docked((0.0, 0.0), walls, 0.0, 'sit_chair', ch, 0.10)
    dt_ms = 1e3 * (time.perf_counter() - t0)
    report.check('step-over pre-lifts RAISE, skin bump triggers watch replan, walled dock exits fast, and floor trail draws',
                 raised > 0.12 and len(cr) == 1 and 'stops' in w_ans and sh_d is not None and len(sh_d.get('way', ())) >= 2
                 and any(0x2800 < cp < 0x2900 for (r, _c), (cp, _ink) in drawn_t.items() if r >= 15)
                 and walled is None and dt_ms < 50.0,
                 (round(raised, 3), len(cr), 'stops' in w_ans, round(dt_ms, 2)))


def test_organic_shortcut_and_fluid_docking(report, _c=None):
    """Open-floor routes cut straight, bed-skirting routes round in one curve, and chair docking flows smoothly."""
    import numpy as np
    from machine.law import latent, se2
    from machine.process import sprung, worker
    from machine.senses import edge
    from machine.texts import maneuver
    from machine.way import dock, furniture, planner, route, steer
    from machine.world import physics, room
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    s = worker.session()
    g, m, d = s['g'], s['g']['world'].model, s['g']['world'].data
    for _ in range(300):
        worker.stepped(s)
    floor = min(float(f['sole'][1]) for f in g['s']['feet'])
    from typing import Any
    direct_ok = True
    for verb in ('sit_chair', 'lie_bed', 'exit_door'):
        box = furniture.nearest(g, verb)[6]
        assert box is not None
        so = maneuver.standoff(verb) if verb in maneuver.PLAYED else 0.0
        ans: dict[str, Any] = planner.answered({
            'kind': 'dock', 'at': (0.0, 0.0), 'yaw': 0.0, 'still': True,
            'things': list(g['things']), 'floor': floor, 'seen': None,
            'slot': int(box[4]) if len(box) > 4 else -1, 'face': None, 'to': None,
            'warm': (), 'dock': (verb, box, so), 'passed': 0.0, 'way': ()})
        straight = verb != 'lie_bed'
        direct_ok = direct_ok and len(ans['stops']) == 1 and (not straight or len(ans['curve']) == 0)
    door_box = furniture.nearest(g, 'exit_door')[6]
    assert door_box is not None
    around: dict[str, Any] = planner.answered({
        'kind': 'dock', 'at': (-1.85, 0.0), 'yaw': 1.57, 'still': True,
        'things': list(g['things']), 'floor': floor, 'seen': None,
        'slot': int(door_box[4]), 'face': None, 'to': None,
        'warm': (), 'dock': ('exit_door', door_box, 0.0), 'passed': 0.0, 'way': ()})
    around_curve = np.asarray(around['curve'], float)
    cells = route.blocked(g['things'], floor, int(door_box[4]), around['laid']['face'])
    report.check('open-floor routes cut straight to stage and bed-skirting route rounds in one unbarred curve',
                 direct_ok and len(around['stops']) == 1 and len(around_curve) > 20
                 and not route.barred(cells, [tuple(q) for q in around_curve[:, :2]]),
                 (direct_ok, len(around['stops']), len(around_curve)))
    pelvis_id = m.body('pelvis').id
    walk_roots = {0, m.body('rug').id, m.body('deck').id}
    robot_geoms = {gid for gid in range(m.ngeom) if int(m.body_rootid[int(m.geom_bodyid[gid])]) == pelvis_id}
    floor_geoms = {gid for gid in range(m.ngeom) if int(m.body_rootid[int(m.geom_bodyid[gid])]) in walk_roots}
    worker.apply(s, {'say': 'sit_chair', 'at': tuple(room.CHAIR_AT)})
    t0, phases, bumps = float(g['t']), [], []
    while g['t'] - t0 < 30.0 and s['fallen_at'] is None and g.get('_errand') is not None:
        worker.stepped(s)
        er = g.get('_errand')
        if er and (not phases or phases[-1] != er['phase']):
            phases.append(er['phase'])
        for ci in range(int(d.ncon)):
            con = d.contact[ci]
            g1, g2 = int(con.geom1), int(con.geom2)
            if (g1 in robot_geoms) != (g2 in robot_geoms):
                og = g2 if g1 in robot_geoms else g1
                if og not in floor_geoms and con.dist < -0.002:
                    bumps.append(m.body(int(m.geom_bodyid[og])).name or m.geom(og).name or str(og))
    for _ in range(int(round(3.0 / worker.DT))):
        worker.stepped(s)
    direct_place = 'place' not in phases or phases[phases.index('place') - 1] == 'turn'
    report.check('chair approach docks fluidly without corner stops, post-turn settle freeze, or prop bumps',
                 'corner' not in phases and direct_place and not bumps
                 and s['fallen_at'] is None and sprung.doing(g).startswith('seated'),
                 (phases, bumps[:3], round(float(g['t'] - t0), 2), sprung.doing(g), s['fallen_at']))
    dep_tw = []
    g['asked'], g['has_heading'], g['_steer_spin'], g['_steer_arc'] = None, 0.0, False, False
    g['st'][latent.NOW][latent.GAIN] = 0.0
    py0 = float(edge.yaw(g['sense']))
    g['heading'] = py0
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: dep_tw.append(cmd['twist']),
                1.4 * route.CONE, 1.0, se2.WALK_SPEED, 1.4 * route.CONE, aim_m=2.0, pyaw=py0)
    report.check('setting off within the open departure cone walks and turns simultaneously instead of spinning still',
                 len(dep_tw) == 1 and dep_tw[0][0] == se2.WALK_SPEED and dep_tw[0][2] > 0.0, dep_tw)
    physics.ROOM, physics.SIGHT = 0.0, 0.0


def test_clothoid_slicing_cascade_and_gaze_choreography(report, _c=None):
    """G2 clothoids, chest-gap fallback, turn cascade, curve banking, capture-point landing, and cruise glances."""
    import math
    import numpy as np
    from machine.eyes import gaze, grids
    from machine.law import latent, modal, poise, se2
    from machine.process import worker
    from machine.senses import edge
    from machine.way import dock, errand, planner, route, steer, wayfinder
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    pts, ks = route.clothoid((0.0, 0.0), (0.0, 1.0), (1.0, 0.0), 1.0)
    ds = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
    max_dk = max(abs(b - a) / max(d, 1e-9) for a, b, d in zip(ks, ks[1:], ds))
    s = worker.session()
    g = s['g']
    for _ in range(40):
        worker.stepped(s)
    py0 = float(edge.yaw(g['sense']))
    g['heading'], g['st'][latent.NOW][latent.GAIN] = py0, 1.0
    g['_steer_spin'], g['_steer_arc'], g['asked'] = False, True, None
    ff_tw = []
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: ff_tw.append(cmd['twist']),
                0.0, 1.0, se2.WALK_SPEED, 0.0, aim_m=1.0, pyaw=py0, bend=0.4)
    g['asked'] = None
    steer.steer(g, s['gym'], lambda _g, _gym, cmd: ff_tw.append(cmd['twist']),
                0.0, -1.0, se2.WALK_SPEED, 0.0, aim_m=1.0, pyaw=py0, bend=-0.4)
    report.check('G2 clothoid starts and ends at zero curvature within DKAPPA and drives signed steer feedforward',
                 ks[0] == 0.0 and ks[-1] == 0.0 and max(ks) > 0.9 and max_dk <= route.DKAPPA + 0.08
                 and len(ff_tw) == 2 and ff_tw[0][2] > 0.2 and ff_tw[1][2] < -0.2,
                 (ks[0], ks[-1], round(max_dk, 3), ff_tw))
    ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    hx, gap_w = 0.04, 0.76
    off = hx + 0.5 * gap_w
    walls = [('wall', (-off - hx - 2.0, 1.0, 0.0), (2.0, 1.0, 0.20), ident, 3, 1.0, 0.0),
             ('wall', (off + hx + 2.0, 1.0, 0.0), (2.0, 1.0, 0.20), ident, 4, 1.0, 0.0)]
    high_gap = [('panel', (-off, 1.35, 0.0), (hx, 0.30, 0.20), ident, 1, 1.0, 0.0),
                ('panel', (off, 1.35, 0.0), (hx, 0.30, 0.20), ident, 2, 1.0, 0.0)] + walls
    low_gap = [('panel', (-off, 0.65, 0.0), (hx, 0.30, 0.20), ident, 1, 1.0, 0.0),
               ('panel', (off, 0.65, 0.0), (hx, 0.30, 0.20), ident, 2, 1.0, 0.0)] + walls
    s_ij, g_ij = route._cell(0.0, -1.5), route._cell(0.0, 1.5)
    p_plain = grids.astar(route.costs(high_gap, 0.0), s_ij, g_ij)
    p_high = grids.astar(route.squeezed_costs(high_gap, 0.0), s_ij, g_ij)
    p_low = grids.astar(route.squeezed_costs(low_gap, 0.0), s_ij, g_ij)
    from typing import Any
    ans_high: dict[str, Any] = planner.answered({
        'kind': 'plan', 'at': (0.0, -1.5), 'yaw': 0.0, 'still': True,
        'things': high_gap, 'floor': 0.0, 'seen': None, 'slot': -1, 'face': None,
        'to': (0.0, 1.5), 'dock': None, 'warm': (), 'passed': 0.0, 'way': ()})
    report.check('squeezed_costs opens chest-high narrow apertures for planner fallback while keeping hip-high gaps barred',
                 not p_plain and len(p_high) > 10 and not p_low and len(ans_high['stops']) >= 1,
                 (len(p_plain), len(p_high), len(p_low), ans_high['stops']))
    g.pop('_way_poise', None)
    g['_errand'] = {'phase': 'turn', 'hdd': py0 + 1.0}
    g['twist'], g['st'][latent.NOW][latent.GAIN] = (0.0, 0.0, se2.YAW_RATE), 0.0
    ty, hy, _, _, _ = wayfinder.poised(g, g['s'], 0.04)
    p_pos = g['est']['pos']
    g.pop('_way_poise', None)
    g['_errand'] = {'phase': 'door', 'way': [], 'x_dock': float(p_pos[0]), 'z_dock': float(p_pos[2]) - 0.5,
                    'nx': 0.0, 'nz': 1.0}
    g['twist'] = (0.5, 0.0, 0.0)
    _, _, rr, er_, _ = wayfinder.poised(g, g['s'], 0.22)
    g.pop('_way_poise', None)
    cv_sample = np.array([[0.0, 0.0, 0.0, 1.0, 0.5], [0.0, 2.5, 2.5, 1.0, 0.5]])
    g['_errand'] = {'phase': 'walk', 'hdd': py0, 'curve': cv_sample, 'k': 0}
    g['twist'], g['st'][latent.NOW][latent.GAIN] = (se2.WALK_SPEED, 0.0, se2.YAW_RATE), 1.0
    _, _, _, _, bank_l = wayfinder.poised(g, g['s'], 0.18)
    g.pop('_way_poise', None)
    g['twist'] = (se2.WALK_SPEED, 0.0, -se2.YAW_RATE)
    _, _, _, _, bank_r = wayfinder.poised(g, g['s'], 0.18)
    sgn_l = wayfinder.side_sign({'centre': np.array([[0.22, 1.1, 0.0]]), 'half': np.array([[0.05, 0.2, 0.4]]),
                                  'R': np.eye(3)[None]}, (0.0, 0.0), (0.0, 1.0), 0.0)
    sgn_r = wayfinder.side_sign({'centre': np.array([[-0.22, 1.1, 0.0]]), 'half': np.array([[0.05, 0.2, 0.4]]),
                                  'R': np.eye(3)[None]}, (0.0, 0.0), (0.0, 1.0), 0.0)
    report.check('poised cascades head ahead of torso, slices nearer shoulder, banks inward on curves, and raises forearms at a door',
                 hy > ty > 0.0 and sgn_l == 1.0 and sgn_r == -1.0 and rr > 0.15 and er_ > 0.20
                 and bank_l < -0.05 and bank_r > 0.05,
                 (round(ty, 4), round(hy, 4), sgn_l, sgn_r, round(rr, 4), round(er_, 4), round(bank_l, 4), round(bank_r, 4)))
    gx, gz = float(p_pos[0]), float(p_pos[2])
    mid = errand.soles_mid(g, gx, gz)
    om, v_lat = float(g['fr'][modal.OMEGA]), 1.2 * se2.HALT_M_S
    g['a'][modal.STANCE][:] = 1.0
    g['loads'] = [dock.leap_module().TOUCH_N + 20.0, dock.leap_module().TOUCH_N + 20.0]
    er_p = {'rest': (mid[0] + v_lat / om, mid[1]), 'lat_tol': 0.14, 'nx': 0.0, 'nz': 1.0, 'tx': 1.0, 'tz': 0.0}
    v_save = g['y'][modal.VCOM].copy()
    g['y'][modal.VCOM][:] = (v_lat, 0.0, 0.0)
    ok_tau = errand.placed(g, er_p, gx, gz, modal, poise, se2, dock=dock)
    g['y'][modal.VCOM][:] = (-v_lat, 0.0, 0.0)
    no_tau = errand.placed(g, er_p, gx, gz, modal, poise, se2, dock=dock)
    g['y'][modal.VCOM][:] = v_save
    g['_errand'] = {'phase': 'walk', 'slot': 99}
    g['things'] = [('table', (0.45, 0.55, 1.1), (0.3, 0.35, 0.3), ident, 7, 1.0, 0.0)]
    gaze.fix(g, (0.0, 0.5, 3.0))
    gl_mid = gaze.cruise_glance(g, gaze.laid(g))
    gaze.fix(g, (0.0, 0.5, 1.0))
    gl_near = gaze.cruise_glance(g, gaze.laid(g))
    g['_errand'] = None
    report.check('capture-point tau landing settles centered stride early and errand walk gaze glances then locks on dock',
                 ok_tau and not no_tau and gl_mid == (0.45, 0.9, 1.1) and gl_near is None,
                 (ok_tau, no_tau, gl_mid, gl_near))
    corr = [('wall', (-0.85, 1.0, 0.0), (0.10, 1.0, 1.5), ident, 1, 1.0, 0.0),
            ('wall', (0.85, 1.0, 0.0), (0.10, 1.0, 1.5), ident, 2, 1.0, 0.0)]
    c_corr = route.costs(corr, 0.0)
    i_mid, jc = route._cell(0.0, 0.0)
    i_off, _ = route._cell(0.25, 0.0)
    cv, _ = route.rounded(np.zeros(route.grid()[1], bool), [(0.0, 0.0), (0.0, 2.0), (2.0, 2.0), (2.0, 4.0)])
    cm = np.abs(cv[:, 4]) > 1e-6
    sw_r = steer.swirl({'things': [('table', (-0.32, 0.5, 0.30), (0.10, 0.4, 0.10), ident, 5, 1.0, 0.0)]},
                       (0.0, 0.0), 0.0, slot=99)
    sw_l = steer.swirl({'things': [('table', (0.32, 0.5, 0.30), (0.10, 0.4, 0.10), ident, 5, 1.0, 0.0)]},
                       (0.0, 0.0), 0.0, slot=99)
    report.check('thalweg valley centers corridors, clothoid pace scales centripetally, and dipole swirl bows off passing corners',
                 float(c_corr[i_mid, jc]) < float(c_corr[i_off, jc])
                 and float(cv[cm, 3].max()) > float(cv[cm, 3].min()) + 0.05 and sw_r > 0.05 and sw_l < -0.05,
                 (round(float(c_corr[i_mid, jc]), 4), round(float(c_corr[i_off, jc]), 4),
                  round(float(cv[cm, 3].min()), 3), round(float(cv[cm, 3].max()), 3), round(sw_r, 4), round(sw_l, 4)))


ROSTER = (test_the_bed_offers_its_long_side_and_its_foot_on_the_worlds_boxes,
          test_the_bed_offers_its_long_side_and_its_foot_on_the_robots_eyes,
          test_the_robots_floor_mosaic_holds_gain_and_descent,
          test_peek_slot_migration_and_steer_spin_hysteresis,
          test_organic_shortcut_and_fluid_docking,
          test_clothoid_slicing_cascade_and_gaze_choreography)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
