"""Step 6 wayfinder tests: shield pullback, 140 ms baking, contorted guard, and crural foothold."""
import math


def _inv2_pullback(flow, normals, weights, eta: float):
    """Reference 2x2 matrix inverse `(I + eta sum w_k n_k n_k^T)^-1 flow` over opposing normals."""
    fx, fz = float(flow[0]), float(flow[1])
    g00, g01, g11 = 1.0, 0.0, 1.0
    for (nx, nz), w in zip(normals, weights):
        hn = math.hypot(nx, nz)
        ux, uz = nx / hn, nz / hn
        if fx * ux + fz * uz < 0.0:
            a = eta * w
            g00 += a * ux * ux
            g01 += a * ux * uz
            g11 += a * uz * uz
    det = g00 * g11 - g01 * g01
    return (g11 * fx - g01 * fz) / det, (-g01 * fx + g00 * fz) / det


def test_flow_bends_by_sherman_morrison_and_bakes_past_140_ms(report):
    """Sherman-Morrison pullback matches matrix inverse at eta=18.5, bends walking aim away from active
    upper-body shield rows, and bakes boxes held past 140 ms at 50x with 0-ULP C parity and rerouting."""
    import numpy as np
    from machine.way import corridor, obstacles, pullback, route
    f0 = (0.35, 1.0)
    n1, w1 = [(-0.7, -0.7)], [1.0]
    p1, r1 = pullback.pullback(f0, n1, w1), _inv2_pullback(f0, n1, w1, pullback.ETA)
    n2, w2 = [(-0.8, -0.6), (0.3, -0.95)], [0.9, 0.6]
    p2, r2 = pullback.pullback(f0, n2, w2), _inv2_pullback(f0, n2, w2, pullback.ETA)
    p_away = pullback.pullback((0.0, 1.0), [(0.0, 1.0)], [1.0])
    err1 = math.hypot(p1[0] - r1[0], p1[1] - r1[1])
    err2 = math.hypot(p2[0] - r2[0], p2[1] - r2[1])
    g_mock: dict = {
        't': 1.0,
        '_errand': {'phase': 'walk', 'slot': 9},
        '_room_shield': {
            'n_rows': 2, 'n_held': 2, 'evaded': True,
            'row_n': np.array([[-0.7, 0.0, -0.7], [-0.7, 0.0, -0.7]]),
            'row_cap': np.array([10, 2], dtype=np.int32),
            'row_box': np.array([0, 1], dtype=np.int32),
            'row_slot': (5, 6),
            'row_kkt': np.array([12.0, 12.0]),
            'row_spill': np.array([0.0, 0.0]),
            'crural_d': np.full(8, 1.0), 'crural_n': np.zeros((8, 3)),
        },
    }
    aim_b, along_b = corridor._bent_aim(g_mock, {'slot': 9}, 'walk', (0.0, 0.0), (0.0, 1.0), 0.0)
    aim_tgt, _ = corridor._bent_aim(g_mock, {'slot': 5}, 'walk', (0.0, 0.0), (0.0, 1.0), 0.0)
    report.check('Sherman-Morrison pullback matches matrix inverse at eta=18.5 and bends walking aim off non-target rows',
                 err1 < 1e-13 and err2 < 1e-13 and p_away == (0.0, 1.0)
                 and aim_b[0] < -0.25 and along_b < -0.25 and aim_tgt == (0.0, 1.0),
                 (round(err1, 15), round(err2, 15), round(aim_b[0], 3), aim_tgt))
    box_arr = (1, np.array([[0.0, 1.1, 0.6]]), np.array([[0.15, 0.5, 0.15]]),
               np.eye(3)[None], np.array([5], dtype=np.int32), np.zeros(1, dtype=np.uint8))
    res_held = {
        'n_rows': 1, 'n_held': 1, 'evaded': True,
        'row_n': np.array([[0.0, 0.0, -1.0]]),
        'row_cap': np.array([10], dtype=np.int32), 'row_box': np.array([0], dtype=np.int32),
        'row_kkt': np.array([15.0]), 'row_spill': np.array([0.0]),
        'crural_d': np.full(8, 1.0), 'crural_n': np.zeros((8, 3)),
    }
    g_bake: dict = {'t': 2.0, '_errand': {'phase': 'walk', 'slot': 9}}
    for _ in range(130):
        pullback.note_held(g_bake, box_arr, res_held, 0.001)
    early_baked = pullback.baked_boxes(g_bake)
    early_dirty = bool(g_bake['_errand'].get('crowd_dirty', False))
    for _ in range(15):
        pullback.note_held(g_bake, box_arr, res_held, 0.001)
    now_baked = pullback.baked_boxes(g_bake)
    now_dirty = bool(g_bake['_errand'].get('crowd_dirty', False))
    ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    things = [('crate', (0.0, 1.1, 0.6), (0.15, 0.5, 0.15), ident, 5, 1.0, 0.0)]
    at_g, shp = route.grid()
    base_c = obstacles.costed(at_g, things, 0.0, np.ones(len(at_g))).reshape(shp)
    c_sh = obstacles.shaped(base_c, at_g, things, 0.0, baked=now_baked)
    py_sh = obstacles.shaped_twin(base_c, at_g, things, 0.0, baked=now_baked)
    c_plain = obstacles.shaped(base_c, at_g, things, 0.0)
    ci, cj = route.cell(0.60, 0.60)
    ratio = float(c_sh[ci, cj]) / max(float(c_plain[ci, cj]), 1e-9)
    way_plain = route.way((0.58, -0.4), (0.58, 1.6), route.costs(things, 0.0))
    way_baked = route.way((0.58, -0.4), (0.58, 1.6), route.costs(things, 0.0, baked=now_baked))
    mid_plain = max(abs(float(p[0])) for p in way_plain)
    mid_baked = max(abs(float(p[0])) for p in way_baked)
    report.check('box held past 140 ms bakes at 50x with 0-ULP C parity, flags crowd_dirty, and detours route',
                 not early_baked and not early_dirty and ('slot', 5) in now_baked and now_dirty
                 and np.array_equal(c_sh.view(np.uint64), py_sh.view(np.uint64))
                 and ratio >= 45.0 and mid_baked > mid_plain + 0.10,
                 (early_baked, now_baked, round(ratio, 1), round(mid_plain, 3), round(mid_baked, 3)))


def test_contorted_width_impassable_and_no_oscillation_before_doorway(report):
    """Gaps narrower than CONTORTED are marked inf while passable chest gaps open, and doorway slice
    hysteresis eliminates trunk-twist sign chatter under bipedal sway in MuJoCo."""
    import numpy as np
    from machine import libm
    from machine.eyes import grids
    from machine.law import schema
    from machine.process import worker
    from machine.way import planner, route, steer, wayfinder, words
    from machine.world import physics
    ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    exp_cont = wayfinder.NOMINAL * libm.cos(wayfinder.TWIST) + wayfinder.DEPTH * libm.sin(wayfinder.TWIST)
    walls = [('wall', (-2.55, 1.0, 0.0), (2.0, 1.0, 0.20), ident, 3, 1.0, 0.0),
             ('wall', (2.55, 1.0, 0.0), (2.0, 1.0, 0.20), ident, 4, 1.0, 0.0)]
    gap_ok = [('panel', (-0.37, 1.35, 0.0), (0.20, 0.30, 0.20), ident, 1, 1.0, 0.0),
              ('panel', (0.37, 1.35, 0.0), (0.20, 0.30, 0.20), ident, 2, 1.0, 0.0)] + walls
    gap_bad = [('panel', (-0.325, 1.35, 0.0), (0.20, 0.30, 0.20), ident, 1, 1.0, 0.0),
               ('panel', (0.325, 1.35, 0.0), (0.20, 0.30, 0.20), ident, 2, 1.0, 0.0)] + walls
    gap_neg = [('panel', (-0.325, 1.35, 0.0), (0.20, 0.30, 0.20), ident, 1, 1.0, -0.30),
               ('panel', (0.325, 1.35, 0.0), (0.20, 0.30, 0.20), ident, 2, 1.0, -0.30)] + walls
    s_ij, g_ij = route.cell(0.0, -1.5), route.cell(0.0, 1.5)
    p_ok = grids.astar(route.squeezed_costs(gap_ok, 0.0), s_ij, g_ij)
    p_bad = grids.astar(route.squeezed_costs(gap_bad, 0.0), s_ij, g_ij)
    p_neg = grids.astar(route.costs(gap_neg, 0.0), s_ij, g_ij)
    ans_ok = planner.answered({
        'kind': 'plan', 'at': (0.0, -1.5), 'yaw': 0.0, 'still': True, 'things': gap_ok, 'floor': 0.0,
        'seen': None, 'slot': -1, 'face': None, 'to': (0.0, 1.5), 'dock': None, 'warm': (), 'passed': 0.0, 'way': ()})
    report.check('0.34 m chest gap opens in squeezed_costs while 0.25 m (< CONTORTED=%.3f m) is impassable' % exp_cont,
                 math.isclose(wayfinder.CONTORTED, exp_cont, abs_tol=1e-9)
                 and not wayfinder.impassable(0.34) and wayfinder.impassable(0.25)
                 and len(p_ok) > 10 and not p_bad and not p_neg and len(ans_ok['stops']) >= 1,
                 (round(wayfinder.CONTORTED, 4), len(p_ok), len(p_bad), len(p_neg)))
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g = s['g']
    for _ in range(20):
        worker.stepped(s)
    posts = [('panel', (-0.27, 1.30, 1.35), (0.10, 0.40, 0.15), np.eye(3), 1, 1.0, 0.0),
             ('panel', (0.27, 1.30, 1.35), (0.10, 0.40, 0.15), np.eye(3), 2, 1.0, 0.0)]
    g['things'], g['heading'], g['twist'] = posts, 0.0, (0.8, 0.0, 0.0)
    g['_errand'] = {'phase': 'walk', 'slot': -1}
    g.pop('_slice_sign', None)
    boxes = schema.room(posts)
    raw_s, hyst_s = [], []
    for k in range(36):
        sx = 0.025 * libm.sin(0.5 * k)
        g['est']['pos'][0], g['est']['pos'][2] = sx, 0.87
        raw_s.append(wayfinder.side_sign(boxes, (sx, 1.35), (0.0, 1.0), 0.0, prev=0.0))
        val = float(wayfinder.gauged(g, g['s']))
        if abs(val) > 1e-4:
            hyst_s.append(1.0 if val > 0.0 else -1.0)
    raw_flips = sum(a != b for a, b in zip(raw_s, raw_s[1:]))
    hyst_flips = sum(a != b for a, b in zip(hyst_s, hyst_s[1:]))
    s_live = worker.session()
    gl = s_live['g']
    er_live = words.looking(gl, 'exit_door', None)
    er_live.update(phase='door', through=True, x_dock=0.0, z_dock=1.35, nx=0.0, nz=-1.0, tx=-1.0, tz=0.0,
                   xd=0.0, zd=2.5, d_stage=1.2, d_most=2.2, hdd=0.0, way=[(0.0, 2.5)], curve=())
    gl['_errand'] = er_live
    live_s, st_hist, max_deg = [], [], 0.0
    while gl['t'] < 2.8 and s_live['fallen_at'] is None:
        gl['things'], gl['things_at'] = posts, 1e9
        worker.stepped(s_live)
        gv = float(wayfinder.gauged(gl, gl['s']))
        max_deg = max(max_deg, abs(math.degrees(gv)))
        if abs(gv) > 1e-4:
            live_s.append(1.0 if gv > 0.0 else -1.0)
        st_hist.append(steer.at(gl))
    live_flips = sum(a != b for a, b in zip(live_s, live_s[1:]))
    toggles = sum(a == steer.TURNS and b == steer.GOES for a, b in zip(st_hist, st_hist[1:]))
    report.check('doorway slice hysteresis removes sway sign flips (%d -> %d) and holds live walk steady (%.1f deg)'
                 % (raw_flips, hyst_flips, max_deg),
                 raw_flips >= 4 and hyst_flips == 0 and max_deg > 50.0 and live_flips == 0
                 and toggles == 0 and s_live['fallen_at'] is None,
                 (raw_flips, hyst_flips, round(max_deg, 1), live_flips, toggles, s_live['fallen_at']))


def _bar_hits(d, gid: int) -> int:
    """Count active MuJoCo contacts touching crossbar geom `gid`."""
    return sum(1 for k in range(d.ncon) if int(d.contact[k].geom1) == gid or int(d.contact[k].geom2) == gid)


def _track_guard_limb(fh, fhl, rec, limb: int, swing_hi: float):
    """Update active-window phase bounds and post-0.38 latch stability for `limb`."""
    dx, dz, on = fh[limb]
    u_i = float(fhl[limb][2])
    rec['max_sh'] = max(rec['max_sh'], math.hypot(dx, dz))
    if not on:
        rec['latched'][limb] = None
        return
    if u_i <= swing_hi:
        rec['u_min'] = min(rec['u_min'], u_i)
        rec['u_max'] = max(rec['u_max'], u_i)
        return
    prev = rec['latched'][limb]
    if prev is None:
        rec['latched'][limb] = (dx, dz)
        return
    if prev != (dx, dz):
        rec['frozen_ok'] = False


def _record_touchdowns(g, modal, was_st, lands):
    """Append `(t, limb, sole_x, sole_z)` on each stance rising edge and return current stance flags."""
    st = [float(g['a'][modal.STANCE][0]) > 0.5, float(g['a'][modal.STANCE][1]) > 0.5]
    for limb in (0, 1):
        if st[limb] and not was_st[limb]:
            sole = g['s']['feet'][limb]['sole']
            lands.append((round(g['t'], 3), limb, float(sole[0]), float(sole[2])))
    return st


def _walk_crossbar(bar_x, bar_z, guarded: bool):
    """Run a live MuJoCo walk over a physical `sill` mocap chair crossbar and collect contacts and landings."""
    import numpy as np
    from machine.law import modal
    from machine.process import worker
    from machine.way import foothold
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g = s['g']
    m, d = g['world'].model, g['world'].data
    bid = m.body('sill').id
    mid, gid = int(m.body_mocapid[bid]), int(m.body_geomadr[bid])
    bar_y, bar_h = 0.045, (0.22, 0.018, 0.015)
    was_gpos, was_gsz, was_mpos = m.geom_pos[gid].copy(), m.geom_size[gid].copy(), d.mocap_pos[mid].copy()
    try:
        if bar_z is not None:
            d.mocap_pos[mid] = (bar_x, bar_y, bar_z)
            m.geom_pos[gid], m.geom_size[gid] = (0.0, 0.0, 0.0), bar_h
            g['world']._mj.mj_forward(m, d)
        worker.apply(s, {'say': 'walk'})
        bar_thing = [('chair_bar', (bar_x, bar_y, bar_z), bar_h, np.eye(3), 77, 1.0, 0.0)] if (guarded and bar_z is not None) else ()
        was_st, lands, n_hits = [True, True], [], 0
        rec = {'max_sh': 0.0, 'u_min': 1.0, 'u_max': 0.0, 'frozen_ok': True, 'latched': [None, None]}
        while g['t'] < 3.4 and s['fallen_at'] is None:
            g['things'], g['things_at'] = bar_thing, 1e9
            worker.stepped(s)
            n_hits += _bar_hits(d, gid) if bar_z is not None else 0
            fh, fhl = g.get('_foothold'), g.get('_foothold_last')
            if fh and fhl:
                _track_guard_limb(fh, fhl, rec, 0, foothold.SWING_HI)
                _track_guard_limb(fh, fhl, rec, 1, foothold.SWING_HI)
            was_st = _record_touchdowns(g, modal, was_st, lands)
        return {'fell': s['fallen_at'], 'hits': n_hits, 'max_sh': rec['max_sh'],
                'u_min': rec['u_min'], 'u_max': rec['u_max'], 'frozen_ok': rec['frozen_ok'], 'lands': lands}
    finally:
        m.geom_pos[gid], m.geom_size[gid], d.mocap_pos[mid] = was_gpos, was_gsz, was_mpos


def test_crural_foothold_guard_places_foot_off_chair_crossbar(report):
    """Crural foothold guard updates over swing 0.05-0.38, freezes past 0.38, and places the sole off a
    physical chair crossbar in MuJoCo with 0 contacts vs unguarded strike."""
    from machine.law import poise
    from machine.way import foothold
    base = _walk_crossbar(0.0, None, False)
    pick = [r for r in base['lands'] if r[0] >= 1.6][1]
    bx, bz = pick[2], pick[3]
    ung = _walk_crossbar(bx, bz, False)
    grd = _walk_crossbar(bx, bz, True)
    grd_step = [r for r in grd['lands'] if r[1] == pick[1] and abs(r[0] - pick[0]) < 0.35]
    clr_m = (abs(grd_step[0][3] - bz) - (0.015 + poise.HALF_M)) if grd_step else -1.0
    report.check('crural foothold guard places sole off chair crossbar (0 vs %d hits, +%.1f mm clear, u=%.2f..%.2f)'
                 % (ung['hits'], 1e3 * clr_m, grd['u_min'], grd['u_max']),
                 ung['hits'] > 0 and grd['hits'] == 0 and grd['fell'] is None
                 and grd['frozen_ok'] and foothold.SWING_LO <= grd['u_min'] <= grd['u_max'] <= foothold.SWING_HI
                 and 0.0 < grd['max_sh'] <= foothold.MAX_XY_M + 1e-9 and clr_m >= foothold.MIN_SHIN_M,
                 (ung['hits'], grd['hits'], round(1e3 * clr_m, 1), round(grd['max_sh'], 4),
                  round(grd['u_min'], 3), round(grd['u_max'], 3), grd['frozen_ok'], grd['fell']))
