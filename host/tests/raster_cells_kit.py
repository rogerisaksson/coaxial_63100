"""The drawings' core in C beside its Python oracles, bit for bit (test_views_drawing)."""
import math

from machine import sown


def test_c11_raster_cells_parity(report):
    """C11 `raster.c` and `raster_cells.c` match `engine.raster_py`, `engine.fold_py`,
    `drape.bent_py`, and `lit.braille_cells_py`; where a compiler is, the core is here: refused, its numpy twin drew every
    page in its place and each suite of the views passed."""
    import numpy as np
    from coaxial.graphics import drape, engine, gynoid, lit, shading, shapes
    from machine.body import figure
    from tools.cores import build, found, raster as c_raster
    from tools.render.oracle import DISTANCE, cube
    here = c_raster.ensure() is not None
    report.check("the drawings' core compiles here", here or build.find_cc() is None, found.WHY)
    if not here:
        return
    solid, half = cube()
    reach = math.sqrt(sum(h * h for h in half))
    fine_c = engine.fine(engine.camera(48, 22, reach, distance=DISTANCE))
    m_cube = engine.pose(35, 25, 110)
    d_c, t_c, s_c = engine.raster(solid, m_cube, fine_c, beam=shading.LIGHT, sun_min=shading.SUN_MIN)
    d_p, t_p, s_p = engine.raster_py(solid, m_cube, fine_c, beam=shading.LIGHT, sun_min=shading.SUN_MIN)
    db_c, tb_c, sb_c = engine.raster(solid, m_cube, fine_c, beam=shading.LIGHT, sun_min=shading.SUN_MIN, band=(12, 52))
    db_p, tb_p, sb_p = engine.raster_py(solid, m_cube, fine_c, beam=shading.LIGHT, sun_min=shading.SUN_MIN, band=(12, 52))
    f_c = engine.fold(d_c, t_c, s_c, 48, 22)
    f_p = engine.fold_py(d_p, t_p, s_p, 48, 22)
    report.check('C11 triangle raster and 2x4 fold bit-exact with Python oracles',
                 d_c == d_p and t_c == t_p and s_c == s_p
                 and db_c == db_p and tb_c == tb_p and sb_c == sb_p and f_c == f_p)

    body = gynoid.body()
    stride = dict(figure.stand(), left_hip=-28.0, right_hip=20.0, left_knee=42.0, waist_yaw=14.0)
    frames = body.frames_at(stride, ((0.0, figure.standing(), 0.0), figure.IDENT))
    p_dc, n_dc = shapes.moved(body.dense[0], body.dense[1], body.dense_spans, frames)
    p_dp, n_dp = p_dc.copy(), n_dc.copy()
    drape.bent(p_dc, n_dc, frames, stride, body.bends, dense=True)
    drape.bent_py(p_dp, n_dp, frames, stride, body.bends, dense=True)
    drape_err = max(float(np.max(np.abs(p_dc - p_dp))), float(np.max(np.abs(n_dc - n_dp))))
    report.check('C11 drape cloth skinning matches Python bent_py within 1e-14',
                 drape_err <= 1e-14, 'max %.2e' % drape_err)

    view_m = shapes.view(30.0, 14.0)
    cam_b = engine.fine(engine.camera(48, 22, 1.0, distance=3.5))
    depth_b, rgb_b = lit.splat((p_dc, n_dc, body.dense[3], body.dense[2]), view_m, cam_b, (0.0, 0.85, 0.0))
    fl_b = lit.grid(view_m, cam_b, (0.0, 0.85, 0.0))
    _np, _k, _f, _h, _pl, _bt, fl_ink, ld_ink = lit.const()
    over = np.zeros_like(depth_b, dtype=bool)
    over[16:24, 20:28] = True
    alone = np.zeros_like(depth_b, dtype=bool)
    alone[28:32, 30:34] = True
    leaders = np.zeros_like(depth_b, dtype=bool)
    leaders[4:12, 4:12] = True
    bc_c = c_raster.braille_cells(depth_b, rgb_b, fl_b, lit.noise64(), over, alone, leaders,
                                  floor_ink=fl_ink, leader_ink=ld_ink, width=48, height=22)
    bc_p = lit.braille_cells_py(depth_b, rgb_b, fl_b, over, alone, leaders, fl_ink, leader_ink=ld_ink, width=48, height=22)
    ink_err = float(np.max(np.abs(bc_c[2] - bc_p[2]))) if bc_c is not None else math.inf
    report.check('C11 Braille cell fold matches _braille_cells_py',
                 bc_c is not None and np.array_equal(bc_c[0], bc_p[0])
                 and np.array_equal(bc_c[1], bc_p[1]) and ink_err <= 1e-12,
                 'ink max %.2e' % ink_err)

    from coaxial.graphics import callouts, inset, onboard, quadcopter, scenery
    rng = np.random.default_rng(42)
    dc2, dp2 = np.zeros((144, 208), bool), np.zeros((144, 208), bool)
    ax, ay = sown.uniform(rng, -40.0, 240.0, 160), sown.uniform(rng, -30.0, 180.0, 160)
    bx, by = sown.uniform(rng, -40.0, 240.0, 160), sown.uniform(rng, -30.0, 180.0, 160)
    callouts.lines(dc2, ax, ay, bx, by)
    callouts.lines_twin(dp2, ax, ay, bx, by)
    lines_ok = np.array_equal(dc2, dp2)

    cam_s = engine.fine({'scale': 62.0, 'cx': 52.0, 'cy': 18.0, 'distance': 11.0, 'width': 104, 'height': 36, 'reach': 11.0})
    m_s, ctr_s = shapes.view(25.0, -18.0), (0.2, 1.8, -0.4)
    g_c, g_py = scenery.ground(m_s, cam_s, ctr_s), scenery.ground_twin(m_s, cam_s, ctr_s)
    ground_ok = np.array_equal(g_c.view(np.uint64), g_py.view(np.uint64))
    ends, _inks = scenery.edges(0, True)
    ys_c, xs_c, w_c, wh_c = scenery.strokes(ends, m_s, cam_s, ctr_s)
    ys_p, xs_p, w_p, wh_p = scenery.strokes_twin(ends, m_s, cam_s, ctr_s)
    strokes_ok = (np.array_equal(ys_c, ys_p) and np.array_equal(xs_c, xs_p)
                  and np.array_equal(wh_c, wh_p) and np.array_equal(w_c.view(np.uint64), w_p.view(np.uint64)))
    turn_q = shapes.turn_about('z', 28.0) @ shapes.turn_about('x', -19.0) @ shapes.turn_about('y', 43.0)
    at_q = np.array([0.2, 2.4, -5.0])
    pose = {'turn': turn_q, 'at': at_q, 'controls': (0.4, 0.25, -0.3, 0.15)}
    rotors = [(0.5, 420.0, 48.0, 42.0, 36.0), (1.2, 10.0, 49.0, 43.0, 36.5),
              (2.1, 420.0, 47.0, 41.0, 35.5), (0.8, 8.0, 48.5, 42.5, 36.0)]
    pos_c, nrm_c, uv_c, mat_c, idx_c = quadcopter.posed(pose, rotors, True, 'shell')
    from machine.aircraft import quad as quad_phys
    q_frame, q_prop = quadcopter.mesh('frame', 'shell'), quadcopter.mesh('prop')
    q_mov = [(q_prop, shapes.turn_about('y', math.degrees(sp * r[0])), (rx, quad_phys.DISC_M + 0.006, rz))
             for (rx, rz), sp, r in zip(quad_phys.ROTOR_AT, quad_phys.SPIN, rotors)
             if abs(r[1]) < quadcopter.BLADES_RAD_S]
    ref_p = np.concatenate([q_frame.dense[0] @ turn_q.T + at_q]
                           + [pt.dense[0] @ (turn_q @ rl).T + at_q + turn_q @ np.asarray(sp3, float)
                              for pt, rl, sp3 in q_mov])
    ref_n = np.concatenate([q_frame.dense[1] @ turn_q.T]
                           + [pt.dense[1] @ (turn_q @ rl).T for pt, rl, _sp3 in q_mov])
    pose_err = max(float(np.max(np.abs(pos_c - ref_p))), float(np.max(np.abs(nrm_c - ref_n))))
    pos_tw, nrm_tw, _uv_tw, _mat_tw, _idx_tw = quadcopter.pose_meshes_twin(
        pose, rotors, True, q_frame, q_mov)
    twin_ok = (np.array_equal(pos_c.view(np.uint64), pos_tw.view(np.uint64))
               and np.array_equal(nrm_c.view(np.uint64), nrm_tw.view(np.uint64)))
    import gc
    from machine.aircraft import airfield
    class _TempMesh:
        def __init__(self, n):
            self.corners = np.zeros((n, 3))
            self.normals = np.zeros((n, 3))
            self.uv = np.zeros((n, 2))
            self.materials = np.zeros(n, dtype=int)
            self.index = np.zeros((1, 3), dtype=int)
            self.dense = (self.corners, self.normals, self.uv, self.materials)
            self.parts = []
    cache_ok = True
    for n_a, n_b in ((3, 5), (4, 7), (6, 2)):
        m_a = _TempMesh(n_a)
        _, _, uv_a, _, _ = quadcopter.pose_meshes(pose, [], False, m_a, [])
        del m_a
        gc.collect()
        m_b = _TempMesh(n_b)
        _, _, uv_b, _, _ = quadcopter.pose_meshes(pose, [], False, m_b, [])
        cache_ok = cache_ok and len(uv_a) == n_a and len(uv_b) == n_b
    unhash_ok = (not scenery.hashable(([0.0],))
                 and len(scenery.edges(None, line_=([0.0],), field=airfield)[0]) > 0)
    from coaxial.graphics import lit, lit_cells
    was_cached, was_esc = dict(lit.CACHED), dict(lit.ESCAPES)
    try:
        lit.CACHED.clear()
        lit.CACHED['c'] = 'kept'
        for k in range(25):
            lit_cells.put_sized((k, k), k)
        sized_keys = [k for k in lit.CACHED if isinstance(k, tuple)]
        for k in range(4150):
            lit.escape(k)
        lit_bound_ok = len(sized_keys) == 16 and lit.CACHED.get('c') == 'kept' and len(lit.ESCAPES) <= 4096
    finally:
        lit.CACHED.clear()
        lit.CACHED.update(was_cached)
        lit.ESCAPES.clear()
        lit.ESCAPES.update(was_esc)
    pic = onboard.picture((0.0, 2.5, -6.0), (0.15, -0.12, 0.08), gate=0, line_=True)
    thumb = rng.integers(0, 256, (32, 48, 3), dtype=np.uint8)
    eyes_box = inset.eyes((thumb, [('chair', (210, 150, 80), [(80, 120), (220, 110), (240, 290), (70, 280)])]), 104, 36)
    report.check('C11 raster_strokes.c lines, strokes, ground, pose_parts and insets hold parity',
                 lines_ok and ground_ok and strokes_ok and pose_err <= 1e-14 and twin_ok
                 and cache_ok and unhash_ok and lit_bound_ok
                 and len(pos_c) == len(nrm_c) == len(uv_c) == len(mat_c) and len(idx_c) > 0
                 and len(pic) == onboard.HIGH and len(eyes_box) > 0,
                 'lines=%s ground=%s strokes=%s pose_err=%.2e twin=%s cache=%s unhash=%s lit=%s'
                 % (lines_ok, ground_ok, strokes_ok, pose_err, twin_ok, cache_ok, unhash_ok, lit_bound_ok))
