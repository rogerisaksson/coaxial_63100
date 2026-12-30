"""The landscape behind the board (coaxial.graphics.ground): the floor laid at once."""
import sys

from coaxial.graphics import approach, engine, ground, ground_fan, wireframe
from structure_kit import Report
from tools.dev.focus import chosen
from machine import sown


def test_the_floor_is_laid_at_once(report):
    """`_lay` lays every segment at once: cell for cell, bit for bit, what `_segment` and
    `_ground_dot` lay one dot at a time, and `_shaded` greys them as `_greys` does - flat and
    rolled by a bank, at two sizes."""

    def dot_by_dot(runs, width, height, roll):
        cells = {}
        for line, points, fade in runs:
            def dot(fx, fy, depth, _k, line=line, fade=fade):
                ground.ground_dot(cells, width, height, fx, fy, depth, line, fade=fade)
            prev = None
            for fx, fy, depth in points:
                if roll is not None:
                    fx, fy = roll(fx, fy)
                if prev is not None:
                    ground.segment(dot, prev, fx, fy, depth, line)
                prev = (fx, fy, depth)
        return cells

    def same(a, b):
        return set(a) == set(b) and all(a[at][:4] == b[at][:4] and a[at][5] == b[at][5]
                                        and len(a[at][4]) == len(b[at][4]) for at in a)

    for width, height in ((60, 20), (108, 44)):
        cam = engine.camera(width, height, 1.5, distance=3.2, zoom=1.0, tip=wireframe.CAMERA_TIP)
        static = ground_fan.ground_static(width, height, 3.2, cam['view'])
        for step, bank, bob in ((0, None, None), (25, 12.0, 0.7), (71, -31.0, -1.2)):
            runs = ground.runs(static, width, height, step)
            roll = (approach.roller({'bank': bank, 'bob': bob}, width, height, static)
                    if bank is not None else None)
            once, slow = ground.lay(runs, width, height, roll), dot_by_dot(runs, width, height, roll)
            laid = ground.runs_laid(runs, width, height, roll)
            shaded = {} if laid is None else {at: (mk, (g, g, g)) for at, mk, g in zip(
                laid[0].tolist(), laid[1].tolist(), ground.shaded(laid, static).tolist())}
            report.check('the floor laid at once is the floor laid dot by dot, %dx%d step %d%s'
                         % (width, height, step, ' rolled' if roll else ''),
                         same(once, slow) and shaded == ground.greys(slow, static),
                         '%d cells against %d' % (len(once), len(slow)))


def test_wave7_c_kernels_match_python(report):
    """`rs_ground_step`, `raster_draw` (`ascii3d`, `cross_section`, `dial`, `thermalmap`,
    `splat_lit`) match their Python/NumPy implementations."""
    import numpy as np
    from coaxial.draw import cross_section, dial, orientation, thermalmap
    from coaxial.graphics import gynoid, lit, shapes
    from tools.cores import raster_board, raster_draw

    report.check('raster_draw C11 library is built and loaded', raster_draw.library() is not None)
    cam = engine.camera(80, 28, 1.5, distance=3.2, zoom=1.0, tip=wireframe.CAMERA_TIP)
    static = ground_fan.ground_static(80, 28, 3.2, cam['view'])
    step_ok = True
    for step, bank in ((0, None), (13, 11.0), (47, -24.0), (95, None)):
        rl = approach.roller({'bank': bank, 'bob': 0.5}, 80, 28, static) if bank is not None else None
        c_g = raster_board.ground_step_shaded(static, ground.rungs_at(static, step / ground.RUNG_STEPS),
                                              80, 28, step, 16, rl)
        laid = ground.runs_laid(ground.runs(static, 80, 28, step), 80, 28, rl)
        assert c_g is not None and laid is not None
        step_ok = step_ok and (c_g[0].tolist(), c_g[1].tolist(), c_g[2].tolist()) == (
            laid[0].tolist(), laid[1].tolist(), ground.shaded(laid, static).tolist())
    cam_far = engine.camera(80, 28, 1.5, distance=6.0, zoom=1.0, tip=wireframe.CAMERA_TIP)
    static_far = ground_fan.ground_static(80, 28, 6.0, cam_far['view'])
    c_far = raster_board.ground_step_shaded(static_far, ground.rungs_at(static_far, 0.0),
                                            80, 28, 0, 16, None)
    laid_far = ground.runs_laid(ground.runs(static_far, 80, 28, 0), 80, 28, None)
    assert c_far is not None and laid_far is not None
    step_ok = step_ok and (c_far[0].tolist(), c_far[1].tolist(), c_far[2].tolist()) == (
        laid_far[0].tolist(), laid_far[1].tolist(), ground.shaded(laid_far, static_far).tolist())
    report.check('rs_ground_step matches _runs + _laid + _shaded across scroll steps', step_ok)

    q = (0.18, 0.31, -0.22, 0.908)
    real_lib = raster_draw.library
    a3_ok = True
    for tn, wr, cl in ((True, False, True), (True, True, True), (False, False, False)):
        c_txt = orientation.render(q, 64, 22, toon=tn, wire=wr, colour=cl)
        raster_draw.library = lambda: None
        try:
            p_txt = orientation.render(q, 64, 22, toon=tn, wire=wr, colour=cl)
        finally:
            raster_draw.library = real_lib
        a3_ok = a3_ok and (c_txt == p_txt)
    report.check('ascii3d C11 raster + resolve match Python bit-for-bit across toon/wire/ascii', a3_ok)

    cs_ok = True
    for deg, blur, amps, tdeg in ((17.5, 0.0, (25.0, -12.0, -13.0), 42.0),
                                  (143.0, 0.45, (0.0, 0.0, 0.0), None)):
        cross_section.SEAT_ARRAYS.clear()
        c_cs = cross_section.render(deg, 24, 28, 60, 24, truth_deg=tdeg, amps=amps, full=40.0,
                                    pointer_deg=deg, colour=True, sweep=14.0, blur=blur)
        cross_section.SEAT_ARRAYS.clear()
        raster_draw.library = lambda: None
        try:
            p_cs = cross_section.render(deg, 24, 28, 60, 24, truth_deg=tdeg, amps=amps, full=40.0,
                                        pointer_deg=deg, colour=True, sweep=14.0, blur=blur)
        finally:
            raster_draw.library = real_lib
        cs_ok = cs_ok and (c_cs == p_cs)
    report.check('cross_section C11 seat + body match Python bit-for-bit', cs_ok)

    dl_ok = True
    real_mono = dial.time.monotonic
    dial.time.monotonic = lambda: 10.25
    try:
        for w, h, asp, use_tr in ((58, 21, 2.0, False), (76, 28, 2.3, True)):
            tr_c = dial.trail() if use_tr else None
            tr_p = dial.trail() if use_tr else None
            if tr_c is not None and tr_p is not None:
                dial.glowed(tr_c, 1.2, 10.0)
                dial.glowed(tr_p, 1.2, 10.0)
            dial.ARRAYS.clear()
            c_dl = dial.instrument(128.4, 520.0, 314.15, width=w, height=h, aspect=asp,
                                   colour=True, trail=tr_c)
            dial.ARRAYS.clear()
            raster_draw.library = lambda: None
            try:
                p_dl = dial.instrument(128.4, 520.0, 314.15, width=w, height=h, aspect=asp,
                                       colour=True, trail=tr_p)
            finally:
                raster_draw.library = real_lib
            dl_ok = dl_ok and (c_dl == p_dl)
    finally:
        dial.time.monotonic = real_mono
    report.check('dial C11 sample arrays + frame scatter match Python bit-for-bit', dl_ok)

    nodes = {'phase_u': 64.0, 'phase_v': 57.0, 'mcu': 46.0, 'board': 38.0, 'patch_u': 52.0}
    thermalmap.MASKS.clear()
    c_tm = thermalmap.render(nodes, 38.0, cells=64, colour=True, reserve=0, trailing=0)
    thermalmap.MASKS.clear()
    raster_draw.library = lambda: None
    try:
        p_tm = thermalmap.render(nodes, 38.0, cells=64, colour=True, reserve=0, trailing=0)
    finally:
        raster_draw.library = real_lib
    report.check('thermalmap C11 halftone + ramp match Python bit-for-bit', c_tm == p_tm)

    who = gynoid.body()
    pos, nrm = who.pose({'left_hip_z': 15.0, 'right_knee': -25.0}, dense=True)
    m_v = shapes.view(30.0, 12.0)
    fine = engine.fine(engine.camera(64, 24, 0.92, distance=3.2))
    d_c, rgb_c = lit.splat((pos, nrm, who.dense[3], who.dense[2]), m_v, fine, (0.0, 0.84, 0.0))
    raster_draw.library = lambda: None
    try:
        d_p, rgb_p = lit.splat((pos, nrm, who.dense[3], who.dense[2]), m_v, fine, (0.0, 0.84, 0.0))
    finally:
        raster_draw.library = real_lib
    rgb_diff = int(np.max(np.abs(rgb_c.astype(np.int32) - rgb_p.astype(np.int32))))
    report.check('splat_lit matches lit.splat 0-ULP depth and <=1 LSB RGBA',
                 np.array_equal(d_c.view(np.uint64), d_p.view(np.uint64)) and rgb_diff <= 1,
                 'rgb max diff %d' % rgb_diff)


def test_fsaa_braille_and_gpu_cpu_parity(report):
    """4x RGSS (4-rooks) Braille FSAA and GPU/CPU lighting parity hold across materials and crafts."""
    import numpy as np
    from coaxial.errors import RigError
    from coaxial.graphics import card, engine, fsaa, gpu, lit, quadcopter, shapes
    from tools.cores import raster as c_raster, raster_draw
    if c_raster.ensure() is None:
        return

    pose = {'turn': np.eye(3).tolist(), 'at': [0.0, 1.2, 0.0], 'controls': (0.45, 0.1, -0.15, 0.05)}
    rotors = [(0.3, 12.0, 42.0, 38.0, 35.0)] * 4
    m_v = shapes.view(30.0, 18.0)
    fine = engine.fine(engine.camera(80, 28, quadcopter.REACH,
                                     distance=quadcopter.SIGHT * quadcopter.REACH))
    pos, nrm, uvs, mats, idx = quadcopter.posed(pose, rotors, False, 'shell')

    d_c4, c_c4 = fsaa.raster_mesh(pos, nrm, uvs, mats, idx, m_v, fine, centre=pose['at'], fsaa=True)
    d_p4, c_p4 = fsaa.raster_mesh_py(pos, nrm, uvs, mats, idx, m_v, fine, centre=pose['at'], fsaa=True)
    d_c1, _c1 = fsaa.raster_mesh(pos, nrm, uvs, mats, idx, m_v, fine, centre=pose['at'], fsaa=False)
    cov_eq = np.array_equal(d_c4 > 0, d_p4 > 0)
    d_err = float(np.max(np.abs(d_c4 - d_p4)))
    c_err = int(np.max(np.abs(c_c4.astype(np.int32) - c_p4.astype(np.int32))))
    report.check('C11 4x RGSS FSAA triangle raster matches NumPy oracle (<=1 LSB RGBA)',
                 cov_eq and d_err <= 1e-6 and c_err <= 1,
                 'cov_eq=%s d_err=%.2e c_err=%d' % (cov_eq, d_err, c_err))
    report.check('4x RGSS FSAA captures thin struts/skids missed by 1x point sampling',
                 int((d_c4 > 0).sum()) > int((d_c1 > 0).sum()) + 20,
                 '4x=%d vs 1x=%d dots' % (int((d_c4 > 0).sum()), int((d_c1 > 0).sum())))

    fl = np.zeros_like(d_c4)
    _np, _k, _f, _h, _pl, _bt, fl_ink, ld_ink = lit.const()
    bc_c = c_raster.braille_cells(d_c4, c_c4, fl, lit.noise64(), None, None, None,
                                  floor_ink=fl_ink, leader_ink=ld_ink, width=80, height=28)
    bc_p = lit.braille_cells_py(d_c4, c_c4, fl, None, None, None, fl_ink, leader_ink=ld_ink, width=80, height=28)
    assert bc_c is not None
    report.check('C11 coverage-aware Braille fold matches _braille_cells_py on 4x FSAA rasters',
                 np.array_equal(bc_c[0], bc_p[0]) and np.array_equal(bc_c[1], bc_p[1])
                 and float(np.max(np.abs(bc_c[2] - bc_p[2]))) <= 1e-12)

    d_h = np.full((8, 4), 0.5, np.float64)
    rgb_h = np.full((8, 4, 4), 200, np.uint8)
    rgb_h[..., 3] = 248
    bh_c = c_raster.braille_cells(d_h, rgb_h, np.zeros_like(d_h), lit.noise64(), None, None, None,
                                  floor_ink=fl_ink, leader_ink=ld_ink, width=2, height=2)
    bh_p = lit.braille_cells_py(d_h, rgb_h, np.zeros_like(d_h), None, None, None, fl_ink, leader_ink=ld_ink, width=2, height=2)
    assert bh_c is not None
    report.check('Braille coverage clamps hand=248 to positive sub-dot weight in C and Python',
                 np.array_equal(bh_c[2], bh_p[2]) and float(bh_c[2][0, 0, 0]) > 50.0,
                 'c=%s py=%s' % (bh_c[2][0, 0].tolist(), bh_p[2][0, 0].tolist()))

    pos_nan = np.array([[np.nan, 0.0, 0.0], [0.5, 0.0, 0.0], [0.0, 0.5, 0.0]])
    nrm_nan = np.array([[0.0, 0.0, 1.0]] * 3)
    got_nan = raster_draw.lit_mesh_fsaa(pos_nan, nrm_nan, np.zeros((3, 2)), np.zeros(3, np.uint32),
                                        np.array([[0, 1, 2]], np.int32), np.eye(3), fine,
                                        centre=(0.0, 0.0, 0.0), under_flag=lit.UNDER, layer_m=lit.LAYER_M, fsaa=True)
    got_empty = raster_draw.lit_mesh_fsaa(pos_nan[:0], nrm_nan[:0], np.zeros((0, 2)),
                                          np.zeros(0, np.uint32), np.zeros((0, 3), np.int32),
                                          np.eye(3), fine, centre=(0.0, 0.0, 0.0), under_flag=lit.UNDER, layer_m=lit.LAYER_M, fsaa=True)
    assert got_nan is not None and got_empty is not None
    report.check('C11 FSAA handles NaN vertices and empty meshes safely',
                 int((got_nan[0] > 0).sum()) == 0 and int((got_empty[0] > 0).sum()) == 0)

    ad = card.adapter()
    if ad is not None:
        with gpu.LitRaster(found=ad) as lr:
            d_g4, c_g4 = lr.raster(pos, nrm, uvs, mats, idx, m_v, fine, centre=tuple(pose['at']),
                                   reach=quadcopter.REACH)
            cg, cc = d_g4 > 0, d_c4 > 0
            jacc = float((cg & cc).sum()) / float(max(1, (cg | cc).sum()))
            both = cg & cc
            rgb_mad = float(np.mean(np.abs(c_g4[both, :3].astype(float) - c_c4[both, :3].astype(float))))
            report.check('GPU LitRaster 4x FSAA agrees with C11 4x FSAA (Jaccard > 0.97, RGB MAD < 2.0)',
                         jacc > 0.97 and rgb_mad < 2.0,
                         'jaccard=%.4f rgb_mad=%.2f' % (jacc, rgb_mad))
            p_q = np.array([[-0.4, -0.4, 0.0], [0.4, -0.4, 0.0], [-0.4, 0.4, 0.0], [0.4, 0.4, 0.0]])
            n_q = np.array([[0.0, 0.0, 1.0]] * 4)
            u_q, m_q = np.zeros((4, 2)), np.full(4, lit.paint((180, 210, 240)), np.uint32)
            f_small = engine.fine(engine.camera(20, 10, 1.0, distance=3.0))
            d_e, _ = lr.raster(p_q[:0], n_q[:0], u_q[:0], m_q[:0], np.zeros((0, 3), np.int32),
                               np.eye(3), f_small, centre=(0.0, 0.0, 0.0), reach=1.0)
            d_t1, _ = lr.raster(p_q, n_q, u_q, m_q, np.array([[0, 1, 2]], np.int32),
                                np.eye(3), f_small, centre=(0.0, 0.0, 0.0), reach=1.0)
            d_t2, _ = lr.raster(p_q, n_q, u_q, m_q, np.array([[1, 3, 2]], np.int32),
                                np.eye(3), f_small, centre=(0.0, 0.0, 0.0), reach=1.0)
            report.check('GPU LitRaster accepts (3, 3) view, empty mesh, and updated same-size index buffer',
                         int((d_e > 0).sum()) == 0 and int((d_t1 > 0).sum()) > 0
                         and int((d_t2 > 0).sum()) > 0 and not np.array_equal(d_t1 > 0, d_t2 > 0))
            import threading
            import time
            errs = []
            f_alt = engine.fine(engine.camera(28, 14, 1.0, distance=3.0))

            def worker_resize(cam_arg):
                try:
                    for _ in range(12):
                        lr.raster(p_q, n_q, u_q, m_q, np.array([[0, 1, 2], [1, 3, 2]], np.int32),
                                  np.eye(3), cam_arg, centre=(0.0, 0.0, 0.0), reach=1.0)
                except BaseException as exc:
                    errs.append(repr(exc))

            ts = [threading.Thread(target=worker_resize, args=(c,)) for c in (f_small, f_alt)]
            for t in ts:
                t.start()
            for t in ts:
                t.join(timeout=10.0)
            from terminal import stand
            stand.warm()
            sv = stand.fresh(time.monotonic() - 20.0)
            stop_s = threading.Event()

            def spin_stand():
                try:
                    while not stop_s.is_set():
                        stand.turntable(sv, 52, 18)
                except BaseException as exc:
                    errs.append(repr(exc))
                    stop_s.set()

            td = threading.Thread(target=spin_stand, daemon=True)
            td.start()
            for _ in range(4):
                stand.warm()
            stop_s.set()
            td.join(timeout=5.0)
            stand.close()
        closed_err = False
        try:
            lr.raster(p_q, n_q, u_q, m_q, np.array([[0, 1, 2]], np.int32),
                      np.eye(3), f_small, centre=(0.0, 0.0, 0.0), reach=1.0)
        except RigError:
            closed_err = True
        report.check('GPU LitRaster and stand.warm serialize concurrent resize and reject closed raster',
                     not errs and closed_err, (errs, closed_err))


def test_dod_braille_and_swept_rings_parity(report):
    """Fused C11 Braille prop, run-encoder, branchless cell fold, and swept-rings kernels match NumPy."""
    import math
    import numpy as np
    from coaxial.graphics import engine, lit, quadcopter as qg, shapes
    from machine.aircraft import quad
    from tools.cores import raster as c_raster, raster_braille as c_braille
    if c_raster.ensure() is None:
        return
    rng = np.random.default_rng(7)
    w, h = 36, 18
    wd, hd = w * 2, h * 4
    depth = np.where(rng.random((hd, wd)) < 0.35, sown.uniform(rng, 0.1, 2.5, (hd, wd)), 0.0)
    rgb = rng.integers(0, 256, (hd, wd, 4), dtype=np.uint8)
    floor = np.where(rng.random((hd, wd)) < 0.25, sown.uniform(rng, 0.1, 1.0, (hd, wd)), 0.0)
    over = rng.random((hd, wd)) < 0.06
    alone = rng.random((hd, wd)) < 0.04
    leaders = rng.random((hd, wd)) < 0.08
    _, _, _, _, _, _, fl_ink, ld_ink = lit.const()
    bc = c_raster.braille_cells(depth, rgb, floor, lit.noise64(), over, alone, leaders,
                                floor_ink=fl_ink, leader_ink=ld_ink, width=w, height=h)
    bp = lit.braille_cells_py(depth, rgb, floor, over, alone, leaders, fl_ink, leader_ink=ld_ink, width=w, height=h)
    assert bc is not None
    ink_err = float(np.max(np.abs(bc[2] - bp[2])))
    report.check('branchless C11 rs_braille_cell empty+covered fold matches _braille_cells_py',
                 np.array_equal(bc[0], bp[0]) and np.array_equal(bc[1], bp[1]) and ink_err <= 1e-12,
                 'ink_err=%.2e' % ink_err)

    prop_err = 0.0
    for mode in (0, 1, 2, 4):
        for is_3d in (False, True):
            dots = rng.random((hd, wd)) < 0.18
            p_ink = sown.uniform(rng, 0.0, 255.0, (h, w, 3)) if is_3d else np.array([120.0, 180.0, 210.0])
            ic, ip = bc[2].copy(), bc[2].copy()
            ok_c = c_braille.braille_prop(dots, p_ink, mode, bc[0], bc[1], ic, w, height=h)
            c_braille.prop_fallback(dots, p_ink, mode, bc[0], bc[1], ip, w, height=h)
            prop_err = max(prop_err, float(np.max(np.abs(ic - ip))) if ok_c else 999.0)
    report.check('C11 rs_braille_prop matches prop_fallback across modes (0, 1, 2, 4) and 1D/3D inks',
                 prop_err <= 1e-12, 'max_err=%.2e' % prop_err)

    cells_r = bc[0].copy()
    cells_r[0, :] = 0
    cells_r[h - 1, :] = 0
    ov = {
        (0, 4): (ord('A'), (12 << 40) | (34 << 32) | (56 << 24) | 0xAABBCC),
        (2, 0): (ord('B'), 0x112233),
        (2, 9): (ord('C'), (1 << 24) | 0x445566),
        (6, w - 1): (ord('D'), (255 << 40) | (200 << 32) | (100 << 24) | 0x010203),
    }
    rc = c_braille.braille_runs(cells_r, bc[2], lit.INK_STEP, w, h, ov)
    rp = c_braille.runs_fallback(cells_r, bc[2], lit.INK_STEP, w, h, ov)
    report.check('C11 rs_braille_runs matches runs_fallback on blank rows and 49-bit bg keys',
                 rc == rp, 'mismatch' if rc != rp else 'bit-exact')

    ang = np.arange(96) * (2.0 * math.pi / 96)
    ring = np.stack([np.cos(ang), np.zeros_like(ang), np.sin(ang)], 1) * quad.DISC_R
    rings_3d = np.asarray([ring] * 4, float)
    spots_3d = np.asarray([(x, quad.DISC_M + 0.006, z) for x, z in quad.ROTOR_AT], float)
    cam = engine.fine(engine.camera(110, 36, 0.8, distance=3.0))
    ring_bad = 0
    for _ in range(16):
        turn = (shapes.turn_about('y', float(sown.uniform(rng, -180, 180)))
                @ shapes.turn_about('x', float(sown.uniform(rng, -60, 60)))
                @ shapes.turn_about('z', float(sown.uniform(rng, -60, 60))))
        at = sown.uniform(rng, -1.5, 1.5, 3)
        centre = at + sown.uniform(rng, -0.3, 0.3, 3)
        m_v = shapes.view(float(sown.uniform(rng, -180, 180)), float(sown.uniform(rng, -45, 45)))
        rim_c = np.zeros((int(cam['height']), int(cam['width'])), bool)
        rim_p = np.zeros((int(cam['height']), int(cam['width'])), bool)
        ok_r = c_braille.swept_rings(rings_3d, spots_3d, turn, at, m_v, cam, centre, rim_every=qg.RIM_EVERY, rim=rim_c)
        for rg, sp in zip(rings_3d, spots_3d):
            hub = at + turn @ sp
            sx, sy, sw = lit.project(rg @ turn.T + hub, m_v, cam, centre)
            x1, y1, w1 = np.roll(sx, -1), np.roll(sy, -1), np.roll(sw, -1)
            seg = (sw > 0.0) & (w1 > 0.0)
            if not seg.any():
                continue
            ds = np.where(seg, np.hypot(x1 - sx, y1 - sy), 0.0)
            total = float(ds.sum())
            if total < 1.0:
                continue
            n_dot = max(1, int(round(total / qg.RIM_EVERY)))
            knots, ask = np.r_[0.0, np.cumsum(ds)], np.arange(n_dot) * (total / n_dot)
            kk = np.clip(np.searchsorted(knots, ask, side='right') - 1, 0, len(sx) - 1)
            valid = seg[kk] & (ds[kk] > 1e-9)
            kk, ask = kk[valid], ask[valid]
            t_seg = (ask - knots[kk]) / ds[kk]
            px = np.rint(sx[kk] + (x1[kk] - sx[kk]) * t_seg).astype(np.int32)
            py = np.rint(sy[kk] + (y1[kk] - sy[kk]) * t_seg).astype(np.int32)
            c_braille.rim_dots(px, py, rim_p)
        if not ok_r or not np.array_equal(rim_c, rim_p):
            ring_bad += 1
    report.check('C11 rs_swept_rings matches NumPy arc resample across 16 random 3D poses',
                 ring_bad == 0, '%d mismatches' % ring_bad)


ROSTER = (test_the_floor_is_laid_at_once, test_wave7_c_kernels_match_python,
          test_fsaa_braille_and_gpu_cpu_parity, test_dod_braille_and_swept_rings_parity)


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
