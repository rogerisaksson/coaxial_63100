"""GPU 3D per-vertex and world-shutter motion blur across aircraft stunts, obstacle courses, and humanoid limbs."""
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report


def test_global_3d_per_vertex_motion_blur(report):
    """Global 3D per-vertex GPU motion blur works across aircraft torque rolls and articulated robot limbs,
    staying strictly silent when stationary or moving slowly and never overwriting live mesh cells."""
    from coaxial.graphics import aerobat as aero_gfx, card, engine, gpu, gpu_motion, gynoid, shapes
    from machine.body import figure

    gpu_motion.reset_motion()
    m0 = shapes.view(30.0, 12.0)
    fine = engine.fine(engine.camera(72, 24, 2.0, distance=7.5, zoom=1.0))
    p0 = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 0.0), 'turn': ((1, 0, 0), (0, 1, 0), (0, 0, 1))}
    gpu_motion.step_motion(p0, fine, m0, (0.0, 2.0, 0.0), 30.0, 1.0, gate=1)
    gpu_motion.step_motion(p0, fine, m0, (0.04, 2.0, 0.0), 30.0, 1.033, gate=1)
    _, (_, _, ws_slow) = gpu_motion.step_motion(p0, fine, m0, (0.08, 2.0, 0.0), 30.0, 1.066, gate=1)
    _, (_, _, ws_snap) = gpu_motion.step_motion(p0, fine, shapes.view(34.5, 12.0), (0.36, 2.0, 0.0), 34.5, 1.099, gate=1)
    report.check('world motion blur stays silent on slow drift and activates on fast viewport acceleration',
                 ws_slow == 0.0 and ws_snap > 0.35, f'ws_slow={ws_slow:.2f} ws_snap={ws_snap:.2f}')

    found = card.adapter()
    if found is None:
        return
    r2 = [(0.2, 220.0, 35.0, 32.0, 28.0)] * 2
    nose_up = shapes.turn_about('x', 90.0)
    with gpu.LitRaster(found=found) as lr:
        wb = gpu_motion.world_blur_for(lr)
        assert wb is not None
        counts = []
        for rate_dps in (0.0, 8.0, 260.0):
            gpu_motion.reset_motion()
            for k in range(3):
                t = 2.0 + k * 0.033
                turn = nose_up @ shapes.turn_about('y', rate_dps * (k * 0.033))
                pose = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 0.0), 'turn': turn,
                        'controls': (0.5, 0.0, 0.0, 0.0)}
                pos, nrm, uv, mat, idx = aero_gfx._posed(pose, r2, False)
                depth, _ = lr.raster(pos, nrm, uv, mat, idx, m0, fine, (0.0, 2.0, 0.0), 2.5, clock=t)
            out = wb.render_mesh(72, 24, lr, gpu_motion.mask_vacated(depth))
            dots = sum(int(d[0].sum()) for d in out)
            overlap = sum(int((d[0] & (depth > 0.0)).sum()) for d in out)
            counts.append((dots, overlap))
        report.check('torque-roll pure rotation blurs wingtips in vacated cells with zero slow/static blur',
                     counts[0] == (0, 0) and counts[1] == (0, 0) and counts[2][0] > 0 and counts[2][1] == 0,
                     str(counts))

        g_counts = []
        for amp_deg in (0.0, 95.0):
            gpu_motion.reset_motion()
            who = gynoid.body(dressed=True, see=None, like=None, plates=False, own_head=False, built=False)
            gm, gfine, gcen = gynoid._looked(72, 24, 50.0, 8.0, 1.0, (0.0, 0.0))
            for k in range(4):
                tk = k * 0.033
                ang = dict(figure.stand(), right_shoulder=amp_deg * math.sin(2.0 * math.pi * 2.4 * tk))
                pos, nrm = who.pose(ang)
                depth, _ = lr.raster(pos, nrm, who.uv, who.materials, who.index, gm, gfine, gcen,
                                     gynoid.REACH * 1.4, clock=5.0 + tk)
            out = wb.render_mesh(72, 24, lr, gpu_motion.mask_vacated(depth))
            g_counts.append((sum(int(d[0].sum()) for d in out),
                             sum(int((d[0] & (depth > 0.0)).sum()) for d in out)))
        report.check('global 3D mesh blur tracks fast humanoid limb swings while staying silent when standing',
                     g_counts[0] == (0, 0) and g_counts[1][0] > 0 and g_counts[1][1] == 0, str(g_counts))

        # Orbiting, zooming, and panning with the mouse around a standing humanoid must emit zero blur.
        gpu_motion.reset_motion()
        who = gynoid.body(dressed=True, see=None, like=None, plates=False, own_head=False, built=False)
        pos, nrm = who.pose(figure.stand())
        for k in range(4):
            om, ofine, ocen = gynoid._looked(72, 24, 50.0 + k * 14.0, 8.0 + k * 4.0, 1.0 + k * 0.14, (k * 0.08, 0.0))
            depth, _ = lr.raster(pos, nrm, who.uv, who.materials, who.index, om, ofine, ocen,
                                 gynoid.REACH * 1.4, clock=6.0 + k * 0.033)
        orbit_dots = sum(int(d[0].sum()) for d in gpu_motion.mesh_blur_props(lr, 72, 24, depth))
        report.check('mouse orbit, scroll zoom, and pan around standing humanoid produce zero motion blur',
                     orbit_dots == 0, f'orbit_dots={orbit_dots}')


def test_ux_motion_blur_hard_accel_safety(report):
    """Hard accelerations, near-plane history, zero normals, and peak world shutter stay bounded without glitches."""
    from coaxial.graphics import aerobat as aero_gfx, card, engine, gpu, gpu_motion, gpu_motion_state, shapes
    from coaxial.model.blocks import numpy as np
    from machine.aircraft import grounds

    found = card.adapter()
    if found is None:
        return
    w, h = 96, 32
    m0 = shapes.view(0.0, 10.0)
    fine = engine.fine(engine.camera(w, h, 2.2, distance=10.0, zoom=1.0))
    r2 = [(0.2, 220.0, 35.0, 32.0, 28.0)] * 2
    with gpu.LitRaster(found=found) as lr:
        wb = gpu_motion.world_blur_for(lr)
        assert wb is not None
        gpu_motion.reset_motion()
        for k, at in enumerate(((0.0, 2.0, 0.0), (0.0, 2.0, 0.0), (0.14, 2.0, 0.45))):
            pose = {'at': at, 'vel': (4.2, 0.0, 13.5), 'turn': ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
                    'controls': (1.0, 0.0, 0.0, 0.0)}
            pos, nrm, uv, mat, idx = aero_gfx._posed(pose, r2, False)
            depth, _ = lr.raster(pos, nrm, uv, mat, idx, m0, fine, (0.0, 2.0, 0.0), 3.0, clock=1.0 + k * 0.033)
        out = wb.render_mesh(w, h, lr, gpu_motion.mask_vacated(depth))
        cy, cx = np.nonzero(np.asarray(depth) > 0.0)
        bx = np.nonzero(np.asarray(out[0][0]))[1] if out else np.array([], int)
        by = np.nonzero(np.asarray(out[0][0]))[0] if out else np.array([], int)
        pad = int(gpu_motion_state.MESH_MAX_DISP_PX) + 2
        bounded = (len(bx) == 0 or (int(bx.min()) >= int(cx.min()) - pad and int(bx.max()) <= int(cx.max()) + 2
                                    and int(by.min()) >= int(cy.min()) - pad and int(by.max()) <= int(cy.max()) + pad))
        report.check('hard Z+X acceleration trails strictly behind craft without parabolic forward glitches',
                     bounded, f'cx=[{int(cx.min())},{int(cx.max())}] bx={[int(bx.min()), int(bx.max())] if len(bx) else []}')

        gpu_motion.reset_motion()
        fine_near = engine.fine(engine.camera(w, h, 1.0, distance=1.2, zoom=1.0))
        for k, z in enumerate((0.5, 1.35, 0.2)):
            pose = {'at': (0.0, 2.0, z), 'vel': (0.0, 0.0, -30.0),
                    'turn': ((1, 0, 0), (0, 1, 0), (0, 0, 1)), 'controls': (1.0, 0.0, 0.0, 0.0)}
            pos, nrm, uv, mat, idx = aero_gfx._posed(pose, r2, False)
            depth, _ = lr.raster(pos, np.zeros_like(nrm), uv, mat, idx, m0, fine_near,
                                 (0.0, 2.0, 0.0), 3.0, clock=3.0 + k * 0.033)
        near_out = wb.render_mesh(w, h, lr, gpu_motion.mask_vacated(depth))
        near_dots = sum(int(d[0].sum()) for d in near_out)
        report.check('near-plane previous-frame vertices and zero normals never explode across screen',
                     near_dots == 0, f'near_dots={near_dots}')

        m_prev = shapes.view(22.0, 10.0)
        w_out = wb.render(m0, np.array([0.0, 2.0, 0.0]), m_prev, np.array([0.8, 2.0, 0.0]),
                          fine, w, h, gate=2, line_=True, field=grounds, shutter=1.25, lit=lr,
                          blocked_cells=gpu_motion.mask_vacated(depth), mesh_blur=False)
        ok_rgb = all(bool(np.isfinite(p[1]).all()) for p in w_out)
        report.check('world motion blur stays finite and bounded under peak shutter and sharp turn',
                     ok_rgb and len(w_out) <= 2, f'layers={len(w_out)}')


def test_obstacle_course_roll_side_pitch_motion_blur(report):
    """Fast roll, lateral/side jink, pitch, and constant-speed sharp banks trigger 3D motion blur along the obstacle
    course while hover, slow drift, and smooth straight chase cruise keep the craft razor sharp."""
    from coaxial.graphics import aerobat as aero_gfx, card, engine, gpu, gpu_motion, quadcopter, shapes

    gpu_motion.reset_motion()
    w, h = 120, 36
    fine_q = engine.fine(engine.camera(w, h, 4.0, distance=4.0 * quadcopter.SIGHT, zoom=1.0))
    fine_a = engine.fine(engine.camera(w, h, 2.4, distance=2.4 * aero_gfx.SIGHT, zoom=1.0))

    # Constant-speed centripetal banking turn (scalar speed unchanged, 3D vector acceleration ~22 m/s^2).
    spd, dt = 4.2, 0.033
    r_m = spd * spd / 22.0
    cen_turn = [(0.0, 2.0, 0.0)]
    for k in range(1, 4):
        ang = (spd / r_m) * (k * dt)
        cen_turn.append((r_m * math.sin(ang), 2.0, r_m * (1.0 - math.cos(ang))))
    ws_bank = 0.0
    for k, cen in enumerate(cen_turn):
        ang_deg = math.degrees((spd / r_m) * (k * dt))
        vx, vz = spd * math.cos(math.radians(ang_deg)), spd * math.sin(math.radians(ang_deg))
        pose = {'at': cen, 'vel': (vx, 0.0, vz), 'turn': shapes.turn_about('z', 42.0)}
        _, (_, _, ws_bank) = gpu_motion.step_motion(
            pose, fine_q, shapes.view(30.0 + ang_deg * 0.4, 18.0), cen, 30.0 + ang_deg * 0.4, 1.0 + k * dt, gate=1)
    report.check('constant-speed sharp centripetal banking turn activates world motion blur',
                 ws_bank > 0.35, f'ws_bank={ws_bank:.2f}')

    found = card.adapter()
    if found is None:
        return
    r4 = [(0.2, 220.0, 35.0, 32.0, 28.0)] * 4
    r2 = [(0.2, 220.0, 35.0, 32.0, 28.0)] * 2
    level_aero = shapes.turn_about('z', -90.0)
    cases = (
        ('quad_cruise', quadcopter._posed, r4, fine_q, 4.0,
         lambda k: ((k * 0.40, 2.0, 0.0), (12.0, 0.0, 0.0), shapes.turn_about('z', -18.0), (k * 0.40, 2.0, 0.0))),
        ('quad_roll', quadcopter._posed, r4, fine_q, 4.0,
         lambda k: ((k * 0.35, 2.0, 0.0), (10.5, 0.0, 0.0), shapes.turn_about('z', k * 14.0), (k * 0.35, 2.0, 0.0))),
        ('quad_pitch', quadcopter._posed, r4, fine_q, 4.0,
         lambda k: ((k * 0.35, 2.0 + 0.06 * k * k, 0.0), (10.5, 2.0 * k, 0.0), shapes.turn_about('x', k * 9.0),
                    (k * 0.35, 2.0, 0.0))),
        ('quad_side', quadcopter._posed, r4, fine_q, 4.0,
         lambda k: ((k * 0.35, 2.0, 0.08 * k * k), (10.5, 0.0, 3.0 * k), shapes.turn_about('y', k * 6.0),
                    (k * 0.35, 2.0, 0.0))),
        ('aero_cruise', aero_gfx._posed, r2, fine_a, 2.4,
         lambda k: ((k * 0.50, 3.0, 0.0), (15.0, 0.0, 0.0), level_aero, (k * 0.50, 3.0, 0.0))),
        ('aero_roll', aero_gfx._posed, r2, fine_a, 2.4,
         lambda k: ((k * 0.50, 3.0, 0.0), (15.0, 0.0, 0.0), level_aero @ shapes.turn_about('y', k * 8.0),
                    (k * 0.50, 3.0, 0.0))),
        ('aero_pitch', aero_gfx._posed, r2, fine_a, 2.4,
         lambda k: ((k * 0.50, 3.0 + 0.07 * k * k, 0.0), (15.0, 2.5 * k, 0.0),
                    level_aero @ shapes.turn_about('x', k * 7.0), (k * 0.50, 3.0, 0.0))),
        ('aero_side', aero_gfx._posed, r2, fine_a, 2.4,
         lambda k: ((k * 0.45, 3.0, 0.09 * k * k), (13.5, 0.0, 3.5 * k),
                    level_aero @ shapes.turn_about('z', k * 7.0), (k * 0.45, 3.0, 0.0))),
    )
    m0 = shapes.view(30.0, 18.0)
    got = {}
    with gpu.LitRaster(found=found) as lr:
        wb = gpu_motion.world_blur_for(lr)
        assert wb is not None
        for label, posed_fn, rot, fine, reach, fn in cases:
            gpu_motion.reset_motion()
            for k in range(3):
                at, vel, turn, cen = fn(k)
                pose = {'at': at, 'vel': vel, 'turn': turn, 'controls': (0.6, 0.0, 0.0, 0.0)}
                pos, nrm, uv, mat, idx = posed_fn(pose, rot, False)
                depth, _ = lr.raster(pos, nrm, uv, mat, idx, m0, fine, cen, reach * 1.5, clock=2.0 + k * dt)
            out = wb.render_mesh(w, h, lr, gpu_motion.mask_vacated(depth), chased=True)
            got[label] = (sum(int(d[0].sum()) for d in out),
                          sum(int((d[0] & (depth > 0.0)).sum()) for d in out))
        # Chase-camera zoom-out (reach pull) and idle yaw settle on a straight/parked craft emit zero mesh blur.
        gpu_motion.reset_motion()
        for k, (rch, yaw_k) in enumerate(((0.85, 30.0), (1.35, 38.0), (1.90, 46.0))):
            fk = engine.fine(engine.camera(w, h, rch, distance=rch * aero_gfx.SIGHT, zoom=1.0))
            pose = {'at': (k * 0.40, 2.0, 0.0), 'vel': (12.0, 0.0, 0.0), 'turn': level_aero,
                    'controls': (0.6, 0.0, 0.0, 0.0)}
            pos, nrm, uv, mat, idx = aero_gfx._posed(pose, r2, False)
            depth, _ = lr.raster(pos, nrm, uv, mat, idx, shapes.view(yaw_k, 18.0), fk,
                                 (k * 0.40, 2.0, 0.0), rch * 1.5, clock=5.0 + k * dt)
        zoom_dots = sum(int(d[0].sum()) for d in wb.render_mesh(w, h, lr, gpu_motion.mask_vacated(depth), chased=True))
    ok = (got['quad_cruise'] == (0, 0) and got['aero_cruise'] == (0, 0) and zoom_dots == 0
          and all(got[k][0] > 0 and got[k][1] == 0
                  for k in ('quad_roll', 'quad_pitch', 'quad_side', 'aero_roll', 'aero_pitch', 'aero_side')))
    report.check('obstacle-course fast roll, pitch, and side maneuvers blur cleanly while straight cruise and zoom stay sharp',
                 ok, f'{got} zoom_dots={zoom_dots}')


ROSTER = (test_global_3d_per_vertex_motion_blur, test_ux_motion_blur_hard_accel_safety,
          test_obstacle_course_roll_side_pitch_motion_blur)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
