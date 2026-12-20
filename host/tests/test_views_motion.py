"""GPU 3D motion blur. Per-vertex and world-shutter blur across aircraft stunts, obstacle courses, and humanoid limbs."""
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
                pos, nrm, uv, mat, idx = aero_gfx.posed(pose, r2, False)
                depth, _ = lr.raster(pos, nrm, uv, mat, idx, m0, fine, centre=pose['at'], reach=2.5, clock=t)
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
            gm, gfine, gcen = gynoid.looked(72, 24, 50.0, 8.0, 1.0, (0.0, 0.0))
            for k in range(4):
                tk = k * 0.033
                ang = dict(figure.stand(), right_shoulder=amp_deg * math.sin(2.0 * math.pi * 2.4 * tk))
                pos, nrm = who.pose(ang)
                depth, _ = lr.raster(pos, nrm, who.uv, who.materials, who.index, gm, gfine, centre=gcen,
                                     reach=gynoid.REACH * 1.4, clock=5.0 + tk)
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
            om, ofine, ocen = gynoid.looked(72, 24, 50.0 + k * 14.0, 8.0 + k * 4.0, 1.0 + k * 0.14, (k * 0.08, 0.0))
            depth, _ = lr.raster(pos, nrm, who.uv, who.materials, who.index, om, ofine, centre=ocen,
                                 reach=gynoid.REACH * 1.4, clock=6.0 + k * 0.033)
        orbit_dots = sum(int(d[0].sum()) for d in gpu_motion.mesh_blur_props(lr, 72, 24, depth))
        report.check('mouse orbit, scroll zoom, and pan around standing humanoid produce zero motion blur',
                     orbit_dots == 0, f'orbit_dots={orbit_dots}')


def test_ux_motion_blur_hard_accel_safety(report):
    """Hard accelerations, near-plane history, zero normals, and peak world shutter stay bounded without glitches."""
    from coaxial.graphics import aerobat as aero_gfx, card, engine, gpu, gpu_motion, mesh_motion, shapes
    from coaxial.model.blocks import numpy as np
    from machine.aircraft import grounds

    found = card.adapter()
    if found is None:
        return
    w, h = 96, 32
    m0 = shapes.view(0.0, 10.0)
    fine = engine.fine(engine.camera(w, h, 2.2, distance=10.0, zoom=1.0))
    r2, mid = [(0.2, 220.0, 35.0, 32.0, 28.0)] * 2, (0.0, 2.0, 0.0)
    with gpu.LitRaster(found=found) as lr:
        wb = gpu_motion.world_blur_for(lr)
        assert wb is not None
        gpu_motion.reset_motion()
        for k, at in enumerate((mid, mid, (0.14, 2.0, 0.45))):
            pose = {'at': at, 'vel': (4.2, 0.0, 13.5), 'turn': ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
                    'controls': (1.0, 0.0, 0.0, 0.0)}
            pos, nrm, uv, mat, idx = aero_gfx.posed(pose, r2, False)
            depth, _ = lr.raster(pos, nrm, uv, mat, idx, m0, fine, centre=mid, reach=3.0, clock=1.0 + k * 0.033)
        out = wb.render_mesh(w, h, lr, gpu_motion.mask_vacated(depth))
        cy, cx = np.nonzero(np.asarray(depth) > 0.0)
        bx = np.nonzero(np.asarray(out[0][0]))[1] if out else np.array([], int)
        by = np.nonzero(np.asarray(out[0][0]))[0] if out else np.array([], int)
        pad = int(mesh_motion.MESH_MAX_DISP_PX) + 2
        bounded = (len(bx) == 0 or (int(bx.min()) >= int(cx.min()) - pad and int(bx.max()) <= int(cx.max()) + 2
                                    and int(by.min()) >= int(cy.min()) - pad and int(by.max()) <= int(cy.max()) + pad))
        report.check('hard Z+X acceleration trails strictly behind craft without parabolic forward glitches',
                     bounded, f'cx=[{int(cx.min())},{int(cx.max())}] bx={[int(bx.min()), int(bx.max())] if len(bx) else []}')

        gpu_motion.reset_motion()
        fine_near = engine.fine(engine.camera(w, h, 1.0, distance=1.2, zoom=1.0))
        for k, z in enumerate((0.5, 1.35, 0.2)):
            pose = {'at': (0.0, 2.0, z), 'vel': (0.0, 0.0, -30.0),
                    'turn': ((1, 0, 0), (0, 1, 0), (0, 0, 1)), 'controls': (1.0, 0.0, 0.0, 0.0)}
            pos, nrm, uv, mat, idx = aero_gfx.posed(pose, r2, False)
            depth, _ = lr.raster(pos, np.zeros_like(nrm), uv, mat, idx, m0, fine_near,
                                 centre=mid, reach=3.0, clock=3.0 + k * 0.033)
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
        ('aero_cruise', aero_gfx.posed, r2, fine_a, 2.4,
         lambda k: ((k * 0.50, 3.0, 0.0), (15.0, 0.0, 0.0), level_aero, (k * 0.50, 3.0, 0.0))),
        ('aero_roll', aero_gfx.posed, r2, fine_a, 2.4,
         lambda k: ((k * 0.50, 3.0, 0.0), (15.0, 0.0, 0.0), level_aero @ shapes.turn_about('y', k * 8.0),
                    (k * 0.50, 3.0, 0.0))),
        ('aero_pitch', aero_gfx.posed, r2, fine_a, 2.4,
         lambda k: ((k * 0.50, 3.0 + 0.07 * k * k, 0.0), (15.0, 2.5 * k, 0.0),
                    level_aero @ shapes.turn_about('x', k * 7.0), (k * 0.50, 3.0, 0.0))),
        ('aero_side', aero_gfx.posed, r2, fine_a, 2.4,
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
                depth, _ = lr.raster(pos, nrm, uv, mat, idx, m0, fine, centre=cen, reach=reach * 1.5, clock=2.0 + k * dt)
            out = wb.render_mesh(w, h, lr, gpu_motion.mask_vacated(depth), chased=True)
            got[label] = (sum(int(d[0].sum()) for d in out),
                          sum(int((d[0] & (depth > 0.0)).sum()) for d in out))
        def _dots(seq, posed_fn, rot, fine, rch, t0, ch):
            gpu_motion.reset_motion()
            for k, item in enumerate(seq):
                at, vel, turn, m_k, cen = item[:5]
                fk, rk = (item[5], item[6]) if len(item) > 5 else (fine, rch)
                p, n, u, mat, idx = posed_fn({'at': at, 'vel': vel, 'turn': turn, 'controls': (0.6, 0, 0, 0)}, rot, False)
                dep, _ = lr.raster(p, n, u, mat, idx, m_k, fk, centre=cen, reach=rk * 1.5, clock=t0 + k * dt)
            return sum(int(d[0].sum()) for d in wb.render_mesh(w, h, lr, gpu_motion.mask_vacated(dep), chased=ch))
        # Chase zoom-out, idle yaw settle, and camera-tracked gate turns stay strictly sharp.
        zoom_dots = _dots([((k * 0.4, 2, 0), (12, 0, 0), level_aero, shapes.view(yk, 18), (k * 0.4, 2, 0),
                            engine.fine(engine.camera(w, h, rk, distance=rk * aero_gfx.SIGHT, zoom=1.0)), rk)
                           for k, (rk, yk) in enumerate(((0.85, 30), (1.35, 38), (1.90, 46)))],
                          aero_gfx.posed, r2, fine_a, 2.4, 5.0, True)
        rocket_dots = _dots([((0, y, 0), (0, 12 + 1.8 * k, 0), shapes.turn_about('z', 0),
                              shapes.view(30, -10 - 2 * k), (0, y, 0)) for k, y in enumerate((2.0, 2.40, 2.86))],
                            quadcopter._posed, r4, fine_q, 4.0, 8.0, False)
        steady_aero_dots = _dots([((k * 0.66, 4, 0), (20, 0, 0), level_aero,
                                   shapes.view(30, 12), (k * 0.66, 4, 0)) for k in range(3)],
                                 aero_gfx.posed, r2, fine_a, 2.4, 9.0, False)
        chase_turn = [(shapes.turn_about('y', k * 4.5), k * 4.5) for k in range(3)]
        chase_turn_dots = _dots([((0, 3, 0), (18, 0, 0), r @ level_aero, shapes.view(a, 16),
                                  tuple(r @ (0.96, 0, 0) + (0, 3, 0))) for r, a in chase_turn],
                                aero_gfx.posed, r2, fine_a, 2.4, 10.0, True)
    ok = (got['quad_cruise'] == (0, 0) and got['aero_cruise'] == (0, 0) and zoom_dots == 0
          and rocket_dots > 0 and steady_aero_dots == 0 and chase_turn_dots == 0
          and all(got[k][0] > 0 and got[k][1] == 0
                  for k in ('quad_roll', 'quad_pitch', 'quad_side', 'aero_roll', 'aero_pitch', 'aero_side')))
    report.check('maneuvers and hard launches blur cleanly while steady tracked flight stays sharp',
                 ok, f'{got} zoom={zoom_dots} rocket={rocket_dots} steady={steady_aero_dots} turn={chase_turn_dots}')


def test_crt_optics_degauss_halation_and_reactive_chrome(report):
    """Degauss coil wave, 1-cell phosphor halation, RGB jolt fringe, and telemetry-reactive chrome."""
    import io
    import re
    from rich.cells import cell_len
    from rich.color import Color
    from rich.console import Console
    from rich.segment import Segment
    from rich.style import Style
    from rich.text import Text
    from terminal.ui import chrome, crt_fx, phosphor, stage

    try:
        phosphor.reset_transient()
        phosphor.set_profile('spinner')
        phosphor.cycle_profile()
        u_now, env_now = crt_fx.degauss_level()
        _u_end, env_end = crt_fx.degauss_level(crt_fx.FX['degauss_t'] + crt_fx.DEGAUSS_S + 0.05)
        report.check('Ctrl+P / cycle_profile triggers a decaying magnetic de-gauss wave',
                     0.0 <= u_now < 1.0 and env_now > 0.2 and env_end == 0.0,
                     f'u={u_now:.3f} env={env_now:.3f} end={env_end:.3f}')

        bad = []
        w, h = 80, 22
        for prof in phosphor.PROFILES:
            phosphor.reset_transient()
            phosphor.set_profile(prof)
            t0 = 100.0
            crt_fx.trigger_degauss(t0)
            phosphor.jolt(0.9, 'BUS/TRIP: TEST', alarm=True, now=t0)
            crt_fx.set_stress(0.9, alarm=True, now=t0)
            was = chrome.time.monotonic
            chrome.time.monotonic = lambda: t0 + 0.08
            try:
                buf = io.StringIO()
                con = Console(file=buf, force_terminal=True, width=w, height=h,
                              color_system='truecolor', legacy_windows=False, theme=stage.THEME)
                body = Text.assemble(('  \u28ff\u28ff\u28ff\u28ff\u28ff\u28ff  ', Style(color=Color.from_rgb(245, 220, 120))),
                                     ('\u6f22\u5b57', Style(color=Color.from_rgb(240, 240, 240))))
                con.print(chrome.Crt(chrome.Chrome(body, 'QUAD ACRO FLYING', now=t0 + 0.08)), end='')
            finally:
                chrome.time.monotonic = was
            plain = re.sub(r'\x1b\[[0-9;]*m', '', buf.getvalue()).splitlines()
            if len(plain) != h or {cell_len(ln) for ln in plain} != {w}:
                bad.append((prof, len(plain), sorted({cell_len(ln) for ln in plain})))
        report.check('degauss, halation, jolt fringe, and wide glyphs keep exact row width across all profiles',
                     not bad, str(bad))

        hot = Style(color=Color.from_rgb(250, 230, 180))
        rows = [chrome.Row([Segment(' ' * 24)]) for _ in range(4)]
        rows[1] = chrome.Row([Segment('   ', None), Segment('\u28ff\u28ff', hot), Segment(' ' * 19, None)])
        stride = 26
        free = bytearray([1] * (stride * 6))
        free[2 * stride + 4] = 0
        free[2 * stride + 5] = 0
        placed = crt_fx.apply_halation(rows, free, stride, 'spinner')
        left_ok = 2 in rows[1].put and rows[1].put[2][0] == chr(0x2800 + crt_fx.HUG_LEFT_DOT)
        right_ok = 5 in rows[1].put and rows[1].put[5][0] == chr(0x2800 + crt_fx.HUG_RIGHT_DOT)
        report.check('apply_halation bleeds dim edge-hugging dots strictly into blank neighbors',
                     placed == 2 and left_ok and right_ok and 3 not in rows[1].put and 4 not in rows[1].put,
                     f'placed={placed} keys={sorted(rows[1].put)}')

        crt_fx.reset_fx()
        base_f = Style(color=Color.from_rgb(0, 95, 95))
        calm_f = crt_fx.frame_style(base_f, 50.0, 'spinner')
        crt_fx.set_stress(0.85, alarm=False, now=50.0)
        wep_f = crt_fx.frame_style(base_f, 50.05, 'spinner')
        crt_fx.set_stress(1.0, alarm=True, now=50.0)
        al_f = crt_fx.frame_style(base_f, 50.05, 'spinner')
        hb_idle = crt_fx.heartbeat(50.0, False, False, phosphor.palette('spinner'))
        hb_al = crt_fx.heartbeat(50.0, True, True, phosphor.palette('spinner'))
        report.check('reactive chrome preserves base style at rest and warms border/heartbeat under stress',
                     calm_f is base_f and wep_f != base_f and al_f != wep_f and hb_idle[0] == '\u25c7'
                     and hb_al[0] in ('\u25c8', '\u25c7'),
                     f'calm={calm_f is base_f} wep={wep_f} al={al_f} hb={(hb_idle[0], hb_al[0])}')
    finally:
        phosphor.reset_transient()
        phosphor.set_profile('spinner')


def test_avionics_compass_fpm_and_ground_wash(report):
    """Sliding heading compass tape, gate bearing caret, course FPM/bank HUD, and low-hover wash."""
    import math
    from coaxial.graphics import engine, reticle, shapes
    from machine.aircraft import grounds

    gx, gy, gz, heading = grounds.GATES[2][:4]
    rad = math.radians(heading)
    fx, fz = math.sin(rad), math.cos(rad)
    at = (gx - 6.0 * fx, 0.55, gz - 6.0 * fz)
    cam_yaw = (math.degrees(math.atan2(fx, fz)) + 180.0) % 360.0
    m = shapes.view(cam_yaw, 10.0)
    m_back = shapes.view((cam_yaw + 150.0) % 360.0, 10.0)
    centre = (at[0] + 1.5 * fx, at[1], at[2] + 1.5 * fz)
    fine = engine.fine(engine.camera(96, 32, 3.5, distance=14.0, zoom=1.0))

    tape_fwd = reticle.compass_tape(at, m, 96, 32, gate=2, field=grounds)
    tape_back = reticle.compass_tape(at, m_back, 96, 32, gate=2, field=grounds)
    row1_fwd = ''.join(chr(cp) for (r, _c), (cp, _k) in sorted(tape_fwd.items()) if r == 1)
    row1_back = ''.join(chr(cp) for (r, _c), (cp, _k) in sorted(tape_back.items()) if r == 1)
    blocked = {(0, c) for c in range(96)}
    tape_yield = reticle.compass_tape(at, m, 96, 32, gate=2, field=grounds, taken=blocked)
    report.check('compass_tape draws sliding scale, gate caret/clamp, and yields to taken cells',
                 bool(tape_fwd) and any(ch in row1_fwd for ch in ('\u25be', '\u25c6'))
                 and any(ch in row1_back for ch in ('\u25c2', '\u25b8')) and not tape_yield,
                 f'fwd={row1_fwd!r} back={row1_back!r} yield={len(tape_yield)}')

    pose_fast = {'at': at, 'vel': (9.0 * fx, 0.3, 9.0 * fz), 'turn': shapes.turn_about('z', 22.0)}
    pose_slow = {'at': at, 'vel': (0.5 * fx, 0.0, 0.5 * fz), 'turn': shapes.turn_about('z', 0.0)}
    hud_fast = reticle.flight_hud(pose_fast, m, fine, centre, gate=2)
    hud_slow = reticle.flight_hud(pose_slow, m, fine, centre, gate=2)
    hud_off = reticle.flight_hud(pose_fast, m, fine, centre, gate=None)
    report.check('flight_hud renders FPM and bank ticks at course speed and stays silent slow/off-course',
                 len(hud_fast) == 2 and not hud_slow and not hud_off,
                 f'fast={len(hud_fast)} slow={len(hud_slow)} off={len(hud_off)}')

    g_low0 = reticle.ground_effect(at, m, fine, centre, clock=0.10)
    g_low1 = reticle.ground_effect(at, m, fine, centre, clock=0.35)
    g_mid = reticle.ground_effect((at[0], 2.5, at[2]), m, fine, (centre[0], 2.5, centre[2]), clock=0.10)
    g_hi = reticle.ground_effect((at[0], 6.0, at[2]), m, fine, (centre[0], 6.0, centre[2]), clock=0.10)
    wash_moves = len(g_low0) >= 2 and len(g_low1) >= 2 and (g_low0[1][0] != g_low1[1][0]).any()
    report.check('ground_effect draws contact shadow + expanding low-hover wash and fades with altitude',
                 len(g_low0) >= 2 and wash_moves and len(g_mid) == 1 and not g_hi,
                 f'low={len(g_low0)} moves={wash_moves} mid={len(g_mid)} hi={len(g_hi)}')

    # Ground cross wave locks strictly to canonical dots (zero wobble, zero layer overlap, zero cyan bleed).
    import numpy as np
    from coaxial.graphics import lit
    from machine.rig import ansi
    d0, _ = reticle.drop_line(at, m, fine, centre, 96, 32, clock=0.15)
    d1, _ = reticle.drop_line(at, m, fine, centre, 96, 32, clock=0.45)
    u0, u1 = d0[0][0] | d0[1][0] | d0[2][0], d1[0][0] | d1[1][0] | d1[2][0]
    wobble = int((u0 ^ u1).sum())
    ov = int(((d0[0][0] & d0[1][0]) | (d0[0][0] & d0[2][0]) | (d0[1][0] & d0[2][0])).sum())
    blank = np.zeros((int(fine['height']), int(fine['width'])))
    lines = lit.braille(blank, np.zeros(blank.shape + (4,), np.uint8), blank, 96, 32, colour=True, props=d0)
    max_b = max((fg[2] for row in ansi.parse('\n'.join(lines)) for ch, fg, _bg in row if ch != ' '), default=0)
    report.check('ground cross wave stays sub-pixel locked with disjoint layers and pure amber ink',
                 wobble == 0 and ov == 0 and max_b <= 42, f'wobble={wobble} ov={ov} max_b={max_b}')


ROSTER = (test_global_3d_per_vertex_motion_blur, test_ux_motion_blur_hard_accel_safety,
          test_obstacle_course_roll_side_pitch_motion_blur,
          test_crt_optics_degauss_halation_and_reactive_chrome,
          test_avionics_compass_fpm_and_ground_wash)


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
