"""The crafts' marks in the world: drop line, wind, haze, a gate's corners (test_views_tube)."""


def test_nostromo_3d_reticle_overlays(report):
    """3D Nostromo world overlays (drop-line, wind streaks, horizon haze, gate corner reticle)
    render cleanly on flying crafts with both 5-tuple and 6-tuple gate specs."""
    import math
    from coaxial.graphics import engine, onboard, ornithopter, quadcopter, reticle, shapes
    from machine.aircraft import grounds

    gx, gy, gz, heading = grounds.GATES[2][:4]
    rad = math.radians(heading)
    fx, fz = math.sin(rad), math.cos(rad)
    at = (gx - 5.0 * fx, max(2.8, gy + 0.4), gz - 5.0 * fz)
    pose = {'at': at, 'turn': ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
            'vel': (5.0 * fx, 0.0, 5.0 * fz), 'h': at[1], 'controls': (0.4, 0.0, 0.0, 0.0)}
    cam_yaw = (math.degrees(math.atan2(fx, fz)) + 190.0) % 360.0
    m = shapes.view(cam_yaw, 8.0)
    centre = (at[0] + 1.5 * fx, at[1] - 0.4, at[2] + 1.5 * fz)
    fine = engine.fine(engine.camera(80, 28, 4.8, distance=22.0, zoom=1.0))

    h_props = reticle.horizon_band(m, fine)
    w_calm = reticle.wind_streaks((0.5, 0.0, 0.0), 2.5, centre, 4.8, m, fine)
    w_slow = reticle.wind_streaks((1.4, 0.0, 0.0), 2.5, centre, 4.8, m, fine)
    w_props = reticle.wind_streaks((4.0, 0.2, -3.0), 2.5, centre, 4.8, m, fine, vel=(6.0 * fx, 0.0, 6.0 * fz))
    v_only = reticle.wind_streaks(None, 2.5, centre, 4.8, m, fine, vel=(10.0 * fx, 0.0, 10.0 * fz))
    d0, _ = reticle.drop_line(at, m, fine, centre, 80, 28, clock=0.15)
    d1, _ = reticle.drop_line(at, m, fine, centre, 80, 28, clock=0.45)
    rises = len(d0) >= 3 and len(d1) >= 3 and (d0[2][0] != d1[2][0]).any()
    b_props, f_props, over = reticle.overlays(pose, m, fine, centre, 80, 28, 4.8, gate=2,
                                              field=grounds, wind=(4.0, 0.2, -3.0), clock=2.5)
    tags = ''.join(chr(cp) for (_r, _c), (cp, _k) in sorted((over or {}).items()))
    slow_dim = not w_slow or sum(w_slow[0][1]) < sum(v_only[0][1]) // 3
    report.check('reticle.overlays produces horizon, nonlinear wind/speed streaks, traveling normal wave, gate brackets',
                 bool(h_props) and not w_calm and slow_dim and bool(w_props) and bool(v_only) and rises
                 and len(b_props) >= 2 and len(f_props) >= 3 and 'M' in tags and 'G02' in tags,
                 f'h={len(h_props)} calm={len(w_calm)} slow_dim={slow_dim} w={len(w_props)} v={len(v_only)} '
                 f'rises={rises} b={len(b_props)} f={len(f_props)} tags={tags!r}')

    # Onboard gimbal renders pure airspeed streaks (without ambient wind) when flying fast, silent when still.
    g_still = onboard.picture(at, (rad, 0.0, 0.0), gate=2, field=grounds, vel=(0.0, 0.0, 0.0))
    g_slow = onboard.picture(at, (rad, 0.0, 0.0), gate=2, field=grounds, vel=(1.2 * fx, 0.0, 1.2 * fz))
    g_fast = onboard.picture(at, (rad, 0.0, 0.0), gate=2, field=grounds, vel=(14.0 * fx, 0.0, 14.0 * fz))
    report.check('onboard gimbal suppresses airspeed streaks at slow creep and renders them at flight speed',
                 g_slow == g_still and g_fast != g_still and len(g_fast) == len(g_still),
                 f'still={len(g_still)} slow_eq={g_slow == g_still} fast={len(g_fast)}')

    # GPU camera-shutter motion blur: viewport-relative & nonlinear (silent slow, chase keeps craft sharp, flyby blurs craft).
    from coaxial.graphics import card, gpu, gpu_motion
    rx, rz = fz, -fx
    still_pose = dict(pose, at=at, vel=(0.0, 0.0, 0.0))
    slow_pose = dict(pose, at=(at[0] + 0.04 * fx, at[1], at[2] + 0.04 * fz), vel=(1.2 * fx, 0.0, 1.2 * fz))
    fast_pose = dict(pose, at=(at[0] + 0.35 * fx, at[1] + 0.08, at[2] + 0.35 * fz),
                     vel=(10.5 * fx, 1.5, 10.5 * fz),
                     turn=((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)))
    m_pan = shapes.view(cam_yaw + 3.5, 8.0)
    cen_slow = (centre[0] + 0.04 * fx, centre[1], centre[2] + 0.04 * fz)
    cen1 = (centre[0] + 0.35 * fx, centre[1], centre[2] + 0.35 * fz)
    gpu_motion.reset_motion()
    cm0, (_mp0, _cp0, ws0) = gpu_motion.step_motion(still_pose, fine, m, centre, cam_yaw, 1.0, gate=2)
    cm_slow, (_mps, _cps, ws_slow) = gpu_motion.step_motion(slow_pose, fine, m, cen_slow, cam_yaw + 0.2, 1.033, gate=2)
    cm1, (mp1, cp1, ws1) = gpu_motion.step_motion(fast_pose, fine, m_pan, cen1, cam_yaw + 3.7, 1.066, gate=2)
    cen_cut = (centre[0] + 12.0, centre[1], centre[2])
    cm_cut, (_, _, ws_cut) = gpu_motion.step_motion(fast_pose, fine, m_pan, cen_cut, cam_yaw + 3.7, 1.099, gate=2)
    gpu_motion.reset_motion()
    gpu_motion.step_motion(still_pose, fine, m, centre, cam_yaw, 1.5, gate=None)
    cm_sw, (_, _, ws_sw) = gpu_motion.step_motion(fast_pose, fine, m_pan, cen1, cam_yaw + 3.5, 1.533, gate=1)
    gpu_motion.reset_motion()
    gpu_motion.step_motion(still_pose, fine, m, centre, cam_yaw, 2.0, gate=None)
    flyby = dict(pose, at=(at[0] + 0.40 * rx, at[1], at[2] + 0.40 * rz), vel=(12.0 * rx, 0.0, 12.0 * rz))
    cm_fly, (_, _, ws_fly) = gpu_motion.step_motion(flyby, fine, m, centre, cam_yaw, 2.033, gate=None)
    report.check('gpu_motion.step_motion is nonlinear, viewport-relative, and suppresses mode-switch cuts',
                 cm0 is None and ws0 == 0.0 and cm_slow is None and ws_slow == 0.0
                 and cm1 is None and ws1 > 0.3 and cm_cut is None and ws_cut == 0.0
                 and cm_sw is None and ws_sw == 0.0 and cm_fly is not None and ws_fly == 0.0,
                 f'{ws0:.2f} {ws_slow:.2f} {ws1:.2f} {cm1} {ws_cut:.2f} {ws_sw:.2f} {cm_fly} {ws_fly:.2f}')

    found_gpu = card.adapter()
    if found_gpu is not None:
        with gpu.LitRaster(found=found_gpu) as lr:
            wb = gpu_motion.world_blur_for(lr)
            assert wb is not None
            wp_still = wb.render(m_pan, cen1, m_pan, cen1, fine, 80, 28, gate=2, field=grounds, shutter=0.0)
            wp_blur = wb.render(m_pan, cen1, mp1, cp1, fine, 80, 28, gate=2, field=grounds, shutter=ws1)
            rg0 = wb._res_cache[1] if wb._res_cache else None
            wb.render(m_pan, cen1, mp1, cp1, fine, 80, 28, gate=2, field=grounds, shutter=ws1)
            rg_reused = rg0 is not None and wb._res_cache is not None and wb._res_cache[1] is rg0
            dots_still = int(wp_still[0][0].sum()) if wp_still else 0
            dots_blur = int(wp_blur[0][0].sum()) if wp_blur else 0
            gpu_motion.reset_motion()
            r4 = [(0.2, 120.0, 35.0, 32.0, 28.0)] * 4
            q_gpu0 = quadcopter.render(still_pose, r4, 72, 24, yaw=cam_yaw, pitch=14.0, reach=3.6,
                                       centre=centre, colour=True, lit=lr, gate=2, field=grounds, clock=4.0)
            q_gpu1 = quadcopter.render(fast_pose, r4, 72, 24, yaw=cam_yaw + 3.5, pitch=14.0, reach=3.6,
                                       centre=cen1, colour=True, lit=lr, gate=2, field=grounds, clock=4.033)
        report.check('GPU WorldBlur reuses cached bind group and renders fine true-color motion blur cleanly',
                     dots_still == 0 and dots_blur > 0 and rg_reused and len(q_gpu0) == 24 and len(q_gpu1) == 24,
                     f'dots_still={dots_still} dots_blur={dots_blur} rg_reused={rg_reused}')

    class _TallField:
        GATES = ((gx, gy, gz, heading, 3.0, 2.2),)
    g_props, g_over = reticle.gate_reticle(0, at, _TallField, m, fine, centre, 80, height=28)
    report.check('gate_reticle supports 6-tuple (width, height) gate definitions',
                 bool(g_props) and bool(g_over), f'props={len(g_props)} over={len(g_over)}')

    r2 = [(0.2, 120.0, 35.0, 32.0, 28.0)] * 2
    o_lines = ornithopter.render(pose, r2, 72, 24, yaw=cam_yaw, pitch=14.0, reach=4.8, centre=centre,
                                 colour=True, lit=None, gate=2, field=grounds, wind=(4.0, 0.2, -3.0), clock=2.5)
    q_lines = quadcopter.render(pose, r2 * 2, 72, 24, yaw=cam_yaw, pitch=14.0, reach=4.8, centre=centre,
                                colour=True, lit=None, gate=2, field=grounds, wind=(4.0, 0.2, -3.0), clock=2.5)
    report.check('ornithopter and quadcopter render cleanly with Nostromo 3D overlays active',
                 len(o_lines) == 24 and len(q_lines) == 24, f'o={len(o_lines)} q={len(q_lines)}')
