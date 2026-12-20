"""Temporal kinematics, acceleration gating, and GPU uniform packing for 3D motion blur."""
import math
import threading
import weakref
from typing import Any

from coaxial.graphics.lit import project
from coaxial.graphics.lit_cells import FLOOR_INK, KEY
from coaxial.graphics.raster import BRAILLE_BITS, DOTS_X, DOTS_Y

#: Stratified GPU shutter slices accumulated for world lines and 3D meshes.
BLUR_SLICES, MESH_SLICES = 16, 16
#: Maximum cached static scenery vertex buffers held on the GPU (covers all 16 course + 7 airfield gates).
MAX_VB_CACHE = 32
#: Camera-cut guards, streak clamps (dots), mesh shutter span, and valid frame-delta bounds.
CUT_DIST_M, CUT_YAW_DEG, CUT_M_NORM, CUT_SCALE_FRAC = 6.0, 35.0, 0.85, 0.30
MAX_CRAFT_VEL_PX, MESH_SPAN_SCALE, MESH_MAX_DISP_PX = 14.0, 1.82, 13.0
MIN_DT_S, MAX_DT_S = 0.004, 0.30
#: Smooth world-shutter onset ramp and chase-camera matrix crossover band (prevents 1-frame blur pops).
WORLD_SHUTTER_ON, WORLD_SHUTTER_RAMP = 0.025, 0.12
CHASE_BLEND_FLOOR, CHASE_BLEND_SHARE = 0.35, 0.25
#: A point's way on the screen: the nearest it is seen from, m, and what its depth's own change counts, a share.
NEAR_M, DEPTH_OF = 0.12, 0.72
#: The shortest frame a speed is told over, s.
DT_LEAST_S = 0.012
#: A launch's or a brake's surge: where it starts, m/s2, how far on it is whole, its curve and the most of it; and the
#: speed the craft is under way from, m/s.
SURGE_FROM, SURGE_SPAN, SURGE_POW, SURGE_MOST, SURGE_MS = 10.0, 22.0, 1.25, 0.88, 3.5
#: The height a craft's blur is measured by: the least share of the frame's and the times its own span, chased and not;
#: and the speed and its change below which it is still, heights a second and a second each second.
REF_CHASED, REF_FREE, STILL_V, STILL_A = (0.28, 2.25), (0.50, 2.55), 0.25, 1.65
#: The flat blur of a craft: where its speed starts to tell, frame heights a second, how far on it is whole, its curve and
#: the least that counts; its length's share of the way gone, at rest and what speed adds; the ways gone it is drawn for,
#: dots, and the least length drawn.
FLAT_FROM, FLAT_SPAN, FLAT_POW, FLAT_LEAST, FLAT_OF, FLAT_MORE = 0.21, 0.60, 1.30, 0.025, 0.95, 1.20
WAY_LEAST_PX, WAY_MOST_PX, FLAT_LEAST_PX = 1.6, 34.0, 1.8
#: The world's shutter. What drives it, each from where and how far on it is whole: the camera's speed, m/s, and its turn,
#: deg/s, along a curve; under way, from these, the camera's and the craft's accelerations, m/s2, the craft's own turning,
#: deg/s, and the change of the camera's turn, deg/s2, along another.
CAM_FROM, CAM_SPAN, TURN_FROM, TURN_SPAN, DRIVE_POW = 2.2, 7.8, 16.0, 62.0, 1.65
MOVING_MS, MOVING_DEG_S = 1.8, 14.0
CAM_ACC_FROM, CRAFT_ACC_FROM, ACC_SPAN, ROLL_FROM, ROLL_SPAN = 7.0, 8.5, 22.0, 45.0, 145.0
TURN_ACC_FROM, TURN_ACC_SPAN, ACC_POW = 75.0, 230.0, 1.25
#: ... what an acceleration counts beside a speed, alone and with one; the shutter at its least, and the most, frames.
ACC_OF, ACC_WITH, SHUTTER_LEAST, SHUTTER_MOST = 0.90, 0.32, 0.35, 1.35
#: The floor's brightness from which a cell of it is taken.
FLOOR_FROM = 0.02

_UNPACK_BITS = None
_STATE: dict = {}
_TRACKED: weakref.WeakSet = weakref.WeakSet()
_LOCK = threading.Lock()


def bits_mask():
    global _UNPACK_BITS
    if _UNPACK_BITS is None:
        from coaxial.model.blocks import numpy as np
        _UNPACK_BITS = np.array(
            [[BRAILLE_BITS[lane][y] for lane in range(DOTS_X)] for y in range(DOTS_Y)],
            dtype=np.uint8)[None, :, None, :]
    return _UNPACK_BITS


def _cell_occ(dots):
    """`(ch, cw)` bool grid True where a `2x4` Braille cell contains at least one dot."""
    from coaxial.model.blocks import numpy as np
    h, w = dots.shape
    u16 = np.ascontiguousarray(dots, np.bool_).view(np.uint16).reshape(h // DOTS_Y, DOTS_Y, w // DOTS_X)
    return (u16[:, 0] | u16[:, 1] | u16[:, 2] | u16[:, 3]) != 0


def pack_world_vertices(gate, line_, field):
    """Interleaved `(N*2, 7)` float32 `(x, y, z, r, g, b, kind)` for ground grid + scenery edges."""
    from coaxial.graphics import scenery
    from coaxial.model.blocks import numpy as np
    g_ends = np.asarray(scenery.grid()[0], np.float32).reshape(-1, 3)
    g_col = np.broadcast_to(
        np.array([FLOOR_INK[0] / 255.0, FLOOR_INK[1] / 255.0, FLOOR_INK[2] / 255.0, 0.0], np.float32),
        (len(g_ends), 4))
    g_v = np.concatenate([g_ends, g_col], axis=1)
    s_ends, s_inks = scenery.edges(gate, line_, field)
    s_ends_f = np.asarray(s_ends, np.float32).reshape(-1, 3)
    if len(s_ends_f) == 0:
        return np.ascontiguousarray(g_v, np.float32)
    pal = np.asarray(list(scenery.INKS.values()), np.float32) / 255.0
    edge_rgb = np.repeat(pal[np.asarray(s_inks, np.int32)], 2, axis=0)
    s_v = np.concatenate([s_ends_f, edge_rgb, np.ones((len(s_ends_f), 1), np.float32)], axis=1)
    return np.ascontiguousarray(np.vstack([g_v, s_v]), np.float32)


def pad3x4(m3):
    from coaxial.model.blocks import numpy as np
    mf = tuple(np.asarray(m3, np.float32).ravel())
    return np.asarray(mf[0:3] + (0.0,) + mf[3:6] + (0.0,) + mf[6:9] + (0.0,), np.float32)


def _mesh_cut(m_a, c_a, cam_a, m_b, c_b, cam_b):
    from coaxial.model.blocks import numpy as np
    if float(np.linalg.norm(c_a - c_b)) > CUT_DIST_M or float(np.linalg.norm(m_a - m_b)) > CUT_M_NORM:
        return True
    s_a, s_b = float(cam_a[2]), float(cam_b[2])
    return s_a > 0.0 and s_b > 0.0 and abs(s_a / s_b - 1.0) > CUT_SCALE_FRAC


def _vp_pts(pts, m, c, cam):
    from coaxial.model.blocks import numpy as np
    q = (pts - c) @ np.asarray(m, float).reshape(3, 3).T
    cw = np.maximum(cam[4] - q[:, 2], NEAR_M)
    k = cam[2] / cw
    return np.stack([cam[0] + k * q[:, 0], cam[1] - k * cam[3] * q[:, 1], q[:, 2] * k * DEPTH_OF], axis=1)


def _blend_mat(m_a, m_b, u: float, np):
    """Orthonormalized linear blend from 3x3 view basis `m_a` toward `m_b` by `u` in `0..1`."""
    if u <= 0.0:
        return m_a
    if u >= 1.0:
        return m_b
    a = np.asarray(m_a, float).reshape(3, 3)
    b = np.asarray(m_b, float).reshape(3, 3)
    mix = a + u * (b - a)
    r2 = mix[2]
    n2 = float(np.linalg.norm(r2))
    r2 = b[2] if n2 < 1e-6 else (r2 / n2)
    r0 = np.cross(mix[1], r2)
    n0 = float(np.linalg.norm(r0))
    r0 = b[0] if n0 < 1e-6 else (r0 / n0)
    r1 = np.cross(r2, r0)
    return np.vstack((r0, r1, r2)).ravel()


def mesh_spec(lit, w_px: int, h_px: int, object_only: bool = False, chased: bool = False):
    """Validate 2-to-3-frame GPU vertex history on `lit` and pack `UMesh` uniform + vertex bindings.

    With `object_only=True` (humanoid / turntable inspection), prior vertices are projected through
    the current camera so mouse orbit, scroll zoom, and pan never create spurious motion blur.
    With `chased=True` (obstacle-course chase camera), zoom stays matched to `cam0` so takeoff
    reach pull never blurs a straight craft, and the prior view basis picks the smaller of the true
    chase camera (`m1`) and `m0` so smooth camera-tracked gate turns never whip the tail fin while
    idle camera yaw settling behind a straight craft stays strictly sharp.
    """
    from coaxial.model.blocks import numpy as np
    hist = getattr(lit, '_mesh_hist', None)
    if not hist or len(hist) < 2:
        return None
    s0, s1 = hist[-1], hist[-2]
    p0, n0, mat0, idx0, count, nv0, m0, c0, cam0, t0, smp0 = s0
    p1, _n1, _mat1, _idx1, cnt1, nv1, m1_raw, c1, cam1_raw, t1, smp1 = s1
    if nv0 != nv1 or count != cnt1 or count <= 0 or int(cam0[5]) != w_px or int(cam0[6]) != h_px:
        return None
    dt0 = t0 - t1
    if not (MIN_DT_S < dt0 < MAX_DT_S) or (not object_only and _mesh_cut(m0, c0, cam0, m1_raw, c1, cam1_raw)):
        return None
    u_chase = 0.0
    if object_only:
        m1, c1, cam1 = m0, c0, cam0
    elif chased:
        if len(smp0) and len(smp1) == len(smp0):
            vp0_c = _vp_pts(smp0, m0, c0, cam0)
            d_tr = float(np.linalg.norm(vp0_c - _vp_pts(smp1, m1_raw, c1, cam0), axis=1).max())
            d_m0 = float(np.linalg.norm(vp0_c - _vp_pts(smp1, m0, c1, cam0), axis=1).max())
            if d_tr < d_m0:
                band = max(CHASE_BLEND_FLOOR, CHASE_BLEND_SHARE * d_m0)
                x_u = min(1.0, (d_m0 - d_tr) / band)
                u_chase = x_u * x_u * (3.0 - 2.0 * x_u)
        m1, cam1 = _blend_mat(m0, m1_raw, u_chase, np), cam0
    else:
        m1, cam1 = m1_raw, cam0
    has_p2, p2, m2, c2, cam2, dt1, smp2 = 0.0, p1, m1, c1, cam1, dt0, smp1
    if len(hist) >= 3:
        s2 = hist[-3]
        dt_cand = t1 - s2[9]
        if (s2[5] == nv0 and s2[4] == count and MIN_DT_S < dt_cand < MAX_DT_S
                and (object_only or not _mesh_cut(m1_raw, c1, cam1_raw, s2[6], s2[7], s2[8]))):
            has_p2, p2, dt1, smp2 = 1.0, s2[0], dt_cand, s2[10]
            if object_only:
                m2, c2, cam2 = m0, c0, cam0
            elif chased:
                m2, c2, cam2 = _blend_mat(m0, s2[6], u_chase, np), s2[7], cam0
            else:
                m2, c2, cam2 = s2[6], s2[7], cam0
    cam_h = max(float(cam0[6]), 32.0)
    dt0_eff, dt1_eff = max(dt0, DT_LEAST_S), max(dt1, DT_LEAST_S)
    # Tangential launch/braking surge (`|d|v|/dt|`): activates on hard rocket launches and WEP burns
    # while staying strictly 0 on steady constant-speed airplane flight, wide turns, and mouse orbit.
    if not object_only and has_p2 > 0.5 and len(smp0) and len(smp1) == len(smp0) and len(smp2) == len(smp0):
        ctr0, ctr1, ctr2 = smp0.mean(axis=0), smp1.mean(axis=0), smp2.mean(axis=0)
        w_spd0 = float(np.linalg.norm(ctr0 - ctr1)) / dt0_eff
        w_spd1 = float(np.linalg.norm(ctr1 - ctr2)) / dt1_eff
        a_lin = abs(w_spd0 - w_spd1) / max(0.5 * (dt0_eff + dt1_eff), DT_LEAST_S)
        surge = (min(SURGE_MOST, max(0.0, min(1.0, (a_lin - SURGE_FROM) / SURGE_SPAN)) ** SURGE_POW)
                 if w_spd0 > SURGE_MS else 0.0)
        if surge > 0.01:
            c1 = c1 + surge * (c0 - c1)
            m1 = _blend_mat(m1, m0, surge, np)
            c2 = c2 + surge * (c0 - c2)
            m2 = _blend_mat(m2, m0, surge, np)
    vp0, vp1 = _vp_pts(smp0, m0, c0, cam0), _vp_pts(smp1, m1, c1, cam1)
    # Gently assist compact chase-camera craft spans without amplifying close-up stunt views.
    if not object_only and len(vp0) >= 2:
        span_px = max(float(vp0[:, 0].max() - vp0[:, 0].min()), float(vp0[:, 1].max() - vp0[:, 1].min()))
        floor_k, span_k = REF_CHASED if chased else REF_FREE
        ref_h = min(cam_h, max(cam_h * floor_k, span_k * span_px))
    else:
        ref_h = cam_h
    inv_h = 1.0 / max(ref_h, 32.0)
    v0 = (vp0 - vp1) / dt0_eff
    max_v = (float(np.linalg.norm(v0, axis=1).max()) * inv_h) if len(v0) else 0.0
    max_a = 0.0
    if has_p2 > 0.5 and len(smp2) == len(smp0):
        v1 = (vp1 - _vp_pts(smp2, m2, c2, cam2)) / dt1_eff
        max_a = float(np.linalg.norm((v0 - v1) / max(0.5 * (dt0_eff + dt1_eff), DT_LEAST_S), axis=1).max()) * inv_h
    if max_v < STILL_V and max_a < STILL_A:
        return None
    kv = np.asarray(KEY, np.float32)
    kv = kv / max(float(np.linalg.norm(kv)), 1e-6)
    u_mesh = np.concatenate([
        pad3x4(m0), pad3x4(m1), pad3x4(m2),
        [c0[0], c0[1], c0[2], 0.0, c1[0], c1[1], c1[2], 0.0, c2[0], c2[1], c2[2], 0.0],
        [cam0[0], cam0[1], cam0[2], cam0[3], cam0[4], cam0[5], cam0[6], dt0],
        [cam1[0], cam1[1], cam1[2], cam1[3], cam1[4], dt1, float(MESH_SLICES), MESH_SPAN_SCALE],
        [cam2[0], cam2[1], cam2[2], cam2[3], kv[0], kv[1], kv[2], MESH_MAX_DISP_PX],
        [cam2[4], has_p2, inv_h, 0.0],
    ]).astype(np.float32)
    return u_mesh, (p0, p1, p2, n0, mat0, idx0, count)


def _craft_vel(pose, at, m_arr, cam_snap, c_arr, prev, dt):
    """Nonlinear viewport-relative craft blur velocity `(vx_px, vy_px)` (used only as 2D fallback)."""
    if cam_snap is None or prev['cam'] is None:
        return None
    sx_n, sy_n, sw_n = project(at[None, :], m_arr, cam_snap, c_arr)
    sx_p, sy_p, sw_p = project(prev['at'][None, :], prev['m'], prev['cam'], prev['centre'])
    if sw_n[0] <= 0.0 or sw_p[0] <= 0.0:
        return None
    dvx, dvy = float(sx_n[0] - sx_p[0]), float(sy_n[0] - sy_p[0])
    scr_mag = math.hypot(dvx, dvy)
    scr_n = (scr_mag / max(dt, DT_LEAST_S)) / max(float(cam_snap['height']), 32.0)
    c_nl = min(1.0, max(0.0, (scr_n - FLAT_FROM) / FLAT_SPAN)) ** FLAT_POW
    scr_len = min(MAX_CRAFT_VEL_PX, scr_mag * (FLAT_OF + FLAT_MORE * c_nl)) if (WAY_LEAST_PX <= scr_mag <= WAY_MOST_PX and c_nl >= FLAT_LEAST) else 0.0
    return (dvx / scr_mag * scr_len, dvy / scr_mag * scr_len) if scr_len >= FLAT_LEAST_PX else None


def step_motion(pose, cam, m, centre, yaw: float, clock: float, gate=None):
    """Track per-frame viewport-relative camera & craft motion -> `(craft_vel_px, (m_prev, c_prev, world_shutter))`."""
    from coaxial.model.blocks import numpy as np
    at = np.asarray(pose['at'], float).ravel()
    m_arr = np.asarray(m, float).ravel()
    c_arr = np.asarray(centre, float).ravel()
    vel_arr = np.asarray(pose['vel'], float).ravel() if pose.get('vel') is not None else None
    turn_arr = np.asarray(pose['turn'], float).reshape(3, 3) if pose.get('turn') is not None else None
    cam_snap = dict(cam) if cam is not None else None
    chased = gate is not None
    scale = float(cam['scale']) if cam is not None and 'scale' in cam else 0.0
    t = float(clock)

    with _LOCK:
        prev = _STATE.get('last')
    craft_vel = None
    m_prev, c_prev, world_shutter = m_arr, c_arr, 0.0
    settle, cam_speed, rot_s, c_vel = 0, None, None, None

    if prev is not None:
        dt = t - prev['t']
        if MIN_DT_S < dt < MAX_DT_S and prev.get('chased') == chased:
            dyaw = ((float(yaw) - prev['yaw'] + 180.0) % 360.0 - 180.0)
            c_dist = float(np.linalg.norm(c_arr - prev['centre']))
            m_jump = float(np.linalg.norm(m_arr - prev['m']))
            prev_scale = prev.get('scale', 0.0)
            scale_cut = prev_scale > 0.0 and scale > 0.0 and abs(scale / prev_scale - 1.0) > CUT_SCALE_FRAC
            if c_dist > CUT_DIST_M or abs(dyaw) > CUT_YAW_DEG or m_jump > CUT_M_NORM or scale_cut:
                settle = 1
            elif prev.get('settle', 0) > 0:
                settle = prev['settle'] - 1
            else:
                dt_e = max(dt, DT_LEAST_S)
                c_vel = (c_arr - prev['centre']) / dt_e
                cam_speed = c_dist / dt_e
                rot_s = max(abs(dyaw) / dt_e, (m_jump / dt_e) * 40.5)  # known(a small turn's angle off its matrix, 180 / (pi sqrt 2))
                p_cvel, p_rot, p_vel, p_turn = prev.get('c_vel'), prev.get('rot_s'), prev.get('vel'), prev.get('turn')
                # True 3D vector acceleration and body roll/pitch/yaw rate capture banking turns and surges in any axis.
                cam_acc = float(np.linalg.norm((c_vel - p_cvel) / dt_e)) if p_cvel is not None else 0.0
                craft_acc = (float(np.linalg.norm((vel_arr - p_vel) / dt_e))
                             if (vel_arr is not None and p_vel is not None) else 0.0)
                body_rot_s = 0.0
                if turn_arr is not None and p_turn is not None:
                    cos_a = max(-1.0, min(1.0, 0.5 * (float(np.trace(turn_arr @ p_turn.T)) - 1.0)))
                    body_rot_s = math.degrees(math.acos(cos_a)) / dt_e
                rot_acc = abs(rot_s - p_rot) / dt_e if p_rot is not None else 0.0
                w_drive = min(1.0, max(max(0.0, (cam_speed - CAM_FROM) / CAM_SPAN), max(0.0, (rot_s - TURN_FROM) / TURN_SPAN)))
                w_base = w_drive ** DRIVE_POW
                moving = cam_speed > MOVING_MS or rot_s > MOVING_DEG_S
                w_acc = (min(1.0, max(max(0.0, (cam_acc - CAM_ACC_FROM) / ACC_SPAN),
                                      max(0.0, (craft_acc - CRAFT_ACC_FROM) / ACC_SPAN),
                                      max(0.0, (body_rot_s - ROLL_FROM) / ROLL_SPAN),
                                      max(0.0, (rot_acc - TURN_ACC_FROM) / TURN_ACC_SPAN))) ** ACC_POW) if moving else 0.0
                w_eff = min(1.0, max(w_base, ACC_OF * w_acc) + ACC_WITH * w_base * w_acc)
                if w_eff >= WORLD_SHUTTER_ON:
                    m_prev, c_prev = prev['m'], prev['centre']
                    ramp = min(1.0, (w_eff - WORLD_SHUTTER_ON) / WORLD_SHUTTER_RAMP)
                    world_shutter = min(SHUTTER_MOST, ramp * (SHUTTER_LEAST + 1.00 * w_eff))
                if not chased:
                    craft_vel = _craft_vel(pose, at, m_arr, cam_snap, c_arr, prev, dt)
        elif prev.get('chased') != chased:
            settle = 1

    snap_last = {
        't': t, 'm': m_arr.copy(), 'centre': c_arr.copy(), 'yaw': float(yaw),
        'at': at.copy(), 'vel': vel_arr.copy() if vel_arr is not None else None,
        'turn': turn_arr.copy() if turn_arr is not None else None,
        'cam': cam_snap, 'chased': chased, 'scale': scale, 'settle': settle,
        'cam_speed': cam_speed, 'rot_s': rot_s,
        'c_vel': c_vel.copy() if c_vel is not None else None,
    }
    with _LOCK:
        _STATE['last'] = snap_last
    return craft_vel, (m_prev, c_prev, world_shutter)


def mask_vacated(depth, floor=None, scenery_props=()):
    """`(ch, cw)` bool occupancy grid of live mesh, live floor, and live scenery cells."""
    from coaxial.model.blocks import numpy as np
    occ_px = (depth > 0.0) if floor is None else ((depth > 0.0) | (floor > FLOOR_FROM))
    if scenery_props:
        np.logical_or(occ_px, scenery_props[0][0], out=occ_px)
    return _cell_occ(occ_px)


def track_raster(lit):
    """Register `lit` weakly so `reset_motion()` immediately clears its GPU mesh history."""
    if lit is not None:
        with _LOCK:
            _TRACKED.add(lit)


def reset_motion():
    """Clear stored temporal shutter history (used by tests and view resets)."""
    with _LOCK:
        _STATE.clear()
        tracked = list(_TRACKED)
    for lr in tracked:
        hist = getattr(lr, '_mesh_hist', None)
        if hist is not None:
            hist.clear()


#: The frames a craft's page is warmed by: each one's place along the course, m, its yaw and its roll, deg, then those of
#: the airfield after; the drives parked and turning fast (angle, rad/s, temperatures) and as the panels take them; the
#: craft's speed, m/s, the pack's voltage and its share of power; the window's columns and rows; s from frame to frame.
WARM_COURSE = ((0.0, 30.0, 0.0), (0.45, 34.0, 12.0), (1.15, 39.0, 28.0))
WARM_FIELD = ((0.0, 30.0), (0.6, 36.0))
WARM_PARKED, WARM_FAST, WARM_LITE = (0.0, 0.0, 35.0, 32.0, 28.0), (0.0, 200.0, 35.0, 32.0, 28.0), (0.1, 200.0, 12.0)
WARM_MS, WARM_V, WARM_SOA, WARM_W, WARM_H, WARM_AFTER_S, WARM_DT_S = 14.0, 58.0, 0.3, 76, 26, 0.2, 0.033


def warm_craft(render_fn, rotor_count, lit=None, ways=False, field=None):
    """Pre-warm GPU rasterizer, stopped & fast blade meshes, course tracks/gates, WorldBlur VBs, and C11 libs."""
    from coaxial.graphics import avionics, foc_panel, gpu_motion, onboard, retro_meters, scenery, shapes
    from machine.aircraft import airfield, grounds
    from tools.cores import raster_braille, raster_retro
    raster_braille._lib()
    raster_retro._lib()
    wb = gpu_motion.world_blur_for(lit)
    course_field: Any = grounds if field is None else field
    rot_parked = [WARM_PARKED] * rotor_count
    rot_fast = [WARM_FAST] * rotor_count
    labels = tuple('M%d' % k for k in range(rotor_count))
    spec = {'_craft_inset': ((0.0, 0.0, 0.0), True, True, True, True, [WARM_LITE] * rotor_count,
                             labels, 60.0, 90.0, {}, (0, False), True, True, False, WARM_V, 60.0, 60.0, WARM_SOA)}
    # Frame 0 uses parked rotors (w=0) so slow/stopped blade meshes build at boot instead of course-start `idle`.
    for k, (x, yaw, roll_deg) in enumerate(WARM_COURSE):
        pose = {'at': (x, 2.0, 0.0), 'turn': shapes.turn_about('z', roll_deg),
                'vel': (WARM_MS if k else 0.0, 0.0, 0.0), 'acc': (0.0, 0.0, 0.0),
                'h': 2.0, 'controls': (0.0, 0.0, 0.0, 0.0)}
        render_fn(pose, rot_parked if k == 0 else rot_fast, WARM_W, WARM_H, yaw=yaw, centre=(x, 2.0, 0.0),
                  lit=lit, world=True, gate=1, line_=ways, field=course_field,
                  inset=spec if k == 2 else None, clock=k * WARM_DT_S)
    # Pre-cache every course gate's scenery edges, gimbal scene, and GPU WorldBlur VB so gate cuts never stall.
    ways_key = ways if isinstance(ways, tuple) else None
    for g in range(len(course_field.GATES)):
        scenery.edges(g, ways, course_field)
        onboard.scene_cached(g, bool(ways), ways_key, course_field)
        if wb is not None:
            wb._vb_for(g, ways, course_field)
    # Also pre-warm spectator airfield scenery, WorldBlur VB, and gimbal airfield cache for post-course cuts.
    for k, (x, yaw) in enumerate(WARM_FIELD):
        pose = {'at': (x, 2.0, 0.0), 'turn': shapes.turn_about('z', 0.0),
                'vel': (12.0 if k else 0.0, 0.0, 0.0), 'acc': (0.0, 0.0, 0.0),
                'h': 2.0, 'controls': (0.0, 0.0, 0.0, 0.0)}
        render_fn(pose, rot_fast, WARM_W, WARM_H, yaw=yaw, centre=(x, 2.0, 0.0), lit=lit, world=True, gate=None,
                  field=airfield, inset=spec if k == 1 else None, clock=WARM_AFTER_S + k * WARM_DT_S)
    onboard.reset_blur()
    foc_panel.reset_wave()
    avionics.reset_radar_trail()
    retro_meters.reset_meters()
    reset_motion()


def warm_gynoid(render_fn, lit=None):
    """Pre-warm humanoid meshes, face hull, C11 retro/Braille libs, and GPU/cffi pipelines inside `Ahead.serve`."""
    from coaxial.graphics import gpu_motion, likeness, retro_meters
    from machine.body import figure
    from tools.cores import raster_braille, raster_retro
    raster_braille._lib()
    raster_retro._lib()
    gpu_motion.mesh_blur_for(lit)
    root = ((0.0, figure.standing(), 0.0), figure.IDENT)
    render_fn(figure.stand(), 16, 8, lit=lit, like=likeness.FOUND, own_head=True, built=True, root=root, clock=0.0)
    swung = dict(figure.stand(), right_shoulder=45.0)
    render_fn(swung, 16, 8, lit=lit, like=likeness.FOUND, own_head=True, built=True, root=root, clock=0.033)
    retro_meters.reset_meters()
    reset_motion()
