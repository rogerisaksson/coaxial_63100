"""Temporal kinematics, acceleration gating, and GPU uniform packing for 3D motion blur."""
import math
import threading
import weakref
from typing import Any

from coaxial.graphics.lit import project
from coaxial.graphics.lit_cells import FLOOR_INK
from coaxial.graphics.raster import BRAILLE_BITS, DOTS_X, DOTS_Y

#: Stratified GPU shutter slices accumulated for world lines.
BLUR_SLICES = 16
#: Maximum cached static scenery vertex buffers held on the GPU (covers all 16 course + 7 airfield gates).
MAX_VB_CACHE = 32
#: Camera-cut guards, a craft's streak's clamp (dots), and valid frame-delta bounds.
CUT_DIST_M, CUT_YAW_DEG, CUT_M_NORM, CUT_SCALE_FRAC = 6.0, 35.0, 0.85, 0.30
MAX_CRAFT_VEL_PX = 14.0
MIN_DT_S, MAX_DT_S = 0.004, 0.30
#: Smooth world-shutter onset ramp (prevents 1-frame blur pops).
WORLD_SHUTTER_ON, WORLD_SHUTTER_RAMP = 0.025, 0.12
#: The shortest frame a speed is told over, s.
DT_LEAST_S = 0.012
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

_unpack_bits = None
_STATE: dict = {}
_TRACKED: weakref.WeakSet = weakref.WeakSet()
_LOCK = threading.Lock()


def bits_mask():
    global _unpack_bits
    if _unpack_bits is None:
        from coaxial.model.blocks import numpy as np
        _unpack_bits = np.array(
            [[BRAILLE_BITS[lane][y] for lane in range(DOTS_X)] for y in range(DOTS_Y)],
            dtype=np.uint8)[None, :, None, :]
    return _unpack_bits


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


def _craft_vel(now, prev, dt):
    """Nonlinear viewport-relative craft blur velocity `(vx_px, vy_px)` (used only as 2D fallback)."""
    if now['cam'] is None or prev['cam'] is None:
        return None
    sx_n, sy_n, sw_n = project(now['at'][None, :], now['m'], now['cam'], now['centre'])
    sx_p, sy_p, sw_p = project(prev['at'][None, :], prev['m'], prev['cam'], prev['centre'])
    if sw_n[0] <= 0.0 or sw_p[0] <= 0.0:
        return None
    dvx, dvy = float(sx_n[0] - sx_p[0]), float(sy_n[0] - sy_p[0])
    scr_mag = math.hypot(dvx, dvy)
    scr_n = (scr_mag / max(dt, DT_LEAST_S)) / max(float(now['cam']['height']), 32.0)
    c_nl = min(1.0, max(0.0, (scr_n - FLAT_FROM) / FLAT_SPAN)) ** FLAT_POW
    scr_len = min(MAX_CRAFT_VEL_PX, scr_mag * (FLAT_OF + FLAT_MORE * c_nl)) if (WAY_LEAST_PX <= scr_mag <= WAY_MOST_PX and c_nl >= FLAT_LEAST) else 0.0
    return (dvx / scr_mag * scr_len, dvy / scr_mag * scr_len) if scr_len >= FLAT_LEAST_PX else None


def _jumps(prev, now):
    """How far the camera went from the frame `prev` to `now`, its turn about the vertical, deg, the short way, and its view's
    change."""
    from coaxial.model.blocks import numpy as np
    return (float(np.linalg.norm(now['centre'] - prev['centre'])),
            abs((now['yaw'] - prev['yaw'] + 180.0) % 360.0 - 180.0), float(np.linalg.norm(now['m'] - prev['m'])))


def _cut(prev, now, jumps):
    """Whether the camera was cut from the frame `prev` to `now`: moved, turned or zoomed past what a frame takes."""
    was = prev.get('scale', 0.0)
    return (jumps[0] > CUT_DIST_M or jumps[1] > CUT_YAW_DEG or jumps[2] > CUT_M_NORM
            or was > 0.0 and now['scale'] > 0.0 and abs(now['scale'] / was - 1.0) > CUT_SCALE_FRAC)


def _told(prev, now, jumps, dt_e):
    """The camera's speed, its velocity and its turn over `dt_e`, by its `jumps`, into `now`."""
    now['c_vel'] = (now['centre'] - prev['centre']) / dt_e
    now['cam_speed'] = jumps[0] / dt_e
    now['rot_s'] = max(jumps[1] / dt_e, (jumps[2] / dt_e) * 40.5)  # known(a small turn's angle off its matrix, 180 / (pi sqrt 2))


def _accelerated(prev, now, dt_e):
    """How hard the camera or the craft speeds up or turns, 0..1 along its curve: the craft's true 3D acceleration and its
    body's roll, pitch and yaw rate, so a banking turn and a surge tell in any axis."""
    from coaxial.model.blocks import numpy as np

    def rate(key):
        was, is_ = prev.get(key), now[key]
        return float(np.linalg.norm((is_ - was) / dt_e)) if was is not None and is_ is not None else 0.0
    body_rot_s, p_turn, p_rot = 0.0, prev.get('turn'), prev.get('rot_s')
    if now['turn'] is not None and p_turn is not None:
        cos_a = max(-1.0, min(1.0, 0.5 * (float(np.trace(now['turn'] @ p_turn.T)) - 1.0)))
        body_rot_s = math.degrees(math.acos(cos_a)) / dt_e
    rot_acc = abs(now['rot_s'] - p_rot) / dt_e if p_rot is not None else 0.0
    return min(1.0, max(max(0.0, (rate('c_vel') - CAM_ACC_FROM) / ACC_SPAN),
                        max(0.0, (rate('vel') - CRAFT_ACC_FROM) / ACC_SPAN),
                        max(0.0, (body_rot_s - ROLL_FROM) / ROLL_SPAN),
                        max(0.0, (rot_acc - TURN_ACC_FROM) / TURN_ACC_SPAN))) ** ACC_POW


def _shutter(prev, now, dt_e):
    """The world's shutter, frames, by how the camera moves and speeds up; None while that tells too little."""
    cam_speed, rot_s = now['cam_speed'], now['rot_s']
    w_drive = min(1.0, max(max(0.0, (cam_speed - CAM_FROM) / CAM_SPAN), max(0.0, (rot_s - TURN_FROM) / TURN_SPAN)))
    w_base = w_drive ** DRIVE_POW
    w_acc = _accelerated(prev, now, dt_e) if cam_speed > MOVING_MS or rot_s > MOVING_DEG_S else 0.0
    w_eff = min(1.0, max(w_base, ACC_OF * w_acc) + ACC_WITH * w_base * w_acc)
    if not w_eff >= WORLD_SHUTTER_ON:
        return None
    ramp = min(1.0, (w_eff - WORLD_SHUTTER_ON) / WORLD_SHUTTER_RAMP)
    return min(SHUTTER_MOST, ramp * (SHUTTER_LEAST + 1.00 * w_eff))


def _snapped(pose, cam, m, centre, yaw, clock, *, chased):
    """The frame as the next one needs it: its time, its camera's view, centre, yaw and scale, the craft's place, velocity and
    turn, each array its own; nothing told of its motion yet."""
    from coaxial.model.blocks import numpy as np
    turn = pose.get('turn')
    flat = [None if a is None else np.asarray(a, float).ravel() for a in (m, centre, pose['at'], pose.get('vel'))]
    (matrix, middle, at), vel = [a.copy() for a in flat[:3] if a is not None], flat[3]
    return {
        't': float(clock), 'm': matrix, 'centre': middle, 'yaw': float(yaw),
        'at': at, 'vel': vel.copy() if vel is not None else None,
        'turn': np.array(turn, float).reshape(3, 3) if turn is not None else None,
        'cam': dict(cam) if cam is not None else None, 'chased': chased,
        'scale': float(cam['scale']) if cam is not None and 'scale' in cam else 0.0, 'settle': 0,
        'cam_speed': None, 'rot_s': None, 'c_vel': None,
    }


def _motion_between(prev, now, dt, chased, behind, craft_vel):
    """What moved between two frames a usable time apart: a cut settles anew, else where the shutter opened and the
    craft's speed."""
    jumps = _jumps(prev, now)
    if _cut(prev, now, jumps):
        now['settle'] = 1
        return behind, craft_vel
    if prev.get('settle', 0) > 0:
        now['settle'] = prev['settle'] - 1
        return behind, craft_vel
    dt_e = max(dt, DT_LEAST_S)
    _told(prev, now, jumps, dt_e)
    shutter = _shutter(prev, now, dt_e)
    if shutter is not None:
        behind = (prev['m'], prev['centre'], shutter)
    if not chased:
        craft_vel = _craft_vel(now, prev, dt)
    return behind, craft_vel


def _since(now, prev, chased, behind, craft_vel):
    """What the frame before says of this one: where the shutter opened behind it, the craft's speed, and whether
    it settles."""
    dt, same = now['t'] - prev['t'], prev.get('chased') == chased
    if not same:
        now['settle'] = 1
    elif MIN_DT_S < dt < MAX_DT_S:
        behind, craft_vel = _motion_between(prev, now, dt, chased, behind, craft_vel)
    return behind, craft_vel


def step_motion(pose, cam, m, centre, yaw: float, clock: float, gate=None):
    """Track per-frame viewport-relative camera & craft motion -> `(craft_vel_px, (m_prev, c_prev, world_shutter))`."""
    chased = gate is not None
    now = _snapped(pose, cam, m, centre, yaw, clock, chased=chased)
    with _LOCK:
        prev = _STATE.get('last')
    craft_vel, behind = None, (now['m'], now['centre'], 0.0)
    if prev is not None:
        behind, craft_vel = _since(now, prev, chased, behind, craft_vel)
    with _LOCK:
        _STATE['last'] = now
    return craft_vel, behind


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
#: Which pose of WARM_COURSE is drawn with its inset.
INSET_AT = 2
WARM_FIELD = ((0.0, 30.0), (0.6, 36.0))
WARM_PARKED, WARM_FAST, WARM_LITE = (0.0, 0.0, 35.0, 32.0, 28.0), (0.0, 200.0, 35.0, 32.0, 28.0), (0.1, 200.0, 12.0)
WARM_MS, WARM_V, WARM_SOA, WARM_W, WARM_H, WARM_AFTER_S, WARM_DT_S = 14.0, 58.0, 0.3, 76, 26, 0.2, 0.033


def warm_craft(render_fn, rotor_count, lit=None, ways: bool | tuple[Any, ...] = False, field=None):
    """Pre-warm GPU rasterizer, stopped & fast blade meshes, course tracks/gates, WorldBlur VBs, and C11 libs."""
    from coaxial.graphics import avionics, foc_panel, gpu_motion, onboard, retro_meters, scenery, shapes
    from machine.aircraft import airfield, grounds
    from tools.cores import raster_braille, raster_retro
    raster_braille.library()
    raster_retro.library()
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
                  inset=spec if k == INSET_AT else None, clock=k * WARM_DT_S)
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
    raster_braille.library()
    raster_retro.library()
    gpu_motion.mesh_blur_for(lit)
    root = figure.rest()
    render_fn(figure.stand(), 16, 8, lit=lit, like=likeness.FOUND, own_head=True, built=True, root=root, clock=0.0)
    swung = dict(figure.stand(), right_shoulder=45.0)
    render_fn(swung, 16, 8, lit=lit, like=likeness.FOUND, own_head=True, built=True, root=root, clock=0.033)
    retro_meters.reset_meters()
    reset_motion()
