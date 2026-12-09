"""Nostromo 3D overlays: drop-line, wind streaks, horizon haze, and gate reticle.

Each helper returns `(props, overlay)` compatible with `coaxial.graphics.lit.braille`, drawing
strictly behind foreground meshes (horizon haze, wind filaments, floor drop-line) or as compact
tactical HUD brackets and altitude/range tags that yield to any docked gimbal inset.
"""
import math

from coaxial.graphics import scenery
from coaxial.graphics.callouts import line
from coaxial.graphics.lit import BLEND, FLOOR_INK, project
from coaxial.graphics.raster import DOTS_X, DOTS_Y
from machine.aircraft import grounds

#: Nostromo tactical overlay inks (RGB): deep amber base, copper wake, wave crest, subtle airflow.
DROP_INK = (78, 52, 16)
DROP_WAKE_INK = (132, 86, 22)
DROP_CREST_INK = (198, 132, 32)
DROP_TAG_INK = (146, 110, 44)
WIND_INK = (40, 88, 102)
CRAFT_ECHO_INK = (165, 218, 232)
SCENERY_ECHO_INK = (98, 158, 170)
HORIZON_INK = (26, 62, 70)
RETICLE_INK = (240, 206, 82)

#: Deterministic 3D airflow/speed seed points in [0, 1)^3 (golden-ratio Halton sequence, 24 particles).
_SEEDS = tuple(
    (((k * 0.61803398875) % 1.0),
     ((k * 0.32471795724 + 0.17) % 1.0),
     ((k * 0.22074408460 + 0.41) % 1.0))
    for k in range(1, 25)
)
#: Per-renderer CRT phosphor memory: connected craft blur, 2-frame scenery blur, 1-frame near floor.
_MOTION = {
    't': None, 'yaw': 0.0, 'vel': (0.0, 0.0, 0.0), 'turn': None, 'at': None,
    'c1': None, 'sc1': None, 'sc2': None, 'f1': None,
}


def _pack(rgb):
    return (int(rgb[0]) << 16) | (int(rgb[1]) << 8) | int(rgb[2])


def _put_tag(overlay, taken, row, col, text, packed, width, height):
    """Place ASCII `text` into `overlay` at `(row, col)` if wholly inside frame and clear of `taken`."""
    if not (0 <= row < height and 0 <= col and col + len(text) <= width):
        return
    if any((row, col + i) in taken or (row, col + i) in overlay for i in range(len(text))):
        return
    for i, ch in enumerate(text):
        overlay[(row, col + i)] = (ord(ch), packed)


def _wave_segs(x, z, top_y, r_arm, u0, u1):
    """3D segments covering fraction `[u0, u1]` of the vertical normal and all four ground-cross arms."""
    segs = []
    ya, yb = 0.01 + u0 * top_y, 0.01 + u1 * top_y
    if yb - ya > 0.02:
        segs.extend(((x, ya, z), (x, yb, z)))
    ra, rb = u0 * r_arm, u1 * r_arm
    if rb - ra > 0.015:
        segs.extend((
            (x + ra, 0.01, z), (x + rb, 0.01, z),
            (x - ra, 0.01, z), (x - rb, 0.01, z),
            (x, 0.01, z + ra), (x, 0.01, z + rb),
            (x, 0.01, z - ra), (x, 0.01, z - rb),
        ))
    return segs


def drop_line(at, m, cam, centre, width, height, taken=(), clock=0.0):
    """Subdued amber vertical normal and floor cross with a smooth semi-brisk wave traveling
    from their ground intersection both upward to `at` and outward along all four cross arms."""
    from coaxial.model.blocks import numpy as np
    x, y, z = float(at[0]), float(at[1]), float(at[2])
    if y <= 0.28:
        return [], {}
    t = float(clock)
    top_y = max(0.10, y - 0.14)
    r_arm = 0.56
    # Calm, steady subdued base guide: dotted vertical normal + 4-arm ground cross.
    n_dash = min(18, max(3, int(top_y / 0.34)))
    step = top_y / n_dash
    base_segs = []
    for k in range(n_dash):
        y0 = 0.02 + k * step
        base_segs.extend(((x, y0, z), (x, min(top_y, y0 + 0.48 * step), z)))
    base_segs.extend((
        (x - r_arm, 0.01, z), (x + r_arm, 0.01, z),
        (x, 0.01, z - r_arm), (x, 0.01, z + r_arm),
    ))
    # Semi-brisk 1.35 Hz traveling wave: crest + softer wake flowing from intersection (u=0) -> tips/hull (u=1).
    s = (t * 1.35) % 1.0
    env = 1.0 if s < 0.72 else max(0.32, (1.0 - s) / 0.28)
    # Subtle analog shimmer (±6% luminance), never strobing or dropping dots randomly.
    shimmer = 0.94 + 0.06 * math.sin(t * 17.0 + 1.3 * math.sin(t * 5.3))
    w_lo, w_hi = max(0.0, s - 0.26), max(0.0, s - 0.07)
    c_lo, c_hi = max(0.0, s - 0.09), min(1.0, s + 0.04)
    wake_segs = _wave_segs(x, z, top_y, r_arm, w_lo, w_hi) if w_hi > w_lo else []
    crest_segs = _wave_segs(x, z, top_y, r_arm, c_lo, c_hi) if c_hi > c_lo else []

    props = []
    for segs, base_rgb, gain in (
        (base_segs, DROP_INK, shimmer),
        (wake_segs, DROP_WAKE_INK, shimmer * env),
        (crest_segs, DROP_CREST_INK, shimmer * env),
    ):
        if not segs:
            continue
        ys, xs, _w, _which = scenery.strokes(np.asarray(segs, float), m, cam, centre)
        if len(ys):
            dots = np.zeros((cam['height'], cam['width']), bool)
            dots[ys, xs] = True
            ink = tuple(max(14, min(255, int(c * gain))) for c in base_rgb)
            props.append((dots, ink, BLEND))

    tag_ink = tuple(max(20, min(255, int(c * shimmer))) for c in DROP_TAG_INK)
    overlay = {}
    sx, sy, sw = project(np.array([[x, 0.01, z]], float), m, cam, centre)
    if sw[0] > 0.0:
        r_tag = int(sy[0] // DOTS_Y)
        c_tag = int(sx[0] // DOTS_X) + 2
        _put_tag(overlay, taken, r_tag, c_tag, '%.1fM' % y, _pack(tag_ink), width, height)
    return props, overlay


def wind_streaks(wind, clock, centre, reach, m, cam, vel=None, course=False):
    """Crisp 3D airflow and speed streaks driven by relative air velocity (`wind - vel`):
    subtle ambient wind drift while hovering, exhilarating speed rush when riding the course."""
    if wind is None and vel is None:
        return []
    from coaxial.model.blocks import numpy as np
    wx, wy, wz = (float(wind[0]), float(wind[1]), float(wind[2])) if wind is not None else (0.0, 0.0, 0.0)
    vx, vy, vz = (float(vel[0]), float(vel[1]), float(vel[2])) if vel is not None else (0.0, 0.0, 0.0)
    rx, ry, rz = wx - vx, wy - vy, wz - vz
    rel_speed = math.hypot(rx, ry, rz)
    if rel_speed < 0.35:
        return []
    box = max(5.8, (2.30 if course else 2.55) * float(reach))
    half = 0.5 * box
    cx, cy, cz = float(centre[0]), max(half * 0.45, float(centre[1])), float(centre[2])
    scale = 0.115 if course else 0.095
    length = min(1.55 if course else 1.05, max(0.18, scale * rel_speed))
    dx, dy, dz = rx / rel_speed * length, ry / rel_speed * length, rz / rel_speed * length
    t = float(clock)
    segs = []
    for su, sv, sw in _SEEDS:
        px = cx + ((su * box + wx * t - cx) % box) - half
        py = max(0.15, cy + ((sv * box + wy * t - cy) % box) - half)
        pz = cz + ((sw * box + wz * t - cz) % box) - half
        segs.extend(((px, py, pz), (px + dx, py + dy, pz + dz)))
    ends = np.asarray(segs, float)
    ys, xs, _w, _which = scenery.strokes(ends, m, cam, centre)
    if not len(ys):
        return []
    dots = np.zeros((cam['height'], cam['width']), bool)
    dots[ys, xs] = True
    gain = min(1.18, (0.72 if course else 0.66) + 0.036 * rel_speed)
    ink = tuple(min(255, int(c * gain)) for c in WIND_INK)
    return [(dots, ink)]


def horizon_band(m, cam):
    """Whisper-thin dotted atmospheric horizon shimmer across the far horizon behind the scene."""
    from coaxial.model.blocks import numpy as np
    # Camera forward direction in world xz is -row 2 of view matrix `m` (`tz < 0` in front).
    fx, fz = -float(m[6]), -float(m[8])
    h_len = math.hypot(fx, fz)
    if h_len < 1e-6:
        return []
    az = math.atan2(fx, fz)
    pts = np.array([
        (1e4 * math.sin(az - 0.35), 0.0, 1e4 * math.cos(az - 0.35)),
        (1e4 * math.sin(az + 0.35), 0.0, 1e4 * math.cos(az + 0.35)),
    ], float)
    sx, sy, sw = project(pts, m, cam, (0.0, 0.0, 0.0))
    if sw[0] <= 0.0 or sw[1] <= 0.0 or abs(sx[1] - sx[0]) < 1e-3:
        return []
    slope = (sy[1] - sy[0]) / (sx[1] - sx[0])
    h_px, w_px = int(cam['height']), int(cam['width'])
    xs = np.arange(0, w_px, 3)
    hy = np.rint(sy[0] + slope * (xs - sx[0])).astype(int)
    dots = np.zeros((h_px, w_px), bool)
    ok0 = (hy >= 0) & (hy < h_px)
    if not ok0.any():
        return []
    dots[hy[ok0], xs[ok0]] = True
    # Sparse 2-dot upper atmospheric mist shimmer above the horizon line.
    xs2 = np.arange(1, w_px, 7)
    hy2 = np.rint(sy[0] + slope * (xs2 - sx[0])).astype(int) - 2
    ok2 = (hy2 >= 0) & (hy2 < h_px)
    if ok2.any():
        dots[hy2[ok2], xs2[ok2]] = True
    return [(dots, HORIZON_INK)]


def gate_reticle(gate, at, field, m, cam, centre, width, height, taken=()):
    """Tactical glowing corner brackets and `G## ##M` range tag on the active next course gate."""
    if gate is None:
        return [], {}
    from coaxial.model.blocks import numpy as np
    f = field or grounds
    gates = getattr(f, 'GATES', None) or ()
    if not (0 <= gate < len(gates)):
        return [], {}
    place = gates[gate]
    if len(place) < 4:
        return [], {}
    gx, gy, gz, heading = float(place[0]), float(place[1]), float(place[2]), float(place[3])
    size = float(place[4]) if len(place) > 4 else grounds.GATE_M
    high = float(place[5]) if len(place) > 5 else size
    c_h, s_h = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    half, up = 0.5 * size, 0.5 * high
    corners = np.array([
        (gx + a * c_h, max(0.0, gy + b), gz - a * s_h)
        for a, b in ((-half, -up), (half, -up), (half, up), (-half, up))
    ], float)
    sx, sy, sw = project(corners, m, cam, centre)
    if not (sw > 0.0).all():
        return [], {}
    h_px, w_px = int(cam['height']), int(cam['width'])
    x0, x1 = float(sx.min()) - 2.0, float(sx.max()) + 2.0
    y0, y1 = float(sy.min()) - 2.0, float(sy.max()) + 2.0
    if x1 < 4 or x0 > w_px - 4 or y1 < 4 or y0 > h_px - 4 or (x1 - x0) < 6 or (y1 - y0) < 6:
        return [], {}
    arm = max(3.0, min(7.0, 0.22 * min(x1 - x0, y1 - y0)))
    dots = np.zeros((h_px, w_px), bool)
    for (cx, cy), (dx, dy) in (
        ((x0, y0), (arm, arm)), ((x1, y0), (-arm, arm)),
        ((x0, y1), (arm, -arm)), ((x1, y1), (-arm, -arm)),
    ):
        line(dots, (cx, cy), (cx + dx, cy))
        line(dots, (cx, cy), (cx, cy + dy))
    overlay = {}
    dist = math.dist((float(at[0]), float(at[1]), float(at[2])), (gx, gy, gz))
    r_tag = max(0, int(y0 // DOTS_Y) - 1)
    c_tag = max(1, int(x0 // DOTS_X))
    _put_tag(overlay, taken, r_tag, c_tag, 'G%02d %.0fM' % (gate, dist), _pack(RETICLE_INK), width, height)
    return ([(dots, RETICLE_INK, True)] if dots.any() else []), overlay


def _cell_occ(dots):
    """`(ch, cw)` bool grid True where a `2x4` Braille cell contains at least one dot."""
    h, w = dots.shape
    return dots.reshape(h // DOTS_Y, DOTS_Y, w // DOTS_X, DOTS_X).any(axis=(1, 3))


def _mask_free(src, blocked_cells):
    """Copy `src` with every `2x4` Braille cell marked in `blocked_cells` zeroed out."""
    h, w = src.shape
    ch, cw = h // DOTS_Y, w // DOTS_X
    return (src.reshape(ch, DOTS_Y, cw, DOTS_X) & ~blocked_cells[:, None, :, None]).reshape(h, w)


def _scale_ink(rgb, gain: float):
    return tuple(min(255, int(c * gain)) for c in rgb)


def _stamp_shifted(dst, patch, y0: int, x0: int, dx: int, dy: int):
    """OR `patch` (sourced at `(y0, x0)`) into `dst` shifted by `(dx, dy)` dots, clipped to bounds."""
    h, w = dst.shape
    ph, pw = patch.shape
    ty0, tx0 = y0 + dy, x0 + dx
    py0, px0 = max(0, -ty0), max(0, -tx0)
    py1, px1 = min(ph, h - ty0), min(pw, w - tx0)
    if py0 < py1 and px0 < px1:
        dst[ty0 + py0:ty0 + py1, tx0 + px0:tx0 + px1] |= patch[py0:py1, px0:px1]


def _trail_vector(at, m, cam, centre, fresh: bool):
    """`(tx, ty)`: screen-space pixel vector from the craft's live position back to its prior world
    position projected in the current camera (works identically in chase and spectator cameras)."""
    if fresh or at is None or _MOTION['at'] is None or m is None or cam is None or centre is None:
        return 0.0, 0.0
    from coaxial.model.blocks import numpy as np
    pts = np.asarray([at, _MOTION['at']], float)
    sx, sy, sw = project(pts, m, cam, centre)
    if sw[0] <= 0.0 or sw[1] <= 0.0:
        return 0.0, 0.0
    tx, ty = float(sx[1] - sx[0]), float(sy[1] - sy[0])
    return (0.0, 0.0) if math.hypot(tx, ty) > 36.0 else (tx, ty)


def _craft_blur_props(craft_now, prev_c, tx: float, ty: float, craft_move: float, rot_rate: float):
    """Continuous, connected optical CRT motion blur streaming directly off the live craft edges."""
    if craft_move < 0.06 or not craft_now.any():
        return []
    from coaxial.model.blocks import numpy as np
    rows = np.flatnonzero(craft_now.any(axis=1))
    cols = np.flatnonzero(craft_now.any(axis=0))
    y0, y1 = int(rows[0]), int(rows[-1]) + 1
    x0, x1 = int(cols[0]), int(cols[-1]) + 1
    patch = craft_now[y0:y1, x0:x1]
    near_b = np.zeros_like(craft_now)
    far_b = np.zeros_like(craft_now)
    dist = math.hypot(tx, ty)
    if dist >= 0.6:
        ux, uy = tx / dist, ty / dist
        streak = min(11.5, max(2.5, dist * 1.05 + 3.6 * craft_move))
        n_near = min(5, max(2, int(round(min(5.0, streak)))))
        for step in range(1, n_near + 1):
            _stamp_shifted(near_b, patch, y0, x0, int(round(ux * step)), int(round(uy * step)))
        n_far = int(round(streak))
        if n_far > n_near:
            for step in range(n_near + 1, n_far + 1):
                _stamp_shifted(far_b, patch, y0, x0, int(round(ux * step)), int(round(uy * step)))
    # Rotational blur on flips/rolls ONLY while `prev_c` remains physically connected to `craft_now`.
    if rot_rate >= 1.0 and prev_c is not None and prev_c.shape == craft_now.shape and (prev_c & craft_now).any():
        near_b |= prev_c

    occ_c = _cell_occ(craft_now)
    near_b = _mask_free(near_b, occ_c)
    near_b[1::2, :] = False
    props = []
    if far_b.any():
        blk = occ_c | _cell_occ(near_b) if near_b.any() else occ_c
        far_b = _mask_free(far_b, blk)
        far_b[1::2, :] = False
        far_b[0::4, :] = False
        if far_b.any():
            props.append((far_b, _scale_ink(CRAFT_ECHO_INK, 0.24 + 0.12 * craft_move)))
    if near_b.any():
        props.append((near_b, _scale_ink(CRAFT_ECHO_INK, 0.40 + 0.20 * craft_move)))
    return props


def motion_smear(depth, floor, scenery_props, pose, yaw: float, clock: float, gate=None,
                 m=None, cam=None, centre=None):
    """Connected, FPS-safe CRT motion blur: continuous 1-dot-stepped directional phosphor smear
    attached directly to the live aircraft (never a detached twin), uniform-phosphor 2-frame CRT
    scanline blur on moving scenery, and sparse near-floor echo with razor-thin live lines."""
    from coaxial.model.blocks import numpy as np
    vel = pose.get('vel')
    vx, vy, vz = (float(vel[0]), float(vel[1]), float(vel[2])) if vel is not None else (0.0, 0.0, 0.0)
    speed = math.hypot(vx, vy, vz)
    turn = np.asarray(pose['turn'], float)
    at = pose.get('at')
    t = float(clock)
    prev_t = _MOTION['t']
    dyaw, acc, rot_rate, fresh = 0.0, 0.0, 0.0, True
    if prev_t is not None:
        dt = t - prev_t
        if 0.004 < dt < 0.30:
            fresh = False
            dyaw = ((float(yaw) - _MOTION['yaw'] + 180.0) % 360.0 - 180.0) / dt
            pvx, pvy, pvz = _MOTION['vel']
            acc = math.hypot(vx - pvx, vy - pvy, vz - pvz) / dt
            if _MOTION['turn'] is not None:
                rot_rate = float(np.abs(turn - _MOTION['turn']).sum()) / dt
    craft_now = depth > 0.0
    if fresh or _MOTION['c1'] is None or _MOTION['c1'].shape != craft_now.shape:
        _MOTION['c1'] = _MOTION['sc1'] = _MOTION['sc2'] = _MOTION['f1'] = None
        fresh = True

    tx, ty = _trail_vector(at, m, cam, centre, fresh)

    # Responsive craft motion blur: fires on sprints, climbs, dives, flips, rolls, and turns.
    craft_move = min(1.0, max(
        max(0.0, (speed - 1.0) / 7.5),
        max(0.0, (acc - 2.2) / 12.0),
        max(0.0, (rot_rate - 0.6) / 4.2),
        max(0.0, (abs(dyaw) - 18.0) / 95.0),
    ))
    # Responsive scenery motion blur: engages cleanly whenever objects sweep across the view.
    sc_boost = min(1.0, max(
        (1.0 if gate is not None else 0.65) * max(0.0, (speed - 2.0) / 8.5),
        max(0.0, (abs(dyaw) - 18.0) / 100.0),
        max(0.0, (acc - 3.5) / 15.0),
    ))

    smear_props = []
    sc_dots = scenery_props[0][0] if scenery_props else None
    f_now = floor > 0.02
    occ_sc = _cell_occ(sc_dots) if sc_dots is not None else None

    # 1. Combined dim trailing phosphor (2nd-frame lower scenery + near foreground floor echo).
    dim_env = None
    if sc_boost >= 0.22 and _MOTION['f1'] is not None and _MOTION['f1'].shape == f_now.shape:
        occ_f = _cell_occ(f_now)
        fg = _mask_free(_MOTION['f1'], (occ_f | occ_sc) if occ_sc is not None else occ_f)
        fg[:fg.shape[0] * 11 // 20, :] = False
        fg[1::2, :] = False
        if fg.any():
            dim_env = fg
    if sc_boost >= 0.10 and sc_dots is not None and occ_sc is not None:
        sc1_m, sc2_m = _MOTION['sc1'], _MOTION['sc2']
        if sc2_m is not None and sc2_m.shape == sc_dots.shape:
            blk2 = occ_sc | _cell_occ(sc1_m) if (sc1_m is not None and sc1_m.shape == sc_dots.shape) else occ_sc
            d2 = _mask_free(sc2_m, blk2)
            d2[:d2.shape[0] * 7 // 25, :] = False
            d2[1::2, :] = False
            d2[0::4, :] = False
            if d2.any():
                dim_env = d2 if dim_env is None else (dim_env | d2)
        if dim_env is not None:
            smear_props.append((dim_env, _scale_ink(SCENERY_ECHO_INK, 0.24 + 0.12 * sc_boost)))
            dim_env = None
        # 2. Translucent 1st-frame CRT scanline motion blur behind moving scenery (trees, gates, cars).
        if sc1_m is not None and sc1_m.shape == sc_dots.shape:
            d1 = _mask_free(sc1_m, occ_sc)
            d1[1::2, :] = False
            if d1.any():
                smear_props.append((d1, _scale_ink(SCENERY_ECHO_INK, 0.40 + 0.20 * sc_boost)))
    if dim_env is not None:
        smear_props.append((dim_env, _scale_ink(FLOOR_INK, 0.26 + 0.14 * sc_boost)))

    # 3. Continuous, connected CRT motion blur attached directly to the live aircraft edges.
    smear_props.extend(_craft_blur_props(craft_now, _MOTION['c1'], tx, ty, craft_move, rot_rate))

    _MOTION['t'], _MOTION['yaw'], _MOTION['vel'], _MOTION['turn'] = t, float(yaw), (vx, vy, vz), turn
    _MOTION['at'] = (float(at[0]), float(at[1]), float(at[2])) if at is not None else None
    _MOTION['c1'] = craft_now
    _MOTION['sc2'], _MOTION['sc1'] = _MOTION['sc1'], sc_dots
    _MOTION['f1'] = f_now
    return smear_props


def overlays(pose, m, cam, centre, width, height, reach, gate=None, field=None, wind=None, clock=0.0, inset=None):
    """`(back_props, front_props, overlay)` for `quadcopter.render_craft`: horizon and wind stay
    behind scenery; tactical drop-line and gate reticle sit cleanly over scenery (including white
    runways) while still yielding to the 3D craft mesh."""
    taken = set(inset) if inset else set()
    at = pose['at']
    vel = pose.get('vel')
    course = gate is not None
    # On the course (chase camera riding with the craft) stream relative airspeed; in spectator view show ambient wind.
    flow_vel = vel if course else None
    back_props = horizon_band(m, cam) + wind_streaks(
        wind, clock, centre, reach, m, cam, vel=flow_vel, course=course)
    d_props, d_over = drop_line(at, m, cam, centre, width, height, taken, clock=clock)
    taken |= set(d_over)
    g_props, g_over = gate_reticle(gate, at, field, m, cam, centre, width, height, taken)
    front_props = d_props + g_props
    merged = {**d_over, **g_over, **(inset or {})}
    return back_props, front_props, (merged or None)
