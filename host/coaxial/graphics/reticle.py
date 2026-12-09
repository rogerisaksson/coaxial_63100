"""Nostromo 3D overlays: drop-line, wind streaks, horizon haze, and gate reticle.

Each helper returns `(props, overlay)` compatible with `coaxial.graphics.lit.braille`, drawing
strictly behind foreground meshes (horizon haze, wind filaments, floor drop-line) or as compact
tactical HUD brackets and altitude/range tags that yield to any docked gimbal inset.
"""
import math

from coaxial.graphics import scenery
from coaxial.graphics.callouts import line
from coaxial.graphics.lit import BLEND, project
from coaxial.graphics.raster import DOTS_X, DOTS_Y
from machine.aircraft import grounds

#: Nostromo tactical overlay inks (RGB): deep amber base, copper wake, wave crest, crisp airflow.
DROP_INK = (78, 52, 16)
DROP_WAKE_INK = (132, 86, 22)
DROP_CREST_INK = (198, 132, 32)
DROP_TAG_INK = (146, 110, 44)
WIND_INK = (72, 158, 182)
CRAFT_ECHO_INK = (138, 194, 210)
HORIZON_INK = (26, 62, 70)
RETICLE_INK = (240, 206, 82)

#: Deterministic 3D airflow/speed seed points in [0, 1)^3 (golden-ratio Halton sequence, 40 particles).
_SEEDS = tuple(
    (((k * 0.61803398875) % 1.0),
     ((k * 0.32471795724 + 0.17) % 1.0),
     ((k * 0.22074408460 + 0.41) % 1.0))
    for k in range(1, 41)
)
#: Per-renderer 2-frame CRT phosphor memory for craft stunts/maneuvers and high-speed scenery echo.
_MOTION = {
    't': None, 'yaw': 0.0, 'vel': (0.0, 0.0, 0.0), 'turn': None,
    'c1': None, 'c2': None, 'sc1': None,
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
    box = max(5.2, (2.05 if course else 2.45) * float(reach))
    half = 0.5 * box
    cx, cy, cz = float(centre[0]), max(half * 0.45, float(centre[1])), float(centre[2])
    scale = 0.17 if course else 0.115
    length = min(2.40 if course else 1.45, max(0.22, scale * rel_speed))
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
    gain = min(1.42, (0.86 if course else 0.74) + 0.048 * rel_speed)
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


def _cell_free(dots):
    """`(h_px, w_px)` bool mask True only inside `2x4` Braille cells containing zero dots."""
    h, w = dots.shape
    ch, cw = h // DOTS_Y, w // DOTS_X
    empty = ~dots.reshape(ch, DOTS_Y, cw, DOTS_X).any(axis=(1, 3))
    return empty[:, None, :, None].repeat(DOTS_Y, axis=1).repeat(DOTS_X, axis=3).reshape(h, w)


def motion_smear(depth, scenery_props, pose, yaw: float, clock: float, gate=None):
    """Low-overhead CRT phosphor persistence: 2-frame afterglow behind the aircraft during fast
    stunts/moves/turns, plus a single sparse high-speed scenery echo when tearing through the
    course. Never touches `floor` or adds floor-grid ANSI bloat so 30+ fps stays rock-solid."""
    from coaxial.model.blocks import numpy as np
    vel = pose.get('vel')
    vx, vy, vz = (float(vel[0]), float(vel[1]), float(vel[2])) if vel is not None else (0.0, 0.0, 0.0)
    speed = math.hypot(vx, vy, vz)
    turn = np.asarray(pose['turn'], float)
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
        _MOTION['c1'] = _MOTION['c2'] = _MOTION['sc1'] = None

    # Craft stunt/maneuver excitement: rolls, flips, pirouettes, acceleration bursts, or high speed.
    craft_move = min(1.0, max(
        max(0.0, (speed - 2.0) / 8.0),
        max(0.0, (acc - 3.5) / 14.0),
        max(0.0, (rot_rate - 1.2) / 5.5),
        max(0.0, (abs(dyaw) - 30.0) / 110.0),
    ))
    # High-speed course/turn scenery echo (capped strictly to 1 sparse layer to keep ANSI < 74 KB).
    sc_boost = min(1.0, max(
        (1.0 if gate is not None else 0.45) * max(0.0, (speed - 5.0) / 9.0),
        max(0.0, (abs(dyaw) - 55.0) / 130.0),
    ))

    smear_props = []
    sc_dots, sc_ink = scenery_props[0] if scenery_props else (None, None)

    # 1. Sparse 1-frame scenery CRT echo ONLY during genuine fast course runs or hard whip-turns.
    if sc_boost >= 0.25 and sc_dots is not None and sc_ink is not None:
        sc1 = _MOTION['sc1']
        if sc1 is not None and sc1[0].shape == sc_dots.shape:
            d1 = sc1[0] & _cell_free(sc_dots)
            # Thin to every second dot-row so ANSI run overhead stays tiny (< 3 KB) while feeling silky.
            d1[1::2, :] = False
            if d1.any():
                cool = np.array((0.88, 1.03, 1.06), float)
                smear_props.append((d1, np.clip(sc1[1] * (0.24 + 0.14 * sc_boost) * cool, 0.0, 255.0)))

    # 2. Vivid 2-frame CRT phosphor afterglow behind the aircraft on fast moves, flips, and stunts.
    if craft_move >= 0.12:
        free_c = _cell_free(craft_now)
        c2 = _MOTION['c2']
        if c2 is not None and c2.shape == craft_now.shape:
            g2 = c2 & free_c
            if _MOTION['c1'] is not None and _MOTION['c1'].shape == craft_now.shape:
                g2 = g2 & _cell_free(_MOTION['c1'])
            if g2.any():
                gain2 = 0.22 + 0.18 * craft_move
                smear_props.append((g2, tuple(min(255, int(c * gain2)) for c in CRAFT_ECHO_INK)))
        c1 = _MOTION['c1']
        if c1 is not None and c1.shape == craft_now.shape:
            g1 = c1 & free_c
            if g1.any():
                gain1 = 0.42 + 0.28 * craft_move
                smear_props.append((g1, tuple(min(255, int(c * gain1)) for c in CRAFT_ECHO_INK)))

    _MOTION['t'], _MOTION['yaw'], _MOTION['vel'], _MOTION['turn'] = t, float(yaw), (vx, vy, vz), turn
    _MOTION['c2'] = _MOTION['c1']
    _MOTION['c1'] = craft_now
    _MOTION['sc1'] = (sc_dots, sc_ink) if sc_dots is not None else None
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
