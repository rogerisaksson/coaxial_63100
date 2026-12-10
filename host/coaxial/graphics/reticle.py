"""Nostromo 3D overlays: drop-line, wind, horizon haze, avionics HUD, and ground wash.

Each helper returns `(props, overlay)` compatible with `coaxial.graphics.lit.braille`, drawing
strictly behind foreground meshes (horizon haze, ground contact footprint, rotor downwash ripples,
wind filaments) or as compact tactical HUD elements (drop-line, gate brackets, sliding heading
compass, course flight-path marker) that yield cleanly to any docked gimbal inset.
"""
import math

from coaxial.graphics import scenery
from coaxial.graphics.callouts import line
from coaxial.graphics.lit import BLEND, project
from coaxial.graphics.raster import DOTS_X, DOTS_Y
from machine.aircraft import grounds

#: Nostromo tactical overlay inks (RGB): deep amber base, copper wake, wave crest, subtle airflow.
DROP_INK = (78, 52, 16)
DROP_WAKE_INK = (132, 86, 22)
DROP_CREST_INK = (198, 132, 32)
DROP_TAG_INK = (146, 110, 44)
WIND_INK = (68, 152, 174)
HORIZON_INK = (26, 62, 70)
HORIZON_MIST_INK = (16, 40, 48)
RETICLE_INK = (240, 206, 82)
#: Sliding top-edge compass tape inks and geometry (width in cells, deg/cell, minimum viewport).
COMPASS_INK = (46, 118, 128)
COMPASS_CARD_INK = (88, 176, 188)
COMPASS_LUBBER_INK = (196, 152, 54)
COMPASS_SPAN, COMPASS_DEG_CELL, COMPASS_MIN_W, COMPASS_MIN_H = 29, 3.0, 56, 14
#: Course Flight-Path Marker (FPM) and outer bank-reference chevron inks and thresholds.
FPM_INK = (76, 178, 192)
BANK_INK = (54, 128, 142)
FPM_MIN_SPD, FPM_LEAD_M = 2.2, 6.0
#: Altitude-coupled ground contact footprint and low-hover rotor downwash ripple constants.
SHADOW_TOP_M = 4.5
SHADOW_INK = (34, 78, 86)
WASH_LO_M, WASH_TOP_M, WASH_HZ = 0.06, 1.45, 1.45
WASH_R0, WASH_R1 = 0.24, 1.15
WASH_INK = (94, 174, 192)
RING_N = 16
_CARDINALS = {0: 'N', 90: 'E', 180: 'S', 270: 'W'}
_RING_UNIT = tuple((math.cos(k * math.tau / RING_N), math.sin(k * math.tau / RING_N)) for k in range(RING_N))

#: Deterministic 3D airflow/speed seed points in [0, 1)^3 (golden-ratio Halton sequence, 36 particles).
_SEEDS = tuple(
    (((k * 0.61803398875) % 1.0),
     ((k * 0.32471795724 + 0.17) % 1.0),
     ((k * 0.22074408460 + 0.41) % 1.0))
    for k in range(1, 37)
)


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
    """Elongated 3D wind and airspeed streamlines driven nonlinearly by relative airflow (`wind - vel`):
    silent in calm air, whisper-faint at slow drift, and sleek sweeping filaments in brisk wind or speed."""
    if wind is None and vel is None:
        return []
    from coaxial.model.blocks import numpy as np
    wx, wy, wz = (float(wind[0]), float(wind[1]), float(wind[2])) if wind is not None else (0.0, 0.0, 0.0)
    vx, vy, vz = (float(vel[0]), float(vel[1]), float(vel[2])) if vel is not None else (0.0, 0.0, 0.0)
    rx, ry, rz = wx - vx, wy - vy, wz - vz
    rel_speed = math.hypot(rx, ry, rz)
    if rel_speed < 0.75:
        return []
    u = min(1.0, (rel_speed - 0.75) / (9.25 if course else 6.25))
    intensity = u ** 1.50
    box = max(5.8, 2.15 * float(reach))
    half = 0.5 * box
    box_y = max(3.6, 0.62 * box)
    cx, cy, cz = float(centre[0]), float(centre[1]), float(centre[2])
    y_lo = max(0.30, cy - 0.5 * box_y)
    # Elongated aerodynamic streamlines (never short raindrop dashes, restrained at high speed).
    length = min(1.95 if course else 1.80, 0.68 + (0.135 if course else 0.145) * rel_speed)
    dx, dy, dz = rx / rel_speed * length, ry / rel_speed * length, rz / rel_speed * length
    top = 22 if course else 24
    count = max(4, min(top, int(round(4 + (top - 4) * (u ** 1.15)))))
    t = float(clock)
    segs = []
    for su, sv, sw in _SEEDS[:count]:
        px = cx + ((su * box + wx * t - cx) % box) - half
        py = y_lo + ((sv * box_y + wy * t - y_lo) % box_y)
        pz = cz + ((sw * box + wz * t - cz) % box) - half
        segs.extend(((px, py, pz), (px + dx, py + dy, pz + dz)))
    ends = np.asarray(segs, float)
    ys, xs, _w, _which = scenery.strokes(ends, m, cam, centre)
    if not len(ys):
        return []
    dots = np.zeros((cam['height'], cam['width']), bool)
    dots[ys, xs] = True
    gain = round((0.14 + (0.76 if course else 0.80) * intensity) * 16.0) / 16.0
    ink = tuple(min(255, int(c * gain)) for c in WIND_INK)
    return [(dots, ink)]


def horizon_band(m, cam):
    """Multi-tier dotted atmospheric horizon shimmer across the far horizon behind the scene."""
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
    # Soft wet-neon lower/upper horizon haze band fading distant scenery into the sky line.
    mist = np.zeros((h_px, w_px), bool)
    for start, step, dy in ((2, 5, 2), (4, 9, -4)):
        xm = np.arange(start, w_px, step)
        hm = np.rint(sy[0] + slope * (xm - sx[0])).astype(int) + dy
        okm = (hm >= 0) & (hm < h_px)
        if okm.any():
            mist[hm[okm], xm[okm]] = True
    out = [(dots, HORIZON_INK)]
    if mist.any():
        out.append((mist, HORIZON_MIST_INK))
    return out


def ground_effect(at, m, cam, centre, clock=0.0):
    """Altitude-coupled ground contact footprint and low-hover rotor downwash Braille ripples."""
    from coaxial.model.blocks import numpy as np
    x, y, z = float(at[0]), float(at[1]), float(at[2])
    if y < -0.4 or y > SHADOW_TOP_M:
        return []
    out = []
    # Soft altitude-fading ground contact ellipse grounding every takeoff, hover, and low pass.
    h_pos = max(0.0, y)
    prox = max(0.0, 1.0 - h_pos / SHADOW_TOP_M) ** 1.3
    r_sh = 0.24 + 0.12 * min(h_pos, 2.5)
    sh_segs = []
    for k in range(0, RING_N, 2):
        ca, sa = _RING_UNIT[k]
        cb, sb = _RING_UNIT[(k + 1) % RING_N]
        sh_segs.extend(((x + r_sh * ca, 0.01, z + r_sh * sa), (x + r_sh * cb, 0.01, z + r_sh * sb)))
    if h_pos < 0.85:
        r_in = 0.45 * r_sh
        sh_segs.extend(((x - r_in, 0.01, z), (x + r_in, 0.01, z), (x, 0.01, z - r_in), (x, 0.01, z + r_in)))
    ys, xs, _w, _which = scenery.strokes(np.asarray(sh_segs, float), m, cam, centre)
    if len(ys):
        dots = np.zeros((cam['height'], cam['width']), bool)
        dots[ys, xs] = True
        gain = 0.35 + 0.65 * prox
        ink = tuple(max(12, min(255, int(c * gain))) for c in SHADOW_INK)
        out.append((dots, ink, BLEND))
    # Outward-expanding concentric downwash ripples while hovering/skimming low over the pad.
    if WASH_LO_M <= y <= WASH_TOP_M:
        g_prox = max(0.0, 1.0 - (y - WASH_LO_M) / (WASH_TOP_M - WASH_LO_M)) ** 1.4
        t = float(clock)
        for ring_i in (0, 1):
            phase = (t * WASH_HZ + ring_i * 0.5) % 1.0
            fade = g_prox * ((1.0 - phase) ** 1.25)
            if fade <= 0.08:
                continue
            rad = WASH_R0 + (WASH_R1 - WASH_R0) * phase
            spin = t * (0.9 if ring_i == 0 else -0.7)
            c_s, s_s = math.cos(spin), math.sin(spin)
            w_segs = []
            for k in range(0, RING_N, 2):
                ca, sa = _RING_UNIT[k]
                cb, sb = _RING_UNIT[(k + 1) % RING_N]
                ra_x, ra_z = ca * c_s - sa * s_s, ca * s_s + sa * c_s
                rb_x, rb_z = cb * c_s - sb * s_s, cb * s_s + sb * c_s
                w_segs.extend(((x + rad * ra_x, 0.01, z + rad * ra_z), (x + rad * rb_x, 0.01, z + rad * rb_z)))
            wys, wxs, _ww, _wwh = scenery.strokes(np.asarray(w_segs, float), m, cam, centre)
            if len(wys):
                wdots = np.zeros((cam['height'], cam['width']), bool)
                wdots[wys, wxs] = True
                wink = tuple(max(14, min(255, int(c * fade))) for c in WASH_INK)
                out.append((wdots, wink, BLEND))
    return out


def compass_tape(at, m, width, height, gate=None, field=None, taken=()):
    """Top-edge sliding heading compass tape with an amber next-gate bearing caret (`G##`)."""
    if width < COMPASS_MIN_W or height < COMPASS_MIN_H:
        return {}
    fx, fz = -float(m[6]), -float(m[8])
    if math.hypot(fx, fz) < 1e-6:
        return {}
    half = COMPASS_SPAN // 2
    right_lim = min((c for r, c in taken if r in (0, 1) and c >= 20), default=width - 8) - 2
    left_lim = 12
    if right_lim - left_lim < COMPASS_SPAN:
        return {}
    mid = max(left_lim + half, min(right_lim - half - 1, width // 2))
    c0 = mid - half
    if any((0, c) in taken for c in range(c0, c0 + COMPASS_SPAN)):
        return {}
    cam_hdg = math.degrees(math.atan2(fx, fz)) % 360.0
    p_scale, p_card, p_lub = _pack(COMPASS_INK), _pack(COMPASS_CARD_INK), _pack(COMPASS_LUBBER_INK)
    overlay = {(0, c0): (ord('\u2576'), p_scale), (0, c0 + COMPASS_SPAN - 1): (ord('\u2574'), p_scale)}
    occupied = {0, COMPASS_SPAN - 1}
    for k in range(1, COMPASS_SPAN - 1):
        if k in occupied:
            continue
        deg = (cam_hdg + (k - half) * COMPASS_DEG_CELL) % 360.0
        rem = ((deg + 7.5) % 15.0) - 7.5
        if abs(rem) >= 0.5 * COMPASS_DEG_CELL:
            continue
        tick = int(round(deg / 15.0) * 15) % 360
        if tick in _CARDINALS:
            overlay[(0, c0 + k)] = (ord(_CARDINALS[tick]), p_card)
            occupied.add(k)
        elif tick % 30 == 0 and k + 1 < COMPASS_SPAN - 1 and (k + 1) not in occupied:
            lbl = '%02d' % (tick // 10)
            overlay[(0, c0 + k)] = (ord(lbl[0]), p_scale)
            overlay[(0, c0 + k + 1)] = (ord(lbl[1]), p_scale)
            occupied.update((k, k + 1))
        else:
            overlay[(0, c0 + k)] = (ord('\u00b7'), p_scale)
            occupied.add(k)
    lub_at = (1, mid)
    if lub_at not in taken:
        overlay[lub_at] = (ord('\u25b4'), p_lub)
    if gate is not None:
        f = field or grounds
        gates = getattr(f, 'GATES', None) or ()
        if 0 <= gate < len(gates) and len(gates[gate]) >= 3:
            gx, gz = float(gates[gate][0]), float(gates[gate][2])
            g_hdg = math.degrees(math.atan2(gx - float(at[0]), gz - float(at[2]))) % 360.0
            diff = (g_hdg - cam_hdg + 180.0) % 360.0 - 180.0
            gk = int(round(half + diff / COMPASS_DEG_CELL))
            p_gate = _pack(RETICLE_INK)
            if gk < 1:
                pos, ch = (1, c0), '\u25c2'
            elif gk > COMPASS_SPAN - 2:
                pos, ch = (1, c0 + COMPASS_SPAN - 1), '\u25b8'
            elif c0 + gk == mid:
                pos, ch = (1, mid), '\u25c6'
            else:
                pos, ch = (1, c0 + gk), '\u25be'
            if pos not in taken:
                overlay[pos] = (ord(ch), p_gate)
    return overlay


def flight_hud(pose, m, cam, centre, gate=None):
    """Course Flight-Path Marker (velocity vector pipper) and subtle bank-reference horizon ticks."""
    if gate is None:
        return []
    vel = pose.get('vel')
    if vel is None:
        return []
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    spd = math.hypot(vx, vy, vz)
    if spd < FPM_MIN_SPD:
        return []
    from coaxial.model.blocks import numpy as np
    at = pose['at']
    ax, ay, az = float(at[0]), float(at[1]), float(at[2])
    lead = (ax + FPM_LEAD_M * vx / spd, ay + FPM_LEAD_M * vy / spd, az + FPM_LEAD_M * vz / spd)
    sx, sy, sw = project(np.array([lead, (ax, ay, az)], float), m, cam, centre)
    h_px, w_px = int(cam['height']), int(cam['width'])
    out = []
    if sw[0] > 0.0 and 8.0 <= sx[0] <= w_px - 8.0 and 8.0 <= sy[0] <= h_px - 8.0:
        px, py = float(sx[0]), float(sy[0])
        fpm = np.zeros((h_px, w_px), bool)
        line(fpm, (px - 5.0, py), (px - 2.0, py))
        line(fpm, (px + 2.0, py), (px + 5.0, py))
        line(fpm, (px, py - 4.0), (px, py - 2.0))
        iy, ix = int(round(py + 2.0)), int(round(px))
        if 0 <= iy < h_px and 0 <= ix < w_px:
            fpm[iy, ix] = True
        if fpm.any():
            out.append((fpm, FPM_INK, BLEND))
    turn = pose.get('turn')
    if turn is not None and sw[1] > 0.0 and 16.0 <= sx[1] <= w_px - 16.0 and 12.0 <= sy[1] <= h_px - 12.0:
        # Column 0 of `turn` is craft body-right; project into view XY for crisp screen-plane bank angle.
        rx, ry, rz = float(turn[0][0]), float(turn[1][0]), float(turn[2][0])
        vrx = float(m[0]) * rx + float(m[1]) * ry + float(m[2]) * rz
        vry = float(m[3]) * rx + float(m[4]) * ry + float(m[5]) * rz
        if math.hypot(vrx, vry) > 0.25:
            roll = math.atan2(-vry, vrx)
            c_r, s_r = math.cos(roll), math.sin(roll)
            rad = max(12.0, min(20.0, 0.14 * min(w_px, h_px)))
            cx_d, cy_d = float(sx[1]), float(sy[1])
            ticks = np.zeros((h_px, w_px), bool)
            for sign in (-1.0, 1.0):
                p0 = (cx_d + sign * rad * c_r, cy_d + sign * rad * s_r)
                p1 = (cx_d + sign * (rad + 5.0) * c_r, cy_d + sign * (rad + 5.0) * s_r)
                line(ticks, p0, p1)
            if ticks.any():
                out.append((ticks, BANK_INK, BLEND))
    return out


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
    back_props = (horizon_band(m, cam)
                  + ground_effect(at, m, cam, centre, clock=clock)
                  + wind_streaks(wind, clock, centre, reach, m, cam, vel=flow_vel, course=course))
    d_props, d_over = drop_line(at, m, cam, centre, width, height, taken, clock=clock)
    taken |= set(d_over)
    g_props, g_over = gate_reticle(gate, at, field, m, cam, centre, width, height, taken)
    taken |= set(g_over)
    c_over = compass_tape(at, m, width, height, gate=gate, field=field, taken=taken)
    h_props = flight_hud(pose, m, cam, centre, gate=gate)
    front_props = d_props + g_props + h_props
    merged = {**c_over, **d_over, **g_over, **(inset or {})}
    return back_props, front_props, (merged or None)
