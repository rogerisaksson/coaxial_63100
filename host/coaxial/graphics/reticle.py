"""Nostromo 3D overlays: drop-line, wind, horizon haze, avionics HUD, and ground wash.

Each helper returns `(props, overlay)` compatible with `coaxial.graphics.lit.braille`, drawing
strictly behind foreground meshes (horizon haze, ground contact footprint, rotor downwash ripples,
wind filaments) or as compact tactical HUD elements (drop-line, gate brackets, sliding heading
compass, course flight-path marker) that yield cleanly to any docked gimbal inset.
"""
import math

from coaxial.graphics import avionics, avionics_retro, scenery
from coaxial.graphics.callouts import lines as draw_lines
from coaxial.graphics.lit import BLEND, project
from coaxial.graphics.raster import DOTS_X, DOTS_Y
from machine.aircraft import grounds

#: Nostromo tactical overlay inks (RGB): deep amber base, copper wake, wave crest, subtle airflow.
DROP_INK = (78, 52, 16)
DROP_WAKE_INK = (132, 86, 22)
DROP_CREST_INK = (198, 132, 32)
DROP_TAG_INK = (146, 110, 44)
WIND_INK = (44, 102, 118)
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
DROP_MIN_M, DROP_FADE_M, DROP_ARM_M, DROP_DASH_M = 0.20, 0.35, 0.56, 0.34
DROP_WAVE_HZ = 1.15
SHADOW_TOP_M = 4.5
SHADOW_R0, SHADOW_R_GAIN = 0.68, 0.08
SHADOW_INK = (34, 78, 86)
WASH_LO_M, WASH_TOP_M, WASH_HZ = 0.06, 1.45, 1.25
WASH_R0, WASH_R1 = 0.66, 1.48
WASH_INK = (88, 168, 186)
QUAD_CHORDS = 4
_CARDINALS = {0: 'N', 90: 'E', 180: 'S', 270: 'W'}
#: Precomputed diagonal quadrant arcs (24..66 deg in each quadrant), cleanly clearing cardinal cross axes.
_QUAD_ARCS = tuple(
    ((math.cos(math.radians(base + a0)), math.sin(math.radians(base + a0))),
     (math.cos(math.radians(base + a1)), math.sin(math.radians(base + a1))))
    for base in (24.0, 114.0, 204.0, 294.0)
    for k in range(QUAD_CHORDS)
    for a0, a1 in ((42.0 * k / QUAD_CHORDS, 42.0 * (k + 1) / QUAD_CHORDS),)
)

#: Deterministic 3D airflow/speed seed points in [0, 1)^3 (golden-ratio Halton sequence, 36 particles).
_SEEDS = tuple(
    (((k * 0.61803398875) % 1.0),
     ((k * 0.32471795724 + 0.17) % 1.0),
     ((k * 0.22074408460 + 0.41) % 1.0))
    for k in range(1, 37)
)


def _pack(rgb):
    return (int(rgb[0]) << 16) | (int(rgb[1]) << 8) | int(rgb[2])


def _put_tag(overlay, taken, row, col, text, packed, width, *, height):
    """Place ASCII `text` into `overlay` at `(row, col)` if wholly inside frame and clear of `taken`."""
    if not (0 <= row < height and 0 <= col and col + len(text) <= width):
        return
    if any((row, col + i) in taken or (row, col + i) in overlay for i in range(len(text))):
        return
    for i, ch in enumerate(text):
        overlay[(row, col + i)] = (ord(ch), packed)


def _smooth(u: float) -> float:
    c = max(0.0, min(1.0, u))
    return c * c * (3.0 - 2.0 * c)


def _mix_rgb(a: tuple, b: tuple, u: float, gain: float) -> tuple:
    k = max(0.0, min(1.0, u))
    return tuple(max(14, min(255, int((x + (y - x) * k) * gain))) for x, y in zip(a, b))


def drop_line(at, m, cam, centre, width, height, taken=(), *, clock=0.0):
    """Subdued amber vertical normal and floor cross with a sub-pixel-locked traveling wave
    partitioned strictly across the canonical cross dots (zero wobble, zero wrap snap)."""
    from coaxial.model.blocks import numpy as np
    x, y, z = float(at[0]), float(at[1]), float(at[2])
    if y <= DROP_MIN_M:
        return [], {}
    t = float(clock)
    h_gain = 0.38 + 0.62 * _smooth((y - DROP_MIN_M) / DROP_FADE_M)
    top_y = max(0.10, y - 0.14)
    r_arm = DROP_ARM_M
    inter = (x, 0.01, z)
    tips = (
        (x, top_y, z),
        (x + r_arm, 0.01, z), (x - r_arm, 0.01, z),
        (x, 0.01, z + r_arm), (x, 0.01, z - r_arm),
    )
    segs = [pt for tip in tips for pt in (inter, tip)]
    ys, xs, _w, which = scenery.strokes(np.asarray(segs, float), m, cam, centre)
    if not len(ys):
        return [], {}
    sx, sy, sw = project(np.array([inter, *tips], float), m, cam, centre)
    ix, iy = float(sx[0]), float(sy[0])
    dx = sx[1:] - ix
    dy = sy[1:] - iy
    len2 = np.maximum(1.0, dx * dx + dy * dy)
    valid_seg = (sw[0] > 0.0) & (sw[1:] > 0.0)
    u = np.where(
        valid_seg[which],
        np.clip(((xs - ix) * dx[which] + (ys - iy) * dy[which]) / len2[which], 0.0, 1.0),
        -1.0,
    )
    # World-space ground-anchored dashing on the vertical normal (which == 0) never snaps with height.
    keep = (which != 0) | (u < 0.06) | (((u * top_y) % DROP_DASH_M) < 0.50 * DROP_DASH_M)
    ys, xs, u = ys[keep], xs[keep], u[keep]
    if not len(ys):
        return [], {}

    s = (t * DROP_WAVE_HZ) % 1.0
    pos = -0.14 + 1.38 * s
    env = round(_smooth(s / 0.18) * _smooth((1.0 - s) / 0.28) * 16.0) / 16.0
    shimmer = round((0.95 + 0.05 * math.sin(t * 14.0 + 1.1 * math.sin(t * 4.7))) * h_gain * 16.0) / 16.0

    # Strictly disjoint dot partition over the canonical stroke mask: zero off-base wobble or double-blend.
    in_crest = (u >= 0.0) & (u >= pos - 0.08) & (u <= pos + 0.06)
    in_wake = (~in_crest) & (u >= 0.0) & (u >= pos - 0.28) & (u < pos - 0.08)
    in_base = (~in_crest) & (~in_wake)
    h_px, w_px = int(cam['height']), int(cam['width'])
    base_d = np.zeros((h_px, w_px), bool)
    wake_d = np.zeros((h_px, w_px), bool)
    crest_d = np.zeros((h_px, w_px), bool)
    if in_base.any():
        base_d[ys[in_base], xs[in_base]] = True
    if in_wake.any():
        wake_d[ys[in_wake], xs[in_wake]] = True
    if in_crest.any():
        crest_d[ys[in_crest], xs[in_crest]] = True
    # Enforce strict pixel-level priority (crest > wake > base) at shared segment intersection dots.
    wake_d &= ~crest_d
    base_d &= ~(crest_d | wake_d)

    base_ink = _mix_rgb(DROP_INK, DROP_INK, 0.0, shimmer)
    wake_ink = _mix_rgb(DROP_INK, DROP_WAKE_INK, env, shimmer)
    crest_ink = _mix_rgb(DROP_INK, DROP_CREST_INK, env, shimmer)
    props = [(base_d, base_ink, BLEND), (wake_d, wake_ink, BLEND), (crest_d, crest_ink, BLEND)]

    tag_ink = tuple(max(20, min(255, int(c * shimmer))) for c in DROP_TAG_INK)
    overlay = {}
    if sw[0] > 0.0:
        r_tag = int(iy // DOTS_Y)
        c_tag = int(ix // DOTS_X) + 2
        _put_tag(overlay, taken, r_tag, c_tag, '%.1fM' % y, _pack(tag_ink), width, height=height)
    return props, overlay


def wind_streaks(wind, clock, centre, reach, m, cam, vel=None, *, course=False):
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
    out: list = [(dots, HORIZON_INK)]
    if mist.any():
        out.append((mist, HORIZON_MIST_INK))
    return out


def _quad_arc_segs(x: float, z: float, rad: float) -> list:
    """Curved diagonal quadrant arcs at radius `rad`, cleanly avoiding all four cardinal cross axes."""
    segs = []
    for (ca, sa), (cb, sb) in _QUAD_ARCS:
        segs.extend(((x + rad * ca, 0.01, z + rad * sa), (x + rad * cb, 0.01, z + rad * sb)))
    return segs


def ground_effect(at, m, cam, centre, clock=0.0):
    """Altitude-coupled diagonal contact bracket arcs and smooth low-hover rotor downwash ripples."""
    from coaxial.model.blocks import numpy as np
    x, y, z = float(at[0]), float(at[1]), float(at[2])
    if y < -0.4 or y > SHADOW_TOP_M:
        return []
    out = []
    # Soft altitude-fading diagonal quadrant footprint arcs outside the cross tips (zero cross clash).
    h_pos = max(0.0, y)
    prox = max(0.0, 1.0 - h_pos / SHADOW_TOP_M) ** 1.3
    r_sh = SHADOW_R0 + SHADOW_R_GAIN * min(h_pos, 2.5)
    ys, xs, _w, _which = scenery.strokes(np.asarray(_quad_arc_segs(x, z, r_sh), float), m, cam, centre)
    if len(ys):
        dots = np.zeros((cam['height'], cam['width']), bool)
        dots[ys, xs] = True
        gain = round((0.35 + 0.65 * prox) * 16.0) / 16.0
        ink = tuple(max(12, min(255, int(c * gain))) for c in SHADOW_INK)
        out.append((dots, ink, BLEND))
    # Smoothly expanding diagonal downwash arcs while hovering/skimming low over the pad.
    if WASH_LO_M <= y <= WASH_TOP_M:
        g_prox = max(0.0, 1.0 - (y - WASH_LO_M) / (WASH_TOP_M - WASH_LO_M)) ** 1.4
        t = float(clock)
        for ring_i in (0, 1):
            phase = (t * WASH_HZ + ring_i * 0.5) % 1.0
            fade = round(g_prox * _smooth(phase / 0.18) * ((1.0 - phase) ** 1.35) * 16.0) / 16.0
            if fade <= 0.07:
                continue
            rad = WASH_R0 + (WASH_R1 - WASH_R0) * phase
            wys, wxs, _ww, _wwh = scenery.strokes(np.asarray(_quad_arc_segs(x, z, rad), float), m, cam, centre)
            if len(wys):
                wdots = np.zeros((cam['height'], cam['width']), bool)
                wdots[wys, wxs] = True
                wink = tuple(max(14, min(255, int(c * fade))) for c in WASH_INK)
                out.append((wdots, wink, BLEND))
    return out


def compass_mid(width: int, taken, rows_chk: tuple):
    """Shared viewport-center horizontal anchor for the sliding compass tape, yielding only on collision."""
    half = COMPASS_SPAN // 2
    right_lim = min((c for r, c in taken if r in rows_chk and c >= 20), default=width) - 2
    left_lim = 12 if width >= 72 else 2
    if right_lim - left_lim + 1 < COMPASS_SPAN:
        return None
    return max(left_lim + half, min(right_lim - half, width // 2))


def compass_tape(at, m, width, height, gate=None, field=None, taken=(), *, row: int = 0):
    """Centered sliding heading compass tape on `row` with lubber and next-gate bearing caret on `row + 1`."""
    if width < COMPASS_MIN_W or height < COMPASS_MIN_H or row < 0 or row + 1 >= height:
        return {}
    fx, fz = -float(m[6]), -float(m[8])
    if math.hypot(fx, fz) < 1e-6:
        return {}
    half = COMPASS_SPAN // 2
    mid = compass_mid(width, taken, (row, row + 1))
    if mid is None:
        return {}
    c0 = mid - half
    if any((row, c) in taken for c in range(c0, c0 + COMPASS_SPAN)):
        return {}
    cam_hdg = math.degrees(math.atan2(fx, fz)) % 360.0
    p_scale, p_card, p_lub = _pack(COMPASS_INK), _pack(COMPASS_CARD_INK), _pack(COMPASS_LUBBER_INK)
    overlay = {(row, c0): (ord('\u2576'), p_scale), (row, c0 + COMPASS_SPAN - 1): (ord('\u2574'), p_scale)}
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
            overlay[(row, c0 + k)] = (ord(_CARDINALS[tick]), p_card)
            occupied.add(k)
        elif tick % 30 == 0 and k + 1 < COMPASS_SPAN - 1 and (k + 1) not in occupied:
            lbl = '%02d' % (tick // 10)
            overlay[(row, c0 + k)] = (ord(lbl[0]), p_scale)
            overlay[(row, c0 + k + 1)] = (ord(lbl[1]), p_scale)
            occupied.update((k, k + 1))
        else:
            overlay[(row, c0 + k)] = (ord('\u00b7'), p_scale)
            occupied.add(k)
    lub_at = (row + 1, mid)
    if lub_at not in taken:
        overlay[lub_at] = (ord('\u25b4'), p_lub)
    if gate is not None:
        f = field or grounds
        gates: list | tuple = getattr(f, 'GATES', None) or ()
        if 0 <= gate < len(gates) and len(gates[gate]) >= 3:
            gx, gz = float(gates[gate][0]), float(gates[gate][2])
            g_hdg = math.degrees(math.atan2(gx - float(at[0]), gz - float(at[2]))) % 360.0
            diff = (g_hdg - cam_hdg + 180.0) % 360.0 - 180.0
            gk = int(round(half + diff / COMPASS_DEG_CELL))
            p_gate = _pack(RETICLE_INK)
            if gk < 1:
                pos, ch = (row + 1, c0), '\u25c2'
            elif gk > COMPASS_SPAN - 2:
                pos, ch = (row + 1, c0 + COMPASS_SPAN - 1), '\u25b8'
            elif c0 + gk == mid:
                pos, ch = (row + 1, mid), '\u25c6'
            else:
                pos, ch = (row + 1, c0 + gk), '\u25be'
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
        draw_lines(fpm, (px - 5.0, px + 2.0, px), (py, py, py - 4.0),
                   (px - 2.0, px + 5.0, px), (py, py, py - 2.0))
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
            r0, r1 = rad, rad + 5.0
            draw_lines(ticks, (cx_d - r0 * c_r, cx_d + r0 * c_r), (cy_d - r0 * s_r, cy_d + r0 * s_r),
                       (cx_d - r1 * c_r, cx_d + r1 * c_r), (cy_d - r1 * s_r, cy_d + r1 * s_r))
            if ticks.any():
                out.append((ticks, BANK_INK, BLEND))
    return out


def gate_reticle(gate, at, field, m, cam, centre, width, *, height, taken=(), vel=None):
    """Tactical glowing corner brackets, alignment lock pips, and `G## ##M #.#S` range/ETA tag."""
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
    tag, locked = avionics_retro.gate_lock_info(gate, at, vel, gx, gy, gz)
    arm = max(3.0, min(7.0, 0.22 * min(x1 - x0, y1 - y0)))
    dots = np.zeros((h_px, w_px), bool)
    ax_l = [x0, x0, x1, x1, x0, x0, x1, x1]
    ay_l = [y0, y0, y0, y0, y1, y1, y1, y1]
    bx_l = [x0 + arm, x0, x1 - arm, x1, x0 + arm, x0, x1 - arm, x1]
    by_l = [y0, y0 + arm, y0, y0 + arm, y1, y1 - arm, y1, y1 - arm]
    if locked:
        mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        ax_l.extend((mx - 2.0, mx - 2.0, x0, x1))
        ay_l.extend((y0, y1, my - 1.0, my - 1.0))
        bx_l.extend((mx + 2.0, mx + 2.0, x0, x1))
        by_l.extend((y0, y1, my + 1.0, my + 1.0))
    draw_lines(dots, ax_l, ay_l, bx_l, by_l)
    overlay = {}
    r_tag = max(0, int(y0 // DOTS_Y) - 1)
    c_tag = max(1, int(x0 // DOTS_X))
    ink = avionics_retro.LOCK_INK if locked else RETICLE_INK
    _put_tag(overlay, taken, r_tag, c_tag, tag, _pack(ink), width, height=height)
    return ([(dots, ink, True)] if dots.any() else []), overlay


def overlays(pose, m, cam, centre, width, height, reach, *, gate=None, field=None, wind=None, clock=0.0, inset=None):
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
    c_mid = compass_mid(width, taken, (1, 2))
    c_row = 1 if (c_mid is not None and any((0, c) in taken for c in range(c_mid - 4, c_mid + 5))) else 0
    c_over = compass_tape(at, m, width, height, gate=gate, field=field, taken=taken, row=c_row)
    taken |= set(c_over)
    d_props, d_over = drop_line(at, m, cam, centre, width, height, taken, clock=clock)
    taken |= set(d_over)
    g_props, g_over = gate_reticle(gate, at, field, m, cam, centre, width, height=height, taken=taken, vel=vel)
    taken |= set(g_over)
    p_over = avionics_retro.gate_pass_banner(gate, width, height, clock=clock, taken=taken)
    taken |= set(p_over)
    t_over = avionics_retro.terrain_warning(pose, width, height, gate=gate, clock=clock, taken=taken)
    taken |= set(t_over)
    a_over = avionics.hud_overlays(pose, width, height, gate=gate, clock=clock, taken=taken)
    h_props = flight_hud(pose, m, cam, centre, gate=gate)
    front_props = d_props + g_props + h_props
    merged = {**a_over, **t_over, **p_over, **c_over, **d_over, **g_over, **(inset or {})}
    return back_props, front_props, (merged or None)
