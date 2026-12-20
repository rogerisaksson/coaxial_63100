"""Marks of a craft over the ground: its drop line, wind, horizon haze, footprint and downwash.

Each returns `props` for `coaxial.graphics.lit.braille`, the drop line its height's tag too.
"""
import math

from coaxial.graphics import scenery
from coaxial.graphics.lit import BLEND, project
from coaxial.graphics.raster import DOTS_X, DOTS_Y

#: Nostromo tactical overlay inks (RGB): deep amber base, copper wake, wave crest, subtle airflow.
DROP_INK = (78, 52, 16)
DROP_WAKE_INK = (132, 86, 22)
DROP_CREST_INK = (198, 132, 32)
DROP_TAG_INK = (146, 110, 44)
WIND_INK = (44, 102, 118)
HORIZON_INK = (26, 62, 70)
HORIZON_MIST_INK = (16, 40, 48)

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


def pack_rgb(rgb):
    return (int(rgb[0]) << 16) | (int(rgb[1]) << 8) | int(rgb[2])


def put_tag(overlay, taken, row, col, text, packed, width, *, height):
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
        put_tag(overlay, taken, r_tag, c_tag, '%.1fM' % y, pack_rgb(tag_ink), width, height=height)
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
