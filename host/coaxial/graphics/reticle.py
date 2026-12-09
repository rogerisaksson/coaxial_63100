"""Nostromo 3D overlays: drop-line, wind streaks, horizon haze, and gate reticle.

Each helper returns `(props, overlay)` compatible with `coaxial.graphics.lit.braille`, drawing
strictly behind foreground meshes (horizon haze, wind filaments, floor drop-line) or as compact
tactical HUD brackets and altitude/range tags that yield to any docked gimbal inset.
"""
import math

from coaxial.graphics import scenery
from coaxial.graphics.callouts import line
from coaxial.graphics.lit import project
from coaxial.graphics.raster import DOTS_X, DOTS_Y
from machine.aircraft import grounds

#: Nostromo tactical overlay inks (RGB).
DROP_INK = (225, 165, 55)
WIND_INK = (54, 112, 118)
HORIZON_INK = (26, 64, 72)
RETICLE_INK = (255, 222, 88)

#: Deterministic 3D dust/wind seed points in [0, 1)^3 (golden-ratio Halton sequence, 32 particles).
_SEEDS = tuple(
    (((k * 0.61803398875) % 1.0),
     ((k * 0.32471795724 + 0.17) % 1.0),
     ((k * 0.22074408460 + 0.41) % 1.0))
    for k in range(1, 33)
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


def drop_line(at, m, cam, centre, width, height, taken=()):
    """Nostromo dashed vertical drop-line from `at` to ground `(x, 0, z)`, floor cross, and altitude tag."""
    from coaxial.model.blocks import numpy as np
    x, y, z = float(at[0]), float(at[1]), float(at[2])
    if y <= 0.28:
        return [], {}
    segs = []
    # Dashed vertical drop-line from just beneath the craft down to the floor plane.
    top_y = max(0.05, y - 0.14)
    n_dash = min(20, max(2, int(top_y / 0.38)))
    step = top_y / n_dash
    for k in range(n_dash):
        y0 = 0.02 + k * step
        y1 = min(top_y, y0 + 0.52 * step)
        segs.extend(((x, y0, z), (x, y1, z)))
    # Ground cross (+) and compact inner diamond on y = 0.01.
    r_c, r_d = 0.34, 0.14
    segs.extend((
        (x - r_c, 0.01, z), (x + r_c, 0.01, z),
        (x, 0.01, z - r_c), (x, 0.01, z + r_c),
        (x - r_d, 0.01, z), (x, 0.01, z + r_d),
        (x, 0.01, z + r_d), (x + r_d, 0.01, z),
        (x + r_d, 0.01, z), (x, 0.01, z - r_d),
        (x, 0.01, z - r_d), (x - r_d, 0.01, z),
    ))
    ends = np.asarray(segs, float)
    ys, xs, _w, _which = scenery.strokes(ends, m, cam, centre)
    dots = np.zeros((cam['height'], cam['width']), bool)
    if len(ys):
        dots[ys, xs] = True
    overlay = {}
    sx, sy, sw = project(np.array([[x, 0.01, z]], float), m, cam, centre)
    if sw[0] > 0.0:
        r_tag = int(sy[0] // DOTS_Y)
        c_tag = int(sx[0] // DOTS_X) + 2
        _put_tag(overlay, taken, r_tag, c_tag, '%.1fM' % y, _pack(DROP_INK), width, height)
    return ([(dots, DROP_INK)] if dots.any() else []), overlay


def wind_streaks(wind, clock, centre, reach, m, cam):
    """3D drifting wind/dust streaks advecting along live `wind` vector around `centre`."""
    if wind is None:
        return []
    from coaxial.model.blocks import numpy as np
    wx, wy, wz = float(wind[0]), float(wind[1]), float(wind[2])
    speed = math.hypot(wx, wy, wz)
    box = max(6.0, 2.8 * float(reach))
    half = 0.5 * box
    cx, cy, cz = float(centre[0]), max(half * 0.45, float(centre[1])), float(centre[2])
    if speed >= 0.25:
        length = min(1.20, max(0.14, 0.19 * speed))
        dx, dy, dz = wx / speed * length, wy / speed * length, wz / speed * length
    else:
        dx, dy, dz = 0.0, -0.08, 0.0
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
    # Brighten streaks subtly with stronger gusts so turbulent wind visibly intensifies.
    gain = min(1.45, 0.72 + 0.15 * speed)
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


def overlays(pose, m, cam, centre, width, height, reach, gate=None, field=None, wind=None, clock=0.0, inset=None):
    """Combined 3D Nostromo world props and overlay dict for `quadcopter.render_craft`."""
    taken = set(inset) if inset else set()
    at = pose['at']
    props = horizon_band(m, cam) + wind_streaks(wind, clock, centre, reach, m, cam)
    d_props, d_over = drop_line(at, m, cam, centre, width, height, taken)
    props += d_props
    taken |= set(d_over)
    g_props, g_over = gate_reticle(gate, at, field, m, cam, centre, width, height, taken)
    props += g_props
    merged = {**d_over, **g_over, **(inset or {})}
    return props, (merged or None)
