"""The quad's camera's picture: its world from the gimbal's lens, dots over its sky and ground.

    body = onboard.picture(eye, aim, gate, line_)        # for `inset.docked`

What the page's own view draws (`scenery`: the ground's grid, what stands, the course's gates and
its line) from the lens at `eye`, looking where the gimbal's `aim` (pan, tilt, roll) has it: the
horizon a row, level or leant as the sight is rolled. An edge fades into its cell's air as it
goes off, not into black; a grid's lines end where they would close to a band (APART).
"""
import functools
import math
from typing import Any

from coaxial.graphics import inset, scenery
from coaxial.graphics.engine import fine
from coaxial.graphics.lit import project
from coaxial.graphics.lit_cells import FLOOR_INK
from coaxial.graphics.raster import DOTS_X, DOTS_Y, NOISE
from machine.aircraft import grounds
from tools.cores import raster_retro as c_retro

#: The picture, cells; the lens' field across it, degrees; how far off an edge is drawn in its
#: full ink, m - `scenery.FAR_SIZE` of it four times as far, and no further.
WIDE, HIGH, FIELD_DEG, FULL_M = 36, 12, 84.0, 12.0

#: A row's air: the sky from the horizon to overhead, the ground from the horizon to underfoot.
SKY, GROUND = ((16, 40, 54), (4, 10, 20)), ((10, 26, 30), (2, 6, 8))

#: A grid's lines are drawn as far as they stand this many dots apart, seen from the lens'
#: height: further they close to a band under the horizon.
APART = 3.0
#: The far ground the horizon is told by stands this far either side of the sight, rad; a cell's air is kept by the sight's
#: pitch and roll in steps of this, rad, so many a rad.
HORIZON_RAD, AIR_STEP_RAD, AIR_STEPS = 0.3, 0.005, 200.0

#: The streaks: the speed they start at and how far on it they are whole, m/s; the box about the eye they stand in, across
#: and up, m; one's length, at rest, for each m/s and the most; the most of them and their number's curve; their ink, at
#: the least and what speed adds.
STREAK_FROM_MS, STREAK_SPAN_MS, BOX_M, BOX_UP_M = 1.6, 7.4, 7.2, 4.8
STREAK_M, STREAK_S, STREAK_MOST_M, STREAKS_MOST, STREAKS_POW = 0.50, 0.120, 1.75, 20, 1.15
STREAK_INK, STREAK_INK_MORE = 0.05, 0.42
#: Pure airspeed radial streak tint and 30 deterministic 3D world-wrapped particle seeds for the gimbal.
SPEED_INK = (92, 148, 164)
_SPEED_SEEDS = tuple(
    (((k * 0.61803398875) % 1.0),
     ((k * 0.32471795724 + 0.23) % 1.0),
     ((k * 0.22074408460 + 0.59) % 1.0))
    for k in range(1, 31)
)


@functools.lru_cache(maxsize=None)
def lens():
    """The lens as the engine's camera, at the dots' resolution: FIELD_DEG across the picture,
    its framed point FULL_M along the sight."""
    return fine({'scale': WIDE / (2.0 * math.tan(math.radians(FIELD_DEG) / 2.0)),
                 'cx': WIDE / 2.0, 'cy': HIGH / 2.0, 'distance': FULL_M, 'width': WIDE,
                 'height': HIGH, 'reach': FULL_M})


def air(tilt, roll=0.0):
    """(HIGH, WIDE, 3): each cell's ground with the sight `tilt` rad over the horizon and
    rolled `roll` - the sky, darker overhead, over the ground, darker underfoot; a cell the
    horizon crosses both, by their shares of it. The horizon is where the lens has the far
    ground either side of its sight."""
    from coaxial.model.blocks import numpy as np
    m, centre = sight((0.0, 0.0, 0.0), (0.0, tilt, roll))
    sx, sy, _w = project([(1e4 * math.sin(a), 0.0, 1e4 * math.cos(a)) for a in (-HORIZON_RAD, HORIZON_RAD)],
                         m, lens(), centre)
    cols = (np.arange(WIDE) + 0.5) * DOTS_X
    dx = sx[1] - sx[0]
    if abs(dx) < 1e-6:
        dx = 1e-6 if dx >= 0.0 else -1e-6
    horizon = (sy[0] + (sy[1] - sy[0]) / dx * (cols - sx[0]))[None, :]
    top = (np.arange(HIGH) * float(DOTS_Y))[:, None]
    over = np.clip((horizon - top) / DOTS_Y, 0.0, 1.0)[..., None]
    off = (top + DOTS_Y / 2.0 - horizon) / (HIGH * DOTS_Y)
    tones = [np.asarray(near, float)
             + (np.asarray(far, float) - near) * np.clip(way, 0.0, 1.0)[..., None]
             for (near, far), way in ((SKY, -off), (GROUND, off))]
    return tones[0] * over + tones[1] * (1.0 - over)


def sight(eye, aim):
    """(m, centre): the engine's view of the lens at `eye`, m, looking as `aim` has it (pan, rad
    about up from z toward x; tilt, rad over the horizon; roll, rad, leant to the side a
    growing pan looks to - none where `aim` is two), and the point `lens` frames."""
    from coaxial.model.blocks import numpy as np
    pan, tilt = float(aim[0]), float(aim[1])
    cp_y, sp_y = math.cos(pan), math.sin(pan)
    cp_t, sp_t = math.cos(tilt), math.sin(tilt)
    # Closed-form equivalent of `turn_about('x', -tilt) @ turn_about('y', -(pan + pi))`.
    r00, r01, r02 = -cp_y, 0.0, sp_y
    r10, r11, r12 = -sp_t * sp_y, cp_t, -sp_t * cp_y
    r20, r21, r22 = -cp_t * sp_y, -sp_t, -cp_t * cp_y
    if len(aim) > 2 and aim[2]:
        c, s = math.cos(float(aim[2])), math.sin(float(aim[2]))
        m = (c * r00 - s * r10, c * r01 - s * r11, c * r02 - s * r12,
             s * r00 + c * r10, s * r01 + c * r11, s * r02 + c * r12,
             r20, r21, r22)
    else:
        m = (r00, r01, r02, r10, r11, r12, r20, r21, r22)
    d = lens()['distance']
    return m, np.array((float(eye[0]) - d * r20, float(eye[1]) - d * r21, float(eye[2]) - d * r22), float)


@functools.lru_cache(maxsize=64)
def scene_cached(gate, has_line, ways, field):
    from coaxial.model.blocks import numpy as np
    (floor, pitch), (ends, inks) = scenery.grid(), scenery.edges_cached(gate, has_line, ways, field)
    palette = np.asarray(list(scenery.INKS.values()) + [FLOOR_INK], float)
    all_inks = np.concatenate([np.full(len(pitch), len(palette) - 1), inks])
    return np.vstack([floor, ends]), pitch, all_inks, palette


def _speed_streaks(eye, vel, m, cam, centre):
    """Nonlinear pure-airspeed 3D radial streaks (no ambient wind): silent at hover/creep, crisp at speed."""
    if vel is None:
        return None, None
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    speed = math.hypot(vx, vy, vz)
    if speed < STREAK_FROM_MS:
        return None, None
    from coaxial.model.blocks import numpy as np
    u = min(1.0, (speed - STREAK_FROM_MS) / STREAK_SPAN_MS)
    intensity = u ** 1.50
    ex, ey, ez = float(eye[0]), float(eye[1]), float(eye[2])
    box, box_y = BOX_M, BOX_UP_M
    half = 0.5 * box
    y_lo = max(0.25, ey - 0.5 * box_y)
    length = min(STREAK_MOST_M, STREAK_M + STREAK_S * speed)
    dx, dy, dz = -vx / speed * length, -vy / speed * length, -vz / speed * length
    count = max(4, min(STREAKS_MOST, int(round(4 + 16 * (u ** STREAKS_POW)))))
    segs = []
    for su, sv, sw in _SPEED_SEEDS[:count]:
        px = ex + ((su * box - ex) % box) - half
        py = y_lo + ((sv * box_y - y_lo) % box_y)
        pz = ez + ((sw * box - ez) % box) - half
        segs.extend(((px, py, pz), (px + dx, py + dy, pz + dz)))
    ys, xs, _w, _which = scenery.strokes(np.asarray(segs, float), m, cam, centre)
    if not len(ys):
        return None, None
    return ys, xs, STREAK_INK + STREAK_INK_MORE * intensity


#: Optical nose-camera OSD crosshair ink (subdued Nostromo lens cyan-ash, yields to scenery).
OSD_INK = (78, 146, 156)
OSD_MIX = 0.70
#: Gimbal camera-shutter motion blur constants (nonlinear onset, exposure cap, slices, decay).
BLUR_LIN_LO, BLUR_LIN_SPAN = 2.2, 9.5
BLUR_ANG_LO, BLUR_ANG_SPAN = 0.55, 2.8
BLUR_SHUTTER_FRAC, BLUR_SLICES, BLUR_DECAY = 0.72, 3, 1.90
BLUR_MAX_M, BLUR_MAX_RAD = 0.55, 0.18
BLUR_CUT_M, BLUR_CUT_RAD, BLUR_DT_MAX = 6.0, 1.1, 0.20
#: ... the shortest time between two sights it is told by, s, the least of it drawn, and the frame a speed alone is told
#: over, s; a slice's ink; the share of its dots drawn, of the farthest and what nearness adds, and the most; how fast a
#: cell takes the ink laid on it, and the most it takes.
BLUR_DT_MIN, BLUR_FROM, FRAME_S, BLUR_INK = 0.004, 0.02, 0.033, 0.68
BLUR_FAR, BLUR_NEAR, BLUR_MOST, BLUR_TAKE, BLUR_TAKE_MOST = 0.45, 0.55, 0.92, 1.45, 0.82
#: The noise: its moves a second, and how far one move and one slice shift it, dots; a glitch's seed at the clock's start.
NOISE_HZ, NOISE_STEP, NOISE_SLICE, GLITCH_SEED = 30.0, 13, 19, 17
#: The bank's notches: the farthest they go, dots, and the bank that takes them there, rad.
BANK_DOTS, BANK_RAD = 14, 0.7
#: The radio's stress: the load it starts at, how far on it is whole, g, and the most of it; the height it starts under,
#: and the one it is cut at by the ground, m, over the span it grows, m, and the most; past the rated current, flat; the
#: least that breaks the picture.
RF_FROM_G, RF_SPAN_G, RF_MOST_G = 3.2, 2.6, 0.88
RF_LOW_M, RF_GROUND_M, RF_LOW_SPAN_M, RF_MOST_LOW, RF_OVER, RF_SHOWN = 1.6, 0.08, 1.5, 0.62, 0.28, 0.04

_GIMBAL_PREV: dict[str, Any] = {'state': None, 'bn64': None}


def _bn64(np):
    bn = _GIMBAL_PREV['bn64']
    if bn is None:
        bn = _GIMBAL_PREV['bn64'] = np.asarray(NOISE, float) * (1.0 / 4096.0)
    return bn


def reset_blur():
    """Clear stored prior gimbal camera pose (call on flight reset or mode cut)."""
    _GIMBAL_PREV['state'] = None


def _smoothstep(u: float) -> float:
    c = max(0.0, min(1.0, u))
    return c * c * (3.0 - 2.0 * c)


def _ang_delta(a: float, b: float) -> float:
    return (a - b + math.pi) % math.tau - math.pi


#: No shutter: what `_blur_shutter` answers where nothing is blurred.
_SHARP = (0.0, None, None)


def _by_speed(eye, aim, vel):
    """`_blur_shutter` with no clock: the craft's velocity `vel` over a frame's time."""
    if vel is None:
        return _SHARP
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    spd = math.hypot(vx, vy, vz)
    if spd <= BLUR_LIN_LO:
        return _SHARP
    gain = _smoothstep((spd - BLUR_LIN_LO) / BLUR_LIN_SPAN)
    step = min(BLUR_MAX_M, spd * FRAME_S * BLUR_SHUTTER_FRAC)
    inv = step / spd
    return gain, (eye[0] - vx * inv, eye[1] - vy * inv, eye[2] - vz * inv), aim


def _blur_shutter(eye, aim, field, vel, clock):
    """`(shutter_gain, eye_back, aim_back)` for true 3D gimbal shutter blur, or `(0.0, None, None)`."""
    ex, ey, ez = float(eye[0]), float(eye[1]), float(eye[2])
    a0, a1 = float(aim[0]), float(aim[1])
    a2 = float(aim[2]) if len(aim) > 2 else 0.0
    cur_eye, cur_aim = (ex, ey, ez), (a0, a1, a2)
    if clock is None:
        return _by_speed(cur_eye, cur_aim, vel)
    t = float(clock)
    prev = _GIMBAL_PREV['state']
    _GIMBAL_PREV['state'] = (t, cur_eye, cur_aim, field)
    if prev is None or prev[3] is not field or not BLUR_DT_MIN < t - prev[0] <= BLUR_DT_MAX:
        return _SHARP
    t0, pe, pa, _field = prev
    dt = t - t0
    dx, dy, dz = ex - pe[0], ey - pe[1], ez - pe[2]
    dist = math.hypot(dx, dy, dz)
    dp, dl, dr = _ang_delta(a0, pa[0]), _ang_delta(a1, pa[1]), _ang_delta(a2, pa[2])
    ang = math.hypot(dp, dl, dr)
    if not (dist <= BLUR_CUT_M and ang <= BLUR_CUT_RAD):
        return _SHARP
    u_lin = (dist / dt - BLUR_LIN_LO) / BLUR_LIN_SPAN
    u_ang = (ang / dt - BLUR_ANG_LO) / BLUR_ANG_SPAN
    gain = _smoothstep(max(u_lin, u_ang))
    if not gain > BLUR_FROM:
        return _SHARP
    k_lin = min(BLUR_SHUTTER_FRAC, BLUR_MAX_M / max(dist, 1e-9))
    k_ang = min(BLUR_SHUTTER_FRAC, BLUR_MAX_RAD / max(ang, 1e-9))
    return (gain, (ex - dx * k_lin, ey - dy * k_lin, ez - dz * k_lin),
            (a0 - dp * k_ang, a1 - dl * k_ang, a2 - dr * k_ang))


def _blended(ink, ground, sharp_cells, gathered):
    """The blur's light `gathered` (its weight, its red, green and blue, a cell each) over the `ground` into `ink`, in the
    cells none of the scenery stands sharp in; whether any took it."""
    from coaxial.model.blocks import numpy as np
    acc_w2, *acc = (a.reshape(HIGH, WIDE) for a in gathered)
    has_b = (acc_w2 > 0.0) & (~sharp_cells)
    if not has_b.any():
        return False
    inv_w = 1.0 / acc_w2[has_b]
    mean_rgb = np.column_stack(tuple(a[has_b] * inv_w for a in acc))
    blend = np.rint(np.clip(1.0 - np.exp(-BLUR_TAKE * acc_w2[has_b]), 0.0, BLUR_TAKE_MOST) * 16.0) * (1.0 / 16.0)
    ink[has_b] = ground[has_b] + (mean_rgb - ground[has_b]) * blend[:, None]
    return True


def _apply_gimbal_blur(dots, ink, ground, sharp_cells, all_ends, inks, palette, *, reach,
                       eye, aim, eye_back, aim_back, gain, clock):
    """Stochastic blue-noise CRT phosphor optical-flow blur behind sharp gimbal scenery."""
    from coaxial.model.blocks import numpy as np
    cam = lens()
    ex, ey, ez = float(eye[0]), float(eye[1]), float(eye[2])
    a0, a1 = float(aim[0]), float(aim[1])
    a2 = float(aim[2]) if len(aim) > 2 else 0.0
    dex, dey, dez = eye_back[0] - ex, eye_back[1] - ey, eye_back[2] - ez
    da0, da1, da2 = aim_back[0] - a0, aim_back[1] - a1, aim_back[2] - a2
    phase = int((float(clock) if clock is not None else 0.0) * NOISE_HZ) * NOISE_STEP
    n_cells = HIGH * WIDE
    acc_w = np.zeros(n_cells, float)
    acc_r = np.zeros(n_cells, float)
    acc_g = np.zeros(n_cells, float)
    acc_b = np.zeros(n_cells, float)
    blur_dots = np.zeros_like(dots)
    bn = _bn64(np)
    far_size, far_ink = scenery.FAR_SIZE, scenery.FAR_INK
    inv_span = 1.0 / (1.0 - far_size)
    inv_far_ink = 1.0 - far_ink
    cam_dist = cam['distance']
    pal_r, pal_g, pal_b = palette[:, 0], palette[:, 1], palette[:, 2]
    for k in range(1, BLUR_SLICES + 1):
        frac = k / float(BLUR_SLICES)
        mk, ck = sight((ex + frac * dex, ey + frac * dey, ez + frac * dez),
                       (a0 + frac * da0, a1 + frac * da1, a2 + frac * da2))
        bys, bxs, bw, bwh = scenery.strokes(all_ends, mk, cam, ck)
        if not len(bys):
            continue
        size = bw * cam_dist
        vis = (size >= far_size) & (bw * reach[bwh] >= 1.0)
        if not vis.any():
            continue
        bys, bxs, bwh, size = bys[vis], bxs[vis], bwh[vis], size[vis]
        br, bc = bys // DOTS_Y, bxs // DOTS_X
        free_m = ~sharp_cells[br, bc]
        if not free_m.any():
            continue
        bys, bxs, bwh, size, br, bc = bys[free_m], bxs[free_m], bwh[free_m], size[free_m], br[free_m], bc[free_m]
        t_sz = (size - far_size) * inv_span
        bsh = far_ink + inv_far_ink * np.minimum(1.0, np.maximum(0.0, t_sz))
        decay = gain * math.exp(-BLUR_DECAY * frac) * BLUR_INK
        prob = np.minimum(BLUR_MOST, decay * (BLUR_FAR + BLUR_NEAR * bsh))
        keep = prob > bn[bys & 63, (bxs + k * NOISE_SLICE + phase) & 63]
        if not keep.any():
            continue
        ky, kx, kwh, ksh, kr, kc = bys[keep], bxs[keep], bwh[keep], bsh[keep], br[keep], bc[keep]
        blur_dots[ky, kx] = True
        flat = kr * WIDE + kc
        w_slice = decay * ksh
        ki = inks[kwh]
        acc_w += np.bincount(flat, weights=w_slice, minlength=n_cells)
        acc_r += np.bincount(flat, weights=pal_r[ki] * w_slice, minlength=n_cells)
        acc_g += np.bincount(flat, weights=pal_g[ki] * w_slice, minlength=n_cells)
        acc_b += np.bincount(flat, weights=pal_b[ki] * w_slice, minlength=n_cells)
    if _blended(ink, ground, sharp_cells, (acc_w, acc_r, acc_g, acc_b)):
        dots |= blur_dots


def _apply_osd(dots, ink, ground, sharp_cells, roll: float):
    """Paint open optical crosshair, Esper corner framing ticks, and bank notches in free cells."""
    h_px, w_px = HIGH * DOTS_Y, WIDE * DOTS_X
    cx, cy = w_px // 2, h_px // 2
    dy = max(-BANK_DOTS, min(BANK_DOTS, int(round(math.tan(max(-BANK_RAD, min(BANK_RAD, roll))) * 10.0))))
    pts = (
        (cx - 5, cy), (cx - 4, cy), (cx + 3, cy), (cx + 4, cy),
        (cx, cy - 4), (cx, cy - 3), (cx, cy + 2), (cx, cy + 3),
        (1, cy - dy), (2, cy - dy), (w_px - 3, cy + dy), (w_px - 2, cy + dy),
        # Subtle optical framing ticks in all four corners of the ESPER/nose gimbal lens.
        (2, 2), (3, 2), (2, 3), (w_px - 3, 2), (w_px - 4, 2), (w_px - 3, 3),
        (2, h_px - 3), (3, h_px - 3), (2, h_px - 4),
        (w_px - 3, h_px - 3), (w_px - 4, h_px - 3), (w_px - 3, h_px - 4),
    )
    for px, py in pts:
        if 0 <= px < w_px and 0 <= py < h_px:
            r, c = py // DOTS_Y, px // DOTS_X
            if not sharp_cells[r, c]:
                dots[py, px] = True
                g = ground[r, c]
                ink[r, c] = (g[0] + (OSD_INK[0] - g[0]) * OSD_MIX,
                             g[1] + (OSD_INK[1] - g[1]) * OSD_MIX,
                             g[2] + (OSD_INK[2] - g[2]) * OSD_MIX)


@functools.lru_cache(maxsize=64)
def _air_ground_q(qt: int, qr: int):
    return (air(qt * AIR_STEP_RAD, qr * AIR_STEP_RAD).astype(int) & 0xFC).astype(float)


def rf_level(pose, over: bool = False) -> float:
    """RF-multipath / high-G gimbal interference intensity (`0..1`) from live telemetry."""
    if not pose:
        return 0.0
    vel = pose.get('vel')
    spd = math.hypot(float(vel[0]), float(vel[1]), float(vel[2])) if vel is not None else 0.0
    acc = pose.get('acc')
    if acc is not None:
        g = math.hypot(float(acc[0]), float(acc[1]) + 9.80665, float(acc[2])) / 9.80665  # known(the standard gravity, m/s2)
    else:
        g = abs(float(pose.get('a', 0.0)) + 9.80665) / 9.80665  # known(the standard gravity, m/s2)
    g_rf = max(0.0, min(RF_MOST_G, (g - RF_FROM_G) / RF_SPAN_G)) if g > RF_FROM_G else 0.0
    at = pose.get('at')
    h_raw = pose.get('h')
    h = float(h_raw) if h_raw is not None else (float(at[1]) if at is not None else 0.0)
    low_rf = max(0.0, min(RF_MOST_LOW, (RF_LOW_M - h) / RF_LOW_SPAN_M)) * min(1.0, spd / 8.0) if (RF_GROUND_M < h < RF_LOW_M and spd > 4.0) else 0.0
    wep_rf = RF_OVER if over else 0.0
    return min(1.0, max(g_rf, low_rf, wep_rf))


def picture(eye, aim, gate=None, line_: object = False, field=grounds, vel=None, clock=None,
            *, rf_stress: float = 0.0):
    """The picture's body (`inset.dotted`) from the lens at `eye` looking as `aim` has it
    (`sight`): the ground's grid and what stands on `field`, with the course's gates where
    `gate` is the one flown to next, its line with `line_`, airspeed streaks, and true
    camera-shutter motion blur when `eye`/`aim` moves fast."""
    from coaxial.model.blocks import numpy as np
    (m, centre), cam = sight(eye, aim), lens()
    roll = aim[2] if len(aim) > 2 else 0.0
    ground = _air_ground_q(int(round(float(aim[1]) * AIR_STEPS)), int(round(float(roll) * AIR_STEPS)))
    ways = line_ if isinstance(line_, tuple) else getattr(line_, 'ways', None)
    if (ways is None or isinstance(ways, tuple)) and scenery.hashable((ways, field)):
        all_ends, pitch, inks, palette = scene_cached(gate, bool(line_), ways, field)
    else:
        (floor, pitch), (ends, raw_inks) = scenery.grid(), scenery.edges(gate, line_, field)
        palette = np.asarray(list(scenery.INKS.values()) + [FLOOR_INK], float)
        all_ends = np.vstack([floor, ends])
        inks = np.concatenate([np.full(len(pitch), len(palette) - 1), raw_inks])
    reach = np.concatenate([np.sqrt(cam['scale'] * max(0.0, float(eye[1])) * pitch / APART),
                            np.full(len(inks) - len(pitch), np.inf)])
    ys, xs, which, share = scenery.drawn(all_ends, m, cam, centre, reach)
    share = np.rint(share * 16.0) * (1.0 / 16.0)
    dots = np.zeros((HIGH * DOTS_Y, WIDE * DOTS_X), bool)
    ink = ground.copy()
    sharp_cells = np.zeros((HIGH, WIDE), bool)
    if len(ys):
        sharp_cells[ys // DOTS_Y, xs // DOTS_X] = True
    # Lay subtle pure-airspeed streaks behind scenery edges so gates and terrain stay crisp.
    sp = _speed_streaks(eye, vel, m, cam, centre)
    if sp[0] is not None:
        sy, sx, gain = sp
        dots[sy, sx] = True
        s_rgb = np.asarray(SPEED_INK, float)
        sr, sc = sy // DOTS_Y, sx // DOTS_X
        ink[sr, sc] = ground[sr, sc] + (s_rgb - ground[sr, sc]) * (round(gain * 16.0) / 16.0)
    # Apply camera-shutter optical-flow motion blur into vacated background cells when moving fast.
    b_gain, eye_back, aim_back = _blur_shutter(eye, aim, field, vel, clock)
    if b_gain > BLUR_FROM and eye_back is not None:
        _apply_gimbal_blur(dots, ink, ground, sharp_cells, all_ends, inks, palette, reach=reach,
                           eye=eye, aim=aim, eye_back=eye_back, aim_back=aim_back, gain=b_gain, clock=clock)
    dots[ys, xs] = True
    rows, cols = ys // DOTS_Y, xs // DOTS_X
    ink[rows, cols] = ground[rows, cols] + (
        palette[inks[which]] - ground[rows, cols]) * share[:, None]
    _apply_osd(dots, ink, ground, sharp_cells, aim[2] if len(aim) > 2 else 0.0)
    if rf_stress > RF_SHOWN:
        seed = int((float(clock) if clock is not None else 0.0) * NOISE_HZ) + GLITCH_SEED
        c_retro.gimbal_rf_glitch(dots, ink, ground, HIGH, WIDE, seed, float(rf_stress))
    return inset.dotted(dots, ink, ground)
