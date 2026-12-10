"""The quad's camera's picture: its world from the gimbal's lens, dots over its sky and ground.

    body = onboard.picture(eye, aim, gate, line_)        # for `inset.docked`

What the page's own view draws (`scenery`: the ground's grid, what stands, the course's gates and
its line) from the lens at `eye`, looking where the gimbal's `aim` (pan, tilt, roll) has it: the
horizon a row, level or leant as the sight is rolled. An edge fades into its cell's air as it
goes off, not into black; a grid's lines end where they would close to a band (APART).
"""
import functools
import math

from coaxial.graphics import inset, scenery, shapes
from coaxial.graphics.engine import fine
from coaxial.graphics.lit import FLOOR_INK, project
from coaxial.graphics.raster import DOTS_X, DOTS_Y, NOISE
from machine.aircraft import grounds

#: The picture, cells; the lens' field across it, degrees; how far off an edge is drawn in its
#: full ink, m - `scenery.FAR_SIZE` of it four times as far, and no further.
WIDE, HIGH, FIELD_DEG, FULL_M = 36, 12, 84.0, 12.0

#: A row's air: the sky from the horizon to overhead, the ground from the horizon to underfoot.
SKY, GROUND = ((16, 40, 54), (4, 10, 20)), ((10, 26, 30), (2, 6, 8))

#: A grid's lines are drawn as far as they stand this many dots apart, seen from the lens'
#: height: further they close to a band under the horizon.
APART = 3.0

#: Pure airspeed radial streak tint and 30 deterministic 3D world-wrapped particle seeds for the gimbal.
SPEED_INK = (132, 202, 220)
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
    sx, sy, _w = project([(1e4 * math.sin(a), 0.0, 1e4 * math.cos(a)) for a in (-0.3, 0.3)],
                         m, lens(), centre)
    cols = (np.arange(WIDE) + 0.5) * DOTS_X
    horizon = (sy[0] + (sy[1] - sy[0]) / (sx[1] - sx[0]) * (cols - sx[0]))[None, :]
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
    level = np.asarray(shapes.view(math.degrees(aim[0]) + 180.0,
                                   -math.degrees(aim[1]))).reshape(3, 3)
    c, s = (math.cos(aim[2]), math.sin(aim[2])) if len(aim) > 2 else (1.0, 0.0)
    m = np.vstack([c * level[0] - s * level[1], s * level[0] + c * level[1], level[2]])
    return tuple(m.ravel().tolist()), np.asarray(eye, float) - lens()['distance'] * level[2]


@functools.lru_cache(maxsize=64)
def _scene_cached(gate, has_line, ways, field):
    from coaxial.model.blocks import numpy as np
    (floor, pitch), (ends, inks) = scenery.grid(), scenery._edges_cached(gate, has_line, ways, field)
    palette = np.asarray(list(scenery.INKS.values()) + [FLOOR_INK], float)
    all_inks = np.concatenate([np.full(len(pitch), len(palette) - 1), inks])
    return np.vstack([floor, ends]), pitch, all_inks, palette


def _speed_streaks(eye, vel, m, cam, centre):
    """Nonlinear pure-airspeed 3D radial streaks (no ambient wind): silent at hover/creep, crisp at speed."""
    if vel is None:
        return None, None
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    speed = math.hypot(vx, vy, vz)
    if speed < 1.6:
        return None, None
    from coaxial.model.blocks import numpy as np
    u = min(1.0, (speed - 1.6) / 7.4)
    intensity = u ** 1.50
    ex, ey, ez = float(eye[0]), float(eye[1]), float(eye[2])
    box, box_y = 7.2, 4.8
    half = 0.5 * box
    y_lo = max(0.25, ey - 0.5 * box_y)
    length = min(1.75, 0.50 + 0.120 * speed)
    dx, dy, dz = -vx / speed * length, -vy / speed * length, -vz / speed * length
    count = max(4, min(20, int(round(4 + 16 * (u ** 1.15)))))
    segs = []
    for su, sv, sw in _SPEED_SEEDS[:count]:
        px = ex + ((su * box - ex) % box) - half
        py = y_lo + ((sv * box_y - y_lo) % box_y)
        pz = ez + ((sw * box - ez) % box) - half
        segs.extend(((px, py, pz), (px + dx, py + dy, pz + dz)))
    ys, xs, _w, _which = scenery.strokes(np.asarray(segs, float), m, cam, centre)
    if not len(ys):
        return None, None
    return ys, xs, 0.06 + 0.52 * intensity


#: Optical nose-camera OSD crosshair ink (subdued Nostromo lens cyan-ash, yields to scenery).
OSD_INK = (78, 146, 156)
OSD_MIX = 0.70
#: Gimbal camera-shutter motion blur constants (nonlinear onset, exposure cap, slices, decay).
BLUR_LIN_LO, BLUR_LIN_SPAN = 2.2, 9.5
BLUR_ANG_LO, BLUR_ANG_SPAN = 0.55, 2.8
BLUR_SHUTTER_FRAC, BLUR_SLICES, BLUR_DECAY = 0.72, 5, 2.15
BLUR_MAX_M, BLUR_MAX_RAD = 0.55, 0.18
BLUR_CUT_M, BLUR_CUT_RAD, BLUR_DT_MAX = 6.0, 1.1, 0.20

_GIMBAL_PREV = {'state': None, 'bn64': None}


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


def _blur_shutter(eye, aim, field, vel, clock):
    """`(shutter_gain, eye_back, aim_back)` for true 3D gimbal shutter blur, or `(0.0, None, None)`."""
    ex, ey, ez = float(eye[0]), float(eye[1]), float(eye[2])
    a0, a1 = float(aim[0]), float(aim[1])
    a2 = float(aim[2]) if len(aim) > 2 else 0.0
    cur_eye, cur_aim = (ex, ey, ez), (a0, a1, a2)
    if clock is not None:
        t = float(clock)
        prev = _GIMBAL_PREV['state']
        _GIMBAL_PREV['state'] = (t, cur_eye, cur_aim, id(field))
        if prev is not None:
            t0, pe, pa, pf = prev
            dt = t - t0
            if pf == id(field) and 0.004 < dt <= BLUR_DT_MAX:
                dx, dy, dz = ex - pe[0], ey - pe[1], ez - pe[2]
                dist = math.hypot(dx, dy, dz)
                dp, dl, dr = _ang_delta(a0, pa[0]), _ang_delta(a1, pa[1]), _ang_delta(a2, pa[2])
                ang = math.hypot(dp, dl, dr)
                if dist <= BLUR_CUT_M and ang <= BLUR_CUT_RAD:
                    u_lin = (dist / dt - BLUR_LIN_LO) / BLUR_LIN_SPAN
                    u_ang = (ang / dt - BLUR_ANG_LO) / BLUR_ANG_SPAN
                    gain = _smoothstep(max(u_lin, u_ang))
                    if gain > 0.02:
                        k_lin = min(BLUR_SHUTTER_FRAC, BLUR_MAX_M / max(dist, 1e-9))
                        k_ang = min(BLUR_SHUTTER_FRAC, BLUR_MAX_RAD / max(ang, 1e-9))
                        eye_b = (ex - dx * k_lin, ey - dy * k_lin, ez - dz * k_lin)
                        aim_b = (a0 - dp * k_ang, a1 - dl * k_ang, a2 - dr * k_ang)
                        return gain, eye_b, aim_b
        return 0.0, None, None
    if vel is None:
        return 0.0, None, None
    vx, vy, vz = float(vel[0]), float(vel[1]), float(vel[2])
    spd = math.hypot(vx, vy, vz)
    if spd <= BLUR_LIN_LO:
        return 0.0, None, None
    gain = _smoothstep((spd - BLUR_LIN_LO) / BLUR_LIN_SPAN)
    step = min(BLUR_MAX_M, spd * 0.033 * BLUR_SHUTTER_FRAC)
    inv = step / spd
    return gain, (ex - vx * inv, ey - vy * inv, ez - vz * inv), cur_aim


def _apply_gimbal_blur(dots, ink, ground, sharp_cells, all_ends, inks, palette, reach,
                       eye, aim, eye_back, aim_back, gain, clock):
    """Stochastic blue-noise CRT phosphor optical-flow blur behind sharp gimbal scenery."""
    from coaxial.model.blocks import numpy as np
    cam = lens()
    ex, ey, ez = float(eye[0]), float(eye[1]), float(eye[2])
    a0, a1 = float(aim[0]), float(aim[1])
    a2 = float(aim[2]) if len(aim) > 2 else 0.0
    dex, dey, dez = eye_back[0] - ex, eye_back[1] - ey, eye_back[2] - ez
    da0, da1, da2 = aim_back[0] - a0, aim_back[1] - a1, aim_back[2] - a2
    phase = int((float(clock) if clock is not None else 0.0) * 30.0) * 13
    acc_rgb = np.zeros_like(ink)
    acc_w = np.zeros((HIGH, WIDE), float)
    blur_dots = np.zeros_like(dots)
    bn = _bn64(np)
    for k in range(1, BLUR_SLICES + 1):
        frac = k / float(BLUR_SLICES)
        mk, ck = sight((ex + frac * dex, ey + frac * dey, ez + frac * dez),
                       (a0 + frac * da0, a1 + frac * da1, a2 + frac * da2))
        bys, bxs, bwh, bsh = scenery.drawn(all_ends, mk, cam, ck, reach)
        if not len(bys):
            continue
        br, bc = bys // DOTS_Y, bxs // DOTS_X
        free_m = ~sharp_cells[br, bc]
        if not free_m.any():
            continue
        bys, bxs, bwh, bsh, br, bc = bys[free_m], bxs[free_m], bwh[free_m], bsh[free_m], br[free_m], bc[free_m]
        decay = gain * math.exp(-BLUR_DECAY * frac) * 0.68
        prob = np.clip(decay * (0.45 + 0.55 * bsh), 0.0, 0.92)
        thresh = bn[bys & 63, (bxs + k * 19 + phase) & 63]
        keep = prob > thresh
        if not keep.any():
            continue
        ky, kx, kwh, ksh, kr, kc = bys[keep], bxs[keep], bwh[keep], bsh[keep], br[keep], bc[keep]
        blur_dots[ky, kx] = True
        w_slice = decay * ksh
        np.add.at(acc_w, (kr, kc), w_slice)
        np.add.at(acc_rgb, (kr, kc), palette[inks[kwh]] * w_slice[:, None])
    has_b = (acc_w > 0.0) & (~sharp_cells)
    if has_b.any():
        dots |= blur_dots
        mean_rgb = acc_rgb[has_b] / acc_w[has_b, None]
        blend = np.clip(1.0 - np.exp(-1.45 * acc_w[has_b]), 0.0, 0.82)
        ink[has_b] = ground[has_b] + (mean_rgb - ground[has_b]) * blend[:, None]


def _apply_osd(dots, ink, ground, sharp_cells, roll: float):
    """Paint open central optical crosshair and edge bank ticks strictly into unoccupied cells."""
    h_px, w_px = HIGH * DOTS_Y, WIDE * DOTS_X
    cx, cy = w_px // 2, h_px // 2
    dy = max(-14, min(14, int(round(math.tan(max(-0.7, min(0.7, roll))) * 10.0))))
    pts = (
        (cx - 5, cy), (cx - 4, cy), (cx + 3, cy), (cx + 4, cy),
        (cx, cy - 4), (cx, cy - 3), (cx, cy + 2), (cx, cy + 3),
        (1, cy - dy), (2, cy - dy), (w_px - 3, cy + dy), (w_px - 2, cy + dy),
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


def picture(eye, aim, gate=None, line_: object = False, field=grounds, vel=None, clock=None):
    """The picture's body (`inset.dotted`) from the lens at `eye` looking as `aim` has it
    (`sight`): the ground's grid and what stands on `field`, with the course's gates where
    `gate` is the one flown to next, its line with `line_`, airspeed streaks, and true
    camera-shutter motion blur when `eye`/`aim` moves fast."""
    from coaxial.model.blocks import numpy as np
    (m, centre), cam = sight(eye, aim), lens()
    ground = (air(aim[1], aim[2] if len(aim) > 2 else 0.0).astype(int) & 0xFC).astype(float)
    ways = line_ if isinstance(line_, tuple) else getattr(line_, 'ways', None)
    if (ways is None or isinstance(ways, tuple)) and scenery._hashable((ways, field)):
        all_ends, pitch, inks, palette = _scene_cached(gate, bool(line_), ways, field)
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
    if b_gain > 0.02 and eye_back is not None:
        _apply_gimbal_blur(dots, ink, ground, sharp_cells, all_ends, inks, palette, reach,
                           eye, aim, eye_back, aim_back, b_gain, clock)
    dots[ys, xs] = True
    rows, cols = ys // DOTS_Y, xs // DOTS_X
    ink[rows, cols] = ground[rows, cols] + (
        palette[inks[which]] - ground[rows, cols]) * share[:, None]
    _apply_osd(dots, ink, ground, sharp_cells, aim[2] if len(aim) > 2 else 0.0)
    return inset.dotted(dots, ink, ground)
