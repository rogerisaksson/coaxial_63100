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
from coaxial.graphics.raster import DOTS_X, DOTS_Y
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
    if speed < 1.8:
        return None, None
    from coaxial.model.blocks import numpy as np
    u = min(1.0, (speed - 1.8) / 10.2)
    intensity = u ** 1.85
    ex, ey, ez = float(eye[0]), float(eye[1]), float(eye[2])
    box, box_y = 8.4, 5.4
    half = 0.5 * box
    y_lo = max(0.25, ey - 0.5 * box_y)
    length = min(2.20, 0.55 + 0.135 * speed)
    dx, dy, dz = -vx / speed * length, -vy / speed * length, -vz / speed * length
    count = max(4, min(22, int(round(4 + 18 * (u ** 1.35)))))
    segs = []
    for su, sv, sw in _SPEED_SEEDS[:count]:
        px = ex + ((su * box - ex) % box) - half
        py = y_lo + ((sv * box_y - y_lo) % box_y)
        pz = ez + ((sw * box - ez) % box) - half
        segs.extend(((px, py, pz), (px + dx, py + dy, pz + dz)))
    ys, xs, _w, _which = scenery.strokes(np.asarray(segs, float), m, cam, centre)
    if not len(ys):
        return None, None
    return ys, xs, 0.05 + 0.61 * intensity


def picture(eye, aim, gate=None, line_: object = False, field=grounds, vel=None):
    """The picture's body (`inset.dotted`) from the lens at `eye` looking as `aim` has it
    (`sight`): the ground's grid and what stands on `field`, with the course's gates where
    `gate` is the one flown to next, its line with `line_`, and pure airspeed streaks with `vel`."""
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
    # Lay subtle pure-airspeed streaks behind scenery edges so gates and terrain stay crisp.
    sp = _speed_streaks(eye, vel, m, cam, centre)
    if sp[0] is not None:
        sy, sx, gain = sp
        dots[sy, sx] = True
        s_rgb = np.asarray(SPEED_INK, float)
        sr, sc = sy // DOTS_Y, sx // DOTS_X
        ink[sr, sc] = ground[sr, sc] + (s_rgb - ground[sr, sc]) * (round(gain * 16.0) / 16.0)
    dots[ys, xs] = True
    rows, cols = ys // DOTS_Y, xs // DOTS_X
    ink[rows, cols] = ground[rows, cols] + (
        palette[inks[which]] - ground[rows, cols]) * share[:, None]
    return inset.dotted(dots, ink, ground)
