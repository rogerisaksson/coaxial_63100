"""Eyelid relief on the outer cheeks: robot_face_1's soft upper-lid roll, crease and lower lid.

Read off the reference front picture outward from the eye opening (`EYE_CUP_*_LOOP`, 1 px ~ 0.2 mm): along the
upper lid a bright roll 2-6 px out and a crease 8-13 px out, deep at the outer corner and gone at the inner one,
back to the plain plate by 22 px; along the lower lid a gentle roll at 0-4 px and a faint dip at 6-16 px.
`lidded` adds the relief to an outer cheek's surface and threads vertex rows along the lid so the mesh resolves it.
"""
import functools
import math

import numpy as np

from tools.render import face_contours as fcon, face_facets as ff, face_ray as fr

#: Upper lid roll and crease: (centre, half-width, height) in mm outside the opening; the crease cuts in.
UPPER_ROLL, UPPER_CREASE = (0.8, 0.8, 0.30), (2.2, 0.8, 0.40)
#: Lower lid roll and dip, as above.
LOWER_ROLL, LOWER_DIP = (0.5, 0.8, 0.22), (2.2, 1.2, 0.12)
#: Share of the upper crease at the inner corner (full at the outer corner).
CREASE_INNER = 0.25
#: The whole relief rises from nothing at the inner corner to full over this share of the eye's width (the reference
#: is flat there, and the inner cheek must stay flush with the nose).
INNER_FADE = (0.15, 0.45)
#: Vertex rows (px outside the opening) threaded through the cheek plates along the lids; a row piece stays
#: `EDGE_PX` clear of the plate's outline and `SEAM_PX` clear of its outline away from the eye (no slivers).
ROWS_PX, EDGE_PX, SEAM_PX = (2, 5, 8, 11, 14, 17), 2.5, 5.0
#: Plane depth (canonical mm) the opening is cast onto, and the relief grid's cell (mm) and margin (mm).
EYE_Z, CELL, MARGIN = 72.0, 0.1, 6.0
#: The relief lives on the outer cheeks (the outer corner's deep crease) and fades out over `SEAM_FADE_MM` toward the
#: inner cheek, which stays plain as the reference's inner lid is: their seam and the inner cheek's nose seam stay flush.
SEAM_FADE_MM = 2.5
_LOOPS = {'OCHEEK_L_LOOP': ('EYE_CUP_L_LOOP', 'ICHEEK_L_LOOP'), 'OCHEEK_R_LOOP': ('EYE_CUP_R_LOOP', 'ICHEEK_R_LOOP')}


def _cast(px, py):
    (ox, oy, oz), (dx, dy, dz) = fr.pixel_ray(px, py, 'front')
    t = (EYE_Z - oz) / dz
    return (ox + t * dx) / fr.HEAD_SX, oy + t * dy


def _bump(d, c, hw, a):
    t = (d - c) / (1.6 * hw)
    return a * np.where(np.abs(t) < 1.0, (1.0 - t * t) ** 3, 0.0)


@functools.lru_cache(maxsize=4)
def _grid(loop, seam_loop):
    """Relief (mm) on a grid over one eye opening `loop`, faded out toward plate `seam_loop`: `(x0, y0, array)`."""
    from PIL import Image, ImageDraw
    from scipy import ndimage
    pm = np.array([_cast(px, py) for px, py in loop], float)
    x0, y0 = pm[:, 0].min() - MARGIN, pm[:, 1].min() - MARGIN
    w, h = int((pm[:, 0].max() + MARGIN - x0) / CELL) + 1, int((pm[:, 1].max() + MARGIN - y0) / CELL) + 1

    def outside(poly):
        img = Image.new('L', (w, h), 0)
        ImageDraw.Draw(img).polygon([((x - x0) / CELL, (y - y0) / CELL) for x, y in poly], fill=1)
        return np.asarray(ndimage.distance_transform_edt(np.asarray(img) == 0), float) * CELL

    d, ds = outside(pm), outside([_cast(px, py) for px, py in seam_loop])
    yy, xx = np.mgrid[0:h, 0:w] * CELL
    xx, yy = xx + x0, yy + y0
    cx, cy, half = pm[:, 0].mean(), pm[:, 1].mean(), 0.5 * (pm[:, 0].max() - pm[:, 0].min())
    up = np.clip((yy - cy + 1.0) / 2.0, 0.0, 1.0)
    up = up * up * (3.0 - 2.0 * up)
    sm = lambda t: (lambda c: c * c * (3.0 - 2.0 * c))(np.clip(t, 0.0, 1.0))
    crease = CREASE_INNER + (1.0 - CREASE_INNER) * sm(((np.abs(xx) - abs(cx)) / half + 0.4) / 0.8)
    upper = _bump(d, *UPPER_ROLL) - crease * _bump(d, *UPPER_CREASE)
    lower = _bump(d, *LOWER_ROLL) - _bump(d, *LOWER_DIP)
    inner = sm(((np.abs(xx) - np.abs(pm[:, 0]).min()) / (2.0 * half) - INNER_FADE[0]) / (INNER_FADE[1] - INNER_FADE[0]))
    return float(x0), float(y0), inner * sm(ds / SEAM_FADE_MM) * (up * upper + (1.0 - up) * lower)


def relief_mm(loop_name, x, y):
    """Lid relief (mm, outward) of outer cheek plate `loop_name` at canonical `(x, y)`; 0 on other plates."""
    if loop_name not in _LOOPS:
        return 0.0
    cup, seam = _LOOPS[loop_name]
    x0, y0, g = _grid(tuple(fcon.active_loop(cup)), tuple(ff.round_eye_loop(seam, fcon.active_loop(seam))))
    u, v = (float(x) - x0) / CELL, (float(y) - y0) / CELL
    if not (0.0 <= u < g.shape[1] - 1 and 0.0 <= v < g.shape[0] - 1):
        return 0.0
    iu, iv = int(u), int(v)
    tu, tv = u - iu, v - iv
    return float((g[iv, iu] * (1 - tu) + g[iv, iu + 1] * tu) * (1 - tv) + (g[iv + 1, iu] * (1 - tu) + g[iv + 1, iu + 1] * tu) * tv)


def _dense(loop, step=2.0):
    p = np.asarray(loop, float)
    return np.vstack([p[i] + (p[(i + 1) % len(p)] - p[i]) * t for i in range(len(p))
                      for t in np.linspace(0.0, 1.0, max(1, int(np.hypot(*(p[(i + 1) % len(p)] - p[i])) / step)), endpoint=False)])


def lid_rows(cup_name, plate_loop):
    """Vertex rows along the lids: segments `((u, -v), (u, -v))` of the opening offset outward by `ROWS_PX`."""
    lp = [(float(x), float(y)) for x, y in fcon.active_loop(cup_name)]
    n, cx, cy = len(lp), sum(p[0] for p in lp) / len(lp), sum(p[1] for p in lp) / len(lp)
    edge, cup = _dense(plate_loop), _dense(lp)
    seam = edge[np.sqrt(((edge[:, None, :] - cup[None, :, :]) ** 2).sum(2)).min(1) > 8.0]
    ax = np.abs(cup[:, 0] - fr.FRONT_MID_PX)
    inner = ax.min() + INNER_FADE[0] * (ax.max() - ax.min())
    clear = lambda q: (abs(q[0] - fr.FRONT_MID_PX) >= inner and np.hypot(*(edge - q).T).min() >= EDGE_PX
                       and (not len(seam) or np.hypot(*(seam - q).T).min() >= SEAM_PX))
    segs = []
    for k in ROWS_PX:
        ring = []
        for i in range(n):
            (ax, ay), (bx, by) = lp[i - 1], lp[(i + 1) % n]
            nx, ny = by - ay, ax - bx
            ln = math.hypot(nx, ny) or 1.0
            if nx * (lp[i][0] - cx) + ny * (lp[i][1] - cy) < 0.0:
                nx, ny = -nx, -ny
            ring.append((lp[i][0] + k * nx / ln, lp[i][1] + k * ny / ln))
        segs += [((a[0], -a[1]), (b[0], -b[1])) for a, b in zip(ring, ring[1:] + ring[:1])
                 if clear(np.array([0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])]))]
    return tuple(segs)


def lidded(loop_name, ez, creases):
    """`(surface, creases)` of plate `loop_name` with the lid relief; every plate but the outer cheeks unchanged."""
    if loop_name not in _LOOPS:
        return ez, creases
    rows = lid_rows(_LOOPS[loop_name][0], ff.round_eye_loop(loop_name, fcon.active_loop(loop_name)))
    return (lambda x, y: ez(x, y) + relief_mm(loop_name, x, y)), tuple(creases) + rows
