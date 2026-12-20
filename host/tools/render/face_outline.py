"""Reference panel outlines as the build cuts them: symmetric about the midline, with sharp corners."""
import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.spatial import KDTree

from tools.render import face_ray as fr

#: The front picture's midline (px): the build is symmetric about it.
MID_PX = 450.0
#: Edges: split where the traced outline strays more than CORNER_PX from its chord, none shorter than EDGE_PX; fine
#: enough that a chamfer (the display's 10 px facet where its sides turn) stays an edge of its own.
CORNER_PX, EDGE_PX = 1.0, 6.0
#: Neighbouring edges turning by SHARP_DEG or more meet in a sharp corner: the traced arc within ARC_PX of it (the
#: reference's rounding of its corners) gives way to where the edges' lines, fitted outside the arcs, meet.
SHARP_DEG, ARC_PX = 30.0, 4.0


def symmetric(mask):
    """`mask` made symmetric about MID_PX: its signed distance averaged with its mirror's."""
    sdf = lambda k: np.asarray(ndimage.distance_transform_edt(~k)) - np.asarray(ndimage.distance_transform_edt(k))
    return sdf(mask) + sdf(np.roll(mask[:, ::-1], int(2 * MID_PX) - mask.shape[1], axis=1)) < 0.0


def corners(p, eps):
    """Indices of the corners of open polyline `p` (Ramer-Douglas-Peucker at `eps` px), its ends included."""
    e = p[-1] - p[0]
    d = np.abs(e[0] * (p[:, 1] - p[0, 1]) - e[1] * (p[:, 0] - p[0, 0])) / max(float(np.hypot(*e)), 1e-9)
    k = int(np.argmax(d))
    if len(p) < 3 or d[k] <= eps:
        return [0, len(p) - 1]
    return corners(p[:k + 1], eps)[:-1] + [k + i for i in corners(p[k:], eps)]


def line(q):
    c = q.mean(0)
    return c, np.linalg.svd(q - c)[2][0]


def meet(l1, l2):
    (c1, d1), (c2, d2) = l1, l2
    a = np.array([d1, -d2]).T
    return 0.5 * (c1 + c2) if abs(np.linalg.det(a)) < 1e-6 else c1 + np.linalg.solve(a, c2 - c1)[0] * d1


def _left_half(lp):
    """The outline `lp` from where it crosses MID_PX at the top to where it crosses it at the bottom, through the
    left (smaller x), densely sampled, its ends on MID_PX."""
    dense = np.vstack([lp[i] + (lp[(i + 1) % len(lp)] - lp[i]) * t for i in range(len(lp)) for t in np.linspace(0.0, 1.0, 8, endpoint=False)])
    n = len(dense)
    cross = [i for i in range(n) if (dense[i, 0] - MID_PX) * (dense[(i + 1) % n, 0] - MID_PX) <= 0.0]
    i0, i1 = min(cross, key=lambda i: dense[i, 1]), max(cross, key=lambda i: dense[i, 1])

    def on(i):
        a, b = dense[i], dense[(i + 1) % n]
        t = 0.0 if b[0] == a[0] else (MID_PX - a[0]) / (b[0] - a[0])
        return np.array([MID_PX, a[1] + t * (b[1] - a[1])])
    path = dense[[(i0 + 1 + k) % n for k in range((i1 - i0) % n)]]
    if path[:, 0].mean() > MID_PX:
        path = dense[[(i0 - k) % n for k in range((i0 - i1) % n)]]
    return np.vstack([on(i0), path, on(i1)])


#: How far (px) an outline may be drawn off its trace by straight lines.
TRACE_PX = 0.62


def polygon(mask):
    """Outline of `mask` (symmetric about MID_PX) as traced, its left half's corners sharpened where neighbouring
    straight edges turn by SHARP_DEG or more (the traced arc between them cut to where their lines meet), mirrored;
    turning as the traced outline turns."""
    lp = np.asarray(fr.trace_exact_crack_polygon(mask, rdp_eps=TRACE_PX), float)
    path = _left_half(lp)
    idx = corners(path, CORNER_PX)
    short = lambda j: min(np.hypot(*(path[idx[j]] - path[idx[j - 1]])), np.hypot(*(path[idx[j + 1]] - path[idx[j]]))) < EDGE_PX
    while any(short(j) for j in range(1, len(idx) - 1)):
        idx.pop(next(j for j in range(1, len(idx) - 1) if short(j)))
    away = lambda a, b: [i for i in range(a, b + 1) if min(np.hypot(*(path[i] - path[a])), np.hypot(*(path[i] - path[b]))) >= ARC_PX]
    lines = [line(path[away(a, b) or [a, b]]) for a, b in zip(idx[:-1], idx[1:])]
    half, k = [], 0
    for j in range(1, len(idx) - 1):
        d1, d2 = lines[j - 1][1], lines[j][1]
        if np.degrees(np.arccos(min(1.0, abs(float(d1 @ d2))))) >= SHARP_DEG:
            arc = [i for i in range(idx[j - 1], idx[j + 1] + 1) if np.hypot(*(path[i] - path[idx[j]])) < ARC_PX]
            half += list(path[k:min(arc)]) + [meet(lines[j - 1], lines[j])]
            k = max(arc) + 1
    half = np.asarray(half + list(path[k:]))
    half = half[corners(half, TRACE_PX)]
    out = np.vstack([half, [(2.0 * MID_PX - x, y) for x, y in half[-2:0:-1]]])
    area = lambda p: float(np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]))
    return [(float(x), float(y)) for x, y in (out if area(out) * area(lp) > 0.0 else out[::-1])]


def _dense(v, step=0.25):
    """Points over the triangles `v` (n x 3, three rows a triangle), no further apart than `step`."""
    t = v.reshape(-1, 3, 3)
    n = np.ceil(np.linalg.norm(t - np.roll(t, 1, 1), axis=2).max(1) / step).astype(int).clip(1)
    out = [v]
    for k in np.unique(n):
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1))
        w = np.c_[i.ravel(), j.ravel()][(i + j).ravel() <= k] / k
        s = t[n == k]
        out.append((s[:, None, 0] + w[None, :, :1] * (s[:, None, 1] - s[:, None, 0])
                    + w[None, :, 1:] * (s[:, None, 2] - s[:, None, 0])).reshape(-1, 3))
    return np.vstack(out)


def rimmed(loop, others, tris, eval_z, rim_px, reach_px, tris_rim=None):
    """`loop` (front px) grown by up to `reach_px` into its opening: kept `rim_px` clear of the outlines `others` as
    the front camera sees them, and, cast on `eval_z`, as far clear in space of the triangles `tris` as `rim_px`
    spans there (or `tris_rim(y)` mm at height y): an even dark rim round the panel from every side it is seen."""
    cam = fr.CANONICAL_CAMERAS['front']
    size = (int(cam['w']), int(cam['h']))
    near, own, flat = Image.new('1', size), Image.new('1', size), Image.new('1', size)
    for lp in others:
        ImageDraw.Draw(near).polygon([(float(x), float(y)) for x, y in lp], fill=1)
    ImageDraw.Draw(own).polygon([(float(x), float(y)) for x, y in loop], fill=1)
    v = fr.head_to_canon(np.vstack([np.asarray(t, float) for t, _c in tris]))
    u, w, _a, _b = fr.project_uv_batch(v, 'front')
    df = ImageDraw.Draw(flat)
    for k in range(0, len(u), 3):
        df.polygon([(float(u[k + i]), float(w[k + i])) for i in range(3)], fill=1)
    edt = lambda im: np.asarray(ndimage.distance_transform_edt(~np.asarray(im, bool)))
    keep = (edt(own) <= reach_px) & (edt(near) >= rim_px)
    ys, xs = np.nonzero(keep & (edt(flat) < rim_px))
    if len(xs):
        hx = np.array([fr.HEAD_SX, 1.0, 1.0])
        p = np.array([fr.project_ray_z(float(x), float(y), cam, eval_z)[0] for x, y in zip(xs, ys)])
        c = p.mean(0)
        sc = abs(float(np.diff(fr.project_uv_batch(np.array([c, c + (0.0, 1.0, 0.0)]), 'front')[1])[0]))
        keep[ys, xs] = KDTree(_dense(v) * hx).query(p * hx)[0] >= (tris_rim(p[:, 1]) if tris_rim else rim_px / sc)
    return polygon(keep)
