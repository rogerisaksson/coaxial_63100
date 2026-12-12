"""The faceted plates' soft rims: along a seam each leaves its planes to meet its neighbour.

robot_face_1's plates step at their seams (its brow stands millimetres proud of its outer cheek); held flush there in
their planes' solve, the facets flatten. So the planes are solved on what the pictures show (face_creases), and only a
narrow band along each seam bends: both plates of a seam to their planes' mean there, a plate beside one that holds
still (the tiara) to that one.
"""
import functools

import numpy as np
from scipy.spatial import KDTree

#: A plate meets its neighbour's height within RIM_LIP_MM of their seam's line and is back on its planes RIM_MM in;
#: along the seam the meeting height is taken over RIM_ALONG_MM; the band's inner line is laid in points RIM_STEP_MM apart.
RIM_MM, RIM_LIP_MM, RIM_ALONG_MM, RIM_STEP_MM = 4.0, 1.2, 1.5, 2.0
#: Per plate, what it meets: another faceted plate (both bend to their planes' mean) or a loop whose plate holds still.
#: The inner cheek's arm does not meet the brow: robot_face_1's stands 3 to 4 mm under it there, the eye socket's rim.
MEETS = {'brow': ('ocheek', 'TIARA_LOOP'), 'ocheek': ('brow', 'icheek'), 'icheek': ('ocheek',)}


def _still(loop, cache_tok):
    """What a plate meets beside the plate `loop` that holds still, z(x, y): the tiara's own surface. (The mouth
    display is no such neighbour yet: met on its law before its arch the cheek read 1.3 mm low, on it as built 1.2
    high.)"""
    from tools.render import face_creases as fcr
    return {'TIARA_LOOP': fcr.tiara_z}[loop](cache_tok)


@functools.lru_cache(maxsize=8)
def _seams(cache_tok, plate):
    """(the seams' points (|x|, y), their tree, per point the neighbour's plane there (a, b, c; nan beside a plate that
    holds still) and which still surface (its index, -1 for none), the still surfaces)."""
    from tools.render import face_creases as fcr
    pts, coef, which, stills = [], [], [], []
    for other in MEETS[plate]:
        if other not in fcr.FACETS:
            stills.append(_still(other, cache_tok))
        for x, y in fcr._lift(cache_tok, plate, fcr._seam_px(cache_tok, fcr.LOOPS[plate], fcr.LOOPS.get(other, other))):
            pts.append((x, y))
            coef.append(fcr.planes(cache_tok, other)[fcr._facet(other, x, y)] if other in fcr.FACETS else (np.nan,) * 3)
            which.append(-1 if other in fcr.FACETS else len(stills) - 1)
    q = np.array(pts, float).reshape(-1, 2)
    return q, (KDTree(q) if len(q) else None), np.array(coef, float).reshape(-1, 3), np.array(which, int), tuple(stills)


def lift(cache_tok, plate, x, y, own):
    """How far (mm) `plate` stands over its plane's height `own` at (x, y): within RIM_LIP_MM of a seam all of the way
    onto the meeting surface (the mean of its plane and its neighbour's carried on, or the still neighbour's own),
    none of it RIM_MM in, eased between; along the seam the nearest points' surfaces weighed over RIM_ALONG_MM."""
    q, tree, coef, which, stills = _seams(cache_tok, plate)
    if tree is None:
        return 0.0
    ax, fy = abs(float(x)), float(y)
    d, i = (np.atleast_1d(v) for v in tree.query((ax, fy), k=min(12, len(q))))
    if d[0] >= RIM_MM:
        return 0.0
    w = np.exp(-0.5 * ((d - d[0]) / RIM_ALONG_MM) ** 2)
    meet = [0.5 * (own + float(coef[k] @ (ax, fy, 1.0))) if which[k] < 0 else float(stills[which[k]](ax, fy)) for k in i]
    t = min(1.0, (RIM_MM - d[0]) / (RIM_MM - RIM_LIP_MM))
    return (float(w @ np.array(meet) / w.sum()) - own) * t * t * (3.0 - 2.0 * t)


@functools.lru_cache(maxsize=8)
def lines(cache_tok, plate):
    """The bands' inner lines on `plate`, (|x|, y) polylines inside its outline: where it leaves its planes, RIM_MM off
    its seams: the lines its triangulation follows (a second line at the lip's end, tried, parted the seams further)."""
    import contourpy
    from matplotlib.path import Path

    from tools.render import face_creases as fcr
    q, tree = _seams(cache_tok, plate)[:2]
    if tree is None:
        return ()
    ol = np.asarray(fcr.outline(cache_tok, plate))
    xs, ys = np.arange(ol[:, 0].min(), ol[:, 0].max(), 0.5), np.arange(ol[:, 1].min(), ol[:, 1].max(), 0.5)
    gx, gy = np.meshgrid(xs, ys)
    grid = np.c_[gx.ravel(), gy.ravel()]
    field = np.where(Path(ol).contains_points(grid), tree.query(grid)[0], -1.0).reshape(gx.shape)
    out = []
    for off, raw in ((RIM_MM, raw) for raw in contourpy.contour_generator(xs, ys, field).lines(RIM_MM)):
        whole = np.asarray(raw, float)
        on = np.abs(tree.query(whole)[0] - off) < 0.3              # the outline's own cut through the field left out
        for run in np.split(np.arange(len(whole)), np.nonzero(np.diff(on.astype(int)))[0] + 1):
            line = whole[run]
            arc = np.r_[0.0, np.cumsum(np.hypot(*np.diff(line, axis=0).T))] if len(line) > 1 else np.zeros(1)
            if not on[run[0]] or arc[-1] < 2.0 * RIM_STEP_MM:
                continue
            s = np.linspace(0.0, arc[-1], int(arc[-1] // RIM_STEP_MM) + 2)
            out.append(tuple((float(np.interp(v, arc, line[:, 0])), float(np.interp(v, arc, line[:, 1]))) for v in s))
    return tuple(out)
