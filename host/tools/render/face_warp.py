"""The head's points moved to robot_face_1's outlines: the rims' pulls cast back as one field.

In every picture the head's outline lies some pixels off robot_face_1's. Each point at the head's rim in a picture is
pulled, across that camera's view, by what the outline there is off; how far along the camera's own ray the point
should move that picture cannot say. The pulls of all pictures are gathered on a grid over the head, spread to a
smooth field, and solved cell by cell for the one move that answers every picture's pull across its view (least
squares; a cell no rim is near stays). The points take the field and the round is run again while the outlines come
closer. `fitted` returns the moved surface and what the fit did: the outlines' misfit a round, each part's move.
"""
import numpy as np
from scipy import ndimage

from tools.render.face_points import cells, seen, visible

#: How deep inside the head's outline a point still counts as at the rim (px).
RIM_PX = 3.0
#: The grid's cell (mm) and how far a rim's pull spreads over the head (the field's Gaussian width, mm): the
#: pictures' outlines lie up to some 6 mm off (their ninth decile), and a field as wide as its moves folds nothing.
CELL_MM, REACH_MM = 2.0, 6.0
#: The pull toward no move, against the rims' own weight where rim points lie: far from every rim the field falls to 0.
REST = 0.1
#: The most rounds run.
ROUNDS = 12
#: The frame added about a picture so that the picture's own edge is no outline (px).
_PAD = 64


def outline(cam, pts):
    """(the outline's inside as `cam` sees points `pts`: the pixels points fall on, gaps of the strewing closed and
    holes filled; which points fall in the picture; their pixels' flat indices; their depths mm)."""
    u, v, z = seen(cam, pts)
    inside, cell = cells(cam, u, v, z)
    on = (np.bincount(cell[inside], minlength=cam['w'] * cam['h']) > 0).reshape(cam['h'], cam['w'])
    return np.asarray(ndimage.binary_fill_holes(ndimage.binary_closing(on, np.ones((5, 5), bool))), bool), inside, cell, z


def _nearest(mask):
    """(distance px, row, column) of the nearest pixel outside `mask`, for every pixel."""
    far, at = ndimage.distance_transform_edt(mask, return_indices=True)  # pyright: ignore[reportGeneralTypeIssues]
    return np.asarray(far), np.asarray(at[0]), np.asarray(at[1])


def pulls(cam, head, pts):
    """(the indices of the points at the head's rim in `cam`'s picture, their pulls true mm across the view, the
    share of picture `head`'s pixels (robot_face_1's head, a mask) the two outlines part on %): each rim point's
    pull is what its nearest outline pixel lies off robot_face_1's outline, at the point's depth, and no longer
    than REACH_MM: a round steps no further than its field is wide, and the next round pulls on."""
    ours, inside, cell, z = outline(cam, pts)
    a, b = np.pad(ours, _PAD, mode='edge'), np.pad(np.asarray(head, bool), _PAD, mode='edge')
    deep, er, ec = _nearest(a)
    _d, out_r, out_c = _nearest(b)
    in_d, in_r, in_c = _nearest(~b)
    bare = b[er, ec]
    less = np.where(bare, 1.0, (in_d[er, ec] - 1.0) / np.maximum(in_d[er, ec], 1.0))
    dv = (np.where(bare, out_r[er, ec], in_r[er, ec]) - er) * less
    du = (np.where(bare, out_c[er, ec], in_c[er, ec]) - ec) * less
    band = (a & (deep <= RIM_PX))[_PAD:-_PAD, _PAD:-_PAD].ravel()
    rim = np.nonzero(inside & band[cell])[0]
    k = z[rim] / cam['focal_px']
    crop = lambda g: g[_PAD:-_PAD, _PAD:-_PAD].ravel()[cell[rim]]  # noqa: E731
    pull = (crop(du) * k)[:, None] * cam['right'] - (crop(dv) * k)[:, None] * cam['up']
    pull *= np.minimum(1.0, REACH_MM / np.maximum(np.linalg.norm(pull, axis=1), 1e-9))[:, None]
    return rim, pull, 100.0 * float((ours ^ np.asarray(head, bool)).sum()) / max(1, int(np.asarray(head).sum()))


def _sampled(move, low, pts):
    """The field `move` (a grid of CELL_MM from corner `low`) read at points `pts` (n, 3)."""
    where = ((np.asarray(pts, np.float64) - low) / CELL_MM).T
    return np.stack([ndimage.map_coordinates(move[..., k], where, order=1, mode='nearest') for k in range(3)], axis=1)


def shifted(pts, grids):
    """Points `pts` (n, 3 true mm) moved by the fields `grids` [(corner, field)] of a fit, one after the other: any
    point of the head, a panel's corner as well as a strewn point, follows the fit this way."""
    out = np.asarray(pts, np.float64).copy()
    for low, move in grids:
        out += _sampled(move, low, out)
    return out


def field(pts, cams, heads, hold=None, mirror=False):
    """(each point's move true mm, {view: the outlines' misfit % as the points stand}, (the grid's corner, the
    field on it)): the pulls of every view of `cams` toward `heads` gathered on a grid of CELL_MM, spread REACH_MM
    wide and solved in every cell for the move whose part across each view is that view's pull, the pull toward
    no move REST. The points view `hold` sees inside its outline pull toward no move across that view: what the
    master picture paints stays under its pixels and moves along its rays alone. With `mirror` every pull is laid
    a second time across the head's midplane (x = 0), as its mirror camera would see it, and the field is the same
    on both sides: a head to be built, which no picture shows from its left."""
    side = np.array([-1.0, 1.0, 1.0])
    lo, hi = np.asarray(pts.min(0), float) - 3.0 * REACH_MM, np.asarray(pts.max(0), float) + 3.0 * REACH_MM
    if mirror:
        half = np.ceil(max(-lo[0], hi[0]) / CELL_MM) * CELL_MM
        lo[0], hi[0] = -half, half
    low = lo
    shape = tuple(int(n) for n in np.ceil((hi - low) / CELL_MM) + 1)
    size, wide = int(np.prod(shape)), REACH_MM / CELL_MM
    lhs, rhs, held, misfit = np.zeros(shape + (3, 3)), np.zeros(shape + (3,)), np.zeros(shape), {}

    def lay(at_pts, pull, fwd, weigh):
        at = np.ravel_multi_index(tuple(np.rint((at_pts - low) / CELL_MM).astype(np.int64).T), shape)
        count = np.bincount(at, minlength=size).reshape(shape).astype(float)
        if pull is not None:
            held[...] += count
            for k in range(3):
                rhs[..., k] += ndimage.gaussian_filter(np.bincount(at, pull[:, k], size).reshape(shape), wide)
        lhs[...] += ndimage.gaussian_filter(count, wide)[..., None, None] * (np.eye(3) - np.outer(fwd, fwd)) * weigh
    for view, cam in cams.items():
        rim, pull, misfit[view] = pulls(cam, heads[view], pts)
        still = None
        if view == hold:
            still = visible(cam, pts)[2]
            still[rim] = False
        for flip in ((1.0, side) if mirror else (1.0,)):
            lay(pts[rim] * flip, pull * flip, cam['fwd'] * flip, 1.0)
            if still is not None:
                lay(pts[still] * flip, None, cam['fwd'] * flip, 1.0)
    weight = np.trace(lhs, axis1=-2, axis2=-1) / 2.0
    rest = REST * float(np.median(weight[held > 0])) if (held > 0).any() else 1.0
    move = np.linalg.solve(lhs + rest * np.eye(3), rhs[..., None])[..., 0]
    if mirror:
        move = 0.5 * (move + move[::-1] * side)
    return _sampled(move, low, pts), misfit, (low, move.astype(np.float32))


def fitted(surf, shots, hold=None, mirror=False):
    """(surface `surf` with its points moved to the outlines of `shots` {view: (camera, rgba picture)}, {'rounds':
    rounds kept, 'misfit': {view: [the outlines' misfit % before, after]}, 'moved_mm': {part: [median, ninth
    decile] of its points' moves}}, the fields of the rounds kept [(corner, field)], which shifted() lays on any
    point): field() run and taken round by round while the misfits' sum falls, view `hold` holding what its picture
    shows, the field alike on both sides of the head with `mirror`."""
    cams = {v: c for v, (c, _p) in shots.items()}
    heads = {v: np.asarray(p)[..., 3] > 127 for v, (_c, p) in shots.items()}
    start, pts = surf['pts'].astype(np.float32), surf['pts'].astype(np.float32)
    earlier, first, last, rounds, grids = None, {}, {}, 0, []
    for _round in range(ROUNDS + 1):
        move, misfit, grid = field(pts, cams, heads, hold, mirror)
        first = first or misfit
        if last and sum(misfit.values()) >= sum(last.values()):
            pts = earlier if earlier is not None else pts
            grids.pop()
            break
        last, earlier, rounds = misfit, pts, rounds + (1 if last else 0)
        if _round == ROUNDS:
            break
        pts = (pts + move).astype(np.float32)
        grids.append(grid)
    far = np.linalg.norm(pts - start, axis=1)
    moved = {name: [round(float(q), 2) for q in np.percentile(far[surf['label'] == k], (50, 90))]      # known(the median and the upper decile)
             for k, name in enumerate(surf['names']) if (surf['label'] == k).any()}
    return dict(surf, pts=pts), {'rounds': rounds, 'misfit': {v: [round(first[v], 3), round(last[v], 3)] for v in first}, 'moved_mm': moved}, grids
