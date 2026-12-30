"""A print's free room among the parts round it, as voxels, and its sections' outlines.

    grid = roomed.Grid(lo, hi, h)                     # a box of `h`-m voxels, in the frame the parts are given in
    grid.mark(points)                                 # the voxels the parts' surfaces pass through
    occupied = grid.closed()                          # ... and all they close round: what no flood reaches
    room = roomed.free(occupied, h, air)              # voxels at least `air` off what is occupied
    outer, holes = roomed.outline(mask, (u0, v0), h, seed)   # a section's free region round `seed`, m

A part stands as its surface's points (`knee_mount.points`); what a part's surface closes round is found by
flooding the box from its six faces through what no surface marks: what the flood never reaches is inside
something. A voxel is free past `air` and half a voxel off every occupied one, so a free voxel's whole cube keeps
`air` off the surface that marked its neighbour. An outline is a section's boundary between its free voxels'
middles and the rest (`contourpy`), the loop round `seed`, its corners within a voxel of the boundary
(Douglas-Peucker) and the loop held inside the free region by as much.
"""
import contextlib
import hashlib
import os
import threading
from typing import Any

from coaxial.graphics.head_coax import WRITTEN_NPZ
from machine.errors import MachineError
from tools.dev import background

#: The most voxels a grid may have, and the most memory a process that lays one may hold, GB: a grid's middles alone (`Grid.centres`) are
#: 24 bytes a voxel, 4.8 GB of these. A size told in mm for m asks a thousand million times the voxels, and took the desk down.
MOST_VOXELS, MOST_GB = 200_000_000, background.FIELD_GB
#: How many cells a side `crossed` looks through of a triangle's box at once, some 200 bytes each: one across a whole room asked for all of them.
LOOKED = 100
#: A kept thing's file, its name and its key; the folder of .cache CAD's solids and what is found of them are kept in.
KEPT, SOLIDS = '%s-%s.npz', 'solids'


def cells(lo, hi, h, most=MOST_VOXELS):
    """(across, up, deep): how many voxels `h` a side a box from `lo` to `hi` (3,) takes: refused before any memory is asked where that is
    more than `most`, or no number at all - a corner a division by nearly nothing threw far off, a step of nought, a size told in mm for m."""
    import numpy as np
    with np.errstate(divide='ignore', invalid='ignore', over='ignore'):
        sides = np.ceil((np.asarray(hi, float) - np.asarray(lo, float)) / h)
    if not np.prod(np.maximum(sides, 1.0)) <= most:
        raise MachineError('refused: a grid of %.6g x %.6g x %.6g voxels, %.0f million at the most: is its box in its voxel\'s unit, %g a side?'
                           % (*sides, most / 1e6, h))
    return tuple(int(n) for n in sides)


class Grid:

    """A box from `lo` to `hi` (3,) m in `h`-m voxels, `marked` the voxels a surface passes through."""

    def __init__(self, lo, hi, h):
        import numpy as np
        self.lo, self.h = np.asarray(lo, float), float(h)
        self.shape = cells(self.lo, hi, self.h)
        background.capped(MOST_GB)
        self.marked = np.zeros(self.shape, bool)

    def centres(self):
        """(x, y, z) [shape] m: each voxel's middle."""
        import numpy as np
        return np.meshgrid(*[self.lo[k] + (np.arange(n) + 0.5) * self.h for k, n in enumerate(self.shape)],
                           indexing='ij')

    def mark(self, points):
        """Mark the voxels holding `points` (k, 3) m - those outside the box let go."""
        import numpy as np
        k = np.floor((np.asarray(points, float) - self.lo) / self.h).astype(int)
        k = k[((k >= 0) & (k < self.shape)).all(axis=1)]
        self.marked[k[:, 0], k[:, 1], k[:, 2]] = True

    def closed(self):
        """[shape] bool: the marked voxels and every one no flood from the box's faces reaches past them."""
        import numpy as np
        from scipy import ndimage
        labelled: Any = ndimage.label(~self.marked)
        lab = np.asarray(labelled[0])
        faces = np.concatenate([lab[0].ravel(), lab[-1].ravel(), lab[:, 0].ravel(), lab[:, -1].ravel(),
                                lab[:, :, 0].ravel(), lab[:, :, -1].ravel()])
        return ~np.isin(lab, np.unique(faces[faces > 0]))


def _boxed(tris, h, top):
    """(a triangle, the cells (n, 3) of its box within `top`): each of `tris`' in turn, a block LOOKED a side of them at a time."""
    import numpy as np
    for tri in tris:
        lo = np.maximum(np.floor(tri.min(axis=0) / h).astype(int) - 1, 0)
        span = np.minimum(np.floor(tri.max(axis=0) / h).astype(int) + 2, top) - lo
        if np.any(span <= 0):
            continue
        for block in np.ndindex(*(-(-span // LOOKED))):
            first = LOOKED * np.array(block)
            yield tri, lo + first + np.indices(np.minimum(LOOKED, span - first)).reshape(3, -1).T


def crossed(tris, h, shape):
    """[shape] bool: the cells `h` a side from the origin that a triangle of `tris` (n, 3, 3), in the cells' units,
    crosses - each cell closed, by the separating-axis test (the cell's three axes, the triangle's normal, and each
    edge across each axis). A face's triangles tile it, so a cell meets the face where it meets one of them: the
    cells a drawing crosses are its faces', however its kernel cut them along their diagonals. A point drawn on a
    face marks only the cell it falls in, and points drawn on triangles follow the cut."""
    import numpy as np
    cells((0.0, 0.0, 0.0), shape, 1.0)
    background.capped(MOST_GB)
    out = np.zeros(shape, bool)
    half, eye, top = 0.5 * h, np.eye(3), np.asarray(shape)
    for tri, at in _boxed(np.asarray(tris, float), h, top):
        v = tri[None] - ((at + 0.5) * h)[:, None]          # the corners about each cell's middle
        normal = np.cross(tri[1] - tri[0], tri[2] - tri[0])
        ok = np.abs(v[:, 0] @ normal) <= half * np.abs(normal).sum()
        ok &= np.all(v.min(axis=1) <= half, axis=1) & np.all(v.max(axis=1) >= -half, axis=1)
        for edge in (tri[1] - tri[0], tri[2] - tri[1], tri[0] - tri[2]):
            for k in range(3):
                axis = np.cross(eye[k], edge)
                along, reach = v @ axis, half * np.abs(axis).sum()
                ok &= (along.min(axis=1) <= reach) & (along.max(axis=1) >= -reach)
        hit = at[ok]
        out[hit[:, 0], hit[:, 1], hit[:, 2]] = True
    return out


def free(occupied, h, air):
    """[shape] bool: the voxels whose middles stand `air` and half a voxel or more off every occupied one."""
    from scipy import ndimage
    return ndimage.distance_transform_edt(~occupied) * h >= air + h


def inside(loop, point):
    """Whether `point` (2,) lies inside the closed polygon `loop` (k, 2): an even-odd ray to +u."""
    import numpy as np
    (u, v), a, b = point, loop, np.roll(loop, -1, axis=0)
    cross = (a[:, 1] > v) != (b[:, 1] > v)
    at = a[:, 0] + (v - a[:, 1]) * (b[:, 0] - a[:, 0]) / np.where(cross, b[:, 1] - a[:, 1], 1.0)
    return bool(np.count_nonzero(cross & (at > u)) % 2)


def _simplified(line, tol):
    """An open polyline `line` (k, 2) with each point dropped that lies within `tol` of the chord kept round it."""
    import numpy as np
    if len(line) < 3:
        return line
    p, q = line[0], line[-1]
    way = q - p
    length = float(np.hypot(*way))
    rel = line - p
    far = (np.abs(way[0] * rel[:, 1] - way[1] * rel[:, 0]) / length if length > 1e-12 else np.hypot(rel[:, 0], rel[:, 1]))
    k = int(np.argmax(far))
    if far[k] <= tol:
        return np.array([p, q])
    return np.vstack([_simplified(line[:k + 1], tol)[:-1], _simplified(line[k:], tol)])


def outline(mask, origin, h, seed, tol=None):
    """(outer (k, 2) m counter-clockwise, [hole (j, 2) m]): the free region of the 2D section `mask` [u, v] round
    `seed` (u, v) m - its voxels' middles at `origin` + (i + 1/2) `h` -, each loop simplified within `tol` (a
    voxel unless told) and kept inside the free region by as much: the outer drawn in, each hole round what is
    not free out; None where no free region holds `seed`."""
    import numpy as np
    import contourpy
    from tools.render import csg_flat
    tol = h if tol is None else tol
    pad = np.pad(np.asarray(mask, float), 1)
    us = origin[0] + (np.arange(pad.shape[0]) - 0.5) * h
    vs = origin[1] + (np.arange(pad.shape[1]) - 0.5) * h
    lines = contourpy.contour_generator(x=vs, y=us, z=pad).lines(0.5)
    loops = [np.asarray(line, float)[:, ::-1] for line in lines if len(line) > 3]
    loops = [lp[:-1] if np.allclose(lp[0], lp[-1]) else lp for lp in loops]

    def area(lp):
        return 0.5 * abs(float(np.sum(lp[:, 0] * np.roll(lp[:, 1], -1) - np.roll(lp[:, 0], -1) * lp[:, 1])))

    def simple(lp):
        far = int(np.argmax(np.hypot(*(lp - lp[0]).T)))
        return np.vstack([_simplified(lp[:far + 1], tol)[:-1], _simplified(np.vstack([lp[far:], lp[:1]]), tol)[:-1]])
    held = [lp for lp in loops if inside(lp, seed)]
    if not held:
        return None
    outer = min(held, key=area)
    holes = [lp for lp in loops if lp is not outer and not inside(lp, seed) and inside(outer, lp[0])
             and len(simple(lp)) >= 3]
    return (csg_flat.inset2d(csg_flat.oriented(simple(outer), ccw=True), tol),
            [csg_flat.inset2d(csg_flat.oriented(simple(lp), ccw=False), tol, outer=False) for lp in holes])


def _held(loop, shape, origin, h):
    """[shape] bool: the voxels of a 2D section whose middles the convex polygon `loop` (k, 2) m holds."""
    import numpy as np
    u, v = np.meshgrid(origin[0] + (np.arange(shape[0]) + 0.5) * h, origin[1] + (np.arange(shape[1]) + 0.5) * h,
                       indexing='ij')
    a, b = loop, np.roll(loop, -1, axis=0)
    return np.all([(q[0] - p[0]) * (v - p[1]) - (q[1] - p[1]) * (u - p[0]) >= 0.0 for p, q in zip(a, b)], axis=0)


def convex(mask, origin, h, seed, ways=24):
    """(k, 2) m counter-clockwise, or None where `seed` (u, v) m is not free: a convex polygon round the seed in
    the free region of the 2D section `mask` [u, v] - its voxels' middles at `origin` + (i + 1/2) `h` -, its
    sides `ways` round, each moved out a voxel at a time in turn while the polygon comes no nearer than half a
    voxel to a middle that is not free, nor past the section's edge: lines only, what a sketch is drawn of."""
    import numpy as np
    mask = np.asarray(mask, bool)
    at = np.floor((np.asarray(seed, float) - origin) / h).astype(int)
    if not (0 <= at[0] < mask.shape[0] and 0 <= at[1] < mask.shape[1] and mask[at[0], at[1]]):
        return None
    shut = np.argwhere(~np.pad(mask, 1)) - 1                         # the section's edge shut round it
    turns = 2.0 * np.pi * np.arange(ways) / ways
    normal = np.c_[np.cos(turns), np.sin(turns)]
    far = ((shut + 0.5) * h + np.asarray(origin, float) - seed) @ normal.T - 0.5 * h
    reach, open_, span = np.full(ways, 0.5 * h), np.ones(ways, bool), h * float(np.hypot(*mask.shape))
    while open_.any():
        for k in np.flatnonzero(open_):
            tried = reach.copy()
            tried[k] += h
            if tried[k] > span or (far < tried).all(axis=1).any():    # past the section: a side the others cut off
                open_[k] = False
            else:
                reach = tried
    loop = 2.0 * span * np.array([(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)])
    for n, d in zip(normal, reach):                                  # the square cut by each side's half plane
        side = loop @ n - d
        cut = []
        for (p, a), (q, b) in zip(zip(loop, side), zip(np.roll(loop, -1, axis=0), np.roll(side, -1))):
            cut += ([p] if a <= 0.0 else []) + ([p + (q - p) * a / (a - b)] if (a <= 0.0) != (b <= 0.0) else [])
        loop = np.array(cut)
    return loop + np.asarray(seed, float)


def cover(mask, origin, h, seeds, least, most, one=True):
    """([(k, 2) m], [u, v] bool): convex polygons (`convex`) over the free region of the 2D section `mask`, and
    the voxels they hold - one round the free middle deepest in what none yet holds, while one more holds `least`
    of the region's voxels more or more, `most` at the most, one of them that overlaps none before it left out
    where they are to be `one` piece;
    then one round each of `seeds` that is free, wherever it stands: each a sketch of lines."""
    import numpy as np
    from scipy import ndimage
    mask = np.asarray(mask, bool)
    loops, held = [], np.zeros(mask.shape, bool)
    apart = np.zeros(mask.shape, bool)                               # what a polygon left out held: not tried again
    while len(loops) < most:
        deep = np.asarray(ndimage.distance_transform_edt(mask & ~held & ~apart), float)
        k = np.unravel_index(int(np.argmax(deep)), deep.shape)
        loop = convex(mask, origin, h, (origin[0] + (k[0] + 0.5) * h, origin[1] + (k[1] + 0.5) * h))
        if loop is None:
            break
        more = _held(loop, mask.shape, origin, h) & mask
        if np.count_nonzero(more & ~held) < least * np.count_nonzero(mask):
            break
        if not (one and loops) or (more & held).any():
            loops.append(loop)
            held |= more
        else:
            apart |= more
    for seed in seeds:
        loop = convex(mask, origin, h, tuple(seed))
        if loop is not None:
            loops.append(loop)
            held |= _held(loop, mask.shape, origin, h) & mask
    return loops, held


def digest(*parts):
    """A short fingerprint of `parts`: bytes, text or anything `repr` tells alike."""
    sha = hashlib.sha256()
    for part in parts:
        sha.update(part if isinstance(part, bytes) else repr(part).encode('utf-8'))
    return sha.hexdigest()[:16]


def _where(name, key, folder):
    """The file `name` is kept in for its `key`."""
    from machine.body import mechatronics
    return os.path.join(os.path.dirname(mechatronics.CACHE), folder, KEPT % (name.replace(' ', '_'), key))


def has(name, key, folder='rooms'):
    """Whether `name` is kept for its `key` (`kept`)."""
    return os.path.isfile(_where(name, key, folder))


def kept(name, key, make, folder='rooms'):
    """{array name: array}: `make()`'s, kept as .cache/`folder`/`name`-`key`.npz and read from there after."""
    import numpy as np
    path = _where(name, key, folder)
    if os.path.isfile(path):
        # Denied, the name stands but another process lays it this moment: made anew, not waited on.
        with contextlib.suppress(PermissionError), np.load(path) as got:
            return {k: got[k] for k in got.files}
    out = make()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    spare = WRITTEN_NPZ % (path[:-4], os.getpid(), threading.get_ident())
    try:
        np.savez_compressed(spare, **out)
        # Never over a file laid meanwhile, its key the same: Windows denies a reader the file replaced under it.
        with contextlib.suppress(FileExistsError, PermissionError):
            os.rename(spare, path)
    finally:
        with contextlib.suppress(OSError):
            if os.path.exists(spare):
                os.remove(spare)
    return out
