"""A print's free room among the parts round it, as voxels, and its sections' outlines.

    grid = roomed.Grid(lo, hi, h)                     # a box of `h`-m voxels, in the frame the parts are given in
    grid.mark(points)                                 # the voxels the parts' surfaces pass through
    occupied = grid.closed()                          # ... and all they close round: what no flood reaches
    room = roomed.free(occupied, h, air)              # voxels at least `air` off what is occupied
    outer, holes = roomed.outline(mask, (u0, v0), h, seed)   # a section's free region round `seed`, m

A part stands as its surface's points (`knee_mount._points`); what a part's surface closes round is found by
flooding the box from its six faces through what no surface marks: what the flood never reaches is inside
something. A voxel is free past `air` and half a voxel off every occupied one, so a free voxel's whole cube keeps
`air` off the surface that marked its neighbour. An outline is a section's boundary between its free voxels'
middles and the rest (`contourpy`), the loop round `seed`, its corners within a voxel of the boundary
(Douglas-Peucker) and the loop held inside the free region by as much.
"""
import contextlib
import hashlib
import math
import os
import threading
from typing import Any

from coaxial.graphics.head_coax import WRITTEN_NPZ

#: A kept thing's file, its name and its key.
KEPT = '%s-%s.npz'


class Grid:

    """A box from `lo` to `hi` (3,) m in `h`-m voxels, `marked` the voxels a surface passes through."""

    def __init__(self, lo, hi, h):
        import numpy as np
        self.lo, self.h = np.asarray(lo, float), float(h)
        self.shape = tuple(int(math.ceil(v)) for v in (np.asarray(hi, float) - self.lo) / self.h)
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
    from tools.render import csg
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
    return (csg.inset2d(csg.oriented(simple(outer), ccw=True), tol),
            [csg.inset2d(csg.oriented(simple(lp), ccw=False), tol, outer=False) for lp in holes])


def digest(*parts):
    """A short fingerprint of `parts`: bytes, text or anything `repr` tells alike."""
    sha = hashlib.sha256()
    for part in parts:
        sha.update(part if isinstance(part, bytes) else repr(part).encode('utf-8'))
    return sha.hexdigest()[:16]


def kept(name, key, make, folder='rooms'):
    """{array name: array}: `make()`'s, kept as .cache/`folder`/`name`-`key`.npz and read from there after."""
    import numpy as np
    from machine.body import mechatronics
    path = os.path.join(os.path.dirname(mechatronics.CACHE), folder, KEPT % (name.replace(' ', '_'), key))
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
