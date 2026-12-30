"""Which cells of a grid stand inside a closed solid: counted along columns, face by face.

    solid = insided.within(tris, h, shape)       # [shape] bool: the cells `h` a side whose middles the closed faces `tris` hold

A solid was filled by marking every cell a face passes and flooding the rest from outside. What the flood never reached was the solid: so a face
that was not there let it in, and the cells the faces pass were all of them the solid's - a lid of 2 mm read a third too thick, a clamp a tenth.
Here a line runs up each column of cells through their middles. Where it meets a face from without it goes in, where it meets one from within
it goes out, and a middle is held where it has gone in more often than out: bodies laid in each other hold it as one does. A line that ends
inside met a solid that is open, and is refused. Corners are laid on a lattice of LATTICE to a cell's side and counted there in whole numbers:
a line through an edge or a corner meets one of the faces that share it, never both and never none.
"""
from typing import Any

from machine.errors import MachineError

#: How many steps of the corners' lattice a cell's side is; the most pairs of a triangle and a column looked at at once.
LATTICE, PAIRS = 2 ** 20, 4_000_000


def _columns(low, high, shape):
    """(a triangle's number, its column's two) of every column within each triangle's box `low` to `high` (n, 2), PAIRS of them at a time."""
    import numpy as np
    first = np.maximum(np.ceil(low / LATTICE - 0.5).astype(np.int64), 0)
    span = np.maximum(np.minimum(np.floor(high / LATTICE - 0.5).astype(np.int64), np.asarray(shape[:2]) - 1) - first + 1, 0)
    many = span[:, 0] * span[:, 1]
    done, ends = 0, np.cumsum(many)
    while done < len(many):
        upto = max(int(np.searchsorted(ends, (ends[done - 1] if done else 0) + PAIRS, side='right')), done + 1)
        which = np.repeat(np.arange(done, upto), many[done:upto])
        place = np.arange(len(which)) - np.repeat(ends[done:upto] - many[done:upto] - (ends[done - 1] if done else 0), many[done:upto])
        yield which, first[which, 0] + place // span[which, 1], first[which, 1] + place % span[which, 1]
        done = upto


def within(tris, h, shape):
    """[shape] bool: the cells `h` a side from the origin whose middles the closed faces `tris` (n, 3, 3), each turned outward, hold."""
    import numpy as np
    from tools.dev import background
    from tools.render import roomed
    roomed.cells((0.0, 0.0, 0.0), shape, 1.0)
    background.capped(roomed.MOST_GB)
    at = np.asarray(tris, float) / h
    flat = np.round(at[..., :2] * LATTICE).astype(np.int64)
    cross = lambda a, b, c: (b[..., 0] - a[..., 0]) * (c[..., 1] - a[..., 1]) - (b[..., 1] - a[..., 1]) * (c[..., 0] - a[..., 0])
    area = cross(flat[:, 0], flat[:, 1], flat[:, 2])
    seen = area != 0                                     # one that stands along the columns meets none
    flat, deep, area = flat[seen], at[seen][..., 2], area[seen]
    flat[area < 0], deep[area < 0] = flat[area < 0][:, ::-1], deep[area < 0][:, ::-1]
    steps: Any = np.zeros((shape[0], shape[1], shape[2] + 1), np.int32)
    for which, i, j in _columns(flat.min(axis=1), flat.max(axis=1), shape):
        point = np.stack([i, j], axis=1) * LATTICE + LATTICE // 2
        corners, share, held = flat[which], [], np.ones(len(which), bool)
        for k in range(3):
            a, b = corners[:, k], corners[:, (k + 1) % 3]
            beside, way = cross(a, b, point), b - a
            held &= (beside > 0) | ((beside == 0) & ((way[:, 1] > 0) | ((way[:, 1] == 0) & (way[:, 0] < 0))))      # a side is one of its two faces'
            share.append(beside)
        which, i, j = which[held], i[held], j[held]
        z = sum(share[(k + 1) % 3][held] * deep[which, k] for k in range(3)) / np.abs(area[which])
        first = np.clip(np.ceil(z - 0.5), 0, shape[2]).astype(np.int64)
        np.add.at(steps, (i, j, first), np.where(area[which] < 0, 1, -1))
    inside = np.cumsum(steps, axis=2)
    lost = int(np.count_nonzero(inside[..., -1]))
    if lost:
        raise MachineError('refused: the solid is open: %d lines up through it end inside' % lost)
    return inside[..., :-1] > 0
