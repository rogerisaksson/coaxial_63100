"""Voxels joined at corners only where what is in them touches: a slit under a voxel wide is open.

    got = cells_apart.meshed(cells, stands, held, sides, h)      # `Apart`: the mesh of the one body that is held, which voxel each of its elements is

A clamp is drawn together over its slit. That is 2.5 mm wide, a voxel 2.4 or 3: of two voxels beside each other the one had print on its far side alone and so had the other, yet they
share the four corners between them - and held the slit shut: a kN on each of a band's screws moved its bore in by 1 um. Here two voxels share a corner only where print of the one stands
on print of the other through the side between them, or where the voxels round that corner lead from the one to the other so. A voxel that holds two parts which do not touch in it
is the greater of them: the other is a corner cut off by a slit that runs aslant.
"""
from typing import Any, NamedTuple

from machine.errors import MachineError
from tools.render import cut_cells

#: What may be lost of a piece as corners cut off and as crumbs that nothing holds, a share of it: more, and a slit goes all the way through it.
CRUMBS = 0.02


class Apart(NamedTuple):
    """A mesh parted so: the scikit-fem mesh and its basis, which voxel each element is, and the small cells it holds (elements, FINE ** 3)."""
    mesh: Any
    basis: Any
    which: Any
    there: Any


def _labelled(stands):
    """(voxels, FINE ** 3) ints: a number for each part of each voxel's small cells that stand side by side, the greatest place in it and one; nought where none stands."""
    import numpy as np
    side = cut_cells.FINE
    got = np.where(stands, np.arange(1, side ** 3 + 1, dtype=np.int16), 0).reshape(-1, side, side, side)
    held = got > 0
    for _step in range(side ** 3):                       # as many as the longest way through a voxel at the most
        last = got
        for axis in (1, 2, 3):
            along = np.moveaxis(got, axis, 0)
            more = np.zeros_like(along)
            more[1:] = along[:-1]
            more[:-1] = np.maximum(more[:-1], along[1:])
            got = np.where(held, np.maximum(got, np.moveaxis(more, 0, axis)), 0)
        if (got == last).all():
            break
    return got.reshape(len(stands), -1)


def greatest(stands):
    """`stands` (voxels, FINE ** 3) bool less what of each voxel does not touch its greatest part."""
    import numpy as np
    some, out = np.flatnonzero(stands.any(axis=1) & ~stands.all(axis=1)), stands.copy()
    if not len(some):                                    # a piece whose faces lie on the grid's own parts no voxel
        return out
    own = _labelled(stands[some])
    size = np.stack([(own == number).sum(axis=1) for number in range(1, own.shape[1] + 1)], axis=1)
    out[some] = own == size.argmax(axis=1)[:, None] + 1
    return out


def _met(cells, there, way):
    """((pairs,), (pairs,)): the voxels whose small cells touch through the side between them, the one below along `way` first."""
    import numpy as np
    index = -np.ones(cells.max(axis=0) + 2, int)
    index[tuple(cells.T)] = np.arange(len(cells))
    other = index[tuple((cells + np.eye(3, dtype=int)[way]).T)]
    one, side = np.flatnonzero(other >= 0), cut_cells.FINE
    grid = there.reshape(-1, side, side, side)
    touch = (np.take(grid, side - 1, axis=way + 1)[one] & np.take(grid, 0, axis=way + 1)[other[one]]).reshape(len(one), -1).any(axis=1)
    return one[touch], other[one[touch]]


def joined(cells, there, sides):
    """((8, voxels) which of all corners each one has, (corners, 3) where they are, voxels, (voxels,) which body each is of): `sides` (3, 8) is the side, -1 or +1, each of a
    voxel's own corners lies on along each way."""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    many, up = len(cells), sides.T > 0
    rows, cols, beside = [], [], []
    for way in range(3):
        one, other = _met(cells, there, way)
        beside.append((one, other))
        for a in np.flatnonzero(up[:, way]):
            b = int(np.flatnonzero((np.delete(up, way, axis=1) == np.delete(up[a], way)).all(axis=1) & ~up[:, way])[0])
            rows.append(8 * one + a)
            cols.append(8 * other + b)

    def one_of(a, b, count):
        return connected_components(coo_matrix((np.ones(len(a), bool), (a, b)), shape=(count, count)), directed=False)
    corners, own = one_of(np.concatenate(rows), np.concatenate(cols), 8 * many)
    places = np.zeros((corners, 3), int)
    places[own] = (cells[:, None, :] + up[None]).reshape(-1, 3)
    ours, theirs = (np.concatenate(ends) for ends in zip(*beside))
    return own.reshape(many, 8).T, places, one_of(ours, theirs, many)[1]


def meshed(cells, stands, held, sides, h) -> Apart:
    """The `Apart` of the voxels `cells` (n, 3) of `h` mm in which the small cells `stands` (n, FINE ** 3) bool hold something: of it the body that has a voxel `held` (n,) bool."""
    import numpy as np
    from skfem import Basis, ElementHex1, ElementVector, MeshHex
    there = greatest(stands)
    corners, places, body = joined(cells, there, sides)
    kept = np.flatnonzero(np.isin(body, np.unique(body[held])) & there.any(axis=1))
    lost = 1.0 - there[kept].sum() / max(int(stands.sum()), 1)
    if lost > CRUMBS:
        raise MachineError('refused: %.1f %% of the piece hangs on nothing that is held: a slit goes all the way through it' % (100.0 * lost))
    corner, at = np.unique(corners[:, kept], return_inverse=True)
    mesh = MeshHex(h * places[corner].T.astype(float), at.reshape(8, -1).astype(np.int64))
    # one point an element: the basis is read for its numbering alone (`knee_topo.grid`)
    return Apart(mesh, Basis(mesh, ElementVector(ElementHex1()), intorder=1), kept, there[kept])
