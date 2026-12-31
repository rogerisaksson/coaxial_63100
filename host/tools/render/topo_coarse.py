"""A piece's large soft moves taken in one stroke: what the steps of `topo_solve` go by.

    smooth = topo_coarse.laid(xp, add, basis, mats, keep, inverse)      # r -> M r, the steps' preconditioner, for loads (freedoms, loads)

`xp` is numpy or, on a card, cupy, `add` (to, at, what) what adds up where places meet: `np.add.at`, `cupyx.scatter_add`.

The steps of `topo_solve` go a voxel at a time by themselves: a long arm's bending, a clamp's lean on its drive, take as many as there are voxels
along it, many times over. Here the piece is parted in COARSE lumps or so, each moved and turned as one stiff body, and what the loads do to the
lumps is solved outright, a small dense matrix's work; the steps are left what is within a lump.
"""
from typing import Any

#: How many lumps a piece is parted in, about; how many voxels are laid in their stiffness at once; what is laid on the lumps' own
#: stiffness lest one with too few corners to turn has none, a share of it; the least of the stiffest move's a move has to be one at all.
COARSE, AT_ONCE, RIDGE, DEAD = 220, 1500, 1e-7, 1e-12
#: A lump's moves: three along, three round.
MOVES = 6


def _lumps(basis):
    """(the lump of each node, how many, each node's place from its lump's middle, a lump's side the length 1): cubes of the grid."""
    import numpy as np
    places = basis.mesh.p.T
    side = float(np.ptp(places[basis.mesh.t[:, 0]], axis=0).max())
    wide = max(2.0, np.ceil((len(places) / COARSE) ** (1.0 / 3.0))) * side
    spot = np.floor((places - places.min(axis=0)) / wide + 1e-6).astype(np.int64)
    lump = np.unique(spot, axis=0, return_inverse=True)[1].reshape(-1)
    count = int(lump.max()) + 1
    middle = np.stack([np.bincount(lump, places[:, k], count) for k in range(3)], axis=1) / np.bincount(lump, minlength=count)[:, None]
    return lump, count, (places - middle[lump]) / wide


def _moves(basis, lump, count, off):
    """(which, how much, how many moves): the lumps' moves each freedom goes with (freedoms, 3) - along its own axis, and round the two across it."""
    import numpy as np
    which, much, dofs = np.zeros((basis.N, 3), np.int64), np.zeros((basis.N, 3)), np.asarray(basis.nodal_dofs)
    for k in range(3):
        at, (i, j) = dofs[k], ((k + 1) % 3, (k + 2) % 3)
        which[at] = MOVES * lump[:, None] + np.array([k, 3 + i, 3 + j])
        much[at] = np.stack([np.ones(len(lump)), off[:, j], -off[:, i]], axis=1)      # known(a turn w moves r by w x r)
    return which, much, MOVES * count


def _stiffness(xp, add, basis, mats, lump, moves):
    """(count, count): what the lumps' `moves` (which, how much, count) meet through the voxels of `mats` [(24 x 24, a modulus a voxel)]. A voxel
    whose corners all go with one lump, and none of them held, bends nothing: only the others are laid."""
    import numpy as np
    which, much, count = moves
    ed, own = np.asarray(basis.element_dofs), lump[basis.mesh.t]
    still: Any = xp.abs(much).sum(axis=1) == 0.0
    held = (still.get() if hasattr(still, 'get') else still)[ed].any(axis=0)
    meets = np.nonzero((own != own[0]).any(axis=0) | held)[0]
    whole = xp.zeros(count * count)
    for first in range(0, len(meets), AT_ONCE):
        run = xp.asarray(meets[first:first + AT_ONCE])
        at = xp.asarray(ed)[:, run]
        go, how = which[at].transpose(0, 2, 1), much[at].transpose(0, 2, 1)          # (24, 3, voxels)
        stiff: Any = sum(local[:, :, None] * modulus[run] for local, modulus in mats)
        met = stiff[:, None, :, None, :] * how[:, :, None, None, :] * how[None, None, :, :, :]
        add(whole, (go[:, :, None, None, :] * count + go[None, None, :, :, :]).ravel(), met.ravel())
    return whole.reshape(count, count)


def laid(xp, add, basis, mats, keep, inverse):
    """What the steps go by: `inverse` (freedoms, 1) of each freedom's own stiffness, and the lumps' answer on top. `mats` [(a voxel's
    stiffness (24, 24), each voxel's modulus)], `keep` (freedoms, 1) the freedoms free to move. A move that nothing stiffens - a turn of a lump that
    is one corner, or a row of them - reads as the numbers' own rounding, 1e-27 where the others read 1e5: it is left out (DEAD). Taken for a stiffness
    it was divided by, the steps lost their way, and five prints that are well held were told as held by nothing."""
    lump, count, off = _lumps(basis)
    which, much, count = _moves(basis, lump, count, off)
    which, much = xp.asarray(which), xp.asarray(much) * keep
    whole = _stiffness(xp, add, basis, mats, lump, (which, much, count))
    own = xp.diag(whole)
    live = own > DEAD * own.max()
    size = xp.where(live, 1.0 / xp.sqrt(xp.where(live, own, 1.0)), 0.0)                       # each move by its own stiffness: all alike, 1 on the diagonal
    alike = 0.5 * (whole + whole.T) * size[:, None] * size[None, :] + xp.diag(xp.where(live, RIDGE, 1.0))
    solved = xp.linalg.inv(alike) * size[:, None] * size[None, :]
    solved = 0.5 * (solved + solved.T)

    def smooth(r):
        pull = xp.zeros((count, r.shape[1]))             # what pulls at each lump's moves, and the lumps' answer as each freedom's
        add(pull, which, much[:, :, None] * r[:, None, :])
        return inverse * r + (much[:, :, None] * (solved @ pull)[which]).sum(axis=1)
    return smooth
