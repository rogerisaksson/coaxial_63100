"""The voxel FE's displacements: conjugate gradients on the processor, or matrix-free on a card.

    from tools.render import topo_solve
    us = topo_solve.moved(basis, k0, young, loads, free, starts, also)   # [displacements], a load case each

The processor lays the stiffness matrix and solves it by Jacobi-preconditioned conjugate gradients (scipy) - or, `thin`, a plate a
voxel thick, by one sparse factor for all its loads: a plate bends thousands of times softer than it stretches, and the
steps go with the root of that; a side plate of 3 700 voxels took 26 s in steps, 0.4 by its factor, 4e-6 apart. With
FE_GPU set to 1 and a card that answers (`host/requirements-cuda13.txt`, `-cuda12`), the same iteration runs on the card with no
matrix laid - each voxel's 24 x 24 stiffness gathered, applied and scattered - in a few arrays the size of the mesh.

A factorised matrix fills: the knee's spigot held 4.3 GB at 2 mm and 9.9 at 1.5, all of a desk's at 1, where these steps hold 38 kB a voxel. What no
step can solve is refused, told: a mesh that is no one sound body, held (`mesh_checked.bricks`, before anything is laid), a freedom nothing stiffens -
Jacobi's step divides by it -, a load that is no number or that pulls at nothing, an answer STEPS_MOST steps did not reach, which was read as one.
"""
from typing import Any

from machine.errors import MachineError
from tools.dev import background

#: The environment's word that solves on a CUDA card (its CuPy, `tools.setup.packages.CARDS`): 1 there, the processor else.
FE_GPU = 'COAXIAL_FE_GPU'
#: The most steps a load case's conjugate gradients take.
STEPS_MOST = 8000
#: What may be left of a load, a share of it; how much nearer than that the card's steps go before what is left is told anew; how often they look, steps.
GOAL, NEARER, LOOK = 1e-4, 0.9, 10
#: The card's memory a run of loads may fill, GB, and of what others leave free on it, a share; how many arrays of a number a voxel's freedom it
#: holds at once.
BATCH_GB, SPARED, WORK = 3.0, 0.5, 4.0
#: What is told where they do not reach the answer.
UNREACHED = 'refused: the finite elements reached no answer in %d steps: a part of the piece that nothing holds?'


def moved(basis, k0, young, loads, free, starts, also=None, *, thin=False, goal=GOAL, cut=None):
    """[displacements] of the load cases by conjugate gradients."""
    background.capped()
    import numpy as np
    from scipy.sparse import coo_matrix
    from tools.render import mesh_checked
    held = np.ones(basis.N, bool)
    held[free] = False
    mesh_checked.bricks(basis.mesh.p.T, basis.mesh.t.T, held[basis.nodal_dofs].T, 'this piece')
    card = _card()
    if card is not None:                                 # on the card, no matrix laid (`FE_GPU`, `_on_card`)
        return _on_card(card, basis, k0, young, loads, free, starts, also=also, share=goal, cut=cut)
    ed = basis.element_dofs.astype(np.int32)
    n = ed.shape[1]
    rows = np.broadcast_to(ed[:, None, :], (24, 24, n)).ravel()
    cols = np.broadcast_to(ed[None, :, :], (24, 24, n)).ravel()
    each = k0[:, :, None] * young[None, None, :]
    for more, moduli in also or ():
        each = each + more[:, :, None] * moduli[None, None, :]
    if cut is not None:
        each[:, :, cut[0]] = np.moveaxis(cut[1], 0, 2)
    stiff = coo_matrix((each.ravel(), (rows, cols)), shape=(basis.N, basis.N)).tocsr()[free][:, free]
    del rows, cols, each
    held = stiff.diagonal()
    _solvable(np.count_nonzero(~(held > 0.0)), [f[free] for f in loads])
    solve = _factored(stiff) if thin else _stepped(stiff, _smooth(basis, [(k0, young), *(also or ())], free, held), goal)
    out = []
    for k, f in enumerate(loads):
        starts[k] = solve(f[free], starts[k])
        u = np.zeros(basis.N)
        u[free] = starts[k]
        out.append(u)
    return out


def _smooth(basis, mats, free, held) -> Any:
    """What the processor's steps go by: each freedom's own stiffness, `held`, with the piece's large moves solved outright (`topo_coarse`)."""
    import numpy as np
    from scipy.sparse.linalg import LinearOperator
    from tools.render import topo_coarse
    keep, inverse = np.zeros((basis.N, 1), bool), np.zeros((basis.N, 1))
    keep[free], inverse[free, 0] = True, 1.0 / held
    smooth = topo_coarse.laid(np, np.add.at, basis, mats, keep, inverse)

    def by(r):
        whole = np.zeros((basis.N, 1))
        whole[free, 0] = np.ravel(r)
        return smooth(whole)[free, 0]
    operator: Any = LinearOperator
    return operator((len(free), len(free)), matvec=by, dtype=float)


def _stepped(stiff, pre, goal):
    """(a load, where to begin) -> its answer on `stiff` by conjugate gradients, `pre` Jacobi's."""
    from scipy.sparse.linalg import cg

    def solve(f, x0):
        x, left = cg(stiff, f, x0=x0, rtol=goal, maxiter=STEPS_MOST, M=pre)
        if left:
            raise MachineError(UNREACHED % STEPS_MOST)
        return x
    return solve


def _factored(stiff):
    """(a load, what is not read) -> its answer on `stiff` by its one factor."""
    from scipy.sparse.linalg import splu
    factor = splu(stiff.tocsc(), permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0.0, options={'SymmetricMode': True})
    return lambda f, _x0: factor.solve(f)


def _solvable(loose, loads):
    """Raises where no step solves it: `loose` freedoms nothing stiffens, or a load of `loads` that is no number."""
    import numpy as np
    if loose:
        raise MachineError('refused: %d freedoms nothing stiffens: a voxel of no modulus, or of one that is no number' % loose)
    lost = [k for k, f in enumerate(loads) if not np.isfinite(f).all()]
    if lost:
        raise MachineError('refused: the loads %s are no numbers: what they were divided by was nought' % lost)
    idle = [k for k, f in enumerate(loads) if not np.any(f)]
    if idle:
        raise MachineError('refused: the loads %s pull at nothing that can move: a patch with no voxel left? The piece would read as holding for ever' % idle)


def _on_card(card, basis, k0, young, loads, free, starts, *, also, share, cut=None):
    """`moved` on the card with no stiffness matrix laid: every voxel is the same cube, so K u is each element's
    corners gathered, its 24 x 24 stiffness times its modulus applied, and scattered back - a few arrays the size
    of the mesh, where the matrix took gigabytes. Conjugate gradients, Jacobi's diagonal with the piece's
    large moves solved outright (`topo_coarse`), as many loads in the same steps as BATCH_GB holds. In numbers half as long a step took half
    the time, and there were five times as many: their noise is what the large moves are made of."""
    import numpy as np
    cp, _csp, _spl = card
    import cupyx
    from tools.render import topo_coarse
    ed, size, at = cp.asarray(basis.element_dofs.astype(np.int64)), basis.N, cp.asarray(free)
    keep = cp.zeros((size, 1), dtype=bool)
    keep[at] = True
    mats = [(cp.asarray(local), cp.asarray(modulus)) for local, modulus in [(k0, young), *(also or ())]]
    which, own = (np.zeros(0, np.int64), np.zeros((0, 24, 24))) if cut is None else cut
    whole, sides, own = cp.ones(ed.shape[1]), ed[:, cp.asarray(which)], cp.asarray(own)          # what a face goes through goes by its own
    whole[cp.asarray(which)] = 0.0

    def stiff(u):                                        # K u of a run of loads (freedoms, loads)
        got, part = cp.zeros(u.shape), u[ed]
        for local, modulus in mats:
            cupyx.scatter_add(got, ed, cp.tensordot(local, part, 1) * (modulus * whole)[None, :, None])
        cupyx.scatter_add(got, sides, cp.einsum('mij,jml->iml', own, u[sides]))
        return got * keep
    diagonal = cp.zeros(size)
    for local, modulus in mats:
        cupyx.scatter_add(diagonal, ed, cp.diag(local)[:, None] * modulus * whole)
    cupyx.scatter_add(diagonal, sides, cp.einsum('mii->im', own))
    _solvable(int(cp.count_nonzero(keep[:, 0] & ~(diagonal > 0.0))), [f[free] for f in loads])
    inverse = cp.where(keep[:, 0], 1.0 / cp.where(diagonal > 0.0, diagonal, 1.0), 0.0)[:, None]
    smooth, out = topo_coarse.laid(cp, cupyx.scatter_add, basis, mats, keep, inverse), []
    many = max(1, int(min(BATCH_GB * 1e9, SPARED * cp.cuda.Device().mem_info[0]) / (WORK * 8.0 * ed.size)))
    for first in range(0, len(loads), many):
        run = range(first, min(first + many, len(loads)))
        b, x = cp.zeros((size, len(run))), cp.zeros((size, len(run)))
        for j, k in enumerate(run):
            b[at, j] = cp.asarray(loads[k][free])
            if starts[k] is not None:
                x[at, j] = cp.asarray(starts[k])
        goal, left = share * cp.linalg.norm(b, axis=0), STEPS_MOST
        while left > 0:                                  # the steps' own count of what is left, held against K x itself
            r = b - stiff(x)
            if not bool(cp.isfinite(cp.linalg.norm(r, axis=0)).all()):
                raise MachineError('refused: the steps lost their numbers: a singular mesh, or a load without end')
            if bool((cp.linalg.norm(r, axis=0) <= goal).all()):
                break
            more, took = _stepped_on(cp, stiff, smooth, r, NEARER * goal, left)
            x, left = x + more, left - took
        else:
            raise MachineError(UNREACHED % STEPS_MOST)
        for j, k in enumerate(run):
            u = cp.asnumpy(x[:, j])
            starts[k] = u[free]
            out.append(u)
    return out


def _stepped_on(cp, stiff, smooth, r, goal, most):
    """(x, the steps it took): the conjugate gradients' answer to the loads `r` (freedoms, loads), each till what is left of it is under its
    `goal`, looked at every LOOK steps, `most` of them at the most."""
    x, z = cp.zeros_like(r), smooth(r)
    p, rz, live, took = z.copy(), (r * z).sum(axis=0), cp.linalg.norm(r, axis=0) > goal, 0
    bent = cp.zeros_like(live)
    over = lambda up, low: cp.where((up > 0.0) & (low > 0.0), up / cp.where(low > 0.0, low, 1.0), 0.0)
    while took < most and bool(live.any()):
        for _step in range(LOOK):
            q = stiff(p)
            pq = (p * q).sum(axis=0)
            bent |= live & (rz > 0.0) & ~(pq > 0.0)
            step = live * over(rz, pq)
            x += step * p
            r = r - step * q
            z = smooth(r)
            rz, last = (r * z).sum(axis=0), rz
            p = z + live * over(rz, last) * p
        if bool(bent.any()):
            raise MachineError('refused: non-positive curvature in conjugate gradient: singular mesh')
        took += LOOK
        live = cp.linalg.norm(r, axis=0) > goal
    return x, took


def _card():
    """(cupy, its sparse matrices, their solvers) where FE_GPU asks for the card and one answers, else None: the
    solve stays on the processor by default - a card's last bits are not a processor's, and a shaped piece's cut
    must be the same on every desk and in CI."""
    import os
    if os.environ.get(FE_GPU, '0') != '1':
        return None
    try:
        import cupy
        import cupyx.scipy.sparse as csp
        import cupyx.scipy.sparse.linalg as spl
        cupy.cuda.runtime.getDeviceCount()
    except Exception:                                    # no card, no driver, no cupy: the processor's solve
        return None
    return cupy, csp, spl
