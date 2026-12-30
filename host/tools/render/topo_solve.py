"""The voxel FE's displacements: conjugate gradients on the processor, or matrix-free on a card.

    from tools.render import topo_solve
    us = topo_solve.moved(basis, k0, young, loads, free, starts, also)   # [displacements], a load case each

The processor lays the stiffness matrix and solves it by Jacobi-preconditioned conjugate gradients (scipy). With
FE_GPU set to 1 and a card that answers (`host/requirements-gpu.txt`), the same iteration runs on the card with no
matrix laid - each voxel's 24 x 24 stiffness gathered, applied and scattered - in a few arrays the size of the mesh.

A factorised matrix fills: the knee's spigot held 4.3 GB at 2 mm and 9.9 at 1.5, all of a desk's at 1, where these steps hold 38 kB a voxel. What no
step can solve is refused, told: a freedom nothing stiffens - Jacobi's step divides by it -, a load that is no number, an answer STEPS_MOST steps
did not reach, which was read as one.
"""
from machine.errors import MachineError
from tools.dev import background

#: The environment's word that solves on a CUDA card (`host/requirements-gpu.txt`): 1 there, the processor else.
FE_GPU = 'COAXIAL_FE_GPU'
#: The most steps a load case's conjugate gradients take.
STEPS_MOST = 8000
#: What is told where they do not reach the answer.
UNREACHED = 'refused: the finite elements reached no answer in %d steps: a part of the piece that nothing holds?'


def moved(basis, k0, young, loads, free, starts, also=None):
    """[displacements] of the load cases by conjugate gradients, each from `starts`' (left there for the next);
    `also` [(a voxel's stiffness, each voxel's modulus)] more materials laid in with the first."""
    background.capped()
    import numpy as np
    from scipy.sparse import coo_matrix, diags
    from scipy.sparse.linalg import cg
    card = _card()
    if card is not None:                                 # on the card, no matrix laid (`FE_GPU`, `_on_card`)
        return _on_card(card, basis, k0, young, loads, free, starts, also=also)
    ed = basis.element_dofs.astype(np.int32)
    n = ed.shape[1]
    rows = np.broadcast_to(ed[:, None, :], (24, 24, n)).ravel()
    cols = np.broadcast_to(ed[None, :, :], (24, 24, n)).ravel()
    each = k0[:, :, None] * young[None, None, :]
    for more, moduli in also or ():
        each = each + more[:, :, None] * moduli[None, None, :]
    stiff = coo_matrix((each.ravel(), (rows, cols)), shape=(basis.N, basis.N)).tocsr()[free][:, free]
    del rows, cols, each
    held = stiff.diagonal()
    _solvable(np.count_nonzero(~(held > 0.0)), [f[free] for f in loads])
    pre = diags(1.0 / held)                              # Jacobi's: the diagonal's inverse

    def solve(f, x0):
        x, left = cg(stiff, f, x0=x0, rtol=1e-4, maxiter=STEPS_MOST, M=pre)
        if left:
            raise MachineError(UNREACHED % STEPS_MOST)
        return x
    out = []
    for k, f in enumerate(loads):
        starts[k] = solve(f[free], starts[k])
        u = np.zeros(basis.N)
        u[free] = starts[k]
        out.append(u)
    return out


def _solvable(loose, loads):
    """Raises where no step solves it: `loose` freedoms nothing stiffens, or a load of `loads` that is no number."""
    import numpy as np
    if loose:
        raise MachineError('refused: %d freedoms nothing stiffens: a voxel of no modulus, or of one that is no number' % loose)
    lost = [k for k, f in enumerate(loads) if not np.isfinite(f).all()]
    if lost:
        raise MachineError('refused: the loads %s are no numbers: what they were divided by was nought' % lost)


def _on_card(card, basis, k0, young, loads, free, starts, *, also):
    """`moved` on the card with no stiffness matrix laid: every voxel is the same cube, so K u is each element's
    corners gathered, its 24 x 24 stiffness times its modulus applied, and scattered back - a few arrays the size
    of the mesh, where the matrix took gigabytes. Conjugate gradients, Jacobi's diagonal, the processor's tolerance."""
    import numpy as np
    cp, _csp, _spl = card
    import cupyx
    ed = cp.asarray(basis.element_dofs.astype(np.int64))
    flat, size = ed.ravel(), basis.N
    mats = [(cp.asarray(k0), cp.asarray(young))] + [(cp.asarray(more), cp.asarray(mod)) for more, mod in also or ()]
    keep = cp.zeros(size, dtype=bool)
    keep[cp.asarray(free)] = True

    def stiff(u):
        got = cp.zeros(size)
        part = u[ed]
        for local, modulus in mats:
            cupyx.scatter_add(got, flat, ((local @ part) * modulus).ravel())
        return got * keep
    diagonal = cp.zeros(size)
    for local, modulus in mats:
        cupyx.scatter_add(diagonal, flat, (cp.diag(local)[:, None] * modulus).ravel())
    _solvable(int(cp.count_nonzero(keep & ~(diagonal > 0.0))), [f[free] for f in loads])
    inverse = cp.where(keep, 1.0 / cp.where(diagonal > 0.0, diagonal, 1.0), 0.0)
    out = []
    for k, f in enumerate(loads):
        b = cp.zeros(size)
        b[cp.asarray(free)] = cp.asarray(f[free])
        x = cp.zeros(size)
        if starts[k] is not None:
            x[cp.asarray(free)] = cp.asarray(starts[k])
        r = b - stiff(x)
        z = inverse * r
        p, rz, goal = z.copy(), float(r @ z), 1e-4 * float(cp.linalg.norm(b))
        for _step in range(STEPS_MOST):
            if float(cp.linalg.norm(r)) <= goal:
                break
            q = stiff(p)
            step = rz / float(p @ q)
            x += step * p
            r -= step * q
            z = inverse * r
            rz, last = float(r @ z), rz
            p = z + (rz / last) * p
        else:
            raise MachineError(UNREACHED % STEPS_MOST)
        u = cp.asnumpy(x)
        starts[k] = u[free]
        out.append(u)
    return out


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
