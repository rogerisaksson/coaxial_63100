"""The map's voxels' covers by their points, two one where their covers meet within their uncertainty.

A voxel's points cover what lies in it: along each axis their mean -+ root 3 sd (a uniform cover's), their spread less
their depth noise's (`noise.spread`), held to the cell; a voxel of no points its cell. Each end is as uncertain as the
points' noise and their mean's standard error. Two neighbours are one where their covers meet along each axis - across
their shared face, and overlapping where they lie side by side - within MEETS of that uncertainty: the text's association
confidence (`assimilate-semantic-quadrics`, its chi2 gate on two degrees of freedom) on one. A cell of strays a voxel
off a face - a stereo's edge drawn past a chair into the space before a wall - is then not of the face, and a top's
reach a cell round is its points' where they reach its cell's edge (`reach`). The joins and the reach run in the
vision's C (`tools.cores.vision_covers`), their numpy the twins (`met_twin`, `reach_twin`) where it is not built.

    lo, hi, tol = covers.covers(moments, noise, flat, shape, origin, voxel)   # (n, 3) each, x y z
    groups = covers.met(on, moments, noise, origin, voxel, offsets)            # `grids.joined`'s, by the evidence
    out = covers.reach(cells, j, moments, noise, origin, voxel)                # (nx, nz) a layer's tops and their reach
"""
import math

from machine import libm
from machine.eyes.grids import joined_if
from machine.texts import kernel

_GATE = kernel.node('assimilate-semantic-quadrics', 'quadric-registry')['gate-threshold']


#: Where the erf's series ends, a term's share of its sum, unitless: under half a double's last bit of the sum (2^-53).
SERIES_END = 1e-17


def _erf(x):
    """erf(x) of its Maclaurin series, 2 / root pi times the sum of (-1)^n x^(2n+1) / (n! (2n+1)) to the first term under
    SERIES_END of it: sums and products alone, one set of bits on every machine (the platform's erf parts between them)."""
    term = total = x
    n = 0
    while abs(term) > SERIES_END * abs(total):
        n += 1
        term *= -x * x / n
        total += term / (2 * n + 1)
    return 2.0 / math.sqrt(math.pi) * total


def _z(p):
    """The normal deviate a two-sided share `p` lies within: erf(z / root 2) = p, by bisection on [0, 10]."""
    lo, hi = 0.0, 10.0
    while hi - lo > 1e-12:
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if _erf(mid / math.sqrt(2.0)) < p else (lo, mid)
    return 0.5 * (lo + hi)


#: Two covers' ends meet within this many of their uncertainty: the text's gate's confidence (chi2 on two degrees of
#: freedom, 1 - e^(-gate / 2)) on one axis.
MEETS = _z(1.0 - libm.exp(-0.5 * _GATE))


def covers(moments, noise, flat, shape, origin, voxel):
    """((n, 3) low and high ends along x, y, z of the voxels `flat`' points' covers, (n, 3) each end's uncertainty) of a
    map's `moments` (.., 7) and depth `noise` (.., 2, x and z summed), its grid `shape`, its cells' `origin` (x, y, z)
    and `voxel` edge."""
    import numpy as np
    i, j, k = np.unravel_index(flat, shape)
    cell_lo = np.column_stack([origin[0] + i * voxel, origin[1] + j * voxel, origin[2] + k * voxel])
    # a cell's high edge the next cell's low one, laid alike: two touching covers part by no rounding
    cell_hi = np.column_stack([origin[0] + (i + 1) * voxel, origin[1] + (j + 1) * voxel, origin[2] + (k + 1) * voxel])
    m, nv = moments.reshape(-1, 7)[flat], noise.reshape(-1, 2)[flat]
    n = m[:, 0]
    c = np.maximum(n, 1.0)[:, None]
    mean = m[:, [1, 5, 3]] / c
    var = np.maximum(m[:, [2, 6, 4]] / c - mean * mean, 0.0)
    told = np.column_stack([nv[:, 0], np.zeros(len(n)), nv[:, 1]]) / c
    half = math.sqrt(3.0) * np.sqrt(np.maximum(var - told, 0.0))
    lo, hi = np.clip(mean - half, cell_lo, cell_hi), np.clip(mean + half, cell_lo, cell_hi)
    tol = np.sqrt(told + var / c)
    none = n <= 0.0
    lo[none], hi[none], tol[none] = cell_lo[none], cell_hi[none], 0.0
    return lo, hi, tol


def met(on, moments, noise, origin, voxel, offsets):
    """`met_twin`'s groups in C (`vision_covers.met`), numpy's own without it."""
    from tools.cores import vision_covers
    got = vision_covers.met(on, moments, noise, origin, voxel, offsets, MEETS)
    return met_twin(on, moments, noise, origin, voxel, offsets) if got is None else got


def met_twin(on, moments, noise, origin, voxel, offsets):
    """`met` in numpy alone, vision_covers.c's vs_voxel_met bit for bit: the connected groups of the voxels `on`
    (`grids.joined`'s order), two neighbours by `offsets` one where their covers (`covers`) meet along each axis within
    MEETS of their ends' uncertainty."""
    import numpy as np
    flat = np.flatnonzero(on)
    lo, hi, tol = covers(moments, noise, flat, on.shape, origin, voxel)

    def meets(a, b, off):
        ok = np.ones(len(a), bool)
        for ax in range(3):
            gap = (lo[b, ax] - hi[a, ax] if off[ax] > 0 else lo[a, ax] - hi[b, ax] if off[ax] < 0
                   else np.maximum(lo[b, ax] - hi[a, ax], lo[a, ax] - hi[b, ax]))
            ok &= gap <= MEETS * np.sqrt(tol[a, ax] * tol[a, ax] + tol[b, ax] * tol[b, ax])
        return ok
    return joined_if(on, offsets, meets)


def reach(cells, j, moments, noise, origin, voxel):
    """`reach_twin`'s in C (`vision_covers.reach`), numpy's own without it."""
    from tools.cores import vision_covers
    got = vision_covers.reach(cells, j, moments, noise, origin, voxel, MEETS)
    return reach_twin(cells, j, moments, noise, origin, voxel) if got is None else got


def reach_twin(cells, j, moments, noise, origin, voxel):
    """`reach` in numpy alone, vision_covers.c's vs_voxel_reach bit for bit: (nx, nz) layer `j`'s tops `cells` and each
    one's four neighbours its points' cover reaches the edge to within MEETS of its uncertainty (`covers`): a cell round
    where the evidence holds it."""
    import numpy as np
    out = cells.copy()
    i, k = np.nonzero(cells)
    if not len(i):
        return out
    shape = (cells.shape[0], moments.shape[1], cells.shape[1])
    lo, hi, tol = covers(moments, noise, (i * shape[1] + j) * shape[2] + k, shape, origin, voxel)
    x0, z0 = origin[0] + i * voxel, origin[2] + k * voxel
    x1, z1 = origin[0] + (i + 1) * voxel, origin[2] + (k + 1) * voxel
    for di, dk, ok in ((-1, 0, lo[:, 0] - MEETS * tol[:, 0] <= x0), (1, 0, hi[:, 0] + MEETS * tol[:, 0] >= x1),
                       (0, -1, lo[:, 2] - MEETS * tol[:, 2] <= z0), (0, 1, hi[:, 2] + MEETS * tol[:, 2] >= z1)):
        ii, kk = i[ok] + di, k[ok] + dk
        inside = (ii >= 0) & (ii < cells.shape[0]) & (kk >= 0) & (kk < cells.shape[1])
        out[ii[inside], kk[inside]] = True
    return out
