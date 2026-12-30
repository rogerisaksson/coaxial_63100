"""A footprint's floor axes by the text's fit: the least-area rectangle's, or the principal ones.

    a, b = footprints.fitted(at, voxel)     # the footprint's cells `at` (n, 2): its longer axis, its shorter
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.eyes.grids import convex_xy, grown

#: Minimum surface voxels, floor cell span, and observed interior free cells to split a concave bridged surface.
_SURFACE_SPLIT_MIN, _SURFACE_SPAN_MIN, _SURFACE_CARVED_MIN, _PAD_CELLS = 4, 2, 2, 1


def least_area(at, voxel):
    """(a, b) the floor axes of the least-area rectangle round points `at` (n, 2), a its longer: over
    their hull's edges' directions, each extent a voxel wider (rotating calipers). The hull of the points as python's
    floats - the same doubles, the same arithmetic -: of numpy's scalars its chain's crosses were 35 ms a look."""
    h = convex_xy(at)
    e = np.roll(h, -1, axis=0) - h
    th = libm.arctan2(e[:, 1], e[:, 0]) % (0.5 * math.pi)
    c, s = libm.cos(th), libm.sin(th)
    along, across = np.ptp(blas.mm(h, np.stack([c, s])), axis=0) + voxel, np.ptp(blas.mm(h, np.stack([-s, c])), axis=0) + voxel
    k = int(np.argmin(along * across))
    a, b = np.array([c[k], s[k]]), np.array([-s[k], c[k]])
    return (a, b) if along[k] >= across[k] else (b, -a)


def principal(at, voxel):
    """(a, b) the principal axes of points `at` (n, 2), a the larger's."""
    mean = at.mean(axis=0)
    _w, v = blas.eigh(blas.mm((at - mean).T, at - mean) / len(at))
    return v[:, 1], v[:, 0]


#: A footprint's floor axes by the text's fit (`orient-stereo-footprints`); an extension's fit its own entry.
FITS = {':min-area-rectangle': least_area, ':principal-axes': principal}


def fitted(at, voxel):
    """(a, b) the floor axes of a footprint's cells `at` (n, 2) by the wayfinder's texts' fit (`FITS`)."""
    from machine.way import obstacles
    return FITS[obstacles.laws()['obstacle-boxes']['footprint-fit']](at, voxel)


def surface_pieces(at, free, told):
    """[(i, j, k)] a surface's cells `at` whole where convex or unseen within, a concave bridge split round the free
    space seen between its parts, in their hull (`vision_voxel.c`'s `vs_surface_split`, its twin where no C is): counted
    in their rectangle, the free floor at two of a bed's rounded corners cut it across the middle, and its halves offered
    no side to lie down from."""
    if len(at[0]) <= _SURFACE_SPLIT_MIN:
        return [at]
    from tools.cores import vision_regions
    got = vision_regions.surface_pieces(at, free, told, fitted, (_SURFACE_SPAN_MIN, _SURFACE_CARVED_MIN))
    return surface_pieces_twin(at, free, told) if got is None else got


def _carving(ii, kk, seen_free):
    """Which side of a piece's middle each of its cells (`ii`, `kk`) lies along it, and the cells between them seen free."""
    lo_i, hi_i, lo_k, hi_k, pad = int(ii.min()), int(ii.max()), int(kk.min()), int(kk.max()), _PAD_CELLS
    pts = np.column_stack([ii, kk]).astype(float)
    a, off, hull = fitted(pts, 1.0)[0], pts - pts.mean(axis=0), convex_xy(pts)
    along, edge = off[:, 0] * a[0] + off[:, 1] * a[1], np.roll(hull, -1, axis=0) - hull
    gi, gk = np.meshgrid(np.arange(lo_i, hi_i + 1), np.arange(lo_k, hi_k + 1), indexing='ij')
    between = np.logical_and.reduce([ex * (gk - y) - ey * (gi - x) >= 0.0 for (x, y), (ex, ey) in zip(hull, edge)])
    occ_sub = np.zeros((hi_i - lo_i + 2 * pad + 1, hi_k - lo_k + 2 * pad + 1), bool)
    occ_sub[ii - lo_i + pad, kk - lo_k + pad] = True
    near_sub = grown(occ_sub, pad)[pad:-pad, pad:-pad]
    carved = seen_free[lo_i:hi_i + 1, lo_k:hi_k + 1] & between & ~near_sub
    return along, carved


def surface_pieces_twin(at, free, told):
    """`surface_pieces` in numpy, the bit-exact oracle of `vision_voxel.c`'s `vs_surface_split`."""
    i0, j0, k0 = at
    j_med = int(np.median(j0))
    seen_free = free[:, j_med, :] > told[:, j_med, :]
    out, todo = [], [np.arange(len(i0))]
    while todo:
        n = todo.pop()
        ii, kk = i0[n], k0[n]
        wide = min(int(np.ptp(ii)), int(np.ptp(kk))) >= _SURFACE_SPAN_MIN
        along, carved = _carving(ii, kk, seen_free) if wide else (np.zeros(0), np.zeros(0, bool))
        if int(carved.sum()) >= _SURFACE_CARVED_MIN and (along >= 0.0).any() and (along < 0.0).any():
            todo += [n[along >= 0.0], n[along < 0.0]]
            continue
        out.append((i0[n], j0[n], k0[n]))
    return out
