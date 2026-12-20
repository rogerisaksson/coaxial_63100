"""A footprint's floor axes by the text's fit: the least-area rectangle's, or the principal ones.

    a, b = footprints.fitted(at, voxel)     # the footprint's cells `at` (n, 2): its longer axis, its shorter
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.eyes.grids import convex_xy


def least_area(at, voxel):
    """(a, b) the floor axes of the least-area rectangle round points `at` (n, 2), a its longer: over
    their hull's edges' directions, each extent a voxel wider (rotating calipers). The hull of the points as python's
    floats - the same doubles, the same arithmetic -: of numpy's scalars its chain's crosses were 35 ms a look."""
    h = convex_xy(at)
    e = np.roll(h, -1, axis=0) - h
    th = libm.arctan2(e[:, 1], e[:, 0]) % (0.5 * math.pi)
    c, s = libm.cos(th), libm.sin(th)
    along, across = np.ptp(h @ np.stack([c, s]), axis=0) + voxel, np.ptp(h @ np.stack([-s, c]), axis=0) + voxel
    k = int(np.argmin(along * across))
    a, b = np.array([c[k], s[k]]), np.array([-s[k], c[k]])
    return (a, b) if along[k] >= across[k] else (b, -a)


def principal(at, voxel):
    """(a, b) the principal axes of points `at` (n, 2), a the larger's."""
    mean = at.mean(axis=0)
    _w, v = np.linalg.eigh((at - mean).T @ (at - mean) / len(at))
    return v[:, 1], v[:, 0]


#: A footprint's floor axes by the text's fit (`orient-stereo-footprints`); an extension's fit its own entry.
FITS = {':min-area-rectangle': least_area, ':principal-axes': principal}


def fitted(at, voxel):
    """(a, b) the floor axes of a footprint's cells `at` (n, 2) by the wayfinder's texts' fit (`FITS`)."""
    from machine.way import obstacles
    return FITS[obstacles.laws()['obstacle-boxes']['footprint-fit']](at, voxel)
