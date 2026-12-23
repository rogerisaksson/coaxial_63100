"""The map's voxels' covers in C (vision_covers.c): their joins and a layer's tops' reach, bit for bit.

    groups = vision_covers.met(on, moments, noise, origin, voxel, offsets, meets)   # [(i, j, k)]; None without C
    out = vision_covers.reach(cells, j, moments, noise, origin, voxel, meets)      # (nx, nz) bool; None without C

The numpy twins are `machine.eyes.covers.met_twin` and `reach_twin`; the library is `tools.cores.vision`'s.
"""
import ctypes
import functools
import threading

import numpy as np

from tools.cores import vision


@functools.lru_cache(maxsize=None)
def _typed():
    """The vision library with its covers' functions typed, None without C."""
    lib = vision.library()
    if lib is not None:
        i32, f64, vp = ctypes.c_int32, ctypes.c_double, ctypes.c_void_p
        lib.vs_voxel_met.argtypes = [vp, i32, i32, i32, vp, i32, vp, vp, f64, f64, f64, f64, f64,
                                     vp, vp, vp, vp, vp, vp, vp, vp, vp]
        lib.vs_voxel_met.restype = i32
        lib.vs_voxel_reach.argtypes = [vp, i32, i32, i32, i32, vp, vp, f64, f64, f64, f64, f64, vp]
        lib.vs_voxel_reach.restype = None
    return lib


@functools.lru_cache(maxsize=4)
def _scratch(_thread: int, nvox: int):
    """A thread's room for a map of `nvox` voxels: (places, the set's, their roots, counts) (nvox,) int32, its covers'
    (low ends, high ends, uncertainty) (nvox, 3) f64, their places (3 nvox,) int64, where their groups begin (nvox + 1,)
    int32."""
    return (np.empty(nvox, dtype=np.int32), np.empty(nvox, dtype=np.int32), np.empty(nvox, dtype=np.int32),
            np.empty(nvox, dtype=np.int32), np.empty(3 * nvox, dtype=np.float64), np.empty(3 * nvox, dtype=np.float64),
            np.empty(3 * nvox, dtype=np.float64), np.empty(3 * nvox, dtype=np.int64), np.empty(nvox + 1, dtype=np.int32))


def _fields(moments, noise, shape):
    """The map's `moments` (.., 7) and `noise` (.., 2) laid as C reads them over a grid of `shape`, None where they are
    not of it."""
    m = np.ascontiguousarray(moments, dtype=np.float64)
    nv = np.ascontiguousarray(noise, dtype=np.float64)
    return (m, nv) if m.shape == tuple(shape) + (7,) and nv.shape == tuple(shape) + (2,) else None


def met(on, moments, noise, origin, voxel, offsets, meets):
    """`machine.eyes.covers.met_twin`'s groups of the set voxels of `on` (nx, ny, nz) in C, bit for bit: each a tuple
    of its (i, j, k) index arrays, the least voxel's group first; None without C."""
    lib = _typed()
    grid = np.ascontiguousarray(on, dtype=np.uint8)
    told = _fields(moments, noise, grid.shape) if grid.ndim == 3 else None
    if lib is None or told is None:
        return None
    offs = np.ascontiguousarray(offsets, dtype=np.int32).reshape(-1, 3)
    nx, ny, nz = grid.shape
    places, at, parent, counts, lo, hi, tol, coords, starts = _scratch(threading.get_ident(), grid.size)
    n = lib.vs_voxel_met(grid.ctypes.data, nx, ny, nz, offs.ctypes.data, len(offs), told[0].ctypes.data,
                         told[1].ctypes.data, float(origin[0]), float(origin[1]), float(origin[2]), float(voxel),
                         float(meets), places.ctypes.data, at.ctypes.data, parent.ctypes.data, counts.ctypes.data,
                         lo.ctypes.data, hi.ctypes.data, tol.ctypes.data, coords.ctypes.data, starts.ctypes.data)
    if n == 0:
        return []
    k = int(starts[n])
    laid = coords[:3 * k].reshape(3, k).copy()
    st = starts[:n + 1].tolist()
    return [(laid[0, a:b], laid[1, a:b], laid[2, a:b]) for a, b in zip(st, st[1:])]


def reach(cells, j, moments, noise, origin, voxel, meets):
    """`machine.eyes.covers.reach_twin` of layer `j`'s tops `cells` (nx, nz) in C, bit for bit: those tops and each one's
    four neighbours its points' cover reaches the edge to; None without C."""
    lib = _typed()
    grid = np.ascontiguousarray(cells, dtype=np.uint8)
    if lib is None or grid.ndim != 2:
        return None
    m = np.ascontiguousarray(moments, dtype=np.float64)
    told = _fields(moments, noise, (grid.shape[0], m.shape[1], grid.shape[1])) if m.ndim == 4 else None
    if told is None:
        return None
    out = np.empty(grid.shape, dtype=np.uint8)
    lib.vs_voxel_reach(grid.ctypes.data, int(j), grid.shape[0], m.shape[1], grid.shape[1], told[0].ctypes.data,
                       told[1].ctypes.data, float(origin[0]), float(origin[1]), float(origin[2]), float(voxel),
                       float(meets), out.ctypes.data)
    return out.view(np.bool_)
