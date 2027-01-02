"""The floor's relief in C (vision_relief.c), bit for bit: a look's heights kept, a lane's bins told.

    took = vision_relief.add(xyz, eye, heights, to, told)             # the rings written in place; None without C
    tops = vision_relief.along(heights, lane, bins, told)             # (b,) each bin's top, nan unseen; None without C

The numpy twins are `machine.eyes.relief.add_twin` and `along_twin`; the library is `tools.cores.vision`'s.
"""
import ctypes
import functools
import threading

import numpy as np

from tools.cores import vision

_LOCAL = threading.local()


@functools.lru_cache(maxsize=None)
def _typed():
    """The vision library with its relief's functions typed, None without C."""
    lib = vision.library()
    if lib is not None:
        lib.vs_relief_add.argtypes = [ctypes.c_void_p, ctypes.c_int64] + [ctypes.c_void_p] * 6
        lib.vs_relief_add.restype = None
        lib.vs_relief_along.argtypes = [ctypes.c_void_p] * 4
        lib.vs_relief_along.restype = ctypes.c_int32
    return lib


def _taken(cells: int):
    """Thread-local byte scratch per cell of a grid of `cells`, left 0 after each call."""
    buf = getattr(_LOCAL, 'taken', None)
    if buf is None or buf.size != cells:
        buf = np.zeros(cells, dtype=np.uint8)
        _LOCAL.taken = buf
    return buf


def add(xyz, eye, heights, to, told):
    """`machine.eyes.relief.add_twin` of a look's points `xyz` (n, 3) seen from `eye` into the rings `heights` (nx, nz,
    kept) float32 and their next places `to` (nx, nz) int64, in place, `told` (the grid's least x and z, a cell's edge,
    the heights taken between, the squares of the ranges taken between) in C, bit for bit; True, None without C or where
    the arrays are not laid so."""
    lib = _typed()
    if (lib is None or xyz.dtype != np.float64 or xyz.ndim != 2 or xyz.shape[1] != 3 or not xyz.flags.c_contiguous
            or heights.dtype != np.float32 or to.dtype != np.int64 or not heights.flags.c_contiguous
            or not to.flags.c_contiguous):
        return None
    shape, at = np.array(heights.shape, dtype=np.int32), np.ascontiguousarray(eye, dtype=np.float64)
    bounds = np.array(told, dtype=np.float64)
    lib.vs_relief_add(xyz.ctypes.data, len(xyz), at.ctypes.data, shape.ctypes.data, bounds.ctypes.data, heights.ctypes.data,
                      to.ctypes.data, _taken(to.size).ctypes.data)
    return True


def along(heights, lane, bins, told):
    """`machine.eyes.relief.along_twin` of the rings `heights` along `lane` (its start x and z, its way's x and z), the
    bins `bins` (the first's number, their count, the lane's cells either side, the heights a bin needs), `told` (the
    grid's least x and z, a cell's edge, the share) in C, bit for bit: (b,) f64; None without C, where the rings are not
    laid so or a bin's lane holds more than the C's room."""
    lib = _typed()
    if lib is None or heights.dtype != np.float32 or not heights.flags.c_contiguous:
        return None
    first, count, half, seen = bins
    shape = np.array(heights.shape + (first, count, half, seen), dtype=np.int32)
    said, out = np.array(tuple(lane) + tuple(told), dtype=np.float64), np.empty(count, dtype=np.float64)
    return out if lib.vs_relief_along(heights.ctypes.data, shape.ctypes.data, said.ctypes.data, out.ctypes.data) else None
