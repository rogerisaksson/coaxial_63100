"""A stereo look's points kept where they are of one surface, in C (vision_plane.c), bit for bit.

    kept = vision_plane.kept(kept, disp, (down, across, every), grain, most)     # (H, W) bool; None without C

The numpy twin is `machine.eyes.surfaces.kept_twin`; the library is `tools.cores.vision`'s.
"""
import ctypes
import functools
import threading

import numpy as np

from tools.cores import vision


@functools.lru_cache(maxsize=None)
def _typed():
    """The vision library with its planes' function typed, None without C."""
    lib = vision.library()
    if lib is not None:
        lib.vs_plane_kept.argtypes = [ctypes.c_void_p] * 7
        lib.vs_plane_kept.restype = None
    return lib


@functools.lru_cache(maxsize=4)
def _scratch(_thread: int, npix: int):
    """A thread's room for a picture of `npix` pixels: its disparities' grains (npix,) int32, its points' scatters and
    their median's own (2 npix,) f64."""
    return np.empty(npix, dtype=np.int32), np.empty(2 * npix, dtype=np.float64)


def kept(kept_, disp, reach, grain: float, most: float):
    """`machine.eyes.surfaces.kept_twin` of a look's disparities `disp` (H, W) and the pixels `kept_` of them, `reach`
    (px down, px across, the lattice's step) in C, bit for bit; None without C or where the pictures are not laid
    alike."""
    lib = _typed()
    if lib is None or kept_.dtype != np.bool_ or disp.dtype != np.float64 or disp.shape != kept_.shape or disp.ndim != 2:
        return None
    was, d = np.ascontiguousarray(kept_), np.ascontiguousarray(disp)
    shape, told = np.array(was.shape + tuple(reach), dtype=np.int32), np.array((grain, most), dtype=np.float64)
    (grains, room), out = _scratch(threading.get_ident(), was.size), np.empty(was.shape, dtype=np.bool_)
    lib.vs_plane_kept(was.ctypes.data, d.ctypes.data, shape.ctypes.data, told.ctypes.data, grains.ctypes.data,
                      room.ctypes.data, out.ctypes.data)
    return out
