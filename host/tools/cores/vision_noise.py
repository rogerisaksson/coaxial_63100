"""A look's disparity noise told on its map's tops in C (vision_voxel.c's vs_voxel_noise), bit for bit.

    sd = vision_noise.told(chart, xyz, eye, fvb, top, hits_min=3, mad=1.4826, origin=(x0, y0, z0))   # px; None no C

The numpy twin is `machine.eyes.noise.told_twin`; the library and its types are `tools.cores.vision`'s.
"""
import functools
import threading

import numpy as np

from tools.cores import vision


@functools.lru_cache(maxsize=8)
def _scratch(_thread: int, nvox: int, cap: int):
    """(counts (nvox,) int32, sums (nvox,) f64, sizes (cap,) f64) of a thread's map of `nvox` voxels and its looks of
    `cap` points at most: the voxels' kept at rest between looks by the C, the sizes its own each look."""
    return np.zeros(nvox, dtype=np.int32), np.zeros(nvox, dtype=np.float64), np.empty(cap, dtype=np.float64)


def told(chart, xyz, eye, fvb: float, top, *, hits_min: int, mad: float, origin):
    """`machine.eyes.noise.told_twin` of points `xyz` (n, 3) seen from `eye` on the tops `top` (nx, ny, nz) of `chart`
    (`voxels.Map`, its voxels' corner `origin` (x, y, z)) in C, bit for bit; None without C."""
    lib = vision.library()
    if lib is None:
        return None
    pts = np.ascontiguousarray(xyz, dtype=np.float64).reshape(-1, 3)
    eye_c = np.ascontiguousarray(eye, dtype=np.float64).ravel()
    on = np.ascontiguousarray(top, dtype=np.uint8).reshape(-1)
    nx, ny, nz = int(chart.nx), int(chart.ny), int(chart.nz)
    if len(eye_c) < 3 or on.size != nx * ny * nz:
        return None
    counts, sums, sizes = _scratch(threading.get_ident(), on.size, 1 << max(len(pts) - 1, 0).bit_length())
    return float(lib.vs_voxel_noise(pts.ctypes.data, len(pts), eye_c.ctypes.data, float(fvb), nx, ny, nz,
                                    float(origin[0]), float(origin[1]), float(origin[2]), float(chart.voxel),
                                    on.ctypes.data, int(hits_min), float(mad), counts.ctypes.data, sums.ctypes.data,
                                    sizes.ctypes.data))
