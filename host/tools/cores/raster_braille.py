"""SIMD C11 Braille prop-composite, run-length encoder, and swept-rotor bindings (`raster.c`)."""
import ctypes
import functools
import threading

import numpy as np

from tools.cores import raster

_tls = threading.local()


@functools.lru_cache(maxsize=1)
def _lib():
    """Bind Braille prop/run and swept-rotor symbols on the shared `raster` C library."""
    lib = raster.ensure()
    if lib is None:
        return None
    i32, i64, f64, vp = ctypes.c_int, ctypes.c_int64, ctypes.c_double, ctypes.c_void_p
    lib.rs_braille_prop.argtypes = [vp, vp, i32, i32, vp, vp, vp, i32, i32]
    lib.rs_braille_prop.restype = None
    lib.rs_braille_runs.argtypes = [vp, vp, i32, i32, i32, i32, vp, vp, vp, vp, vp, vp, vp, vp]
    lib.rs_braille_runs.restype = i64
    lib.rs_rim_dots.argtypes = [vp, vp, i32, i32, i32, vp]
    lib.rs_rim_dots.restype = None
    lib.rs_swept_rings.argtypes = [
        i32, i32, vp, vp, vp, vp, vp, vp,
        f64, f64, f64, f64, f64, f64, i32, i32, vp,
    ]
    lib.rs_swept_rings.restype = None
    return lib


def braille_prop(dots, prop_ink, mode: int, cells, hits, ink, width: int, height: int) -> bool:
    """Composite one bool `lit.braille` prop layer into `ink` in C (`TINT`=3 uses float NumPy)."""
    if mode == 3:
        return False
    lib = _lib()
    if lib is None:
        return False
    d_c = (dots.view(np.uint8) if getattr(dots, 'dtype', None) == np.bool_ and dots.flags.c_contiguous
           else np.ascontiguousarray(dots, dtype=np.uint8))
    p_c = (prop_ink if getattr(prop_ink, 'dtype', None) == np.float64 and prop_ink.flags.c_contiguous
           else np.ascontiguousarray(prop_ink, dtype=np.float64))
    c_c = cells if cells.dtype == np.uint8 and cells.flags.c_contiguous else np.ascontiguousarray(cells, np.uint8)
    h_c = hits if hits.dtype == np.uint8 and hits.flags.c_contiguous else np.ascontiguousarray(hits, np.uint8)
    lib.rs_braille_prop(d_c.ctypes.data, p_c.ctypes.data, 1 if p_c.ndim == 3 else 0,
                        int(mode), c_c.ctypes.data, h_c.ctypes.data, ink.ctypes.data,
                        int(width), int(height))
    return True


def _run_bufs(width: int, height: int):
    bufs = getattr(_tls, 'run_bufs', None)
    key = (width, height)
    if bufs is None or bufs[0] != key:
        n = width * height
        bufs = (key, np.empty(n, np.int64), np.empty(height + 1, np.int32),
                np.empty(n, np.int32), np.empty(n, np.int32), np.empty(n, np.int64))
        _tls.run_bufs = bufs
    return bufs[1:]


def braille_runs(cells, ink, ink_step: int, width: int, height: int, overlay=None):
    """Fused C11 Braille colour-key pack, carry, and SoA run encoder -> `(row_off, at, end, key)`."""
    lib = _lib()
    if lib is None:
        return None
    c_c = cells if cells.dtype == np.uint8 and cells.flags.c_contiguous else np.ascontiguousarray(cells, np.uint8)
    i_c = ink if ink.dtype == np.float64 and ink.flags.c_contiguous else np.ascontiguousarray(ink, np.float64)
    key_buf, row_off, r_at, r_end, r_key = _run_bufs(width, height)
    if overlay:
        items = list(overlay.items())
        n_ov = len(items)
        ov_r = np.fromiter((rc[0] for rc, _ in items), np.int32, count=n_ov)
        ov_c = np.fromiter((rc[1] for rc, _ in items), np.int32, count=n_ov)
        ov_k = np.fromiter((v[1] for _, v in items), np.int64, count=n_ov)
        pr, pc, pk = ov_r.ctypes.data, ov_c.ctypes.data, ov_k.ctypes.data
    else:
        n_ov, pr, pc, pk = 0, 0, 0, 0
    total = int(lib.rs_braille_runs(
        c_c.ctypes.data, i_c.ctypes.data, int(ink_step), int(width), int(height),
        n_ov, pr, pc, pk, key_buf.ctypes.data, row_off.ctypes.data,
        r_at.ctypes.data, r_end.ctypes.data, r_key.ctypes.data))
    return row_off.tolist(), r_at[:total].tolist(), r_end[:total].tolist(), r_key[:total].tolist()


def swept_rings(rings_3d, spots_3d, turn, at, m, cam, centre, rim_every: float, rim) -> bool:
    """Fused C11 swept-rotor projection, arc resampling, and 4-neighbor thinning into `rim`."""
    lib = _lib()
    if lib is None or len(rings_3d) == 0 or rings_3d.shape[1] > 256:
        return False
    rg_c = np.ascontiguousarray(rings_3d, np.float64)
    sp_c = np.ascontiguousarray(spots_3d, np.float64)
    t_c = np.ascontiguousarray(turn, np.float64).ravel()
    a_c = np.ascontiguousarray(at, np.float64).ravel()
    m_c = np.ascontiguousarray(m, np.float64).ravel()
    c_c = np.ascontiguousarray(centre, np.float64).ravel()
    fast = rim.dtype == np.bool_ and rim.flags.c_contiguous
    r_c = rim.view(np.uint8) if fast else np.ascontiguousarray(rim, np.uint8)
    lib.rs_swept_rings(
        len(rg_c), int(rg_c.shape[1]), rg_c.ctypes.data, sp_c.ctypes.data,
        t_c.ctypes.data, a_c.ctypes.data, m_c.ctypes.data, c_c.ctypes.data,
        float(cam['distance']), float(cam['scale']), float(cam['cx']), float(cam['cy']),
        float(cam.get('aspect', 0.5)), float(rim_every),
        int(r_c.shape[1]), int(r_c.shape[0]), r_c.ctypes.data)
    if not fast:
        rim[...] = r_c.astype(bool)
    return True


def rim_dots(px, py, rim) -> bool:
    """Stamp 4-neighbor-thinned rotor rim dots into `rim` in C, or return `False` without C."""
    lib = _lib()
    if lib is None:
        return False
    px_c = np.ascontiguousarray(px, dtype=np.int32).ravel()
    py_c = np.ascontiguousarray(py, dtype=np.int32).ravel()
    fast = rim.dtype == np.bool_ and rim.flags.c_contiguous
    r_c = rim.view(np.uint8) if fast else np.ascontiguousarray(rim, dtype=np.uint8)
    lib.rs_rim_dots(px_c.ctypes.data, py_c.ctypes.data, len(px_c),
                    int(r_c.shape[1]), int(r_c.shape[0]), r_c.ctypes.data)
    if not fast:
        rim[...] = r_c.astype(bool)
    return True
