"""SIMD C11 bindings for FLIR grading, CRT coil/brownout, P7 radar trail, RF glitch, VU, and Sync."""
import ctypes
import math
import threading

import numpy as np

from tools.cores import raster

_tls = threading.local()
_RETRO_LOCK = threading.Lock()
_RETRO_LIB: list = [None]
#: The glitch's least intensity drawn, of 1: under it the picture stands as it is.
GLITCH_LEAST = 0.04


def _lib():
    """Bind retrofuturistic UX C11 kernels on the shared native-SIMD `raster` library."""
    got = _RETRO_LIB[0]
    if got is not None:
        return got
    lib = raster.ready()
    if lib is None:
        return None
    with _RETRO_LOCK:
        if _RETRO_LIB[0] is not None:
            return _RETRO_LIB[0]
        i32, u64, f64, vp = ctypes.c_int, ctypes.c_uint64, ctypes.c_double, ctypes.c_void_p
        lib.rs_flir_grade.argtypes = [vp, vp, i32, f64, f64]
        lib.rs_flir_grade.restype = None
        lib.rs_crt_degauss_grid.argtypes = [i32, i32, f64, f64, f64, f64, f64, vp, vp, vp]
        lib.rs_crt_degauss_grid.restype = None
        lib.rs_radar_p7_trail.argtypes = [
            vp, vp, vp, i32, f64, f64, f64, f64, f64, f64,
            f64, f64, f64, f64, f64, f64, i32, i32, vp, vp,
        ]
        lib.rs_radar_p7_trail.restype = None
        lib.rs_gimbal_rf_glitch.argtypes = [vp, vp, vp, i32, i32, u64, f64]
        lib.rs_gimbal_rf_glitch.restype = None
        lib.rs_vu_needle.argtypes = [i32, i32, f64, f64, vp, vp]
        lib.rs_vu_needle.restype = None
        lib.rs_sync_waves.argtypes = [i32, i32, vp, vp, i32, f64, vp, vp]
        lib.rs_sync_waves.restype = None
        lib.rs_quat_sphere.argtypes = [i32, i32, f64, f64, f64, f64, vp, vp, i32, vp, vp]
        lib.rs_quat_sphere.restype = None
        lib.rs_quat_waves.argtypes = [i32, i32, vp, vp, vp, vp, i32, vp, vp]
        lib.rs_quat_waves.restype = None
        _RETRO_LIB[0] = lib
        return lib


def flir_grade(depth, rgba, peak_c: float, ambient_c: float = 25.0) -> bool:
    """In-place SIMD C11 FLIR ironbow thermal grade on `(h, w)` `depth` + `(h, w, 4)` `rgba`."""
    lib = _lib()
    if lib is None:
        return False
    d_c = depth if depth.dtype == np.float64 and depth.flags.c_contiguous else np.ascontiguousarray(depth, np.float64)
    fast = rgba.dtype == np.uint8 and rgba.flags.c_contiguous and rgba.ndim == 3 and rgba.shape[2] == 4
    r_c = rgba if fast else np.ascontiguousarray(rgba, np.uint8)
    if r_c.size < d_c.size * 4:
        return False
    lib.rs_flir_grade(d_c.ctypes.data, r_c.ctypes.data, int(d_c.size), float(peak_c), float(ambient_c))
    if not fast:
        rgba[...] = r_c
    return True


def crt_degauss_grid(height: int, width: int, u: float, env: float, brownout: float,
                     hum_phase: float, hsync_u: float):
    """Return `(shift_row, pinch_cols, chroma_row)` lists computed via SIMD C11, or `None`."""
    lib = _lib()
    if (lib is None or height <= 0 or width <= 0 or height > 4096 or width > 4096
            or not math.isfinite(u + env + brownout + hum_phase + hsync_u)):
        return None
    cap = getattr(_tls, 'dg_cap', 0)
    if height > cap:
        _tls.dg_cap = max(height, 128)
        _tls.dg_sh = np.empty(_tls.dg_cap, np.int32)
        _tls.dg_pi = np.empty(_tls.dg_cap, np.uint8)
        _tls.dg_ch = np.empty(_tls.dg_cap, np.uint8)
    lib.rs_crt_degauss_grid(
        int(height), int(width), float(u), float(env), float(brownout),
        float(hum_phase), float(hsync_u),
        _tls.dg_sh.ctypes.data, _tls.dg_pi.ctypes.data, _tls.dg_ch.ctypes.data)
    return (_tls.dg_sh[:height].tolist(), _tls.dg_pi[:height].tolist(), _tls.dg_ch[:height].tolist())


def radar_p7_trail(pts_x, pts_z, ages, ax: float, az: float, fx: float, fz: float,
                   *, rx: float, rz: float, range_m: float, cx: float, cy: float,
                   lim_x: float, lim_y: float, max_age: float, w_cells: int, h_cells: int):
    """Return `(bits_flat, decay_flat)` bytearrays of P7 phosphor radar trail, or `None`."""
    lib = _lib()
    if lib is None or w_cells <= 0 or h_cells <= 0 or w_cells > 4096 or h_cells > 4096:
        return None
    x_c = np.ascontiguousarray(pts_x, np.float64).ravel()
    z_c = np.ascontiguousarray(pts_z, np.float64).ravel()
    a_c = np.ascontiguousarray(ages, np.float64).ravel()
    n = min(x_c.size, z_c.size, a_c.size)
    if n <= 0:
        return None
    n_cells = w_cells * h_cells
    bits = np.zeros(n_cells, np.uint8)
    lvls = np.zeros(n_cells, np.uint8)
    lib.rs_radar_p7_trail(
        x_c.ctypes.data, z_c.ctypes.data, a_c.ctypes.data, int(n),
        float(ax), float(az), float(fx), float(fz), float(rx), float(rz),
        float(range_m), float(cx), float(cy), float(lim_x), float(lim_y), float(max_age),
        int(w_cells), int(h_cells), bits.ctypes.data, lvls.ctypes.data)
    return bits.tolist(), lvls.tolist()


def gimbal_rf_glitch(dots, ink, ground, h_cells: int, w_cells: int, seed: int, intensity: float) -> bool:
    """In-place C11 gimbal RF-multipath tracking tear & snow burst on `(4h, 2w)` dots + `(h, w, 3)` ink."""
    if not (math.isfinite(intensity) and intensity > GLITCH_LEAST):
        return True
    if h_cells < 4 or w_cells < 8 or h_cells > 4096 or w_cells > 4096:
        return False
    lib = _lib()
    if lib is None:
        return False
    fast_d = dots.dtype == np.bool_ and dots.flags.c_contiguous
    d_c = dots.view(np.uint8) if fast_d else np.ascontiguousarray(dots, np.uint8)
    fast_i = ink.dtype == np.float64 and ink.flags.c_contiguous
    i_c = ink if fast_i else np.ascontiguousarray(ink, np.float64)
    g_c = ground if ground.dtype == np.float64 and ground.flags.c_contiguous else np.ascontiguousarray(ground, np.float64)
    if d_c.size < h_cells * w_cells * 8 or i_c.size < h_cells * w_cells * 3 or g_c.size < h_cells * w_cells * 3:
        return False
    lib.rs_gimbal_rf_glitch(d_c.ctypes.data, i_c.ctypes.data, g_c.ctypes.data,
                            int(h_cells), int(w_cells), int(seed) & 0xFFFFFFFFFFFFFFFF, float(intensity))
    if not fast_d:
        dots[...] = d_c.astype(bool)
    if not fast_i:
        ink[...] = i_c
    return True


def vu_needle(w_cells: int, h_cells: int, frac: float, redline: float = 0.78):
    """Return `(bits_flat, kind_flat)` lists for the analog mechanical VU dial, or `None`."""
    lib = _lib()
    if lib is None or w_cells < 4 or h_cells < 2 or w_cells > 4096 or h_cells > 4096:
        return None
    n = w_cells * h_cells
    bits = np.empty(n, np.uint8)
    kind = np.empty(n, np.uint8)
    lib.rs_vu_needle(int(w_cells), int(h_cells), float(frac), float(redline),
                     bits.ctypes.data, kind.ctypes.data)
    return bits.tolist(), kind.tolist()


def sync_waves(w_cells: int, h_cells: int, left_w, right_w, warn_thr: float = 0.34):
    """Return `(bits_flat, kind_flat)` lists for the Evangelion/MAGI dual-phase Sync scope, or `None`."""
    lib = _lib()
    if lib is None or w_cells < 4 or h_cells < 2 or w_cells > 4096 or h_cells > 4096:
        return None
    l_c = np.ascontiguousarray(left_w, np.float64).ravel()
    r_c = np.ascontiguousarray(right_w, np.float64).ravel()
    n_h = min(l_c.size, r_c.size)
    if n_h <= 0:
        return None
    n = w_cells * h_cells
    bits = np.empty(n, np.uint8)
    kind = np.empty(n, np.uint8)
    lib.rs_sync_waves(int(w_cells), int(h_cells), l_c.ctypes.data, r_c.ctypes.data,
                      int(n_h), float(warn_thr), bits.ctypes.data, kind.ctypes.data)
    return bits.tolist(), kind.tolist()


def quat_sphere(w_cells: int, h_cells: int, qi: float, qj: float, qk: float, qw: float,
                wake_x=(), *, wake_y=()):
    """Return `(bits_flat, kind_flat)` lists for the P31 spherical quaternion CRT, or `None`."""
    lib = _lib()
    if lib is None or w_cells < 4 or h_cells < 2 or w_cells > 4096 or h_cells > 4096:
        return None
    wx_r = np.ascontiguousarray(wake_x, np.float64).ravel()
    wy_r = np.ascontiguousarray(wake_y, np.float64).ravel()
    nw = min(wx_r.size, wy_r.size)
    wx = wx_r if nw else np.empty(1, np.float64)
    wy = wy_r if nw else np.empty(1, np.float64)
    n = w_cells * h_cells
    bits = np.empty(n, np.uint8)
    kind = np.empty(n, np.uint8)
    lib.rs_quat_sphere(int(w_cells), int(h_cells), float(qi), float(qj), float(qk), float(qw),
                       wx.ctypes.data, wy.ctypes.data, int(nw), bits.ctypes.data, kind.ctypes.data)
    return bits.tolist(), kind.tolist()


def quat_waves(w_cells: int, h_cells: int, qi_h, qj_h, qk_h, qw_h):
    """Return `(bits_flat, kind_flat)` lists for the 4-channel quaternion oscilloscope, or `None`."""
    lib = _lib()
    if lib is None or w_cells < 4 or h_cells < 2 or w_cells > 4096 or h_cells > 4096:
        return None
    a_i = np.ascontiguousarray(qi_h, np.float64).ravel()
    a_j = np.ascontiguousarray(qj_h, np.float64).ravel()
    a_k = np.ascontiguousarray(qk_h, np.float64).ravel()
    a_w = np.ascontiguousarray(qw_h, np.float64).ravel()
    n_h = min(a_i.size, a_j.size, a_k.size, a_w.size)
    if n_h <= 0:
        return None
    n = w_cells * h_cells
    bits = np.empty(n, np.uint8)
    kind = np.empty(n, np.uint8)
    lib.rs_quat_waves(int(w_cells), int(h_cells), a_i.ctypes.data, a_j.ctypes.data,
                      a_k.ctypes.data, a_w.ctypes.data, int(n_h), bits.ctypes.data, kind.ctypes.data)
    return bits.tolist(), kind.tolist()
