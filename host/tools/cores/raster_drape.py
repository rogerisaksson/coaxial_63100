"""SIMD C11 garment skinning and dual-sided blend helpers (`raster_drape.c`)."""
import threading

import numpy as np

_drape_tls = threading.local()
_DRAPE_CACHE_MAX = 64
_BLEND_COLS = 10


def _drape_cache() -> dict:
    got = getattr(_drape_tls, 'cache', None)
    if got is None:
        got = {}
        _drape_tls.cache = got
    return got


def _laid_arrays(laid):
    cache = _drape_cache()
    key = id(laid)
    hit = cache.get(key)
    if hit is None or hit[0] is not laid:
        while len(cache) >= _DRAPE_CACHE_MAX:
            del cache[next(iter(cache))]
        full, there, facing, mid, share, at_pts, out_nrm, blend, about = laid
        f_idx = np.ascontiguousarray(full, dtype=np.int64)
        th_c = np.ascontiguousarray(there, dtype=np.float64)
        fa_c = np.ascontiguousarray(facing, dtype=np.float64)
        m_idx = np.ascontiguousarray(mid, dtype=np.int64)
        sh_c = np.ascontiguousarray(share, dtype=np.float64)
        at_c = np.ascontiguousarray(at_pts, dtype=np.float64)
        ou_c = np.ascontiguousarray(out_nrm, dtype=np.float64)
        ab_c = None if about is None else np.ascontiguousarray(about, dtype=np.float64)
        if blend is None:
            bl_c = None
        else:
            held = np.ascontiguousarray(blend[2], dtype=np.int64).ravel()
            wf = np.ascontiguousarray(blend[0], dtype=np.float64).ravel()
            wm = np.ascontiguousarray(blend[1], dtype=np.float64).ravel()
            if len(held) == 0 and (len(f_idx) > 0 or len(m_idx) > 0):
                bl_c = None
            elif len(wf) < len(f_idx) or len(wm) < len(m_idx):
                bl_c = None
            else:
                sf = np.ascontiguousarray(
                    np.clip(np.searchsorted(held, f_idx), 0, max(0, len(held) - 1)),
                    dtype=np.int64)
                sm = np.ascontiguousarray(
                    np.clip(np.searchsorted(held, m_idx), 0, max(0, len(held) - 1)),
                    dtype=np.int64)
                if ((len(f_idx) > 0 and not np.array_equal(held[sf], f_idx))
                        or (len(m_idx) > 0 and not np.array_equal(held[sm], m_idx))):
                    bl_c = None
                else:
                    bl_c = (held, sf, wf, sm, wm)
        idxs = [a for a in (f_idx, m_idx, None if bl_c is None else bl_c[0])
                if a is not None and len(a) > 0]
        lo_v = min(int(a.min()) for a in idxs) if idxs else 0
        hi_v = max(int(a.max()) for a in idxs) if idxs else -1
        hit = cache[key] = (laid, f_idx, th_c, fa_c, m_idx, sh_c, at_c, ou_c, ab_c, bl_c, lo_v, hi_v)
    return hit[1:]


def _buffers_ok(pos, norm, hi_v: int, lo_v: int = 0) -> bool:
    return (isinstance(pos, np.ndarray) and isinstance(norm, np.ndarray)
            and pos.dtype == np.float64 and norm.dtype == np.float64
            and pos.flags.c_contiguous and norm.flags.c_contiguous
            and pos.ndim == 2 and pos.shape[1] == 3 and norm.shape == pos.shape
            and lo_v >= 0 and hi_v < len(pos))


def apply_row(lib, pos, norm, turn, spot, base, hinge, *, laid, rot_axes, rot_rads, sums=None) -> bool:
    """Apply one `drape` garment row in C into `(pos, norm)` or `sums`, returning `True` if run."""
    if lib is None:
        return False
    f_idx, th_c, fa_c, m_idx, sh_c, at_c, ou_c, ab_c, bl_c, lo_v, hi_v = _laid_arrays(laid)
    if not _buffers_ok(pos, norm, hi_v, lo_v):
        return False
    if (th_c.size < len(f_idx) * 3 or fa_c.size < len(f_idx) * 3
            or sh_c.size < len(m_idx) or at_c.size < len(m_idx) * 3 or ou_c.size < len(m_idx) * 3):
        return False
    if sums is not None:
        if bl_c is None:
            return False
        need_sums = len(bl_c[0]) * _BLEND_COLS
        if (not isinstance(sums, np.ndarray) or sums.dtype != np.float64
                or not sums.flags.c_contiguous or sums.size < need_sums):
            return False
    t9 = np.ascontiguousarray(turn, dtype=np.float64).ravel()
    sp3 = np.ascontiguousarray(spot, dtype=np.float64).ravel()
    b9 = np.ascontiguousarray(base, dtype=np.float64).ravel()
    hi3 = np.ascontiguousarray(hinge, dtype=np.float64).ravel()
    ax_c = np.ascontiguousarray(rot_axes, dtype=np.int32).ravel()
    rd_c = np.ascontiguousarray(rot_rads, dtype=np.float64).ravel()
    if (len(t9) < 9 or len(sp3) < 3 or len(b9) < 9 or len(hi3) < 3
            or (ab_c is not None and ab_c.size < 3) or ax_c.size < 2 * len(rd_c)):
        return False
    lib.rs_drape_row(
        len(f_idx), f_idx.ctypes.data, th_c.ctypes.data, fa_c.ctypes.data, t9.ctypes.data,
        sp3.ctypes.data, len(m_idx), m_idx.ctypes.data, sh_c.ctypes.data, at_c.ctypes.data,
        ou_c.ctypes.data, 0 if ab_c is None else ab_c.ctypes.data,
        len(rd_c), ax_c.ctypes.data, rd_c.ctypes.data, b9.ctypes.data, hi3.ctypes.data,
        0 if bl_c is None else bl_c[1].ctypes.data,
        0 if bl_c is None else bl_c[2].ctypes.data,
        0 if bl_c is None else bl_c[3].ctypes.data,
        0 if bl_c is None else bl_c[4].ctypes.data,
        pos.ctypes.data, norm.ctypes.data, 0 if sums is None else sums.ctypes.data,
    )
    return True


def finish_blend(lib, pos, norm, laid, sums) -> bool:
    """Finish two-sided garment blend `sums` into `(pos, norm)` in C."""
    if lib is None:
        return False
    _, _, _, _, _, _, _, _, bl_c, lo_v, hi_v = _laid_arrays(laid)
    if bl_c is None or not _buffers_ok(pos, norm, hi_v, lo_v):
        return False
    held = bl_c[0]
    if (not isinstance(sums, np.ndarray) or sums.dtype != np.float64
            or not sums.flags.c_contiguous or sums.size < len(held) * _BLEND_COLS):
        return False
    lib.rs_drape_finish(len(held), held.ctypes.data, sums.ctypes.data, pos.ctypes.data,
                        norm.ctypes.data)
    return True
