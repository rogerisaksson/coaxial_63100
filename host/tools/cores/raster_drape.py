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


def _blend_held(blend, f_idx, m_idx):
    """(the vertices a blend holds, where those all its cloth's and those half are among them, each side's weights), None
    where there is no blend or a vertex of the row is not held by it."""
    if blend is None:
        return None
    held = np.ascontiguousarray(blend[2], dtype=np.int64).ravel()
    sides = []
    for idx, weights in ((f_idx, blend[0]), (m_idx, blend[1])):
        w = np.ascontiguousarray(weights, dtype=np.float64).ravel()
        if len(w) < len(idx) or (len(held) == 0 and len(idx) > 0):
            return None
        at = np.ascontiguousarray(np.clip(np.searchsorted(held, idx), 0, max(0, len(held) - 1)), dtype=np.int64)
        if len(idx) > 0 and not np.array_equal(held[at], idx):
            return None
        sides += [at, w]
    return (held, *sides)


def _laid_arrays(laid):
    """A garment row's arrays as the C reads them, kept a thread: its points, their places, facing, blend and the range of
    vertices it touches."""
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
        bl_c = _blend_held(blend, f_idx, m_idx)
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


def _sums_ok(sums, rows: int) -> bool:
    """Whether `sums` is an array of `rows` rows of _BLEND_COLS doubles at least, in C's order."""
    return (isinstance(sums, np.ndarray) and sums.dtype == np.float64 and sums.flags.c_contiguous
            and sums.size >= rows * _BLEND_COLS)


def _row_ok(row) -> bool:
    """Whether the arrays of `_laid_arrays`'s `row` hold a place and a facing each of its points."""
    f_idx, th_c, fa_c, m_idx, sh_c, at_c, ou_c = row[:7]
    return (min(th_c.size, fa_c.size) >= len(f_idx) * 3 and sh_c.size >= len(m_idx)
            and min(at_c.size, ou_c.size) >= len(m_idx) * 3)


def _turned(turn, spot, base, hinge, rot_axes, rot_rads):
    """(the bone's turn and spot, its base and hinge, the turns' axes and angles) as the C reads them, None where one is
    short."""
    t9, sp3, b9, hi3 = (np.ascontiguousarray(a, dtype=np.float64).ravel() for a in (turn, spot, base, hinge))
    ax_c = np.ascontiguousarray(rot_axes, dtype=np.int32).ravel()
    rd_c = np.ascontiguousarray(rot_rads, dtype=np.float64).ravel()
    short = len(t9) < 9 or len(sp3) < 3 or len(b9) < 9 or len(hi3) < 3 or ax_c.size < 2 * len(rd_c)
    return None if short else (t9, sp3, b9, hi3, ax_c, rd_c)


def apply_row(lib, pos, norm, turn, spot, base, hinge, *, laid, rot_axes, rot_rads, sums=None) -> bool:
    """Apply one `drape` garment row in C into `(pos, norm)` or `sums`, returning `True` if run."""
    if lib is None:
        return False
    row = _laid_arrays(laid)
    f_idx, th_c, fa_c, m_idx, sh_c, at_c, ou_c, ab_c, bl_c, lo_v, hi_v = row
    if not _buffers_ok(pos, norm, hi_v, lo_v) or not _row_ok(row) or (ab_c is not None and ab_c.size < 3):
        return False
    if sums is not None and (bl_c is None or not _sums_ok(sums, len(bl_c[0]))):
        return False
    bone = _turned(turn, spot, base, hinge, rot_axes, rot_rads)
    if bone is None:
        return False
    t9, sp3, b9, hi3, ax_c, rd_c = bone
    blend = (0, 0, 0, 0) if bl_c is None else tuple(a.ctypes.data for a in bl_c[1:])
    lib.rs_drape_row(
        len(f_idx), f_idx.ctypes.data, th_c.ctypes.data, fa_c.ctypes.data, t9.ctypes.data,
        sp3.ctypes.data, len(m_idx), m_idx.ctypes.data, sh_c.ctypes.data, at_c.ctypes.data,
        ou_c.ctypes.data, 0 if ab_c is None else ab_c.ctypes.data,
        len(rd_c), ax_c.ctypes.data, rd_c.ctypes.data, b9.ctypes.data, hi3.ctypes.data,
        *blend, pos.ctypes.data, norm.ctypes.data, 0 if sums is None else sums.ctypes.data,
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
    if not _sums_ok(sums, len(held)):
        return False
    lib.rs_drape_finish(len(held), held.ctypes.data, sums.ctypes.data, pos.ctypes.data,
                        norm.ctypes.data)
    return True
