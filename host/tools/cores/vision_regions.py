"""Regions in C beside their numpy twins: joined cells, hulls and pieces, a map's tops, kept pixels.

vision_grid.c, vision_hull.c, vision_tops.c and vision_voxel.c, in the library `tools.cores.vision` holds.
"""
import threading

import numpy as np

from tools.cores import vision

#: The most cells a grid's components are counted over in C, as a power of two: past it the caller counts them itself.
CELLS_BITS = 26

_tls = threading.local()


def _cc_scratch(n_total: int):
    got = getattr(_tls, 'cc', None)
    if got is None or got[0] < n_total:
        cap = max(n_total, 4096)
        got = (
            cap,
            np.empty(cap, dtype=np.int32),
            np.empty(cap, dtype=np.int32),
            np.empty(cap, dtype=np.int32),
            np.empty(cap, dtype=np.int32),
            np.empty(cap + 1, dtype=np.int32),
        )
        _tls.cc = got
    return got[1:]


def _hull_scratch(n_pts: int):
    got = getattr(_tls, 'hull', None)
    if got is None or got[0] < n_pts:
        cap = max(n_pts, 512)
        got = (
            cap,
            np.empty((cap, 2), dtype=np.float64),
            np.empty((2 * cap, 2), dtype=np.float64),
        )
        _tls.hull = got
    return got[1:]


def convex_f64(pts_xy):
    """`(m, 2)` float64 CCW convex hull of `(n, 2)` `pts_xy` in C, or `None` on non-finite/no C."""
    lib = vision.library()
    if lib is None:
        return None
    raw = np.asarray(pts_xy, dtype=np.float64)
    if raw.size == 0:
        return np.empty((0, 2), dtype=np.float64)
    if raw.ndim != 2 or raw.shape[1] != 2:
        return None
    pts = np.ascontiguousarray(raw, dtype=np.float64)
    n_pts = len(pts)
    work_xy, out_xy = _hull_scratch(n_pts)
    m = lib.vs_convex_f64(pts.ctypes.data, n_pts, work_xy.ctypes.data, out_xy.ctypes.data)
    if m < 0:
        return None
    return out_xy[:m].copy()


def _surface_scratch(n: int, cells: int):
    got = getattr(_tls, 'surface', None)
    if got is None or got[0] < n or got[1] < cells:
        got = (n, cells, np.empty(n, dtype=np.float64), np.empty((n, 2), dtype=np.float64),
               np.empty(n, dtype=np.int32), np.empty(cells, dtype=np.uint8))
        _tls.surface = got
    return got[2:]


def surface_pieces(at, free, told, fit, limits):
    """[(i, j, k)] a surface's cells `at` split round the free space seen between them in C, matching
    `footprints.surface_pieces_twin`: `fit` their rectangle's axes, `limits` (span, carved); `None` without C."""
    lib = vision.library()
    if lib is None:
        return None
    i0, j0, k0 = (np.ascontiguousarray(a, dtype=np.int64) for a in at)
    fr, td = np.ascontiguousarray(free, dtype=np.int32), np.ascontiguousarray(told, dtype=np.int32)
    (nx, ny, nz), n, (span, carved) = fr.shape, len(i0), limits
    order, pts = np.arange(n, dtype=np.int32), np.empty((n, 2), dtype=np.float64)
    pts[:, 0], pts[:, 1] = i0, k0
    along, pts_buf, order_buf, occ = _surface_scratch(n, (nx + 2) * (nz + 2))
    level = lib.vs_surface_level(j0.ctypes.data, n)
    todo, out = [(0, n)], []
    while todo:
        lo, hi = todo.pop()
        mid, here = 0, pts.ctypes.data + 2 * pts.itemsize * lo
        if lib.vs_surface_wide(here, hi - lo, int(span)):
            axis, hull = np.ascontiguousarray(fit(pts[lo:hi], 1.0)[0], dtype=np.float64), convex_f64(pts[lo:hi])
            mid = lib.vs_surface_split(order.ctypes.data + order.itemsize * lo, here, hi - lo, axis.ctypes.data,
                                       hull.ctypes.data, len(hull), fr.ctypes.data, td.ctypes.data, ny, nz, level,
                                       int(carved), along.ctypes.data, pts_buf.ctypes.data, order_buf.ctypes.data,
                                       occ.ctypes.data)
        if mid:
            todo += [(lo, lo + mid), (lo + mid, hi)]
        else:
            out.append(order[lo:hi].copy())
    return [(i0[n_], j0[n_], k0[n_]) for n_ in out]


def topped(occ, moments, free, lim):
    """(nx, ny, nz) which of the voxels `occ` are a top's in C, matching `tops.topped_twin`: `moments` (.., 7) their
    points' sums, `free` how often each was seen through, `lim` (the rise that stands over, the level spread); `None`
    without C or where the arrays are not laid as the map lays them."""
    lib = vision.library()
    if (lib is None or occ.dtype != np.bool_ or occ.ndim != 3 or moments.dtype != np.float64 or free.dtype != np.int32
            or moments.shape != occ.shape + (7,) or free.shape != occ.shape or 0 in occ.shape):
        return None
    occ, moments, free = (np.ascontiguousarray(a) for a in (occ, moments, free))
    shape, lims = np.array(occ.shape, dtype=np.int32), np.array(lim, dtype=np.float64)
    mean, grows, top = np.empty(occ.shape), np.empty(occ.shape, dtype=np.uint8), np.empty(occ.shape, dtype=np.uint8)
    lib.vs_topped(occ.ctypes.data, moments.ctypes.data, free.ctypes.data, shape.ctypes.data, lims.ctypes.data,
                  mean.ctypes.data, grows.ctypes.data, top.ctypes.data)
    return top.view(np.bool_)


def lattice(kept, disp, rgb, every):
    """((n,) rows, (n,) columns, (n,) disparities, (n, 3) colours) of the pixels `kept` (H, W) on every `every`th row
    and column in C, matching `sight_eyes._lattice_twin`; `None` without C or where the pictures are not laid alike."""
    lib = vision.library()
    if (lib is None or every < 1 or kept.dtype != np.bool_ or rgb.dtype != np.uint8 or disp.dtype != np.float64
            or disp.shape != kept.shape or rgb.shape != kept.shape + (3,)):
        return None
    kept, disp, rgb = (np.ascontiguousarray(a) for a in (kept, disp, rgb))
    shape = np.array(kept.shape + (every,), dtype=np.int32)
    most = len(range(0, kept.shape[0], every)) * len(range(0, kept.shape[1], every))
    rows, cols = np.empty(most, dtype=np.int64), np.empty(most, dtype=np.int64)
    d, c = np.empty(most, dtype=np.float64), np.empty((most, 3), dtype=np.uint8)
    n = lib.vs_lattice(kept.ctypes.data, disp.ctypes.data, rgb.ctypes.data, shape.ctypes.data, rows.ctypes.data,
                       cols.ctypes.data, d.ctypes.data, c.ctypes.data)
    return rows[:n], cols[:n], d[:n], c[:n]


def _offs3(offsets, ndim: int):
    raw = np.asarray(offsets, dtype=np.int32)
    if raw.size == 0:
        return np.empty((0, 3), dtype=np.int32)
    if raw.ndim != 2 or raw.shape[1] != ndim:
        return None
    offs = np.pad(raw, ((0, 0), (3 - ndim, 0))) if ndim < 3 else raw
    return np.ascontiguousarray(offs, dtype=np.int32)


def grid_joined(on, offsets):
    """Connected components of boolean `on` (1D/2D/3D) in C matching `grids.joined`, or `None`."""
    lib = vision.library()
    arr = np.asarray(on, dtype=np.bool_)
    ndim = arr.ndim
    if lib is None or ndim not in (1, 2, 3) or arr.size > (1 << CELLS_BITS):
        return None
    if arr.size == 0:
        return []
    offs3 = _offs3(offsets, ndim)
    if offs3 is None:
        return None
    src = np.ascontiguousarray(arr, dtype=np.uint8)
    d0, d1, d2 = ((1, 1) + src.shape)[-3:]
    pos_b, par_b, aux_b, lbl_b, st_b = _cc_scratch(src.size)
    coords = np.empty(ndim * src.size, dtype=np.int64)
    n_comp = lib.vs_grid_cc(
        src.ctypes.data, None, ndim, d0, d1, d2, offs3.ctypes.data, len(offs3),
        pos_b.ctypes.data, par_b.ctypes.data, aux_b.ctypes.data,
        coords.ctypes.data, lbl_b.ctypes.data, st_b.ctypes.data)
    if n_comp == 0:
        return []
    k_act = int(st_b[n_comp])
    c_tight = coords[:ndim * k_act].reshape(ndim, k_act)
    st = st_b[:n_comp + 1].tolist()
    if ndim == 3:
        c0, c1, c2 = c_tight[0], c_tight[1], c_tight[2]
        return [(c0[a:b], c1[a:b], c2[a:b]) for a, b in zip(st, st[1:])]
    if ndim == 2:
        c0, c1 = c_tight[0], c_tight[1]
        return [(c0[a:b], c1[a:b]) for a, b in zip(st, st[1:])]
    c0 = c_tight[0]
    return [(c0[a:b],) for a, b in zip(st, st[1:])]


def grid_cc_codes(codes, offsets):
    """`(idx, label, value)` for `codes >= 0` (1D/2D/3D) in C matching `grids.joined_by`, or `None`."""
    lib = vision.library()
    arr = np.asarray(codes)
    ndim = arr.ndim
    if lib is None or ndim not in (1, 2, 3) or arr.size > (1 << CELLS_BITS):
        return None
    if arr.size == 0:
        return None
    offs3 = _offs3(offsets, ndim)
    if offs3 is None:
        return None
    src = np.ascontiguousarray(arr, dtype=np.int64)
    d0, d1, d2 = ((1, 1) + src.shape)[-3:]
    pos_b, par_b, aux_b, lbl_b, st_b = _cc_scratch(src.size)
    coords = np.empty(ndim * src.size, dtype=np.int64)
    k_act = lib.vs_grid_cc(
        None, src.ctypes.data, ndim, d0, d1, d2, offs3.ctypes.data, len(offs3),
        pos_b.ctypes.data, par_b.ctypes.data, aux_b.ctypes.data,
        coords.ctypes.data, lbl_b.ctypes.data, st_b.ctypes.data)
    if k_act == 0:
        return ()
    idx = coords[:ndim * k_act].reshape(ndim, k_act).copy()
    label = lbl_b[:k_act].astype(np.int64)
    value = src.reshape(-1)[aux_b[:k_act]]
    return idx, label, value
