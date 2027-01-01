"""Bit-exact SIMD C11 wayfinding distance, separating-axis footprint gap, and A* kernels (`way.c`)."""
import ctypes
import functools
import math
import os
import threading

import numpy as np

from tools import REPO
from tools.cores import build, found

_HERE = os.path.dirname(os.path.abspath(__file__))
WAY_C = os.path.join(_HERE, 'way.c')
WAY_SHAPED_C = os.path.join(_HERE, 'way_shaped.c')
WAY_SEARCH_C = os.path.join(_HERE, 'way_search.c')
WAY_NARROW_C = os.path.join(_HERE, 'way_narrow.c')
WAY_SOURCES = [WAY_C, WAY_SHAPED_C, WAY_SEARCH_C, WAY_NARROW_C, os.path.join(REPO, 'wbc', 'src', 'wbc_libm.c')]
WAY_INCLUDES = [os.path.join(REPO, 'wbc', 'inc')]
WAY_FLAGS = ('-O3', '-ffp-contract=off', '-fno-math-errno', '-fno-trapping-math',
             '-fvect-cost-model=dynamic') + build.native()
_way_tls = threading.local()


def current() -> bool:
    """Whether `way.c` is already loaded or compiled on disk for this host."""
    return found.here(library, WAY_SOURCES, WAY_INCLUDES, 'way', WAY_FLAGS)


def ensure():
    """Compile and load `way.c` if a host C compiler is available."""
    return library()


@functools.lru_cache(maxsize=1)
def library():
    """`way.c` loaded with `wbc_libm.c`, built where it is not yet; None where neither can be (`found`)."""
    path = found.library(WAY_SOURCES, WAY_INCLUDES, 'way', WAY_FLAGS)
    if path is None:
        return None
    lib = ctypes.CDLL(path)
    i32, f64, vp = ctypes.c_int32, ctypes.c_double, ctypes.c_void_p
    lib.wy_apart.argtypes = [i32, vp, i32, vp, vp, vp, vp]
    lib.wy_apart.restype = None
    lib.wy_costed.argtypes = [
        i32, vp, i32, vp, vp, vp, vp,
        i32, f64, f64, f64, f64, f64, vp, vp,
        i32, f64, f64, i32, f64, vp, i32, vp,
    ]
    lib.wy_costed.restype = None
    lib.wy_gaps.argtypes = [
        i32, vp, vp, vp, vp, vp, i32, i32, vp, vp, vp, vp, vp,
        f64, f64, f64, vp,
    ]
    lib.wy_gaps.restype = i32
    lib.wy_barred.argtypes = [i32, vp, vp, vp, i32, vp, vp, vp, vp, i32, vp]
    lib.wy_barred.restype = i32
    lib.wy_astar.argtypes = [
        vp, i32, i32, i32, i32, i32, i32,
        vp, vp, vp, vp, i32, vp,
    ]
    lib.wy_astar.restype = i32
    lib.wy_nearest_free.argtypes = [vp, i32, i32, i32, i32, vp]
    lib.wy_nearest_free.restype = None
    lib.wy_walked.argtypes = [vp, i32, i32, i32, i32, f64, f64, f64, vp, vp, vp, i32]
    lib.wy_walked.restype = i32
    lib.wy_shaped.argtypes = [
        vp, i32, i32, vp, f64, f64, f64, f64,
        i32, vp, vp, f64,
        i32, vp, vp, f64, f64,
        i32, vp, vp, f64,
        i32, vp, f64, f64, vp,
    ]
    lib.wy_shaped.restype = i32
    return lib


def _f64(a, *shape):
    """`a` as doubles in C's order, in the shape told."""
    return np.ascontiguousarray(a, np.float64).reshape(shape)


def apart(points, centres, axes, half):
    """`(N, M)` floor distances from `points` to footprints `(centres, axes, half)` in C."""
    lib = library()
    if lib is None:
        return None
    pts, c_arr = _f64(points, -1, 2), _f64(centres, -1, 2)
    ax_arr, hf_arr = _f64(axes, -1, 2, 2), _f64(half, -1, 2)
    n_pts, m_things = len(pts), len(c_arr)
    if len(ax_arr) < m_things or len(hf_arr) < m_things:
        raise ValueError('way.apart footprint arrays shorter than %d things' % m_things)
    out = np.empty((n_pts, m_things), dtype=np.float64)
    if n_pts > 0 and m_things > 0:
        lib.wy_apart(n_pts, pts.ctypes.data, m_things, c_arr.ctypes.data,
                     ax_arr.ctypes.data, hf_arr.ctypes.data, out.ctypes.data)
    return out


def barred(cost, base, points, boxes, told, ways) -> bool:
    """`cost`'s finite cells - where `base` is given, those infinite in it - made infinite in C where the least gap over the `ways` (m, 2), at their place in `points`, among the `boxes`
    (centres, halves, turns) is too narrow, as `pullback.bar_impassable`'s own loop does bit for bit: `told` the floor, the band over it from and to, the farthest a side is looked and the width
    that bars. Whether it did: not without C, nor a map laid another way, nor among more boxes than it takes."""
    lib = library()
    if lib is None or cost.dtype != np.float64 or not cost.flags.c_contiguous:
        return False
    centre, half, turn = (_f64(a, -1) for a in boxes)
    pts, along, words = _f64(np.asarray(points)[:, :2], -1, 2), _f64(ways, -1, 2), _f64(told, -1)
    under = None if base is None else _f64(base, -1)
    if len(pts) < cost.size or (under is not None and under.size != cost.size):
        raise ValueError('way.barred: %d places for a map of %d' % (len(pts), cost.size))
    return lib.wy_barred(cost.size, cost.ctypes.data, 0 if under is None else under.ctypes.data, pts.ctypes.data, centre.size // 3, centre.ctypes.data, half.ctypes.data, turn.ctypes.data,
                         words.ctypes.data, len(along), along.ctypes.data) == 0


def _seen_of(seen, n_pts: int):
    """How far each of `n_pts` points was seen, as doubles: one told of all of them theirs each, None of another many."""
    s_arr = _f64(seen, -1)
    if len(s_arr) == 1 and n_pts > 1:
        return np.full(n_pts, float(s_arr[0]), dtype=np.float64)
    return s_arr if len(s_arr) == n_pts else None


def _opened(aperture, m_things: int):
    """(1, the aperture's place, way and exponent, its things hit and how far ahead) as the C reads them - 0 and none of
    them without one -, None where it tells of fewer than `m_things` things."""
    if aperture is None:
        return 0, 0.0, 0.0, 0.0, 0.0, 1.0, None, None
    tx, tz, fx, fz, cone_exp, hit_u8, ahead_h = aperture
    hit_c, ah_c = np.ascontiguousarray(hit_u8, dtype=np.uint8).reshape(-1), _f64(ahead_h, -1)
    if len(hit_c) < m_things or len(ah_c) < m_things:
        return None
    return 1, float(tx), float(tz), float(fx), float(fz), float(cone_exp), hit_c, ah_c


def _at(a):
    """Where the array `a`'s data is, 0 for None or an empty one: a C argument that may be left out."""
    return 0 if a is None or a.size == 0 else a.ctypes.data


def costed(points, centres, axes, half, margin0, aperture, clear_cfg, *, unk_cfg, seen, clear_first: bool):
    """`(N,)` fused obstacle costmap in C, bit-for-bit equal to `obstacles.costed`."""
    lib = library()
    if lib is None:
        return None
    pts, m_things = _f64(points, -1, 2), len(margin0)
    n_pts = len(pts)
    out = np.empty(n_pts, dtype=np.float64)
    if n_pts == 0:
        return out
    c_arr, ax_arr, hf_arr, m0_arr = _f64(centres, -1, 2), _f64(axes, -1, 2, 2), _f64(half, -1, 2), _f64(margin0, -1)
    (has_clear, w_clear, decay_m), (has_unk, w_unk) = clear_cfg, unk_cfg
    if min(len(c_arr), len(ax_arr), len(hf_arr)) < m_things or has_clear and float(decay_m) == 0.0:
        return None
    s_arr = _seen_of(seen, n_pts) if has_unk else None
    opened = _opened(aperture, m_things)
    if has_unk and s_arr is None or opened is None:
        return None
    *cone, hit_c, ah_c = opened
    lib.wy_costed(
        n_pts, pts.ctypes.data, m_things, c_arr.ctypes.data, ax_arr.ctypes.data, hf_arr.ctypes.data,
        m0_arr.ctypes.data, *cone, 0 if hit_c is None else hit_c.ctypes.data, 0 if ah_c is None else ah_c.ctypes.data,
        int(has_clear), float(w_clear), float(decay_m),
        int(has_unk), float(w_unk), 0 if s_arr is None else s_arr.ctypes.data, 1 if clear_first else 0, out.ctypes.data,
    )
    return out


def _turned(phi):
    """(the directions `phi`'s cosines, their sines), kept a thread while they are the same."""
    trig = getattr(_way_tls, 'phi_trig', None)
    if trig is None or trig[0] is not phi:
        trig = _way_tls.phi_trig = (phi, np.ascontiguousarray(np.cos(phi), dtype=np.float64),
                                    np.ascontiguousarray(np.sin(phi), dtype=np.float64))
    return trig[1], trig[2]


def gaps(poses, phi, k_dirs: int, meets, toward, centres, axes, *, half):
    """`(N, M)` separating-axis pose-to-thing gaps in C, bit-for-bit equal to `footprint.gaps_twin`."""
    lib = library()
    if lib is None:
        return None
    p_arr = np.ascontiguousarray(poses, dtype=np.float64).reshape(-1, 3)
    k_i = int(k_dirs)
    if k_i <= 0:
        return None
    n_poses, m_things = len(p_arr), len(meets)
    if m_things == 0:
        return np.full((n_poses, 0), np.inf)
    out = np.empty((n_poses, m_things), dtype=np.float64)
    if n_poses == 0:
        return out
    yaw = p_arr[:, 2]
    sy = np.ascontiguousarray(np.sin(yaw), dtype=np.float64)
    cy = np.ascontiguousarray(np.cos(yaw), dtype=np.float64)
    cos_phi, sin_phi = _turned(phi)
    m_u8, tw_c = np.ascontiguousarray(meets, np.uint8), np.ascontiguousarray(toward, np.float64)
    c_c, ax_c, hf_c = (np.ascontiguousarray(centres, np.float64), np.ascontiguousarray(axes, np.float64),
                       np.ascontiguousarray(half, np.float64))
    if (c_c.size < 2 * m_things or ax_c.size < 4 * m_things
            or hf_c.size < 2 * m_things or tw_c.size < k_i * m_things):
        return None
    two_pi = 2.0 * float(np.pi)
    rc = lib.wy_gaps(
        n_poses, p_arr.ctypes.data, sy.ctypes.data, cy.ctypes.data,
        cos_phi.ctypes.data, sin_phi.ctypes.data, k_i, m_things, m_u8.ctypes.data, tw_c.ctypes.data,
        c_c.ctypes.data, ax_c.ctypes.data, hf_c.ctypes.data,
        two_pi, two_pi / k_i, math.cos(math.pi / k_i), out.ctypes.data,
    )
    return out if rc == 0 else None


def _astar_scratch(ncells: int):
    got = getattr(_way_tls, 'astar', None)
    if got is None or got[0] < ncells:
        cap = max(256, 8 * ncells)
        got = (
            ncells,
            cap,
            np.empty(ncells, dtype=np.float64),
            np.empty(ncells, dtype=np.int32),
            np.empty(cap, dtype=np.float64),
            np.empty(cap, dtype=np.int32),
            np.empty((ncells, 2), dtype=np.int32),
        )
        _way_tls.astar = got
    return got[1:]


def astar(cost, start: tuple[int, int], goal: tuple[int, int]):
    """8-way minimum-cost grid path from `start` to `goal` in C, or `None` without C."""
    lib = library()
    if lib is None:
        return None
    c_arr = np.ascontiguousarray(cost, dtype=np.float64)
    if c_arr.ndim != 2:
        return None
    nx, nz = c_arr.shape
    ncells = nx * nz
    if ncells == 0:
        return []
    cap, spent, came, heap_f, heap_n, out_path = _astar_scratch(ncells)
    length = lib.wy_astar(
        c_arr.ctypes.data, nx, nz, int(start[0]), int(start[1]), int(goal[0]), int(goal[1]),
        spent.ctypes.data, came.ctypes.data, heap_f.ctypes.data, heap_n.ctypes.data, cap,
        out_path.ctypes.data,
    )
    if length < 0:
        return None
    if length == 0:
        return []
    return list(map(tuple, out_path[:length].tolist()))


def nearest_free(blocked, cell: tuple[int, int]):
    """Nearest free `(i, j)` cell of 2D bool `blocked` in C, or `None` without C."""
    lib = library()
    if lib is None or getattr(blocked, 'ndim', 0) != 2:
        return None
    b_arr = np.ascontiguousarray(blocked, dtype=np.uint8)
    nx, nz = b_arr.shape
    if nx == 0 or nz == 0:
        return (int(cell[0]), int(cell[1]))
    out_ij = (ctypes.c_int32 * 2)()
    lib.wy_nearest_free(b_arr.ctypes.data, nx, nz, int(cell[0]), int(cell[1]), out_ij)
    return (int(out_ij[0]), int(out_ij[1]))


def walked(cells, start: tuple[int, int], d0: float, cell_m: float):
    """8-way Dijkstra distance field `(nx, nz)` from `start` over free `cells` in C."""
    lib = library()
    if lib is None or getattr(cells, 'ndim', 0) != 2:
        return None
    b_arr = np.ascontiguousarray(cells, dtype=np.uint8)
    nx, nz = b_arr.shape
    ncells = nx * nz
    if ncells == 0:
        return np.empty((nx, nz), dtype=np.float64)
    cap, _spent, _came, heap_f, heap_n, _out_path = _astar_scratch(ncells)
    out = np.empty((nx, nz), dtype=np.float64)
    w_card = float(cell_m) * math.hypot(1, 0)
    w_diag = float(cell_m) * math.hypot(1, 1)
    rc = lib.wy_walked(
        b_arr.ctypes.data, nx, nz, int(start[0]), int(start[1]),
        float(d0), w_card, w_diag, out.ctypes.data, heap_f.ctypes.data, heap_n.ctypes.data, cap,
    )
    return out if rc == 0 else None


def _shapes_ok(ncells: int, movers, wake_t, low, slopes, crowd) -> bool:
    """Whether each part `shaped` lays on a floor of `ncells` has the arrays it counts: five a mover and the wake's three,
    a distance a cell of each low thing and slope (`low`, `slopes`: their distances, their things), three a crowd's."""
    moving = movers is None or not len(movers) or (
        movers.size >= 5 * len(movers) and wake_t is not None and wake_t.size >= 3)
    laid = all(of is None or not len(of) or (d is not None and d.size >= ncells * len(of)) for d, of in (low, slopes))
    return moving and laid and (crowd is None or crowd.size >= 3 * len(crowd))


def shaped(base, grid_pts, th_cfg, mov_cfg, low_cfg, slp_cfg, crd_cfg):
    """Bit-exact `(nx, nz)` shaped costmap in C (`wy_shaped`), or `None` without C."""
    lib = library()
    if lib is None or getattr(base, 'ndim', 0) != 2:
        return None
    b_arr = np.ascontiguousarray(base, dtype=np.float64)
    nx, nz = b_arr.shape
    ncells = nx * nz
    pts = np.ascontiguousarray(grid_pts, np.float64)
    if pts.size < 2 * ncells:
        return None
    th_gain, decay_m, cell_m, span_m = th_cfg
    movers, wake_t, wake_cost = mov_cfg
    low_d, low_h, rough_gain, step_pad_m = low_cfg
    slp_d, slp_c, slp_pad_m = slp_cfg
    crowd, crowd_cost, inv_2s2 = crd_cfg
    if not _shapes_ok(ncells, movers, wake_t, (low_d, low_h), (slp_d, slp_c), crowd):
        return None
    n_mov, n_low, n_slp, n_crd = (0 if a is None else len(a) for a in (movers, low_h, slp_c, crowd))
    out = np.empty((nx, nz), dtype=np.float64)
    rc = lib.wy_shaped(
        b_arr.ctypes.data, nx, nz, pts.ctypes.data,
        float(th_gain), float(decay_m), float(cell_m), float(span_m),
        n_mov, _at(movers), _at(wake_t), float(wake_cost),
        n_low, _at(low_d), _at(low_h), float(rough_gain), float(step_pad_m),
        n_slp, _at(slp_d), _at(slp_c), float(slp_pad_m),
        n_crd, _at(crowd), float(crowd_cost), float(inv_2s2),
        out.ctypes.data,
    )
    return out if rc == 0 else None
