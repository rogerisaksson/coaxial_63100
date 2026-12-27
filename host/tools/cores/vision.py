"""SIMD C11 L2-wavefront stereo SGM disparity and 3D voxel raycast/scatter kernels (`vision.c`)."""
import ctypes
import functools
import os
import threading

import numpy as np

from tools.cores import build

_DIR = os.path.dirname(os.path.abspath(__file__))
VISION_C = os.path.join(_DIR, 'vision.c')
VISION_EPI_C = os.path.join(_DIR, 'vision_epi.c')
VISION_GRID_C = os.path.join(_DIR, 'vision_grid.c')
VISION_SGM_C = os.path.join(_DIR, 'vision_sgm.c')
VISION_VOXEL_C = os.path.join(_DIR, 'vision_voxel.c')
VISION_SQUINT_C, VISION_TOPS_C = os.path.join(_DIR, 'vision_squint.c'), os.path.join(_DIR, 'vision_tops.c')
VISION_COVERS_C, VISION_PLANE_C = os.path.join(_DIR, 'vision_covers.c'), os.path.join(_DIR, 'vision_plane.c')
VISION_RELIEF_C = os.path.join(_DIR, 'vision_relief.c')
VISION_SOURCES = [VISION_C, VISION_EPI_C, VISION_GRID_C, VISION_SGM_C, VISION_VOXEL_C, VISION_SQUINT_C, VISION_TOPS_C,
                  VISION_COVERS_C, VISION_PLANE_C, VISION_RELIEF_C]
VISION_FLAGS = ('-O3', '-ffp-contract=off', '-fno-math-errno', '-fno-trapping-math',
                '-fvect-cost-model=dynamic') + build.native()
MAX_THREADS = 8
#: The most an entry of a C `int32` table counts: the finer picture's areas `vs_epi_from_d`'s `at4` tells apart.
INT32_MAX = 2 ** 31 - 1
#: The most cells a grid's components are counted over in C, as a power of two: past it the caller counts them itself.
CELLS_BITS = 26
_vision_tls = threading.local()


def current() -> bool:
    """Whether `vision.c` is already loaded or compiled on disk for this host."""
    return library.cache_info().currsize > 0 or build.is_built(VISION_SOURCES, [], 'vision', VISION_FLAGS)


def ensure():
    """Compile and load `vision.c` if a host C compiler is available."""
    return library()


@functools.lru_cache(maxsize=1)
def library():
    """Compile and load `vision.c`, or return `None` when no host C compiler is available."""
    if build.find_cc() is None:
        return None
    path, _warn = build.cached(VISION_SOURCES, [], 'vision', VISION_FLAGS)
    lib = ctypes.CDLL(path)
    i32, i64, f32, f64, vp = (ctypes.c_int32, ctypes.c_int64, ctypes.c_float,
                              ctypes.c_double, ctypes.c_void_p)
    lib.vs_grey_u8.argtypes = [vp, vp, i32]
    lib.vs_grey_u8.restype = None
    lib.vs_box_i64.argtypes = [vp, vp, vp, vp, i32, i32, i32]
    lib.vs_box_i64.restype = None
    lib.vs_stereo_core.argtypes = [
        vp, vp, i32, i32, i32, i32, i32, i32, i64, i32, f32, f32,
        vp, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.vs_stereo_core.restype = i32
    lib.vs_stereo_post.argtypes = [
        vp, vp, vp, vp, vp, vp, vp, vp,
        i32, i32, i32, i32, f64, f32, f64,
        vp, vp, vp, vp, vp, vp,
    ]
    lib.vs_stereo_post.restype = None
    lib.vs_voxel_add.argtypes = [
        vp, vp, i32, vp, i32, i32, i32,
        f64, f64, f64, f64, f64, f64, f64, f64, f64, f64, i32, i32,
        vp, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.vs_voxel_add.restype = None
    lib.vs_voxel_noise.argtypes = [vp, i32, vp, f64, i32, i32, i32, f64, f64, f64, f64, vp, i32, f64, vp, vp, vp]
    lib.vs_voxel_noise.restype = f64
    lib.vs_warp_u8.argtypes = [vp, vp, vp, vp, i32, i32, i32, vp]
    lib.vs_warp_u8.restype = None
    lib.vs_epi_from_d.argtypes = [vp, i32, i32, f64, i32, i32, vp, vp, vp, vp, vp]
    lib.vs_epi_from_d.restype = None
    lib.vs_epi_kept.argtypes = [vp, vp, vp, i32, i32, vp]
    lib.vs_epi_kept.restype = None
    lib.vs_convex_f64.argtypes = [vp, i32, vp, vp]
    lib.vs_convex_f64.restype = i32
    lib.vs_grid_cc.argtypes = [vp, vp, i32, i32, i32, i32, vp, i32, vp, vp, vp, vp, vp, vp]
    lib.vs_grid_cc.restype = i32
    lib.vs_surface_level.argtypes = [vp, i32]
    lib.vs_surface_level.restype = i32
    lib.vs_surface_wide.argtypes = [vp, i32, i32]
    lib.vs_surface_wide.restype = i32
    lib.vs_surface_split.argtypes = [vp, vp, i32, vp, vp, i32, vp, vp, i32, i32, i32, i32, vp, vp, vp, vp]
    lib.vs_surface_split.restype = i32
    lib.vs_topped.argtypes = [vp, vp, vp, vp, vp, vp, vp, vp]
    lib.vs_topped.restype = i32
    lib.vs_lattice.argtypes = [vp, vp, vp, vp, vp, vp, vp, vp]
    lib.vs_lattice.restype = i32
    lib.vs_squint_ncc.argtypes = [vp, vp, i32, vp, vp, vp, i32, vp, vp, vp]
    lib.vs_squint_ncc.restype = None
    lib.vs_squint_follow.argtypes = [vp, vp, vp, vp, i32, vp, vp, vp, vp]
    lib.vs_squint_follow.restype = i32
    return lib


def _stereo_scratch(height: int, width: int, d_stride: int, rad: int):
    key = (height, width, d_stride, rad)
    got = getattr(_vision_tls, 'stereo', None)
    if got is None or got[0] != key:
        npix = height * width
        ring_rows = 2 * rad + 2
        got = (
            key,
            np.empty(4 * npix, dtype=np.uint64),
            np.empty(npix * d_stride, dtype=np.uint8),
            np.empty(npix * d_stride, dtype=np.float32),
            np.empty((height + width) * (d_stride + 2), dtype=np.float32),
            np.empty(MAX_THREADS * ring_rows * width, dtype=np.int64),
            np.empty(max(MAX_THREADS * width, width + 2 * npix), dtype=np.int64),
            np.empty(npix, dtype=np.int64),
            np.empty(npix, dtype=np.int64),
            np.empty(npix, dtype=np.int64),
            np.empty(npix, dtype=np.int64),
            np.empty(npix, dtype=np.int64),
            np.empty(npix, dtype=np.int64),
            np.empty(npix, dtype=np.float32),
            np.empty(npix, dtype=np.float32),
            np.empty(npix, dtype=np.int64),
            np.empty(npix, dtype=np.float32),
            np.empty(npix, dtype=np.float32),
            np.empty(npix, dtype=np.float32),
        )
        _vision_tls.stereo = got
    return got[1:]


def _voxel_scratch(nvox: int):
    got = getattr(_vision_tls, 'voxel', None)
    if got is None or got[0] != nvox:
        got = (
            nvox,
            np.empty(nvox, dtype=np.uint8),
            np.zeros(nvox, dtype=np.int32),
            np.zeros(nvox, dtype=np.int32),
        )
        _vision_tls.voxel = got
    return got[1:]


def box_i64(arr, rad: int):
    """`(2 * rad + 1)^2` edge-padded box sum of 2D `int64` `arr` in C, or `None` without C."""
    lib = library()
    if lib is None or arr.ndim != 2 or rad < 0 or rad > 4096:
        return None
    src = np.ascontiguousarray(arr, dtype=np.int64)
    height, width = src.shape
    dst = np.empty_like(src)
    hsum = np.empty_like(src)
    vsum = np.empty(max(1, width), dtype=np.int64)
    lib.vs_box_i64(src.ctypes.data, dst.ctypes.data, hsum.ctypes.data, vsum.ctypes.data,
                   height, width, int(rad))
    return dst


def _grey(lib, img, buf, grey_fn):
    """The picture `img`'s greys as int64: three bytes a dot by the C into `buf`, any other by `grey_fn`."""
    height, width = img.shape[:2]
    if img.dtype == np.uint8 and img.shape == (height, width, 3):
        laid = np.ascontiguousarray(img)
        lib.vs_grey_u8(laid.ctypes.data, buf.ctypes.data, height * width)
        return buf.reshape(height, width)
    return np.ascontiguousarray(grey_fn(img, np), dtype=np.int64)


def _searched(d_count: int, cx: int, cy: int):
    """The search's disparities padded to 16 lanes, None where the C takes no such search or census of `cx` by `cy`."""
    stride = (d_count + 15) & ~15
    refused = d_count <= 0 or stride > 128 or cx <= 0 or cy <= 0 or (cx * cy - 1) > 64
    return None if refused else stride


def disparity(left, right, d_count: int, census_xy: tuple[int, int], quantum: int,
              window: int, p1: float, *, p2: float, texture: float, unique: float, grey_fn,
              edge_px: float = 1.0):
    """Compute `(disp, kept)` matching `stereo.cpu_disparity` bit-for-bit, or `None` without C."""
    lib = library()
    if lib is None:
        return None
    d_stride = _searched(int(d_count), int(census_xy[0]), int(census_xy[1]))
    l_arr, r_arr = np.asarray(left), np.asarray(right)
    if d_stride is None or l_arr.ndim < 2 or r_arr.ndim < 2:
        return None
    height, width = l_arr.shape[:2]
    rad = int(window) // 2
    if height <= 0 or width <= 0 or rad < 0 or rad > 4096 or r_arr.shape[:2] != (height, width):
        return None
    (census_buf, cost_u8, total_hwd, wave_buf, ring_buf, vsum_buf,
     box_a, box_b, box_c, gl_buf, gr_buf, best, tbest, second, seen, c0, lo, hi) = _stereo_scratch(
         height, width, d_stride, rad)
    gl, gr = _grey(lib, l_arr, gl_buf, grey_fn), _grey(lib, r_arr, gr_buf, grey_fn)
    status = lib.vs_stereo_core(
        gl.ctypes.data, gr.ctypes.data, height, width, int(d_count), d_stride,
        int(census_xy[0]) // 2, int(census_xy[1]) // 2, int(quantum), rad,
        float(p1), float(p2),
        census_buf.ctypes.data, cost_u8.ctypes.data, total_hwd.ctypes.data,
        wave_buf.ctypes.data, ring_buf.ctypes.data, vsum_buf.ctypes.data,
        best.ctypes.data, tbest.ctypes.data, second.ctypes.data, seen.ctypes.data,
        c0.ctypes.data, lo.ctypes.data, hi.ctypes.data,
    )
    if status != 0:
        return None
    disp = np.empty((height, width), dtype=np.float64)
    kept = np.empty((height, width), dtype=np.bool_)
    lib.vs_stereo_post(
        gl.ctypes.data, best.ctypes.data, tbest.ctypes.data, second.ctypes.data, seen.ctypes.data,
        c0.ctypes.data, lo.ctypes.data, hi.ctypes.data,
        height, width, int(d_count), rad, float(texture), float(np.float32(unique)), float(edge_px),
        box_a.ctypes.data, box_b.ctypes.data, box_c.ctypes.data, vsum_buf.ctypes.data,
        disp.ctypes.data, kept.ctypes.data,
    )
    return disp, kept


def _cloud(xyz, rgb):
    """(a look's points, their colours) in rows of three as the C reads them, None where the two are not as many."""
    pts = np.ascontiguousarray(xyz, dtype=np.float64)
    cols = np.ascontiguousarray(rgb, dtype=np.float32)
    if pts.size % 3 != 0 or cols.size != pts.size:
        return None
    if pts.ndim != 2 or pts.shape[1] != 3 or cols.shape != pts.shape:
        return pts.reshape(-1, 3), cols.reshape(-1, 3)
    return pts, cols


def _chart_ok(chart) -> bool:
    """Whether `chart`'s arrays hold its voxels, each in C's order."""
    nx, ny, nz = int(chart.nx), int(chart.ny), int(chart.nz)
    n = nx * ny * nz
    held = ((chart.hits, n), (chart.told, n), (chart.free, n), (chart.top, n), (chart.moments, n * 7), (chart.colour, n * 3),
            (chart.noise, n * 2))
    return min(nx, ny, nz) > 0 and all(a.size >= need and a.flags.c_contiguous for a, need in held)


def voxel_add(chart, xyz, rgb, eye, ox: float, floor_m: float, oz: float, *, ceil_m: float,
              near_m: float, far_m: float, hits_min: int, told_min: int, step_vox: float = 0.8, noise=None):
    """Update `chart` (`voxels.Map`) in C matching `Map.add` bit-for-bit - its points' depth noise summed into each
    voxel's, `noise` (sd px, fv B px m) the look's where told -, or `None` without C."""
    lib = library()
    if lib is None:
        return None
    cloud, eye_c = _cloud(xyz, rgb), np.ascontiguousarray(eye, dtype=np.float64).ravel()
    if cloud is None or len(eye_c) < 3 or step_vox <= 0.0 or not _chart_ok(chart):
        return None
    pts, cols = cloud
    n_pts = len(pts)
    sd, fvb = noise or (0.0, 1.0)
    out_flat = np.empty(n_pts, dtype=np.int64)
    if n_pts > 0:
        occ_buf, pass_cnt, counts_buf = _voxel_scratch(chart.hits.size)
        lib.vs_voxel_add(
            pts.ctypes.data, cols.ctypes.data, n_pts, eye_c.ctypes.data,
            int(chart.nx), int(chart.ny), int(chart.nz),
            float(ox), float(floor_m), float(oz), float(chart.voxel),
            float(ceil_m), float(near_m), float(far_m), float(step_vox), float(sd), float(fvb),
            int(hits_min), int(told_min),
            chart.hits.ctypes.data, chart.told.ctypes.data, chart.free.ctypes.data,
            chart.top.ctypes.data, chart.moments.ctypes.data, chart.colour.ctypes.data, chart.noise.ctypes.data,
            occ_buf.ctypes.data, pass_cnt.ctypes.data, counts_buf.ctypes.data,
            out_flat.ctypes.data,
        )
    chart.looks, chart._made = chart.looks + 1, None
    return out_flat


def warp_u8(img, at4, wt4, on_mask, height: int, width: int, bits: int):
    """Bilinear 2x2 area epipolar warp of `(2 * height, 2 * width, 3)` `uint8` `img` in C."""
    lib = library()
    height, width, bits = int(height), int(width), int(bits)
    if lib is None or height <= 0 or width <= 0 or bits < 0 or bits > 15:
        return None
    src = np.ascontiguousarray(img, dtype=np.uint8)
    at_c = np.ascontiguousarray(at4, dtype=np.int32)
    wt_c = np.ascontiguousarray(wt4, dtype=np.int32)
    on_c = np.ascontiguousarray(on_mask, dtype=np.uint8)
    npix = height * width
    if (src.shape != (2 * height, 2 * width, 3) or at_c.size < 4 * npix
            or wt_c.size < 4 * npix or on_c.size < npix):
        return None
    dst = np.empty((height, width, 3), dtype=np.uint8)
    lib.vs_warp_u8(src.ctypes.data, at_c.ctypes.data, wt_c.ctypes.data, on_c.ctypes.data,
                   height, width, bits, dst.ctypes.data)
    return dst


def epi_from_d(d_xyz, height: int, width: int, f_px: float, bits: int, fine: int):
    """Compute `((V, U), on, (at4, wt4))` from `(height, width, 3)` `d_xyz` in C, or `None` without C."""
    lib = library()
    if lib is None or height <= 0 or width <= 0 or fine <= 0 or bits < 0 or bits > 15:
        return None
    if (fine * height - fine + 1) * (fine * width - fine + 1) > INT32_MAX:
        return None
    dc = np.ascontiguousarray(d_xyz, dtype=np.float64)
    if dc.shape != (height, width, 3):
        return None
    npix = height * width
    v_out = np.empty((height, width), dtype=np.int64)
    u_out = np.empty((height, width), dtype=np.int64)
    on_out = np.empty((height, width), dtype=np.bool_)
    at4 = np.empty((4, npix), dtype=np.int32)
    wt4 = np.empty((4, npix), dtype=np.int32)
    lib.vs_epi_from_d(dc.ctypes.data, int(height), int(width), float(f_px), int(bits), int(fine),
                      v_out.ctypes.data, u_out.ctypes.data, on_out.ctypes.data,
                      at4.ctypes.data, wt4.ctypes.data)
    return (v_out, u_out), on_out, (at4, wt4)


def epi_kept(inner0, inner1, disp, height: int, width: int):
    """Compute `(height, width)` epipolar kept mask in C, or `None` without C."""
    lib = library()
    if lib is None or height <= 0 or width <= 0:
        return None
    i0 = np.ascontiguousarray(inner0, dtype=np.uint8)
    i1 = np.ascontiguousarray(inner1, dtype=np.uint8)
    dc = np.ascontiguousarray(disp, dtype=np.float64)
    if i0.shape != (height, width) or i1.shape != (height, width) or dc.shape != (height, width):
        return None
    out = np.empty((height, width), dtype=np.bool_)
    lib.vs_epi_kept(i0.ctypes.data, i1.ctypes.data, dc.ctypes.data, int(height), int(width), out.ctypes.data)
    return out


def _cc_scratch(n_total: int):
    got = getattr(_vision_tls, 'cc', None)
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
        _vision_tls.cc = got
    return got[1:]


def _hull_scratch(n_pts: int):
    got = getattr(_vision_tls, 'hull', None)
    if got is None or got[0] < n_pts:
        cap = max(n_pts, 512)
        got = (
            cap,
            np.empty((cap, 2), dtype=np.float64),
            np.empty((2 * cap, 2), dtype=np.float64),
        )
        _vision_tls.hull = got
    return got[1:]


def convex_f64(pts_xy):
    """`(m, 2)` float64 CCW convex hull of `(n, 2)` `pts_xy` in C, or `None` on non-finite/no C."""
    lib = library()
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
    got = getattr(_vision_tls, 'surface', None)
    if got is None or got[0] < n or got[1] < cells:
        got = (n, cells, np.empty(n, dtype=np.float64), np.empty((n, 2), dtype=np.float64),
               np.empty(n, dtype=np.int32), np.empty(cells, dtype=np.uint8))
        _vision_tls.surface = got
    return got[2:]


def surface_pieces(at, free, told, fit, limits):
    """[(i, j, k)] a surface's cells `at` split round the free space seen between them in C, matching
    `footprints.surface_pieces_twin`: `fit` their rectangle's axes, `limits` (span, carved); `None` without C."""
    lib = library()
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
    lib = library()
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
    and column in C, matching `sight._lattice_twin`; `None` without C or where the pictures are not laid alike."""
    lib = library()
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
    lib = library()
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
    lib = library()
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
