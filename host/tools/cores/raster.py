"""SIMD C11 mesh transform, triangle/splat raster, drape, and Braille fold kernels (`raster.c`)."""
import contextlib
import ctypes
import functools
import os
import threading

import numpy as np

from tools.cores import build, found, raster_drape

SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster.c')
CELLS_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_cells.c')
FOLD_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_fold.c')
STROKES_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_strokes.c')
GROUND_STEP_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_ground_step.c')
GROUND_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_ground.c')
BOARD_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_board.c')
SHADE_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_shade.c')
GLOW_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_glow.c')
DRAW_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_draw.c')
DRAW_CELLS_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_draw_cells.c')
WIN_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_win.c')
INST_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_inst.c')
DIAL_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_dial.c')
THERMAL_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_thermal.c')
FSAA_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_fsaa.c')
FSAA_SCAN_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_fsaa_scan.c')
FSAA_SHADE_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_fsaa_shade.c')
RIM_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_rim.c')
CRT_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_crt.c')
RETRO_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_retro.c')
RETRO_SCOPES_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_retro_scopes.c')
DRAPE_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_drape.c')
CLOTH_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_cloth.c')
UNDER_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_under.c')
TTY_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_tty.c')
PROP_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_prop.c')
AIR_SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raster_air.c')
SOURCES = [SOURCE, CELLS_SOURCE, FOLD_SOURCE, STROKES_SOURCE, GROUND_STEP_SOURCE, GROUND_SOURCE, BOARD_SOURCE,
           SHADE_SOURCE, GLOW_SOURCE, DRAW_SOURCE, DRAW_CELLS_SOURCE, WIN_SOURCE, INST_SOURCE, DIAL_SOURCE,
           THERMAL_SOURCE, FSAA_SOURCE, FSAA_SCAN_SOURCE, FSAA_SHADE_SOURCE, RIM_SOURCE, CRT_SOURCE,
           RETRO_SOURCE, RETRO_SCOPES_SOURCE, DRAPE_SOURCE, CLOTH_SOURCE, UNDER_SOURCE, TTY_SOURCE, PROP_SOURCE,
           AIR_SOURCE]
FLAGS = ('-O3', '-ffp-contract=off', '-fno-math-errno', '-fno-trapping-math',
         '-fvect-cost-model=dynamic') + build.native()
_raster_tls = threading.local()
DEFER_LOCK = threading.Lock()
DEFER = [0]
SCRATCH_SLOTS = 8
#: The cells a kernel counts in an `int` at the most (INT32_MAX): a frame of more is refused here, as its C refuses it.
CELLS_MAX = 2 ** 31 - 1


@contextlib.contextmanager
def deferred():
    """Let UI fallback callers (`ready()`) skip blocking `gcc` compiles while warmup builds `raster`."""
    with DEFER_LOCK:
        DEFER[0] += 1
    try:
        yield
    finally:
        with DEFER_LOCK:
            DEFER[0] = max(0, DEFER[0] - 1)


def deferring():
    """Whether a warmup holds the callers off the compiler (`deferred`)."""
    with DEFER_LOCK:
        return DEFER[0] > 0


def ready():
    """Return loaded `raster` CDLL without blocking the UI thread if warmup is compiling it."""
    if library.cache_info().currsize > 0:
        return library()

    if deferring() and not build.is_built(SOURCES, [], 'raster', FLAGS):
        return None
    return library()


def _tls_dict(attr: str) -> dict:
    got = getattr(_raster_tls, attr, None)
    if got is None:
        got = {}
        setattr(_raster_tls, attr, got)
    return got


def kept(attr: str, of: tuple, laid):
    """What `laid()` makes of the objects `of`, kept a thread under `attr` with them - held, no other takes their ids -:
    sixteen at the most."""
    cache = _tls_dict(attr)
    key = tuple(map(id, of))
    hit = cache.get(key)
    if hit is not None:
        return hit[1]
    if len(cache) >= SCRATCH_SLOTS * 2:
        cache.clear()
    hit = cache[key] = (of, laid())
    return hit[1]


def at(a):
    """Where the array `a`'s data is, 0 for None: a C argument that may be left out."""
    return 0 if a is None else a.ctypes.data


def current() -> bool:
    """Whether `raster.c` is already loaded or compiled on disk for this host."""
    return found.here(library, SOURCES, [], 'raster', FLAGS)


def ensure():
    """Compile and load `raster.c` if a host C compiler is available."""
    return library()


@functools.lru_cache(maxsize=1)
def library():
    """`raster.c` loaded, built where it is not yet; None where neither can be (`found`)."""
    path = found.library(SOURCES, [], 'raster', FLAGS)
    if path is None:
        return None
    lib = ctypes.CDLL(path)
    i32, u32, f64, vp = ctypes.c_int, ctypes.c_uint32, ctypes.c_double, ctypes.c_void_p
    lib.rs_moved.argtypes = [i32, vp, vp, i32, vp, vp, vp, vp, vp]
    lib.rs_moved.restype = None
    lib.rs_project.argtypes = [i32, vp, vp, vp, f64, f64, f64, f64, f64, vp, vp, vp]
    lib.rs_project.restype = None
    lib.rs_splat.argtypes = [
        i32, vp, vp, vp, vp,
        f64, f64, f64, f64, f64,
        i32, i32, u32, f64,
        vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_splat.restype = None
    lib.rs_triangles.argtypes = [
        i32, vp, i32, vp, vp, vp,
        f64, f64, f64, f64, f64, f64, f64, f64, f64,
        i32, i32, i32,
        vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_triangles.restype = None
    lib.rs_fold.argtypes = [vp, vp, vp, i32, i32, vp, vp, vp, vp, vp]
    lib.rs_fold.restype = None
    lib.rs_braille.argtypes = [vp, vp, i32, vp, vp, vp, vp, vp, vp, i32, i32, vp, vp, vp]
    lib.rs_braille.restype = None
    lib.rs_drape_row.argtypes = [
        i32, vp, vp, vp, vp, vp,
        i32, vp, vp, vp, vp, vp,
        i32, vp, vp, vp, vp,
        vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_drape_row.restype = None
    lib.rs_drape_finish.argtypes = [i32, vp, vp, vp, vp]
    lib.rs_drape_finish.restype = None
    i64 = ctypes.c_int64
    lib.rs_lines.argtypes = [vp, i32, i32, i32, vp, vp, vp, vp]
    lib.rs_lines.restype = None
    lib.rs_strokes_prep.argtypes = [
        i32, vp, vp, vp, f64, f64, f64, f64, f64, f64, i32, i32, vp, vp,
    ]
    lib.rs_strokes_prep.restype = None
    lib.rs_strokes_emit.argtypes = [i64, vp, i32, i32, vp, vp, vp, vp]
    lib.rs_strokes_emit.restype = None
    lib.rs_ground.argtypes = [
        i32, vp, vp, vp, f64, f64, f64, f64, f64, f64, i32, i32, vp,
    ]
    lib.rs_ground.restype = None
    lib.rs_pose_parts.argtypes = [i32, vp, vp, vp, vp, vp, vp, vp]
    lib.rs_pose_parts.restype = None
    return lib


def _scratch(ncells: int):
    cache = _tls_dict('scratch')
    hit = cache.get(ncells)
    if hit is None:
        while len(cache) >= SCRATCH_SLOTS:
            del cache[next(iter(cache))]
        hit = cache[ncells] = (
            np.empty(ncells, dtype=np.float64),
            np.empty(ncells, dtype=np.float64),
            np.empty(ncells, dtype=np.int32),
            np.empty(ncells, dtype=np.int32),
            np.empty(ncells, dtype=np.int32),
        )
    return hit


def moved(points, normals, spans, frames):
    """Transform `points` and `normals` by `spans` and `frames` in C, or return `None` without C."""
    lib = library()
    if lib is None:
        return None
    pts = np.ascontiguousarray(points, dtype=np.float64)
    nrm = np.ascontiguousarray(normals, dtype=np.float64)
    if nrm.size < pts.size or pts.size % 3 != 0:
        return None
    out_p = np.empty_like(pts)
    out_n = np.empty_like(nrm)
    spans_c = _tls_dict('spans')
    s_key = id(spans)
    s_hit = spans_c.get(s_key)
    if s_hit is None or s_hit[0] is not spans:
        while len(spans_c) >= SCRATCH_SLOTS:
            del spans_c[next(iter(spans_c))]
        s_arr = np.asarray(spans, dtype=np.int32).reshape(-1, 2)
        s_hit = spans_c[s_key] = (spans, np.ascontiguousarray(s_arr, dtype=np.int32))
    sp_c = s_hit[1]
    nspans = min(len(sp_c), len(frames))
    if nspans <= 0 or len(pts) == 0:
        return out_p, out_n
    turns = np.zeros((nspans, 9), dtype=np.float64)
    spots = np.zeros((nspans, 3), dtype=np.float64)
    for k in range(nspans):
        f = frames[k]
        if f is not None and sp_c[k, 1] > sp_c[k, 0]:
            turns[k] = np.asarray(f[0], dtype=np.float64).ravel()
            spots[k] = f[1]
    lib.rs_moved(len(pts), pts.ctypes.data, nrm.ctypes.data, nspans, sp_c.ctypes.data,
                 turns.ctypes.data, spots.ctypes.data, out_p.ctypes.data, out_n.ctypes.data)
    return out_p, out_n


def project(points, m, cam, centre):
    """Project `points` in C matching `lit.project`, or return `None` when C is unavailable."""
    lib = library()
    if lib is None:
        return None
    pts = np.ascontiguousarray(points, dtype=np.float64)
    n = len(pts)
    sx = np.empty(n, dtype=np.float64)
    sy = np.empty(n, dtype=np.float64)
    w = np.empty(n, dtype=np.float64)
    if not n > 0:
        return sx, sy, w
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    ctr = np.ascontiguousarray(centre, dtype=np.float64).ravel()
    if len(m9) < 9 or len(ctr) < 3 or pts.size < n * 3:
        return None
    lib.rs_project(n, pts.ctypes.data, m9.ctypes.data, ctr.ctypes.data,
                   float(cam['distance']), float(cam['scale']), float(cam['cx']), float(cam['cy']),
                   float(cam.get('aspect', 0.5)), sx.ctypes.data, sy.ctypes.data, w.ctypes.data)
    return sx, sy, w


def splat_bins(positions, materials, m, cam, centre, under_bit: int, layer_m: float):
    """Compute `(depth, win)` 2x2 dot-splat buffers in C, or return `None` when C is unavailable."""
    lib = library()
    if lib is None:
        return None
    pos = np.ascontiguousarray(positions, dtype=np.float64)
    mats = np.ascontiguousarray(materials, dtype=np.uint32)
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    ctr = np.ascontiguousarray(centre, dtype=np.float64).ravel()
    height, width = int(cam['height']), int(cam['width'])
    if height <= 0 or width <= 0 or len(m9) < 9 or len(ctr) < 3 or pos.size < len(pos) * 3 or mats.size < len(pos):
        return None
    ncells = (height + 1) * (width + 1)
    if ncells > CELLS_MAX:
        return None
    best_sc, best_w, best_idx, best_ix, best_iy = _scratch(max(1, ncells))
    depth = np.empty((height, width), dtype=np.float64)
    win = np.empty((height, width), dtype=np.int32)
    lib.rs_splat(
        len(pos), pos.ctypes.data, mats.ctypes.data, m9.ctypes.data, ctr.ctypes.data,
        float(cam['distance']), float(cam['scale']), float(cam['cx']), float(cam['cy']),
        float(cam.get('aspect', 0.5)), width, height, int(under_bit), float(layer_m),
        best_sc.ctypes.data, best_w.ctypes.data, best_idx.ctypes.data,
        best_ix.ctypes.data, best_iy.ctypes.data, depth.ctypes.data, win.ctypes.data,
    )
    return depth, win


def solid_arrays(solid):
    cache = _tls_dict('solid_cache')
    key = id(solid)
    hit = cache.get(key)
    if hit is None or hit[0] is not solid:
        while len(cache) >= SCRATCH_SLOTS * 2:
            del cache[next(iter(cache))]
        pos, idx, nrm = solid
        pos_c = np.ascontiguousarray(pos, dtype=np.float64).ravel()
        idx_c = np.ascontiguousarray(idx, dtype=np.int32).ravel()
        nrm_c = np.ascontiguousarray(nrm, dtype=np.float64).ravel()
        nverts = len(pos_c) // 3
        sx = np.empty(max(1, nverts), dtype=np.float64)
        sy = np.empty(max(1, nverts), dtype=np.float64)
        ooz = np.empty(max(1, nverts), dtype=np.float64)
        hit = cache[key] = (solid, pos_c, idx_c, nrm_c, sx, sy, ooz)
    return hit[1:]


def triangles(solid, m, cam, beam=None, sun_min=0.0, band=None):
    """Rasterize `solid` in C matching `engine.raster`, or return `None` when C is unavailable."""
    lib = library()
    if lib is None:
        return None
    pos_c, idx_c, nrm_c, sx, sy, ooz = solid_arrays(solid)
    width, height = int(cam['width']), int(cam['height'])
    first, last = (int(band[0]), int(band[1])) if band else (0, height)
    rows = max(0, last - first)
    lx, ly, lz = beam if beam else (0.0, 0.0, 1.0)
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    npix = width * rows
    if npix > 0 and len(m9) < 9:
        return None
    depth = np.empty(npix, dtype=np.float64)
    top = np.empty(npix, dtype=np.uint8)
    sun = np.empty(npix, dtype=np.uint8)
    if npix > 0:
        lib.rs_triangles(
            len(pos_c) // 3, pos_c.ctypes.data, min(len(idx_c), len(nrm_c)) // 3, idx_c.ctypes.data,
            nrm_c.ctypes.data, m9.ctypes.data,
            float(cam['distance']), float(cam['scale']), float(cam['cx']), float(cam['cy']),
            float(cam.get('aspect', 0.5)), float(lx), float(ly), float(lz), float(sun_min),
            width, first, last,
            sx.ctypes.data, sy.ctypes.data, ooz.ctypes.data,
            depth.ctypes.data, top.ctypes.data, sun.ctypes.data,
        )
    return depth.tolist(), bytearray(top.tobytes()), bytearray(sun.tobytes())


def fold(depth, top, sun, width: int, height: int):
    """Fold fine dot rasters down to cells in C matching `engine.fold`, or return `None`."""
    lib = library()
    if lib is None:
        return None
    d_c = np.ascontiguousarray(depth, dtype=np.float64)
    t_c = np.ascontiguousarray(top, dtype=np.uint8)
    s_c = np.ascontiguousarray(sun, dtype=np.uint8)
    ncells = max(0, int(width) * int(height))
    out_d = np.empty(ncells, dtype=np.float64)
    out_t = np.empty(ncells, dtype=np.uint8)
    out_s = np.empty(ncells, dtype=np.uint8)
    out_cov = np.empty(ncells, dtype=np.float64)
    out_r = np.empty(ncells, dtype=np.uint8)
    if not ncells > 0:
        return (out_d.tolist(), bytearray(out_t.tobytes()), bytearray(out_s.tobytes()),
                out_cov.tolist(), bytearray(out_r.tobytes()))
    if d_c.size < ncells * 8 or t_c.size < ncells * 8 or s_c.size < ncells * 8:
        return None
    lib.rs_fold(d_c.ctypes.data, t_c.ctypes.data, s_c.ctypes.data, int(width), int(height),
                out_d.ctypes.data, out_t.ctypes.data, out_s.ctypes.data,
                out_cov.ctypes.data, out_r.ctypes.data)
    return (out_d.tolist(), bytearray(out_t.tobytes()), bytearray(out_s.tobytes()),
            out_cov.tolist(), bytearray(out_r.tobytes()))


def _frame_arrays(depth, rgb, floor_b, noise64, marks, npix: int):
    """(the dots' depth, colour, floor, noise, and `marks`: those over, alone and led, each or None) of `npix` dots as the
    C reads them, None where one is short."""
    d_c = np.ascontiguousarray(depth, dtype=np.float64)
    rgb_c = np.ascontiguousarray(rgb, dtype=np.uint8)
    fl_c = np.ascontiguousarray(floor_b, dtype=np.float64)
    n64_c = np.ascontiguousarray(noise64, dtype=np.float64)
    if (d_c.size < npix or fl_c.size < npix or n64_c.size < 4096 or rgb_c.ndim < 3 or rgb_c.shape[-1] < 3
            or rgb_c.size < npix * rgb_c.shape[-1]):
        return None
    laid = [None if a is None else np.ascontiguousarray(a, dtype=np.uint8) for a in marks]
    if any(a is not None and a.size < npix for a in laid):
        return None
    return d_c, rgb_c, fl_c, n64_c, laid


def braille_cells(depth, rgb, floor_b, noise64, over, alone, leaders, *, floor_ink, leader_ink,
                  width: int, height: int):
    """Compute `(cells, hits, ink)` for `lit.braille` in C, or return `None` without C."""
    lib = library()
    if lib is None:
        return None
    if width <= 0 or height <= 0:
        return None
    arrays = _frame_arrays(depth, rgb, floor_b, noise64, (over, alone, leaders), width * 2 * height * 4)
    if arrays is None:
        return None
    d_c, rgb_c, fl_c, n64_c, (ov_c, al_c, ld_c) = arrays
    inks6 = np.array([floor_ink[0], floor_ink[1], floor_ink[2],
                      leader_ink[0], leader_ink[1], leader_ink[2]], dtype=np.float64)
    cells = np.empty((height, width), dtype=np.uint8)
    hits = np.empty((height, width), dtype=np.uint8)
    ink = np.empty((height, width, 3), dtype=np.float64)
    lib.rs_braille(
        d_c.ctypes.data, rgb_c.ctypes.data, int(rgb_c.shape[-1]), fl_c.ctypes.data,
        n64_c.ctypes.data, at(ov_c), at(al_c), at(ld_c),
        inks6.ctypes.data, int(width), int(height),
        cells.ctypes.data, hits.ctypes.data, ink.ctypes.data,
    )
    return cells, hits, ink


def drape_row(pos, norm, turn, spot, base, hinge, laid, *, rot_axes, rot_rads, sums=None):
    """Apply one `drape` garment row in C into `(pos, norm)` or `sums`, returning `True` if run."""
    return raster_drape.apply_row(library(), pos, norm, turn, spot, base, hinge, laid=laid, rot_axes=rot_axes, rot_rads=rot_rads, sums=sums)


def drape_finish(pos, norm, laid, sums):
    """Finish two-sided garment blend `sums` into `(pos, norm)` in C."""
    return raster_drape.finish_blend(library(), pos, norm, laid, sums)


def lines(dots, ax, ay, bx, by) -> bool:
    """Rasterize 2D segments into contiguous `bool` `dots` in C matching `callouts.lines`."""
    lib = library()
    if lib is None or not dots.flags.c_contiguous or dots.dtype != np.bool_:
        return False
    h, w = dots.shape
    ax_c = np.ascontiguousarray(ax, dtype=np.float64).ravel()
    ay_c = np.ascontiguousarray(ay, dtype=np.float64).ravel()
    bx_c = np.ascontiguousarray(bx, dtype=np.float64).ravel()
    by_c = np.ascontiguousarray(by, dtype=np.float64).ravel()
    n = min(len(ax_c), len(ay_c), len(bx_c), len(by_c))
    if n > 0 and h > 0 and w > 0:
        lib.rs_lines(dots.ctypes.data, int(h), int(w), int(n),
                     ax_c.ctypes.data, ay_c.ctypes.data, bx_c.ctypes.data, by_c.ctypes.data)
    return True


def strokes(ends, m, cam, centre, near_m: float):
    """Clip and step 3D segments `ends` `(2n, 3)` in C matching `scenery.strokes`."""
    lib = library()
    if lib is None:
        return None
    ends_c = np.ascontiguousarray(ends, dtype=np.float64).reshape(-1, 3)
    nseg = len(ends_c) // 2
    width, height = int(cam['width']), int(cam['height'])
    if nseg <= 0 or width <= 0 or height <= 0:
        return (np.empty(0, dtype=int), np.empty(0, dtype=int),
                np.empty(0, dtype=np.float64), np.empty(0, dtype=int))
    need = nseg * 10
    scratch = getattr(_raster_tls, 'strokes', None)
    if scratch is None or len(scratch) < need:
        scratch = np.empty(need, dtype=np.float64)
        _raster_tls.strokes = scratch
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    c3 = np.ascontiguousarray(centre, dtype=np.float64).ravel()
    if len(m9) < 9 or len(c3) < 3:
        return None
    counts = np.zeros(2, dtype=np.int64)
    lib.rs_strokes_prep(
        nseg, ends_c.ctypes.data, m9.ctypes.data, c3.ctypes.data,
        float(cam['distance']), float(near_m), float(cam['scale']), float(cam['cx']),
        float(cam['cy']), float(cam.get('aspect', 0.5)), width, height,
        scratch.ctypes.data, counts.ctypes.data,
    )
    kept, total = int(counts[0]), int(counts[1])
    ys = np.empty(total, dtype=np.int64)
    xs = np.empty(total, dtype=np.int64)
    w_out = np.empty(total, dtype=np.float64)
    which = np.empty(total, dtype=np.int64)
    if kept > 0 and total > 0:
        lib.rs_strokes_emit(kept, scratch.ctypes.data, width, height,
                            ys.ctypes.data, xs.ctypes.data, w_out.ctypes.data, which.ctypes.data)
    return ys, xs, w_out, which


def ground(ends, m, cam, centre, near_m: float):
    """Fused `scenery.ground` `(height, width)` grid brightness in C."""
    lib = library()
    if lib is None:
        return None
    ends_c = np.ascontiguousarray(ends, dtype=np.float64).reshape(-1, 3)
    width, height = int(cam['width']), int(cam['height'])
    if width <= 0 or height <= 0:
        return np.zeros((max(0, height), max(0, width)), dtype=np.float64)
    out = np.empty((height, width), dtype=np.float64)
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    c3 = np.ascontiguousarray(centre, dtype=np.float64).ravel()
    if len(m9) < 9 or len(c3) < 3:
        return None
    lib.rs_ground(
        len(ends_c) // 2, ends_c.ctypes.data, m9.ctypes.data, c3.ctypes.data,
        float(cam['distance']), float(near_m), float(cam['scale']), float(cam['cx']),
        float(cam['cy']), float(cam.get('aspect', 0.5)), width, height, out.ctypes.data,
    )
    return out


def _posed_arrays(parts_p_n, turns9, spots3, total_n: int):
    """(the parts' points, their normals, how many each, the turns, the spots) as the C reads them, None where a part's two
    are not as long, their points not `total_n` or a turn or a spot short."""
    p_arrs = [np.ascontiguousarray(p, dtype=np.float64) for p, _n in parts_p_n]
    n_arrs = [np.ascontiguousarray(n, dtype=np.float64) for _p, n in parts_p_n]
    counts = np.array([len(a) for a in p_arrs], dtype=np.int32)
    if int(counts.sum()) != total_n or any(len(p) != len(n) for p, n in zip(p_arrs, n_arrs)):
        return None
    t_c = np.ascontiguousarray(turns9, dtype=np.float64)
    s_c = np.ascontiguousarray(spots3, dtype=np.float64)
    if t_c.size < len(p_arrs) * 9 or s_c.size < len(p_arrs) * 3 or any(p.size < len(p) * 3 for p in p_arrs):
        return None
    return p_arrs, n_arrs, counts, t_c, s_c


def pose_parts(parts_p_n, turns9, spots3, total_n: int):
    """Transform `[(pts, nrm), ...]` in C into `(out_pos, out_nrm)`, or return `None`."""
    lib = library()
    if lib is None:
        return None
    nparts = len(parts_p_n)
    out_p = np.empty((total_n, 3), dtype=np.float64)
    out_n = np.empty((total_n, 3), dtype=np.float64)
    if nparts <= 0 or total_n <= 0:
        return out_p, out_n
    laid = _posed_arrays(parts_p_n, turns9, spots3, total_n)
    if laid is None:
        return None
    p_arrs, n_arrs, counts, t_c, s_c = laid
    p_ptrs = np.array([a.ctypes.data for a in p_arrs], dtype=np.uintp)
    n_ptrs = np.array([a.ctypes.data for a in n_arrs], dtype=np.uintp)
    lib.rs_pose_parts(nparts, p_ptrs.ctypes.data, n_ptrs.ctypes.data, counts.ctypes.data,
                      t_c.ctypes.data, s_c.ctypes.data, out_p.ctypes.data, out_n.ctypes.data)
    return out_p, out_n
