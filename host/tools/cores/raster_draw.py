"""SIMD C11 bindings for ascii3d, cross_section, dial, thermalmap, and lit splat (`raster_draw.c`)."""
import ctypes
import functools
import math
import threading

import numpy as np

from machine.rig import ansi
from tools.cores import raster
from tools.cores.raster import at, kept

_draw_tls = threading.local()
_THERMAL_CONST: list = [None]
_LIT_CONST: list = [None]
#: A dot's samples in the cross-section's tables (`rs_csec_seat`'s 16x): a row of its kind, a and b each.
DOT_SAMPLES = 16
#: The dial's rim, dots: its line's least and its share of the radius, a dot at most; its graduations' step, deg
#: (dial_face.Geometry).
RIM_LINE, RIM_LINE_SHARE, TICK_DEG = 0.8, 0.02, 30


def _scratch(attr: str, key, laid):
    """This thread's arrays `laid()` gives, kept under `attr` and laid anew where `key` is another."""
    hit = getattr(_draw_tls, attr, None)
    if hit is None or hit[0] != key:
        hit = (key, laid())
        setattr(_draw_tls, attr, hit)
    return hit[1]


@functools.lru_cache(maxsize=1)
def library():
    """Bind `raster_draw.c` symbols on the shared `raster` library."""
    lib = raster.ensure()
    if lib is None:
        return None
    i32, vp = ctypes.c_int, ctypes.c_void_p
    lib.rs_ascii3d_raster.argtypes = [
        i32, vp, i32, vp, vp, vp, vp, i32, i32, i32, i32, vp,
        vp, vp, vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_ascii3d_raster.restype = None
    lib.rs_ascii3d_resolve.argtypes = [
        vp, vp, vp, i32, i32, i32, i32, i32, vp, i32, i32, i32, i32, i32,
        i32, vp, i32, vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_ascii3d_resolve.restype = None
    lib.rs_csec_seat.argtypes = [i32, i32, vp, vp, vp, vp, vp, vp]
    lib.rs_csec_seat.restype = i32
    lib.rs_csec_body.argtypes = [
        i32, vp, vp, vp, vp, vp, i32, i32, vp, i32, i32, i32,
        vp, vp, vp, vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_csec_body.restype = None
    lib.rs_dial_arrays.argtypes = [i32, i32, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp]
    lib.rs_dial_arrays.restype = None
    lib.rs_dial_frame.argtypes = [
        i32, i32, i32, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp,
        i32, ctypes.c_double, ctypes.c_double, ctypes.c_double,
        i32, ctypes.c_double, ctypes.c_double, ctypes.c_double,
        vp, vp, vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_dial_frame.restype = None
    lib.rs_thermal_braille.argtypes = [i32, i32, vp, vp, vp, vp, vp, vp, vp, i32, vp, vp]
    lib.rs_thermal_braille.restype = None
    lib.rs_lit_shade_win.argtypes = [i32, i32, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp]
    lib.rs_lit_shade_win.restype = None
    lib.rs_lit_mesh_fsaa.argtypes = [
        i32, vp, vp, vp, vp, i32, vp, vp, vp, vp,
        ctypes.c_uint32, i32, i32, i32,
        vp, vp, vp, vp,
        vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_lit_mesh_fsaa.restype = None
    return lib


def _model_arrays(model):
    pos, idx, nrm = model
    return kept('mesh', (pos, idx, nrm), lambda: (
        np.ascontiguousarray(pos, dtype=np.float64), np.ascontiguousarray(idx, dtype=np.int32),
        np.ascontiguousarray(nrm, dtype=np.float64)))


def _tints_array(tints, n_tris):
    """The triangles' tints as the C reads them, kept a thread; None where there are none or fewer than `n_tris`."""
    if tints is None:
        return None
    laid = kept('tint', (tints,), lambda: np.ascontiguousarray(tints, dtype=np.int32))
    return laid if laid.size >= n_tris else None


def ascii3d_raster(model, matrix, distance, scale, cx, cy, cols, *, top, bottom, lamp, cull,
                   tints=None, who=None):
    """Run `ascii3d.rasterise` in C, returning `(depth_arr, value_arr, who_arr)` or `None`."""
    lib = library()
    if lib is None:
        return None
    pos_c, idx_c, nrm_c = _model_arrays(model)
    if cols <= 0 or bottom <= top:
        return np.empty(0, dtype=np.float64), np.empty(0, dtype=np.float64), (
            np.empty(0, dtype=np.int32) if who is not None else None)
    n_verts, n_tris = pos_c.size // 3, min(idx_c.size // 3, nrm_c.size // 3)
    v_hit = getattr(_draw_tls, 'a3_v', None)
    if v_hit is None or v_hit[0] < n_verts:
        v_hit = (n_verts, tuple(np.empty(max(1, n_verts), dtype=np.float64) for _ in range(6)))
        _draw_tls.a3_v = v_hit
    v_sc = v_hit[1]
    deep = (bottom - top) * cols
    depth = np.empty(deep, dtype=np.float64)
    value = np.empty(deep, dtype=np.float64)
    who_c = None if who is None else np.empty(deep, dtype=np.int32)
    tints_c = _tints_array(tints, n_tris)
    m9 = np.ascontiguousarray(matrix, dtype=np.float64).ravel()
    if m9.size < 9:
        return None
    cam8 = np.array([distance, scale, cx, cy, lamp[0], lamp[1], lamp[2], 0.0], dtype=np.float64)
    lib.rs_ascii3d_raster(
        n_verts, pos_c.ctypes.data, n_tris, idx_c.ctypes.data, nrm_c.ctypes.data,
        m9.ctypes.data, cam8.ctypes.data, int(cols), int(top), int(bottom), int(bool(cull)),
        at(tints_c),
        v_sc[0].ctypes.data, v_sc[1].ctypes.data, v_sc[2].ctypes.data,
        v_sc[3].ctypes.data, v_sc[4].ctypes.data, v_sc[5].ctypes.data,
        depth.ctypes.data, value.ctypes.data, at(who_c),
    )
    if isinstance(who, list) and who_c is not None:
        who[:] = who_c.tolist()
    return depth, value, who_c


def _shades_lut(shades):
    """The colour of each of 256 tones in a row, grey but where `shades` {tone: colour} says."""
    lut = np.repeat(np.arange(256, dtype=np.int32)[:, None], 3, axis=1)
    for k, triple in shades.items():
        if 0 <= k < 256:
            lut[k] = triple
    return np.ascontiguousarray(lut.ravel(), dtype=np.int32)


def _pixels(depth, value, who, n: int):
    """(the depths, the values, whose each is or None) of `n` pixels as the C reads them, None where one is short."""
    depth_c, value_c = np.ascontiguousarray(depth, dtype=np.float64), np.ascontiguousarray(value, dtype=np.float64)
    who_c = None if who is None else np.ascontiguousarray(who, dtype=np.int32)
    short = depth_c.size < n or value_c.size < n or who_c is not None and who_c.size < n
    return None if short or n > raster.CELLS_MAX else (depth_c, value_c, who_c)


def ascii3d_resolve(depth, value, width, height, cols, cell_rows, supersample, *, ramp, invert,
                    ink=None, who=None, ink_colour=None, shades=None, wire=False):
    """Run `ascii3d.resolve` in C, returning formatted multi-line text or `None`."""
    lib = library()
    if lib is None or min(height, width, cols, cell_rows, supersample) <= 0 or not ramp or width * supersample > cols:
        return None
    laid = _pixels(depth, value, who, height * cell_rows * cols)
    if laid is None:
        return None
    depth_c, value_c, who_c = laid
    ncells = width * height
    sc = _scratch('a3_r', (ncells, height), lambda: (
        np.empty(ncells, dtype=np.float64), np.empty(ncells, dtype=np.float64),
        np.empty(ncells, dtype=np.int32), np.empty(ncells, dtype=np.int32),
        np.empty(ncells, dtype=np.int32), np.empty(ncells, dtype=np.int32), np.empty(height, dtype=np.int32)))
    ramp_c = np.array([ord(ch) for ch in ramp], dtype=np.int32)
    lut_c = None if shades is None else kept('shade', (shades,), lambda: _shades_lut(shades))
    lib.rs_ascii3d_resolve(
        depth_c.ctypes.data, value_c.ctypes.data, at(who_c),
        int(width), int(height), int(cols), int(cell_rows), int(supersample),
        ramp_c.ctypes.data, len(ramp_c), int(bool(invert)),
        int(ink is not None), ord(ink) if ink is not None else 0,
        -1 if ink_colour is None else int(ink_colour),
        int(lut_c is not None), at(lut_c), int(bool(wire)),
        sc[0].ctypes.data, sc[1].ctypes.data, 0 if who_c is None else sc[2].ctypes.data,
        sc[3].ctypes.data, sc[4].ctypes.data, sc[5].ctypes.data, sc[6].ctypes.data,
    )
    return _lines(sc[4].view(f'=U{ncells}')[0], None if who_c is None else sc[5].tolist(), sc[6].tolist(), width)


def _lines(text, tones, lens, width: int):
    """The rows of `text` under one another, `width` cells each and `lens` of them drawn, in their `tones` where told."""
    if tones is None:
        return '\n'.join(text[r * width:r * width + n] for r, n in enumerate(lens))
    return '\n'.join(ansi.run_row(text[r * width:r * width + n],
                                  [None if v < 0 else v for v in tones[r * width:r * width + n]]) if n else ''
                     for r, n in enumerate(lens))


def csec_seat(width: int, height: int, seat):
    """Build `cross_section._seat_arrayed` 16x dict in C, or return `None`."""
    lib = library()
    if lib is None:
        return None
    r = seat.radii
    g11 = np.array([seat.cx, seat.cy, seat.stretch, r.can, r.magnet_out, r.magnet_in,
                    r.tooth_out, r.tooth_in, r.bore, r.can_inner, r.line], dtype=np.float64)
    ncap = max(1, width * 2 * height * 4)
    kind = np.empty((ncap, 16), dtype=np.int8)
    a = np.empty((ncap, 16), dtype=np.float64)
    b = np.empty((ncap, 16), dtype=np.float64)
    xs = np.empty(ncap, dtype=np.int32)
    ys = np.empty(ncap, dtype=np.int32)
    m = lib.rs_csec_seat(int(width), int(height), g11.ctypes.data, kind.ctypes.data,
                         a.ctypes.data, b.ctypes.data, xs.ctypes.data, ys.ctypes.data)
    xc, yc = xs[:m].copy(), ys[:m].copy()
    return {'kind': kind[:m].copy(), 'a': a[:m].copy(), 'b': b[:m].copy(),
            'x': xc.tolist(), 'y': yc.tolist(), '_xc': xc, '_yc': yc}


def _seat_arrays(s):
    """(each dot's samples' kind, a and b, its x, its y) of `csec_seat`'s `s` as the C reads them, None where one is
    short of the dots."""
    kind = np.ascontiguousarray(s['kind'], dtype=np.int8)
    a = np.ascontiguousarray(s['a'], dtype=np.float64)
    b = np.ascontiguousarray(s['b'], dtype=np.float64)
    xc, yc = s.get('_xc'), s.get('_yc')
    if xc is None or yc is None:
        xc, yc = s['x'], s['y']
    xc, yc = np.ascontiguousarray(xc, dtype=np.int32), np.ascontiguousarray(yc, dtype=np.int32)
    short = min(kind.size, a.size, b.size) < DOT_SAMPLES * len(kind) or min(xc.size, yc.size) < len(kind)
    return None if short else (kind, a, b, xc, yc)


def csec_body(frame, s, r, rotor_deg: float, slots: int, poles: int, drive, *, blur: float) -> bool:
    """Run `cross_section._body` 16x L2 Braille in C into `frame`, returning `True` on success."""
    lib = library()
    if lib is None or int(slots) <= 0 or int(poles) <= 0:
        return False
    width, height = int(frame.width), int(frame.height)
    if width * height > raster.CELLS_MAX // 8:
        return False
    laid = _seat_arrays(s)
    if laid is None:
        return False
    kind, a, b, xc, yc = laid
    n_dots, ncells = len(kind), width * height
    sc = _scratch('csec', (width, height, n_dots), lambda: (
        np.empty(width * 2 * height * 4, dtype=np.uint8),
        np.empty(max(1, n_dots), dtype=np.int32), np.empty(max(1, n_dots), dtype=np.uint8),
        np.empty(ncells * 8, dtype=np.uint8), np.empty(ncells * 8, dtype=np.int32),
        np.empty(ncells * 8, dtype=np.uint8), np.empty((ncells, 9), dtype=np.int32),
        np.empty((height, width), dtype=np.int32), np.empty((height, width), dtype=np.int32),
        np.empty((height, width), dtype=np.int32)))
    from coaxial.draw import cross_section
    coast = int(drive is not None and max(abs(d) for d in drive) < cross_section.WINDINGS_OFF)
    pars8 = np.array([r.tooth_in, r.tooth_out, r.magnet_in, r.magnet_out, r.line,
                      math.radians(rotor_deg), float(blur), math.tau], dtype=np.float64)
    lib.rs_csec_body(
        n_dots, kind.ctypes.data, a.ctypes.data, b.ctypes.data, xc.ctypes.data, yc.ctypes.data,
        width, height, pars8.ctypes.data, int(slots), int(poles), coast,
        sc[0].ctypes.data, sc[1].ctypes.data, sc[2].ctypes.data, sc[3].ctypes.data,
        sc[4].ctypes.data, sc[5].ctypes.data, sc[6].ctypes.data, sc[7].ctypes.data,
        sc[8].ctypes.data, sc[9].ctypes.data,
    )
    frame.dots = sc[7].tolist()
    frame.owner = sc[8].tolist()
    frame.alpha = sc[9].tolist()
    lit_cells = np.flatnonzero(sc[7].ravel()).tolist()
    t9 = sc[6]
    tally = frame.tally
    for cell_i in lit_cells:
        row, col = divmod(cell_i, width)
        vals = t9[cell_i].tolist()
        tally[row][col] = {cls: cnt for cls, cnt in enumerate(vals) if cnt}
    return True


def dial_arrays(width: int, height: int, aspect: float):
    """Build `dial._arrayed` 16x dict in C, or return `None`."""
    lib = library()
    if lib is None:
        return None
    cx, cy = width * 2 / 2.0 - 0.5, height * 4 / 2.0 - 0.5
    rim = min(width * 2, height * 4) / 2.0 - 7.0 - 4.0 - 1.0
    line = max(RIM_LINE, min(1.0, rim * RIM_LINE_SHARE))
    stretch = aspect / 4.0 * 2.0
    pars12 = np.array([cx, cy, rim, line, stretch, math.tau, math.degrees(1.0), math.radians(1.0),
                       math.radians(TICK_DEG), math.radians(6), math.radians(3), 0.0], dtype=np.float64)
    dcap = max(1, width * 2 * height * 4)
    scap = dcap * 16
    dot = np.empty(scap, dtype=np.int64)
    dx = np.empty(scap, dtype=np.float64)
    dy = np.empty(scap, dtype=np.float64)
    phi = np.empty(scap, dtype=np.float64)
    base = np.empty(scap, dtype=np.int64)
    needle = np.empty(scap, dtype=np.uint8)
    sweep = np.empty(scap, dtype=np.uint8)
    seg = np.empty(scap, dtype=np.int64)
    cell = np.empty(dcap, dtype=np.int64)
    didx = np.empty(dcap, dtype=np.int64)
    counts = np.zeros(2, dtype=np.int64)
    lib.rs_dial_arrays(
        int(width), int(height), pars12.ctypes.data,
        dot.ctypes.data, dx.ctypes.data, dy.ctypes.data, phi.ctypes.data,
        base.ctypes.data, needle.ctypes.data, sweep.ctypes.data, seg.ctypes.data,
        cell.ctypes.data, didx.ctypes.data, counts.ctypes.data,
    )
    nd, ns = int(counts[0]), int(counts[1])
    return {'dot': dot[:ns].copy(), 'dx': dx[:ns].copy(), 'dy': dy[:ns].copy(),
            'phi': phi[:ns].copy(), 'base': base[:ns].copy(),
            'needle': needle[:ns].view(bool).copy(), 'sweep': sweep[:ns].view(bool).copy(),
            'seg': seg[:ns].copy(), 'cell': cell[:nd].copy(), 'didx': didx[:nd].copy()}


def _lit_segments(subs, lit):
    """The class each of 24 graduations of a sub-dial lights by, a dial of `subs` after another, 6 where `lit` has none."""
    flat = []
    for which in range(max(2, len(subs))):
        on = lit[which] if which < len(lit) else None
        flat += [on[k] if on and k < len(on) else 6 for k in range(24)]
    return np.array(flat, dtype=np.int64)


def dial_frame(a, geom, span, needle, lit, glow, width: int, *, height: int):
    """Run `dial._raster_full` 16x L2 Braille resolve in C, or return `None`."""
    lib = library()
    if lib is None or width <= 0 or height <= 0:
        return None
    n_samples, n_dots, ncells = len(a['dot']), len(a['cell']), width * height
    from coaxial.draw import dial_face
    sc = _scratch('dial_f', (n_dots, height, width), lambda: (
        np.empty(max(1, n_dots), dtype=np.int32), np.empty(max(1, n_dots), dtype=np.int64),
        np.empty(ncells * 8, dtype=np.uint8), np.empty(ncells * 8, dtype=np.int64),
        np.empty((height, width), dtype=np.int64), np.empty((height, width), dtype=np.int64),
        np.empty((height, width), dtype=np.int32)))
    seg_lut = _lit_segments(geom.subs, lit) if geom.subs else None
    glow_c = None if glow is None else np.ascontiguousarray(glow, dtype=np.float64)
    if glow_c is not None and glow_c.size < dial_face.TRAIL_BINS:
        return None
    nc, ns_v = (needle[0], needle[1]) if needle is not None else (0.0, 0.0)
    lib.rs_dial_frame(
        n_samples, n_dots, ncells,
        a['dot'].ctypes.data, a['dx'].ctypes.data, a['dy'].ctypes.data, a['phi'].ctypes.data,
        a['base'].ctypes.data, a['needle'].view(np.uint8).ctypes.data,
        a['sweep'].view(np.uint8).ctypes.data, a['seg'].ctypes.data,
        a['cell'].ctypes.data, a['didx'].ctypes.data,
        int(needle is not None), float(nc), float(ns_v), float(geom.needle),
        int(span is not None), float(span or 0.0), dial_face.SWEEP_FADE, math.tau,
        at(glow_c), at(seg_lut),
        sc[0].ctypes.data, sc[1].ctypes.data, sc[2].ctypes.data, sc[3].ctypes.data,
        sc[4].ctypes.data, sc[5].ctypes.data, sc[6].ctypes.data,
    )
    return sc[4].tolist(), sc[5].tolist(), sc[6].tolist()


def stash_thermal_grid(rows, dot_temps):
    """Remember the latest per-dot `(2*down, 2*cells)` temperatures behind `thermalmap._grid`."""
    _draw_tls.grid_stash = (rows, np.ascontiguousarray(dot_temps, dtype=np.float64))


def thermal_dot_temps(grid):
    """Return stashed per-dot temperatures for `grid`, or bilinearly upsample `grid`."""
    stash = getattr(_draw_tls, 'grid_stash', None)
    if stash is not None and stash[0] is grid:
        return stash[1]
    from coaxial.draw import smooth
    return np.ascontiguousarray(smooth.dot_temps_from_grid(grid), dtype=np.float64)


def thermal_braille_rows(dot_temps, fmask, rim_cov, in_cov, labels, noise):
    """Run `thermalmap._braille_rows` 16x-FSAA kernel in C + `ansi.run_row`, or return `None`."""
    lib = library()
    if lib is None or dot_temps.size == 0:
        return None
    high, wide = dot_temps.shape
    down, cells = high // 2, wide // 2
    rows_n = down // 2
    if rows_n <= 0 or cells <= 0:
        return []
    temps_c = np.ascontiguousarray(dot_temps, dtype=np.float64)
    fmask_c = np.ascontiguousarray(fmask, dtype=np.uint8)
    rim_c = np.ascontiguousarray(rim_cov, dtype=np.uint8)
    in_c = np.ascontiguousarray(in_cov, dtype=np.uint8)
    if (fmask_c.size < down * 2 * cells * 2
            or rim_c.size < rows_n * cells * 8 or in_c.size < rows_n * cells * 8):
        return None
    c_const = _THERMAL_CONST[0]
    if c_const is None or c_const[0] is not noise:
        stops_c = np.array([s[0] for s in ansi.THERMAL_STOPS], dtype=np.float64)
        stops_rgb = np.array([ch for _t, rgb in ansi.THERMAL_STOPS for ch in rgb], dtype=np.int32)
        noise_c = np.asarray(noise, dtype=np.uint16, order='C')
        c_const = _THERMAL_CONST[0] = (noise, stops_c, stops_rgb, noise_c)
    out_codes = np.empty(rows_n * cells, dtype=np.int32)
    out_rgb = np.empty(rows_n * cells, dtype=np.int32)
    lib.rs_thermal_braille(
        down, cells, temps_c.ctypes.data, fmask_c.ctypes.data, rim_c.ctypes.data,
        in_c.ctypes.data, c_const[3].ctypes.data, c_const[1].ctypes.data,
        c_const[2].ctypes.data, len(c_const[1]), out_codes.ctypes.data, out_rgb.ctypes.data,
    )
    tones = [None if v < 0 else ((v >> 16) & 255, (v >> 8) & 255, v & 255) for v in out_rgb.tolist()]
    return _labelled(list(out_codes.view(f'=U{rows_n * cells}')[0]), tones, labels, rows_n, cells)


def _labelled(text, tones, labels, rows: int, cells: int):
    """The map's `rows` of `cells` characters and their tones as lines, its `labels` {(row, cell): character} over them."""
    from coaxial.draw import thermalmap
    for (r, c), ch in labels.items():
        if 0 <= r < rows and 0 <= c < cells:
            text[r * cells + c], tones[r * cells + c] = ch, thermalmap.MARK_INK
    return [ansi.run_row(text[r * cells:(r + 1) * cells], tones[r * cells:(r + 1) * cells]) for r in range(rows)]


def splat_lit(arrays, m, cam, centre, under_flag: int, layer_m: float):
    """Run `c_raster.splat_bins` + C11 `rs_lit_shade_win` matching `lit.splat`, or `None`."""
    lib = library()
    if lib is None:
        return None
    positions, normals, materials, uv = arrays
    bins = raster.splat_bins(positions, materials, m, cam, centre, under_flag, layer_m)
    if bins is None:
        return None
    depth, win = bins
    height, width = depth.shape
    c_lit = _lit_constants()
    nrm_c = np.ascontiguousarray(normals, dtype=np.float64).reshape(-1, 3)
    mat_c = np.ascontiguousarray(materials, dtype=np.uint32).ravel()
    uv_c = np.ascontiguousarray(uv, dtype=np.float64).reshape(-1, 2)
    n_pts = min(len(nrm_c), len(mat_c), len(uv_c))
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    rgb = np.empty((height, width, 4), dtype=np.uint8)
    lib.rs_lit_shade_win(
        height * width, n_pts, win.ctypes.data, nrm_c.ctypes.data, mat_c.ctypes.data, uv_c.ctypes.data,
        m9.ctypes.data, c_lit[0].ctypes.data, c_lit[1].ctypes.data, c_lit[2].ctypes.data,
        c_lit[3].ctypes.data, rgb.ctypes.data,
    )
    return depth, rgb


def _lit_constants():
    """lit's key, fill and half vectors and its palette as the C reads them, laid once."""
    c_lit = _LIT_CONST[0]
    if c_lit is None:
        from coaxial.graphics import lit as lit_mod
        _np, key3, fill3, half3, pal, *_ = lit_mod.const()
        c_lit = _LIT_CONST[0] = (
            np.ascontiguousarray(key3, dtype=np.float64),
            np.ascontiguousarray(fill3, dtype=np.float64),
            np.ascontiguousarray(half3, dtype=np.float64),
            np.ascontiguousarray(pal, dtype=np.float64).ravel(),
        )
    return c_lit


def lit_mesh_fsaa(positions, normals, uv, materials, index, m, cam, *, centre, under_flag: int,
                  layer_m: float, fsaa: bool = True):
    """Rasterize indexed lit mesh with 16x Super-RGSS FSAA in C, or return `None` without C."""
    lib = library()
    if lib is None:
        return None
    height, width = int(cam['height']), int(cam['width'])
    if height <= 0 or width <= 0:
        h0, w0 = max(0, height), max(0, width)
        return np.zeros((h0, w0), dtype=np.float64), np.zeros((h0, w0, 4), dtype=np.uint8)
    pos_c = np.ascontiguousarray(positions, dtype=np.float64).reshape(-1, 3)
    nrm_c = np.ascontiguousarray(normals, dtype=np.float64).reshape(-1, 3)
    uv_c = np.ascontiguousarray(uv, dtype=np.float64).reshape(-1, 2)
    mat_c = np.ascontiguousarray(materials, dtype=np.uint32).ravel()
    idx_c = np.ascontiguousarray(index, dtype=np.int32).reshape(-1, 3)
    n_verts = min(len(pos_c), len(nrm_c), len(uv_c), len(mat_c))
    n_tris = len(idx_c)
    ns = 16 if fsaa else 1
    nsub = max(1, height * width * ns)
    vcap = max(1, n_verts * 7)
    sc = getattr(_draw_tls, 'fsaa', None)
    if sc is None or len(sc[0]) < vcap or len(sc[1]) < nsub:
        vc = max(vcap, len(sc[0]) if sc is not None else 0)
        nc = max(nsub, len(sc[1]) if sc is not None else 0)
        sc = (
            np.empty(vc, dtype=np.float64),
            np.empty(nc, dtype=np.float32),
            np.empty(nc, dtype=np.float32),
            np.empty(nc, dtype=np.int32),
            np.empty(nc * 2, dtype=np.float32),
        )
        _draw_tls.fsaa = sc
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    c3 = np.ascontiguousarray(centre, dtype=np.float64).ravel()
    cam7 = np.array([float(cam['distance']), float(cam['scale']), float(cam['cx']),
                     float(cam['cy']), float(cam.get('aspect', 0.5)), float(layer_m), 0.0],
                    dtype=np.float64)
    c_lit = _lit_constants()
    out_d = np.empty((height, width), dtype=np.float64)
    out_c = np.empty((height, width, 4), dtype=np.uint8)
    lib.rs_lit_mesh_fsaa(
        n_verts, pos_c.ctypes.data, nrm_c.ctypes.data, uv_c.ctypes.data, mat_c.ctypes.data,
        n_tris, idx_c.ctypes.data, m9.ctypes.data, c3.ctypes.data, cam7.ctypes.data,
        int(under_flag), width, height, int(bool(fsaa)),
        c_lit[0].ctypes.data, c_lit[1].ctypes.data, c_lit[2].ctypes.data, c_lit[3].ctypes.data,
        sc[0].ctypes.data, sc[1].ctypes.data, sc[2].ctypes.data, sc[3].ctypes.data,
        sc[4].ctypes.data, out_d.ctypes.data, out_c.ctypes.data,
    )
    return out_d, out_c
