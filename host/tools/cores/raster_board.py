"""SIMD C11 board 3D shadow, shading, glow/halftone/rim, silhouette, and ground (`raster_board.c`)."""
import ctypes
import functools
import threading

import numpy as np

from tools.cores import raster
from tools.cores.raster import at

_BOARD_TLS = threading.local()
_ART_CAP = 16


def _art_cache() -> dict:
    cache = getattr(_BOARD_TLS, 'art', None)
    if cache is None:
        cache = _BOARD_TLS.art = {}
    return cache


def _packed_cache() -> dict:
    cache = getattr(_BOARD_TLS, 'packed', None)
    if cache is None:
        cache = _BOARD_TLS.packed = {}
    return cache


@functools.lru_cache(maxsize=1)
def library():
    """Bind `raster_board.c` symbols on the shared `raster` library."""
    lib = raster.ensure()
    if lib is None:
        return None
    i32, f64, vp = ctypes.c_int, ctypes.c_double, ctypes.c_void_p
    lib.rs_shadow_cast.argtypes = [i32, vp, i32, vp, vp, vp, vp, vp, i32, f64, vp, vp, vp, vp]
    lib.rs_shadow_cast.restype = None
    lib.rs_raster_folded.argtypes = [
        i32, vp, i32, vp, vp, vp, f64, f64, f64, f64, f64, f64, f64, f64, f64,
        i32, i32, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_raster_folded.restype = None
    lib.rs_shade.argtypes = [
        i32, i32, vp, vp, vp, vp, vp, vp, vp, i32, i32, vp, i32, f64, vp, vp, vp, vp, vp,
    ]
    lib.rs_shade.restype = None
    lib.rs_paint_glow.argtypes = [
        i32, i32, vp, vp, vp, vp, vp, vp, i32, i32, vp, vp, vp, vp, vp, i32, vp, vp, vp,
    ]
    lib.rs_paint_glow.restype = None
    lib.rs_paint_dots_rim.argtypes = [
        i32, i32, vp, vp, vp, i32, f64, f64, vp, vp, vp, i32, vp, vp,
    ]
    lib.rs_paint_dots_rim.restype = None
    lib.rs_edge.argtypes = [i32, i32, vp, vp, i32, vp, vp, i32, vp, vp, vp, vp]
    lib.rs_edge.restype = None
    lib.rs_ground_shaded.argtypes = [
        i32, vp, vp, vp, vp, vp, vp, i32, i32, i32, f64, f64,
        vp, i32, vp, vp, vp, vp, vp, vp, vp, vp, vp,
    ]
    lib.rs_ground_shaded.restype = i32
    lib.rs_ground_step.argtypes = [
        i32, f64, vp, i32, vp, vp, vp, f64, f64, f64,
        i32, vp, vp, vp, vp, vp, vp, vp, vp, i32, vp,
    ]
    lib.rs_ground_step.restype = None
    return lib


def shadow_cast(solid, m, right, up, light, size: int, extent: float):
    """Orthographic `shadow.cast` depth buffer in C, or `None` without C."""
    lib = library()
    if lib is None:
        return None
    pos_c, idx_c, _nrm, la, lb, lc = raster.solid_arrays(solid)
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    r3 = np.ascontiguousarray(right, dtype=np.float64).ravel()
    u3 = np.ascontiguousarray(up, dtype=np.float64).ravel()
    l3 = np.ascontiguousarray(light, dtype=np.float64).ravel()
    if len(m9) < 9 or min(len(r3), len(u3), len(l3)) < 3 or size < 0:     # a side under 0: a map left unwritten
        return None
    sbuf = np.empty(size * size, dtype=np.float64)
    lib.rs_shadow_cast(len(pos_c) // 3, pos_c.ctypes.data, len(idx_c) // 3, idx_c.ctypes.data,
                       m9.ctypes.data, r3.ctypes.data, u3.ctypes.data, l3.ctypes.data,
                       int(size), float(extent), la.ctypes.data, lb.ctypes.data, lc.ctypes.data,
                       sbuf.ctypes.data)
    return sbuf


def raster_folded(solid, m, fine_cam, width: int, height: int, beam, sun_min: float):
    """Fused fine triangle raster + 2x4 cell fold returning NumPy/bytes buffers, or `None`."""
    lib = library()
    if lib is None:
        return None
    pos_c, idx_c, nrm_c, sx, sy, ooz = raster.solid_arrays(solid)
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    fine_w, fine_h = width * 2, height * 4      # a cell's 2 x 4 dots, each side and their count an `int` in its C
    if len(m9) < 9 or min(fine_w, fine_h) < 0 or max(fine_w, fine_h, fine_w * fine_h) > raster.CELLS_MAX:
        return None
    key = (width, height)
    fine_hit = getattr(_BOARD_TLS, 'fine', None)
    if fine_hit is None or fine_hit[0] != key:
        npix = (width * 2) * (height * 4)
        fine_hit = (
            key,
            np.empty(npix, dtype=np.float64),
            np.empty(npix, dtype=np.uint8),
            np.empty(npix, dtype=np.uint8),
        )
        _BOARD_TLS.fine = fine_hit
    fine_bufs = fine_hit[1:]
    ncells = width * height
    out_d = np.empty(ncells, dtype=np.float64)
    out_t = np.empty(ncells, dtype=np.uint8)
    out_s = np.empty(ncells, dtype=np.uint8)
    out_cov = np.empty(ncells, dtype=np.float64)
    out_r = np.empty(ncells, dtype=np.uint8)
    lx, ly, lz = beam if beam else (0.0, 0.0, 1.0)
    lib.rs_raster_folded(
        len(pos_c) // 3, pos_c.ctypes.data, min(len(idx_c), len(nrm_c)) // 3, idx_c.ctypes.data,
        nrm_c.ctypes.data, m9.ctypes.data,
        float(fine_cam['distance']), float(fine_cam['scale']), float(fine_cam['cx']),
        float(fine_cam['cy']), float(fine_cam.get('aspect', 0.5)),
        float(lx), float(ly), float(lz), float(sun_min), width, height,
        sx.ctypes.data, sy.ctypes.data, ooz.ctypes.data,
        fine_bufs[0].ctypes.data, fine_bufs[1].ctypes.data, fine_bufs[2].ctypes.data,
        out_d.ctypes.data, out_t.ctypes.data, out_s.ctypes.data,
        out_cov.ctypes.data, out_r.ctypes.data,
    )
    return out_d, out_t, out_s, out_cov, out_r


def _art_held(art):
    """(the art's ink as the C reads it, its width, its height), kept a thread by its list: (None, 0, 0) where it has no
    cell, None where its ink is short of its cells."""
    _rows, width, height, dense = art
    if width <= 0 or height <= 0:
        return None, 0, 0
    kept = _art_cache()
    hit = kept.get(id(dense))
    if hit is None or hit[0] is not dense:
        while len(kept) >= _ART_CAP:
            del kept[next(iter(kept))]
        hit = kept[id(dense)] = (dense, np.ascontiguousarray(dense, dtype=np.int32))
    width, height = int(width), int(height)
    return None if hit[1].size < width * height else (hit[1], width, height)


def _shadow_held(shadow):
    """(the shadow's map, its side, its extent, its right, up and beam in a row) as the C reads them, None where one is
    short."""
    sbuf, side, extent, right, up, beam = shadow
    sbuf_c = np.ascontiguousarray(sbuf, dtype=np.float64)
    vecs = np.array([*right, *up, *beam], dtype=np.float64)
    return None if vecs.size < 9 or sbuf_c.size < int(side) * int(side) else (sbuf_c, side, extent, vecs)


def shade_arrays(depth_c, top_c, sun_c, cam, m, pivot: float, slope: float, *, floor_v: float,
                 art, shadow, shadow_step: float, bias: float, planes, tone_depth: float = 0.0):
    """Compute `(classes_bytes, levels_arr, bare_arr, seed_arr)` in C matching `engine.shade`."""
    lib = library()
    if lib is None:
        return None
    width, height = int(cam['width']), int(cam['height'])
    ncells = width * height
    m9 = np.ascontiguousarray(m, dtype=np.float64).ravel()
    planes_of = ((depth_c, np.float64), (top_c, np.uint8), (sun_c, np.uint8))
    d_c, t_c, s_c = (np.ascontiguousarray(a, dtype=kind) for a, kind in planes_of)
    if len(m9) < 9 or min(d_c.size, t_c.size, s_c.size) < ncells:
        return None
    cam5 = np.array([cam['distance'], cam['scale'], cam['cx'], cam['cy'], cam.get('reach', 1.0)],
                    dtype=np.float64)
    plane = float(planes[0]) if planes is not None else 0.0
    pars7 = np.array([pivot, slope, floor_v, shadow_step, bias, plane, tone_depth],
                     dtype=np.float64)
    arts = _art_held(art) if art and m9[8] >= 0.0 else (None, 0, 0)
    cast = _shadow_held(shadow) if shadow else (None, 0, 1.0, None)
    if arts is None or cast is None:
        return None
    (ink, art_w, art_h), (sbuf_c, s_n, s_ext, s_vecs) = arts, cast
    out_cls = np.empty(ncells, dtype=np.uint8)
    levels = np.zeros(ncells, dtype=np.float64)
    bare = np.zeros(ncells, dtype=np.float64)
    seed = np.zeros(ncells, dtype=np.float64)
    lib.rs_shade(
        width, height, d_c.ctypes.data, t_c.ctypes.data, s_c.ctypes.data,
        m9.ctypes.data, cam5.ctypes.data, pars7.ctypes.data,
        at(ink), art_w, art_h, at(sbuf_c), int(s_n), float(s_ext), at(s_vecs),
        out_cls.ctypes.data, levels.ctypes.data, bare.ctypes.data, seed.ctypes.data,
    )
    return bytearray(out_cls.tobytes()), levels, bare, seed


def _rig_arrays(rig):
    """(whether the rig `rig` lights by its key, its key, lamp and distance in a row, its columns', its rows') as the C
    reads them."""
    key, lamp, colf, rowf, distance, _scale = rig
    has_key = int(key is not None and lamp is not None and colf is not None
                  and rowf is not None and distance is not None)
    rig6 = np.array([*(key or (0.0, 0.0)), *(lamp or (0.0, 0.0, 0.0)), distance or 0.0],
                    dtype=np.float64)
    return (has_key, rig6, np.ascontiguousarray(colf if has_key else [0.0], dtype=np.float64),
            np.ascontiguousarray(rowf if has_key else [0.0], dtype=np.float64))


def paint_glow_dots_rim(width: int, height: int, cls_u8, reached_u8, buf_f, cov_f, levels_f,
                        *, bare_f, seed_f, colour: bool, rig, tables, expose_fn, face_dict, persist,
                        glyph, tone):
    """Run `_glow` + `_expose` + `_dots` + `_rim` in C, returning `heat` (or `None` in mono)."""
    lib = library()
    if lib is None:
        return False, None
    has_key, rig6, colf_c, rowf_c = _rig_arrays(rig)
    heat = np.zeros(width * height, dtype=np.float64) if colour else None
    rungs_c = np.ascontiguousarray(tables['rung'], dtype=np.int64)
    rgb_c = np.ascontiguousarray(tables['rgb'], dtype=np.int64)
    lib.rs_paint_glow(
        width, height, cls_u8.ctypes.data, at(levels_f), at(bare_f), at(seed_f),
        cov_f.ctypes.data, buf_f.ctypes.data, int(bool(colour)), has_key,
        rig6.ctypes.data, colf_c.ctypes.data, rowf_c.ctypes.data,
        rungs_c.ctypes.data, rgb_c.ctypes.data, len(rgb_c),
        glyph.ctypes.data, tone.ctypes.data, at(heat),
    )
    lo, hi = expose_fn(heat, face_dict, persist) if colour else (0.0, 1.0)
    noise_c = np.ascontiguousarray(tables['noise'], dtype=np.int64)
    rim_c = np.ascontiguousarray(tables['rim'], dtype=np.int64)
    lib.rs_paint_dots_rim(
        width, height, cls_u8.ctypes.data, reached_u8.ctypes.data, at(heat), int(bool(colour)), float(lo), float(hi),
        noise_c.ctypes.data, rim_c.ctypes.data, rgb_c.ctypes.data, len(rgb_c),
        glyph.ctypes.data, tone.ctypes.data,
    )
    return True, heat


def paint_edge(width: int, height: int, reached_u8, heat, colour: bool, edge_tbl, glow_rgb,
               *, glyph, tone) -> bool:
    """Run `strokes.edge` flood-fill and silhouette rim in C."""
    lib = library()
    if lib is None or width * height > raster.CELLS_MAX:
        return False
    ncells = width * height
    edge_hit = getattr(_BOARD_TLS, 'edge', None)
    if edge_hit is None or edge_hit[0] < ncells:
        edge_hit = (ncells, np.empty(ncells, dtype=np.int32), np.empty(ncells, dtype=np.int32))
        _BOARD_TLS.edge = edge_hit
    scratch = edge_hit[1:]
    et_c = np.ascontiguousarray(edge_tbl, dtype=np.int64)
    rgb_c = np.ascontiguousarray(glow_rgb, dtype=np.int64)
    heat_c = None if heat is None else np.ascontiguousarray(heat, dtype=np.float64)
    lib.rs_edge(
        width, height, reached_u8.ctypes.data, 0 if heat_c is None else heat_c.ctypes.data,
        int(bool(colour)), et_c.ctypes.data, rgb_c.ctypes.data, len(rgb_c),
        scratch[0].ctypes.data, scratch[1].ctypes.data, glyph.ctypes.data, tone.ctypes.data,
    )
    return True


def packed_runs(runs, key=None, cap: int = 192):
    """Pre-flatten `ground.runs` polylines for `ground_shaded`, cached by `key`."""
    p_cache = _packed_cache()
    if key is not None and key in p_cache:
        return p_cache[key]
    kept = [r for r in runs if len(r[1]) > 1]
    if not kept:
        return None
    labels: dict = {}
    ids = np.array([labels.setdefault(line, len(labels)) for line, _p, _f in kept], np.int32)
    fades = np.array([fade for _l, _p, fade in kept], np.float64)
    lengths = np.array([len(pts) for _l, pts, _f in kept], np.int32)
    p = np.array([pt for _l, pts, _f in kept for pt in pts], np.float64)
    start = np.ones(len(p), dtype=bool)
    start[np.cumsum(lengths) - 1] = False
    seg_s = np.flatnonzero(start).astype(np.int32)
    run_of = np.repeat(np.arange(len(kept), dtype=np.int32), lengths - 1)
    out = (p[:, 0], p[:, 1], p[:, 2], seg_s, ids[run_of], fades[run_of],
           len(labels), labels.get('horizon', -1))
    if key is None:
        return out
    if len(p_cache) >= cap:
        p_cache.clear()
    p_cache[key] = out
    return out


def ground_runs_shaded(runs, key, cap: int, width: int, height: int, near_depth: float,
                       reach: float, *, roll=None):
    """Run `packed_runs` + optional `roll` + `ground_shaded` in C, or return `None`."""
    pk = packed_runs(runs, key, cap)
    if pk is None:
        return None
    fx, fy = roll(pk[0], pk[1]) if roll is not None else (pk[0], pk[1])
    return ground_shaded(fx, fy, pk[2], pk[3], pk[4], pk[5], pk[6], horizon_id=pk[7],
                         width=width, height=height, near_depth=near_depth, reach=reach)


def _fan_held(static):
    """(static, the sky's heights, the fan's points, where each run starts, its line, the next line's number), laid once
    a `static` and kept a thread."""
    kept = _art_cache()
    hit = kept.get(('fan', id(static)))
    if hit is None or hit[0] is not static:
        while len(kept) >= _ART_CAP:
            del kept[next(iter(kept))]
        sky_y = np.array([pt[1] for pt in static['horizon']], dtype=np.float64)
        fan = static['fan']
        pts = np.array([pt for _k, run in fan for pt in run], dtype=np.float64).reshape(-1, 4)
        lens = [len(run) for _k, run in fan]
        starts = np.array([0] + list(np.cumsum(lens)), dtype=np.int32)
        lids_map: dict = {}
        lids = np.array([lids_map.setdefault(k, 1 + len(lids_map)) for k, _r in fan], np.int32)
        hit = kept[('fan', id(static))] = (static, sky_y, pts, starts, lids, 1 + len(lids_map))
    return hit


def _rungs_seen(r_list, hrow, base_lid):
    """([each rung's ends, its nearness and its fade], [its line]) of those of `r_list` in view under the horizon's row
    `hrow`, the lines numbered from `base_lid`."""
    rungs, lids = [], []
    for k, (yc, wc, x0, y0, _w0, x1, y1, _w1) in enumerate(r_list):
        if wc <= 0.0 or wc > 2.0 or yc < hrow:
            continue
        beyond = r_list[k + 1][0] if k + 1 < len(r_list) else hrow
        fade = min(1.0, max(0.0, (yc - beyond) / 1.5))
        if fade >= 0.1:
            rungs.append((x0, y0, x1, y1, 1.0 / wc, fade))
            lids.append(base_lid + len(lids))
    return rungs, lids


def _step_packed(lib, static, r_list, width, height, step):
    """The floor's polylines at the scroll step `step` as `packed_runs` lays them, None where they are past the C's."""
    from coaxial.graphics import ground, ground_fan
    _, sky_y, fan_pts, fan_starts, fan_lids, base_lid = _fan_held(static)
    r6, r_lids = _rungs_seen(r_list, static['hrow'], base_lid)
    n_labels = base_lid + len(r_lids)
    if n_labels > 63:
        return None
    rung6 = np.array(r6, dtype=np.float64) if r6 else np.zeros((0, 6), dtype=np.float64)
    rl_c = np.array(r_lids, dtype=np.int32)
    max_pts = (width + 1) + len(fan_pts) * 16 + len(r_lids) * (width + 2) + 64
    fx_b = np.empty(max_pts, dtype=np.float64)
    fy_b = np.empty(max_pts, dtype=np.float64)
    fd_b = np.empty(max_pts, dtype=np.float64)
    ss_b = np.empty(max_pts, dtype=np.int32)
    sl_b = np.empty(max_pts, dtype=np.int32)
    sf_b = np.empty(max_pts, dtype=np.float64)
    cnts = np.zeros(2, dtype=np.int32)
    south = float(static['south'])
    lib.rs_ground_step(
        int(width), float(static['far_depth']), sky_y.ctypes.data,
        len(fan_lids), fan_pts.ctypes.data, fan_starts.ctypes.data, fan_lids.ctypes.data,
        south, step / ground.RUNG_STEPS, south + ground.DASHED * ground_fan.RUNG_SPACING,
        len(r_lids), rung6.ctypes.data, rl_c.ctypes.data,
        fx_b.ctypes.data, fy_b.ctypes.data, fd_b.ctypes.data,
        ss_b.ctypes.data, sl_b.ctypes.data, sf_b.ctypes.data, max_pts, cnts.ctypes.data,
    )
    np_cnt, ns_cnt = int(cnts[0]), int(cnts[1])
    if np_cnt < 0 or ns_cnt <= 0:
        return None
    return (fx_b[:np_cnt].copy(), fy_b[:np_cnt].copy(), fd_b[:np_cnt].copy(),
            ss_b[:ns_cnt].copy(), sl_b[:ns_cnt].copy(), sf_b[:ns_cnt].copy(), n_labels, 0)


def ground_step_shaded(static, r_list, width: int, height: int, step: int, cap: int, roll=None):
    """Build `ground.runs` + `packed_runs` in C (`rs_ground_step`) and shade, or return `None`."""
    lib = library()
    if lib is None:
        return None
    p_cache = _packed_cache()
    key = ('step', id(static), width, height, step)
    pk_hit = p_cache.get(key)
    was = pk_hit[1] if pk_hit is not None and pk_hit[0] is static else None
    pk, kept = was if was is not None else _step_packed(lib, static, r_list, width, height, step), was is not None
    if pk is None:
        return None
    if not kept and len(p_cache) >= cap:
        p_cache.clear()
    if not kept:
        p_cache[key] = (static, pk)
    near_d = float(static['near_depth'])
    fx, fy = roll(pk[0], pk[1]) if roll is not None else (pk[0], pk[1])
    return ground_shaded(fx, fy, pk[2], pk[3], pk[4], pk[5], pk[6], horizon_id=pk[7],
                         width=width, height=height, near_depth=near_d, reach=max(1e-9, float(static['far_depth']) - near_d))


def ground_shaded(fx, fy, fd, seg_s, seg_line, seg_fade, n_labels: int, *, horizon_id: int,
                  width: int, height: int, near_depth: float, reach: float):
    """Compute `(cells, masks, greys)` for `ground.runs_laid` + `ground.shaded` in C, or `None`."""
    lib = library()
    if lib is None or n_labels > 64 or width * height > raster.CELLS_MAX:
        return None
    fx_c = np.ascontiguousarray(fx, dtype=np.float64)
    fy_c = np.ascontiguousarray(fy, dtype=np.float64)
    fd_c = np.ascontiguousarray(fd, dtype=np.float64)
    s_c = np.ascontiguousarray(seg_s, dtype=np.int32)
    l_c = np.ascontiguousarray(seg_line, dtype=np.int32)
    f_c = np.ascontiguousarray(seg_fade, dtype=np.float64)
    last = int(s_c.max()) if s_c.size else -1
    if (last >= 0 and last + 1 >= min(fx_c.size, fy_c.size, fd_c.size)) or min(l_c.size, f_c.size) < s_c.size:
        return None
    ncells = width * height
    ts_cap = 2 * width + 4 * height + 16
    key = (ncells, ts_cap)
    gnd_hit = getattr(_BOARD_TLS, 'gnd', None)
    if gnd_hit is None or gnd_hit[0] != key:
        gnd_hit = (
            key,
            np.empty(ts_cap, dtype=np.float64),
            np.empty(ncells, dtype=np.int32),
            np.empty(ncells, dtype=np.uint64),
            np.empty(ncells, dtype=np.int64),
            np.empty(ncells, dtype=np.int64),
            np.empty(ncells, dtype=np.int64),
            np.empty(ncells, dtype=np.float64),
            np.empty(ncells, dtype=np.float64),
            np.empty(ncells, dtype=np.int32),
            np.empty(ncells, dtype=np.uint8),
        )
        _BOARD_TLS.gnd = gnd_hit
    sc = gnd_hit[1:]
    m = lib.rs_ground_shaded(
        len(s_c), fx_c.ctypes.data, fy_c.ctypes.data, fd_c.ctypes.data,
        s_c.ctypes.data, l_c.ctypes.data, f_c.ctypes.data,
        int(horizon_id), width, height, float(near_depth), float(reach),
        sc[0].ctypes.data, ts_cap, sc[1].ctypes.data, sc[2].ctypes.data,
        sc[3].ctypes.data, sc[4].ctypes.data, sc[5].ctypes.data,
        sc[6].ctypes.data, sc[7].ctypes.data, sc[8].ctypes.data, sc[9].ctypes.data,
    )
    return sc[3][:m].copy(), sc[4][:m].copy(), sc[5][:m].copy()
