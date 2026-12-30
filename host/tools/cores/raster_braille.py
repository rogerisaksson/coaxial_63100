"""SIMD C11 Braille prop-composite, run-length encoder, and swept-rotor bindings (`raster.c`)."""
import ctypes
import threading

import numpy as np

from tools.cores import raster

#: How a prop's dots are laid (`coaxial.graphics.lit`'s): owning their cells, tinting them by how much they cover, mixed
#: under the mesh by their share of a cell.
ALONE, TINT, BLEND = 2, 3, 4

_tls = threading.local()
_BRAILLE_LOCK = threading.Lock()
_BRAILLE_LIB: list = [None]
#: A prop's weight in a cell it shares with the mesh, over the mesh's own ink: the least, what its share of the cell's
#: dots adds, the most; and, tinting a drawn cell, how much over its share it weighs.
OVER_LEAST, OVER_SHARE, OVER_MOST, TINT_GAIN = 0.35, 0.55, 0.88, 1.6


def library():
    """Bind Braille prop/run and swept-rotor symbols on the shared `raster` C library."""
    got = _BRAILLE_LIB[0]
    if got is not None:
        return got
    lib = raster.ready()
    if lib is None:
        return None
    with _BRAILLE_LOCK:
        if _BRAILLE_LIB[0] is not None:
            return _BRAILLE_LIB[0]
        i32, i64, u64, f64, vp = ctypes.c_int, ctypes.c_int64, ctypes.c_uint64, ctypes.c_double, ctypes.c_void_p
        lib.rs_braille_prop.argtypes = [vp, vp, i32, i32, vp, vp, vp, i32, i32]
        lib.rs_braille_prop.restype = None
        lib.rs_braille_runs.argtypes = [vp, vp, i32, i32, i32, i32, vp, vp, vp, vp, vp, vp, vp, vp]
        lib.rs_braille_runs.restype = i64
        lib.rs_braille_stamp_ov.argtypes = [vp, vp, i32, i32, i32, vp, vp, vp]
        lib.rs_braille_stamp_ov.restype = i32
        lib.rs_crt_mark_row.argtypes = [vp, vp, i32, vp]
        lib.rs_crt_mark_row.restype = None
        lib.rs_crt_clear_grid.argtypes = [vp, i32, i32, vp]
        lib.rs_crt_clear_grid.restype = None
        lib.rs_crt_field.argtypes = [vp, i32, i32, u64, f64, f64, f64, f64, f64, f64, f64, vp, vp, vp, vp, i32]
        lib.rs_crt_field.restype = i32
        lib.rs_rim_dots.argtypes = [vp, vp, i32, i32, i32, vp]
        lib.rs_rim_dots.restype = None
        lib.rs_swept_rings.argtypes = [
            i32, i32, vp, vp, vp, vp, vp, vp,
            f64, f64, f64, f64, f64, f64, i32, i32, vp,
        ]
        lib.rs_swept_rings.restype = None
        _BRAILLE_LIB[0] = lib
        return lib


def _prop_over(dots, height, width, mode, no_hit, p, ink):
    """A prop's dots over the ink, or where nothing else is hit."""
    u = np.ascontiguousarray(dots, np.bool_).view(np.uint16).reshape(height, 4, width)
    on = (u[:, 0] | u[:, 1] | u[:, 2] | u[:, 3]) != 0
    if not mode:
        on &= no_hit
    if on.any():
        ink[on] = p[on] if p.ndim == 3 else p


def _prop_blended(dots, mode, no_hit, cells, ink, p):
    """A prop's dots blended into the ink by how many of them the cell shows."""
    height, width = no_hit.shape
    u8 = np.ascontiguousarray(dots, np.bool_).view(np.uint8).reshape(height, 4, width, 2)
    pn = (u8[:, 0] + u8[:, 1] + u8[:, 2] + u8[:, 3]).sum(2)
    nz = (pn > 0) & no_hit if mode == BLEND else pn > 0
    if not nz.any():
        return
    pop = getattr(_tls, 'pop', None)
    if pop is None:
        pop = _tls.pop = np.array([bin(i).count('1') for i in range(256)], np.uint8)
    sh = pn[nz] / np.maximum(pop[cells[nz]], 1)
    w = (np.where(ink[nz].max(-1) > 1, np.clip(OVER_LEAST + OVER_SHARE * sh, 0, OVER_MOST), 1)
         if mode == BLEND else np.where(no_hit[nz], 1, np.minimum(1, sh * TINT_GAIN)))
    ink[nz] += w[:, None] * ((p[nz] if p.ndim == 3 else p) - ink[nz])


def _prop_tinted(dots, height, width, no_hit, ink, p):
    """A prop's share of a cell's dots tinting the ink where nothing is hit."""
    sh = dots.reshape(height, 4, width, 2).sum((1, 3)) / 8.0
    nz = (sh > 0) & ~no_hit
    if nz.any():
        ink[nz] += sh[nz, None] * ((p[nz] if p.ndim == 3 else p) - ink[nz])


def prop_fallback(dots, prop_ink, mode: int, cells, hits, ink, width: int, *, height: int):
    """Pure-NumPy fallback for `braille_prop` (and TINT's float blend)."""
    p = np.asarray(prop_ink, float)
    no_hit = hits == 0
    if mode == TINT:
        _prop_tinted(dots, height, width, no_hit, ink, p)
    elif mode and mode != ALONE:
        _prop_blended(dots, mode, no_hit, cells, ink, p)
    else:
        _prop_over(dots, height, width, mode, no_hit, p, ink)


def runs_fallback(cells, ink, ink_step: int, width: int, height: int, overlay):
    """Pure-NumPy fallback for `braille_runs` -> `(row_off, r_at, r_end, r_key)`."""
    qi = (ink.astype(int) // ink_step) * ink_step
    key = np.where(cells > 0, (qi[..., 0] << 16) | (qi[..., 1] << 8) | qi[..., 2], -1)
    for (r, c), (_ch, pk) in (overlay or {}).items():
        key[r, c] = pk
    carried = np.take_along_axis(key, np.maximum.accumulate(np.where(key >= 0, np.arange(width), 0), 1), 1)
    key = np.where((key < 0) & (carried >= 0), carried & 0xFFFFFF, carried)
    rs, cs = np.nonzero(key[:, 1:] != key[:, :-1])
    cuts = [[] for _ in range(height)]
    for r, c in zip(rs.tolist(), (cs + 1).tolist()):
        cuts[r].append(c)
    ok_rows = (key.max(1) >= 0).tolist()
    row_off, r_at, r_end, r_key = [0], [], [], []
    for r, (ends, ok) in enumerate(zip(cuts, ok_rows)):
        if ok:
            at = 0
            for end in (*ends, width):
                r_at.append(at)
                r_end.append(end)
                r_key.append(int(key[r, at]))
                at = end
        row_off.append(len(r_at))
    return row_off, r_at, r_end, r_key


def _prop_arrays(dots, prop_ink, cells, hits, n: int):
    """(a prop's dots, its ink, the cells' dots, their hits) of `n` cells as the C reads them, None where one is short."""
    d_c = (dots.view(np.uint8) if getattr(dots, 'dtype', None) == np.bool_ and dots.flags.c_contiguous
           else np.ascontiguousarray(dots, np.uint8))
    p_c = np.ascontiguousarray(prop_ink, np.float64)
    c_c, h_c = np.ascontiguousarray(cells, np.uint8), np.ascontiguousarray(hits, np.uint8)
    short = d_c.size < n * 8 or c_c.size < n or h_c.size < n or p_c.size < (n * 3 if p_c.ndim == 3 else 3)
    return None if short else (d_c, p_c, c_c, h_c)


def braille_prop(dots, prop_ink, mode: int, cells, hits, ink, width: int, *, height: int) -> bool:
    """Composite one bool `lit.braille` prop layer into `ink` in C (TINT uses float NumPy)."""
    if mode == TINT or width <= 0 or height <= 0:
        return False
    if not (isinstance(ink, np.ndarray) and ink.dtype == np.float64 and ink.flags.c_contiguous
            and ink.size >= width * height * 3):
        return False
    lib = library()
    if lib is None:
        return False
    laid = _prop_arrays(dots, prop_ink, cells, hits, width * height)
    if laid is None:
        return False
    d_c, p_c, c_c, h_c = laid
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
                np.empty(n, np.int32), np.empty(n, np.int32), np.empty(n, np.int64),
                np.empty((height, width), np.uint32))
        _tls.run_bufs = bufs
    return bufs[1:]


_QUICK_OV: list = [None]


def _quick_unpack():
    fn = _QUICK_OV[0]
    if fn is not None:
        return fn or None
    from tools.cores import quick
    if not quick.current() and raster.deferring():
        return None
    mod = quick.module()
    fn = getattr(mod, 'unpack_overlay', None) if mod is not None else None
    _QUICK_OV[0] = fn if fn is not None else False
    return fn


def unpack_overlay(overlay):
    """Unpack `{(r, c): (ch, pk)}` once into contiguous TLS arrays `(n, ov_r, ov_c, ov_ch, ov_k)`."""
    if not overlay:
        return 0, None, None, None, None
    n = len(overlay)
    cap = getattr(_tls, 'ov_cap', 0)
    if n > cap:
        cap = max(n, 2048)
        _tls.ov_cap = cap
        _tls.ov_r = np.empty(cap, np.int32)
        _tls.ov_c = np.empty(cap, np.int32)
        _tls.ov_ch = np.empty(cap, np.uint32)
        _tls.ov_k = np.empty(cap, np.int64)
    ov_r, ov_c, ov_ch, ov_k = _tls.ov_r, _tls.ov_c, _tls.ov_ch, _tls.ov_k
    c_fn = _quick_unpack()
    if c_fn is not None:
        got = c_fn(overlay, ov_r, ov_c, ov_ch, ov_k)
    if c_fn is not None and got == n:
        return n, ov_r, ov_c, ov_ch, ov_k
    rs, cs, chs, ks = [], [], [], []
    for (r, c), (ch, pk) in overlay.items():
        rs.append(r)
        cs.append(c)
        chs.append(ord(ch) if isinstance(ch, str) else ch)
        ks.append(pk)
    ov_r[:n], ov_c[:n], ov_ch[:n], ov_k[:n] = rs, cs, chs, ks
    return n, ov_r, ov_c, ov_ch, ov_k


def braille_stamp_ov(cells, width: int, height: int, packed_ov=None):
    """C11 SIMD Braille UTF-32 map + overlay stamp -> `(raw_u32_bytes, single_bool)`, or `None`."""
    if width <= 0 or height <= 0:
        return None
    lib = library()
    if lib is None:
        return None
    c_c = np.ascontiguousarray(cells, np.uint8)
    if c_c.size < width * height:
        return None
    raw = _run_bufs(width, height)[5]
    if packed_ov is not None and packed_ov[0] > 0:
        n_ov, ov_r, ov_c, ov_ch, _ov_k = packed_ov
        single = int(lib.rs_braille_stamp_ov(c_c.ctypes.data, raw.ctypes.data, int(width), int(height),
                                             int(n_ov), ov_r.ctypes.data, ov_c.ctypes.data, ov_ch.ctypes.data))
    else:
        single = int(lib.rs_braille_stamp_ov(c_c.ctypes.data, raw.ctypes.data, int(width), int(height), 0, 0, 0, 0))
    return raw.tobytes(), bool(single)


def braille_runs(cells, ink, ink_step: int, width: int, height: int, overlay=None, packed_ov=None):
    """Fused C11 Braille colour-key pack, carry, and SoA run encoder -> `(row_off, at, end, key)`."""
    if width <= 0 or height <= 0:
        return None
    lib = library()
    if lib is None:
        return None
    c_c, i_c = np.ascontiguousarray(cells, np.uint8), np.ascontiguousarray(ink, np.float64)
    if c_c.size < width * height or i_c.size < width * height * 3:
        return None
    key_buf, row_off, r_at, r_end, r_key, _raw = _run_bufs(width, height)
    if packed_ov is None and overlay:
        packed_ov = unpack_overlay(overlay)
    if packed_ov is not None and packed_ov[0] > 0:
        n_ov, ov_r, ov_c, _ov_ch, ov_k = packed_ov
        assert ov_r is not None and ov_c is not None and ov_k is not None
        pr, pc, pk = ov_r.ctypes.data, ov_c.ctypes.data, ov_k.ctypes.data
    else:
        n_ov, pr, pc, pk = 0, 0, 0, 0
    total = int(lib.rs_braille_runs(
        c_c.ctypes.data, i_c.ctypes.data, int(ink_step), int(width), int(height),
        n_ov, pr, pc, pk, key_buf.ctypes.data, row_off.ctypes.data,
        r_at.ctypes.data, r_end.ctypes.data, r_key.ctypes.data))
    return row_off.tolist(), r_at[:total].tolist(), r_end[:total].tolist(), r_key[:total].tolist()


def _marked(mark, rows, width: int, height: int, f_ptr: int):
    """The cells of each of `rows` that are blank on no background marked free by `mark` from `f_ptr` on, a padded row
    each: all in one text where the rows fill the frame, else a row at a time."""
    stride = width + 2
    if len(rows) == height and all(len(row.text) == width and len(row.bg) == width for row in rows):
        u32_all = np.frombuffer(''.join(row.text for row in rows).encode('utf-32-le'), np.uint32)
        bg_all = np.frombuffer(b''.join(row.bg for row in rows), np.uint8)
        u_ptr, b_ptr = u32_all.ctypes.data, bg_all.ctypes.data
        for r in range(height):
            mark(u_ptr + r * width * 4, b_ptr + r * width, int(width), f_ptr + (r + 1) * stride + 1)
        return
    for r, row in enumerate(rows[:height]):
        txt, bg = row.text, row.bg
        n = min(width, len(txt), len(bg))
        if n > 0:
            u32 = np.frombuffer(txt.encode('utf-32-le'), np.uint32)
            bg_a = np.frombuffer(bg, np.uint8)
            mark(u32.ctypes.data, bg_a.ctypes.data, int(n), f_ptr + (r + 1) * stride + 1)


def _put_marked(free, rows, width: int):
    """Each cell put over `rows` marked in `free`: free where it is a blank on no background."""
    for r, row in enumerate(rows):
        put = row.put
        if not put:
            continue
        base = (r + 1) * (width + 2) + 1
        for c, cell in put.items():
            if 0 <= c < width:
                is_blank = bool(cell[0]) and cell[0] in ' \u2800' and (cell[1] is None or cell[1].bgcolor is None)
                free[base + c] = 1 if is_blank else 0


def crt_mark_free(rows, width: int, height: int):
    """Build padded `(height+2)*(width+2)` `free` occupancy bytearray via C11 SIMD, or `None`."""
    if width <= 0 or height <= 0:
        return None
    lib = library()
    if lib is None:
        return None
    free = bytearray(b'\x01' * ((width + 2) * (height + 2)))
    _marked(lib.rs_crt_mark_row, rows, width, height, np.frombuffer(free, np.uint8).ctypes.data)
    _put_marked(free, rows[:height], width)
    return free


def crt_field(free: bytearray, width: int, height: int, seed: int, pulse_eff: float, jolt_amp: float,
              beam_dot: float, *, decay_rows: float, noise_base: float, noise_swell: float,
              band_density: float):
    """Run C11 scanline hairline, ambient snow, and decaying wake emitter -> `(r, c, bits, kind)`."""
    if width <= 0 or height <= 0 or len(free) < (width + 2) * (height + 2):
        return None
    lib = library()
    if lib is None:
        return None
    cap = max(512, int(width * height * 0.25) + 4 * width)
    cur_cap = getattr(_tls, 'crt_cap', 0)
    if cap > cur_cap:
        _tls.crt_cap = cap
        _tls.crt_r = np.empty(cap, np.int32)
        _tls.crt_c = np.empty(cap, np.int32)
        _tls.crt_b = np.empty(cap, np.uint8)
        _tls.crt_k = np.empty(cap, np.uint8)
    f_arr = np.frombuffer(free, np.uint8)
    n = int(lib.rs_crt_field(
        f_arr.ctypes.data, int(width), int(height), int(seed) & 0xFFFFFFFFFFFFFFFF,
        float(pulse_eff), float(jolt_amp), float(beam_dot), float(decay_rows),
        float(noise_base), float(noise_swell), float(band_density),
        _tls.crt_r.ctypes.data, _tls.crt_c.ctypes.data,
        _tls.crt_b.ctypes.data, _tls.crt_k.ctypes.data, int(_tls.crt_cap)))
    return (_tls.crt_r[:n].tolist(), _tls.crt_c[:n].tolist(),
            _tls.crt_b[:n].tolist(), _tls.crt_k[:n].tolist())


def _ring_arrays(rings_3d, spots_3d, turn, at, m, centre):
    """(a rotor's rings, its spots, its turn, its place, the view's turn, its centre) as the C reads them, None where one
    is not the shape it must be."""
    rg_c = np.ascontiguousarray(rings_3d, np.float64)
    if rg_c.ndim != 3 or len(rg_c) == 0 or rg_c.shape[1] <= 0 or rg_c.shape[1] > 256 or rg_c.shape[2] != 3:
        return None
    sp_c = np.ascontiguousarray(spots_3d, np.float64)
    t_c = np.ascontiguousarray(turn, np.float64).ravel()
    a_c = np.ascontiguousarray(at, np.float64).ravel()
    m_c = np.ascontiguousarray(m, np.float64).ravel()
    c_c = np.ascontiguousarray(centre, np.float64).ravel()
    short = sp_c.size < len(rg_c) * 3 or t_c.size < 9 or a_c.size < 3 or m_c.size < 9 or c_c.size < 3
    return None if short else (rg_c, sp_c, t_c, a_c, m_c, c_c)


def swept_rings(rings_3d, spots_3d, turn, at, m, cam, centre, *, rim_every: float, rim) -> bool:
    """Fused C11 swept-rotor projection, arc resampling, and 4-neighbor thinning into `rim`."""
    lib = library()
    if lib is None or getattr(rim, 'ndim', 0) != 2 or rim.shape[0] <= 0 or rim.shape[1] <= 0:
        return False
    laid = _ring_arrays(rings_3d, spots_3d, turn, at, m, centre)
    if laid is None:
        return False
    rg_c, sp_c, t_c, a_c, m_c, c_c = laid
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
    if getattr(rim, 'ndim', 0) != 2 or rim.shape[0] <= 0 or rim.shape[1] <= 0:
        return False
    lib = library()
    if lib is None:
        return False
    px_c = np.ascontiguousarray(px, dtype=np.int32).ravel()
    py_c = np.ascontiguousarray(py, dtype=np.int32).ravel()
    n = min(len(px_c), len(py_c))
    fast = rim.dtype == np.bool_ and rim.flags.c_contiguous
    r_c = rim.view(np.uint8) if fast else np.ascontiguousarray(rim, dtype=np.uint8)
    lib.rs_rim_dots(px_c.ctypes.data, py_c.ctypes.data, n,
                    int(r_c.shape[1]), int(r_c.shape[0]), r_c.ctypes.data)
    if not fast:
        rim[...] = r_c.astype(bool)
    return True
