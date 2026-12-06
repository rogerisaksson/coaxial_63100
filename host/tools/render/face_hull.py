"""Full-360 multi-view raytraced hull, byte-delta Lorenzo tables, 6x6 stereo grids and cameras."""
import base64
import json
import math
import os
import pathlib
import re
import struct
import sys
import zlib
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import face_honeycomb as fh, face_ray as fr  # noqa: E402

#: Per-camera native-resolution 6-DoF calibration `(dfov, dtx, dty, dtz, dcx_px, dcy_px)`.
CAM_DELTAS: dict[str, tuple[float, ...]] = {
    'front': (0.0000, 0.0000, 0.0000, 0.0000, 3.5000, 1.5000),
    'profile90': (0.0280, -0.1120, 0.6600, 0.0000, -5.7850, 0.2850, -0.4900),
    'threeQuarter': (0.6971, -4.4615, -0.0750, -0.9525, -2.4850, -1.2850, -1.1200),
    'rear': (1.0540, 0.2920, 0.1050, 1.2000, 1.8050, -11.0850, 0.1400),
}

#: Byte-delta 2D-Lorenzo compressed base64 tables (`head_dr`, `neck_xz`, `panel_grids`, `front_outer_x`).
HULL_PACKED = (
    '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'
    '/ECJHzz/s+c/aoucng=='
)

HEAD_NY, HEAD_NPHI = 36, 32
NECK_NY, NECK_NPHI = 40, 32
GRID_N = 14
NECK_Y_MIN, NECK_Y_MAX = -30.0, 91.5

DEFAULT_OUTER_X: tuple[tuple[float, ...], ...] = (
    (160.0, 290.0, 282.0, 290.0, -8.0), (340.0, 348.0, 280.0, 348.0, 18.0),
    (560.0, 336.0, 285.0, 336.0, 2.0), (740.0, 254.0, 250.0, 254.0, 20.0), (900.0, 126.0, 126.0, 126.0, 24.0),
)

PANEL_ORDER = (
    'forehead-diamond', 'forehead-wings', 'face-brows', 'face-inner-cheeks', 'face-outer-cheeks',
    'face-nose', 'face-oled-mouth', 'jaw-chin-cap', 'temple-hex-bezels', 'jaw-front-hex', 'jaw-rear-hex',
)
SIDE_PANELS = frozenset(('temple-hex-bezels', 'jaw-front-hex', 'jaw-rear-hex'))
PANEL_BOUNDS: dict[str, tuple[float, float, float, float]] = {
    'forehead-diamond': (0.0, 22.0, 160.0, 208.0),
    'forehead-wings': (0.0, 78.0, 170.0, 222.0),
    'face-brows': (0.0, 78.0, 142.0, 196.0),
    'face-inner-cheeks': (0.0, 46.0, 96.0, 164.0),
    'face-outer-cheeks': (24.0, 72.0, 98.0, 172.0),
    'face-nose': (0.0, 18.0, 96.0, 168.0),
    'face-oled-mouth': (0.0, 44.0, 64.0, 108.0),
    'jaw-chin-cap': (0.0, 18.0, 50.0, 72.0),
    'temple-hex-bezels': (138.0, 212.0, -82.0, 36.0),
    'jaw-front-hex': (54.0, 112.0, 2.0, 50.0),
    'jaw-rear-hex': (70.0, 122.0, -12.0, 32.0),
}

SIDE_MIDLINE_YZ = (
    (60.3, 50.8), (65.6, 54.5), (70.9, 56.3), (76.2, 57.4), (81.5, 58.4), (86.8, 60.8),
    (92.1, 63.4), (97.4, 65.2), (102.6, 69.5), (107.9, 77.7), (113.2, 82.8), (118.5, 79.7),
    (123.8, 75.0), (129.0, 72.1), (134.3, 70.7), (139.6, 70.7), (144.9, 70.2), (150.2, 72.0),
    (155.4, 72.8), (160.7, 72.8), (166.0, 72.8), (171.2, 71.5), (176.5, 69.9), (181.8, 68.5),
    (187.0, 65.6), (192.3, 63.0), (197.6, 59.3), (202.8, 54.3), (208.1, 49.5),
)


def eval_side_midline_z(y_mm):
    """Interpolate C1 Catmull-Rom sagittal midline `Z(0, y_mm)` from `robot 1_side.png`."""
    pts, fy = SIDE_MIDLINE_YZ, float(y_mm)
    n = len(pts)
    if fy <= pts[0][0]:
        return pts[0][1] + 0.62 * (fy - pts[0][0])
    if fy >= pts[-1][0]:
        return pts[-1][1] - 0.90 * (fy - pts[-1][0])
    lo, hi = 0, n - 1
    while hi - lo > 1:
        mid = (lo + hi) >> 1
        lo, hi = (mid, hi) if pts[mid][0] <= fy else (lo, mid)
    t = (fy - pts[lo][0]) / max(1e-6, pts[hi][0] - pts[lo][0])
    return _cr4(pts[max(0, lo - 1)][1], pts[lo][1], pts[hi][1], pts[min(n - 1, hi + 1)][1], t)


_BAKED_CACHE: list[Any] = [None, None]
_HULL_CACHE: list[Any] = [None, None]


def _lorenzo_encode_2d(m):
    nr, nc = len(m), len(m[0]) if m else 0
    return [max(-32767, min(32767, m[r][c] - ((m[r][c - 1] if c else 0) + (m[r - 1][c] if r else 0) - (m[r - 1][c - 1] if r and c else 0))))
            for r in range(nr) for c in range(nc)]


def _lorenzo_decode_2d(res, nr, nc):
    mat, idx = [[0] * nc for _ in range(nr)], 0
    for r in range(nr):
        for c in range(nc):
            mat[r][c] = int(res[idx]) + (mat[r][c - 1] if c else 0) + (mat[r - 1][c] if r else 0) - (mat[r - 1][c - 1] if r and c else 0)
            idx += 1
    return mat


def _norm_fo_row(p):
    return (round(float(p[0]), 2), round(float(p[1]), 2), round(float(p[2]), 2),
            round(float(p[3]), 2), round(float(p[4] if len(p) > 4 else 14.0), 2))


def pack_tables_hex(hdr, nxz, pg, fo=DEFAULT_OUTER_X):
    """Byte-delta-pack `360`-deg `(head_dr, neck_xz, panel_grids, front_outer_x)` compactly."""
    hny, hnp = len(hdr), len(hdr[0]) if hdr else 0
    nny, nnp = len(nxz), len(nxz[0]) if nxz else 0
    gn, nfo = len(pg[PANEL_ORDER[0]]), len(fo)
    q5 = lambda x: max(-30000, min(30000, int(round(float(x) * 4.0))))
    q10 = lambda x: max(-30000, min(30000, int(round(float(x) * 10.0))))
    ints = (_lorenzo_encode_2d([[q5(x) for x in r] for r in hdr])
            + _lorenzo_encode_2d([[q5(p[0]) for p in r] for r in nxz])
            + _lorenzo_encode_2d([[q5(p[1]) for p in r] for r in nxz])
            + _lorenzo_encode_2d([[q10(v) for v in _norm_fo_row(r)] for r in fo]))
    for k in PANEL_ORDER:
        ints += _lorenzo_encode_2d([[q10(x) for x in r] for r in pg[k]])
    buf = bytearray(struct.pack('<6H', hny, hnp, nny, nnp, gn, nfo))
    for v in ints:
        if -126 <= v <= 126:
            buf.append(v & 0xFF)
        else:
            buf += struct.pack('<bh', -128, v)
    return base64.b64encode(zlib.compress(bytes(buf), level=9)).decode('ascii')


def _unpack_hex(hx: str) -> dict[str, Any]:
    zero_hdr = tuple((0.0,) * HEAD_NPHI for _ in range(HEAD_NY))
    zero_pg = {k: tuple((0.0,) * GRID_N for _ in range(GRID_N)) for k in PANEL_ORDER}
    if not hx:
        return {'head_dr': zero_hdr, 'neck_xz': (), 'panel_grids': zero_pg, 'front_outer_x': DEFAULT_OUTER_X}
    raw = zlib.decompress(base64.b64decode(hx))
    hny, hnp, nny, nnp, gn, nfo = struct.unpack_from('<6H', raw, 0)
    pos, ints, tot = 12, [], hny * hnp + 2 * nny * nnp + nfo * 5 + len(PANEL_ORDER) * gn * gn
    while len(ints) < tot and pos < len(raw):
        b0 = struct.unpack_from('<b', raw, pos)[0]
        ints.append(int(struct.unpack_from('<h', raw, pos + 1)[0]) if b0 == -128 else int(b0))
        pos += 3 if b0 == -128 else 1
    idx = hny * hnp
    hdr = tuple(tuple(v * 0.25 for v in r) for r in _lorenzo_decode_2d(ints[:idx], hny, hnp))
    nxz: tuple[tuple[tuple[float, float], ...], ...] = ()
    if nny > 0 and nnp > 0:
        nxm, nzm = _lorenzo_decode_2d(ints[idx:idx + nny * nnp], nny, nnp), _lorenzo_decode_2d(ints[idx + nny * nnp:idx + 2 * nny * nnp], nny, nnp)
        idx += 2 * nny * nnp
        nxz = tuple(tuple((nxm[r][c] * 0.25, nzm[r][c] * 0.25) for c in range(nnp)) for r in range(nny))
    fo = tuple(tuple(v * 0.10 for v in r) for r in _lorenzo_decode_2d(ints[idx:idx + nfo * 5], nfo, 5)) if nfo > 0 else DEFAULT_OUTER_X
    idx += nfo * 5
    pg = {k: (tuple(tuple(v * 0.10 for v in r) for r in _lorenzo_decode_2d(ints[idx + i * gn * gn:idx + (i + 1) * gn * gn], gn, gn))
              if idx + (i + 1) * gn * gn <= len(ints) else tuple((0.0,) * gn for _ in range(gn)))
          for i, k in enumerate(PANEL_ORDER)}
    return {'head_dr': hdr, 'neck_xz': nxz, 'panel_grids': pg, 'front_outer_x': fo}


def dumps_hull(data):
    """Serialize `data` dict into a compact JSON string safe for Win32 `os.environ['FACE_HULL_JSON']`."""
    cur = hull_state()
    cd = {k: [round(float(x), 4) for x in data.get('cam_deltas', cur['cam_deltas'])[k]] for k in CAM_DELTAS}
    if any(k in data for k in ('head_dr', 'neck_xz', 'panel_grids', 'front_outer_x')):
        hx = pack_tables_hex(data.get('head_dr', cur['head_dr']), data.get('neck_xz', cur['neck_xz']),
                             data.get('panel_grids', cur['panel_grids']), data.get('front_outer_x', cur['front_outer_x']))
        return json.dumps({'cam_deltas': cd, 'packed': hx}, separators=(',', ':'))
    return json.dumps({'cam_deltas': cd}, separators=(',', ':'))


def hull_state() -> dict[str, Any]:
    """Return active hull state dict merged with `FACE_HULL_JSON` when set."""
    if _BAKED_CACHE[0] != HULL_PACKED or _BAKED_CACHE[1] is None:
        _BAKED_CACHE[0], _BAKED_CACHE[1] = HULL_PACKED, _unpack_hex(HULL_PACKED)
    baked = _BAKED_CACHE[1]
    raw = os.environ.get('FACE_HULL_JSON')
    if not raw:
        return {'cam_deltas': CAM_DELTAS, **baked}
    if _HULL_CACHE[0] == raw and _HULL_CACHE[1] is not None:
        return _HULL_CACHE[1]
    parsed: dict[str, Any] = json.loads(raw)
    tbl = _unpack_hex(parsed['packed']) if 'packed' in parsed else baked
    fo = tuple(_norm_fo_row(p) for p in parsed['front_outer_x']) if 'front_outer_x' in parsed else tbl['front_outer_x']
    merged: dict[str, Any] = {
        'cam_deltas': {k: tuple(float(x) for x in parsed.get('cam_deltas', {}).get(k, v)) for k, v in CAM_DELTAS.items()},
        'front_outer_x': fo,
        'head_dr': tuple(tuple(float(x) for x in r) for r in parsed['head_dr']) if 'head_dr' in parsed else tbl['head_dr'],
        'neck_xz': (tuple(tuple((float(p[0]), float(p[1])) for p in r) for r in parsed['neck_xz'])
                    if 'neck_xz' in parsed else tbl['neck_xz']),
        'panel_grids': {k: (tuple(tuple(float(x) for x in r) for r in parsed['panel_grids'][k])
                            if k in parsed.get('panel_grids', {}) else v) for k, v in tbl['panel_grids'].items()},
    }
    _HULL_CACHE[0], _HULL_CACHE[1] = raw, merged
    return merged


def hull_cache_sig():
    return (os.environ.get('FACE_HULL_JSON') or '', HULL_PACKED, tuple(CAM_DELTAS.values()))


def cam_delta_for(preset_id):
    return hull_state()['cam_deltas'].get(preset_id, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))


def _cr4(p0, p1, p2, p3, t):
    return p1 + 0.5 * t * (p2 - p0 + t * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + t * (3.0 * (p1 - p2) + p3 - p0)))


def eval_grid_2d(grid, u_norm, v_norm, periodic_u=False):
    nr = len(grid)
    if not nr:
        return 0.0
    nc, fv = len(grid[0]), max(0.0, min(1.0, float(v_norm))) * (nr - 1)
    iv = min(nr - 2, int(fv))
    tv = fv - iv
    if periodic_u:
        fu = (float(u_norm) % 1.0) * nc
        iu, tu = int(fu) % nc, fu - int(fu)
        cu = ((iu - 1) % nc, iu, (iu + 1) % nc, (iu + 2) % nc)
    else:
        fu = max(0.0, min(1.0, float(u_norm))) * (nc - 1)
        iu = min(nc - 2, int(fu))
        tu = fu - iu
        cu = (max(0, iu - 1), iu, iu + 1, min(nc - 1, iu + 2))
    rv = [_cr4(grid[r][cu[0]], grid[r][cu[1]], grid[r][cu[2]], grid[r][cu[3]], tu)
          for r in (max(0, iv - 1), iv, iv + 1, min(nr - 1, iv + 2))]
    return _cr4(rv[0], rv[1], rv[2], rv[3], tv)


def panel_offset(pid, u_val, v_val):
    grid = hull_state()['panel_grids'].get(pid)
    if not grid:
        return 0.0
    u0, u1, v0, v1 = PANEL_BOUNDS[pid]
    uq = float(u_val) if pid in SIDE_PANELS else abs(float(u_val))
    return eval_grid_2d(grid, (uq - u0) / max(1e-6, u1 - u0), (float(v_val) - v0) / max(1e-6, v1 - v0))


_RAY_F_CACHE: list[Any] = [None, None]
_PROF_P_CACHE: list[Any] = [None, None]


def inside_profile_poly(y_mm, z_mm, loop_pts):
    cd = cam_delta_for('profile90')
    if _PROF_P_CACHE[0] != (loop_pts, cd) or _PROF_P_CACHE[1] is None:
        arr = fh.np_mod().asarray(loop_pts, float)
        poly = (arr.mean(0) + 1.03 * (arr - arr.mean(0))).tolist()
        (ox, oy, oz), _t, fwd, right, up, _d, tan_h, _a, w, h, dcx, dcy = fr._cam_basis(fr.CANONICAL_CAMERAS['profile90'], cd, 'profile90')
        _PROF_P_CACHE[0], _PROF_P_CACHE[1] = (loop_pts, cd), (poly, ox, oy, oz, fwd, right, up, 0.5 * w - 0.5 + dcx, 0.5 * h - 0.5 + dcy, 0.5 * h / tan_h)
    poly, ox, oy, oz, fwd, right, up, cx_p, cy_p, sc = _PROF_P_CACHE[1]
    vx, vy, vz = 62.0 - ox, float(y_mm) - oy, float(z_mm) - oz
    zc = max(1e-6, vx * fwd[0] + vy * fwd[1] + vz * fwd[2])
    x, y = cx_p + sc * (vx * right[0] + vy * right[1] + vz * right[2]) / zc, cy_p - sc * (vx * up[0] + vy * up[1] + vz * up[2]) / zc
    inside, n = False, len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        if ((y0 > y) != (y1 > y)) and (x < (x1 - x0) * (y - y0) / ((y1 - y0) + 1e-18) + x0):
            inside = not inside
    return inside


def ray_front_x_bounds(y_mm, z_mm):
    """Fast scalar perspective-exact `(x_sil_mm, x_t_in_mm, x_t_out_mm, z_ant_mm)` at `(y_mm, z_mm)`."""
    hs = hull_state()
    cd, pts = hs['cam_deltas']['front'], hs['front_outer_x']
    if _RAY_F_CACHE[0] != cd or _RAY_F_CACHE[1] is None:
        (ox, oy, oz), _t, fwd, _r, up, _d, tan_h, _a, _w, h, _dcx, dcy = fr._cam_basis(fr.CANONICAL_CAMERAS['front'], cd, 'front')
        _RAY_F_CACHE[0], _RAY_F_CACHE[1] = cd, (ox, oy, oz, fwd[1], fwd[2], up[1], up[2], 0.5 * h - 0.5 + dcy, 0.5 * h / tan_h, tan_h / (0.5 * h))
    _ox, oy, oz, fy, fz, uy, uz, cy_p, sc, k_mm = _RAY_F_CACHE[1]
    vy, vz = float(y_mm) - oy, float(z_mm) - oz
    py = cy_p - sc * (vy * uy + vz * uz) / max(1e-6, vy * fy + vz * fz)
    if py <= pts[0][0]:
        hw_s, hw_i, hw_o, za = pts[0][1], pts[0][2], pts[0][3], pts[0][4]
    elif py >= pts[-1][0]:
        hw_s, hw_i, hw_o, za = pts[-1][1], pts[-1][2], pts[-1][3], pts[-1][4]
    else:
        lo, hi = 0, len(pts) - 1
        while hi - lo > 1:
            mid = (lo + hi) >> 1
            lo, hi = (mid, hi) if pts[mid][0] <= py else (lo, mid)
        p0, p1 = pts[lo], pts[hi]
        t = (py - p0[0]) / max(1e-6, p1[0] - p0[0])
        hw_s, hw_i, hw_o, za = (p0[k] + t * (p1[k] - p0[k]) for k in (1, 2, 3, 4))
    mm_px = max(100.0, oz - float(z_mm)) * k_mm / fr.HEAD_SX
    return hw_s * mm_px, hw_i * mm_px, hw_o * mm_px, za


def front_jaw_max_x(y_mm, z_mm=22.0):
    return ray_front_x_bounds(y_mm, z_mm)[0]


def head_dr_mm(phi, y_loc):
    u = (math.atan2(math.sin(float(phi)), math.cos(float(phi))) + math.pi) / (2.0 * math.pi)
    return eval_grid_2d(hull_state()['head_dr'], u, (float(y_loc) + 62.0) / 152.5, periodic_u=True)


def default_neck_xz(yv, phi, bust_rx=1.020):
    sa, ca = math.sin(float(phi)), math.cos(float(phi))
    sgn, asa = (1.0 if sa >= 0 else -1.0), abs(sa)
    if yv >= 51.0:
        t = min(1.0, (yv - 51.0) / 45.0)
        return ((32.5 + 11.0 * t * asa) * sa, -40.5 - 2.0 * t + ((25.0 - 5.0 * t) * ca if ca >= 0 else (33.0 + 17.0 * t) * ca))
    t = max(0.0, (51.0 - yv) / 85.0)
    sd = 3.2 + 10.2 * math.sin(min(1.0, t * 1.25) * 0.5 * math.pi)
    z = ((ca ** 0.80) * (1.6 + 11.5 * (t ** 1.15))) if ca >= 0 else (-((-ca) ** 0.78) * (73.0 + 28.0 * (t ** 0.95)))
    z += (-math.exp(-((asa / 0.28) ** 2)) * sd + math.exp(-(((asa - 0.46) / 0.20) ** 2)) * (3.6 if 2 < yv < 28 else 1.0)) if ca > 0.12 else 0.0
    z += (math.exp(-((asa / 0.26) ** 2)) * sd - math.exp(-(((asa - 0.44) / 0.20) ** 2)) * (3.2 if 3 < yv < 34 else 0.8)) if ca < -0.15 else 0.0
    return (sgn * (asa ** 0.80) * (33.5 + 83.5 * (t ** 1.15)) * bust_rx, z)


def build_neck_and_bust_shells(bust_rx=1.020):
    np = fh.np_mod()
    nxz = hull_state()['neck_xz']
    hr = np.array([0.0, 0.065, 0.012], float)
    if nxz and len(nxz) >= 12:
        ny, nphi = len(nxz), len(nxz[0])
        ys_all = np.linspace(NECK_Y_MIN, NECK_Y_MAX, ny)
        def _npt(x0, y0, z0):
            yc = min(82.5 if z0 > -14.0 else (92.8 if z0 < -22.0 else 82.5 + 10.3 * (-14.0 - z0) / 8.0), y0)
            tk = 1.0 - 0.25 * max(0.0, min(1.0, (yc - 83.5) / 9.3)) if z0 < -14.0 else 1.0
            if abs(tk * x0) >= 9.5 and z0 > -4.5:
                yc = min(yc, 58.6)
            zc = min(z0, 16.5 - 0.60 * max(0.0, yc - 52.0)) if (yc > 52.0 and abs(x0) < 35.0) else (-41.0 + tk * (z0 + 41.0))
            if abs(tk * x0) < 14.5 and -8.0 < yc < 45.0:
                zc = min(zc, 0.2)
            return fr.canon_to_head((tk * x0, yc, zc)) + hr

        ring_all = np.array([[_npt(float(nxz[i][j % nphi][0]), float(ys_all[i]), float(nxz[i][j % nphi][1]))
                              for j in range(nphi + 1)] for i in range(ny)])
    else:
        nphi, ny = 48, 36
        ys_all = np.linspace(NECK_Y_MIN, NECK_Y_MAX, ny)
        phis = np.linspace(-math.pi, math.pi, nphi + 1)
        ring_all = np.array([[fr.canon_to_head((default_neck_xz(float(yv), float(a), bust_rx)[0],
                                                float(yv), default_neck_xz(float(yv), float(a), bust_rx)[1])) + hr
                              for a in phis] for yv in ys_all])
    split_y = max(4, min(len(ys_all) - 4, int(round((46.0 - NECK_Y_MIN) / (NECK_Y_MAX - NECK_Y_MIN) * (len(ys_all) - 1)))))
    q0, q1, q2, q3, q4 = 0, nphi // 4, nphi // 2, (3 * nphi) // 4, nphi
    gb, gs = ring_all[:split_y + 1], ring_all[split_y:]
    sp = fh.shell_patch
    trap_r, clav_r = sp(gb[:, q0:q1 + 1], 0.0022, 0.0004, (52, 54, 58), (0, -0.035, -0.01), fh.FRAME_VOID), sp(gb[:, q1:q2 + 1], 0.0022, 0.0004, fh.CHASSIS_CF, (0, -0.035, -0.025), fh.FRAME_VOID)
    clav_l, trap_l = sp(gb[:, q2:q3 + 1], 0.0022, 0.0004, fh.CHASSIS_CF, (0, -0.035, -0.025), fh.FRAME_VOID), sp(gb[:, q3:q4 + 1], 0.0022, 0.0004, (52, 54, 58), (0, -0.035, -0.01), fh.FRAME_VOID)
    slv_r, slv_l = sp(gs[:, q0:q2 + 1], 0.0018, 0.0003, fh.BAFFLE_DARK, (0, 0.048, -0.006), fh.FRAME_VOID), sp(gs[:, q2:q4 + 1], 0.0018, 0.0003, fh.BAFFLE_DARK, (0, 0.048, -0.006), fh.FRAME_VOID)
    clav_l += fh.socket_bolt(fr.canon_to_head((26.5, -14, 12.2)) + hr, (0.18, 0.3, 0.94), 0.0021, 0.00045)
    clav_r += fh.socket_bolt(fr.canon_to_head((-26.5, -14, 12.2)) + hr, (-0.18, 0.3, 0.94), 0.0021, 0.00045)
    return slv_l, slv_r, clav_l, clav_r, trap_l, trap_r


def bake_hull_into_source(data):
    """Compress and write converged `cam_deltas` and `HULL_PACKED` into `face_hull.py`."""
    global CAM_DELTAS, HULL_PACKED
    cur = hull_state()
    cd = {k: tuple(round(float(x), 4) for x in data.get('cam_deltas', cur['cam_deltas'])[k]) for k in CAM_DELTAS}
    pk = pack_tables_hex(*(data.get(k, cur[k]) for k in ('head_dr', 'neck_xz', 'panel_grids', 'front_outer_x')))
    hp = 'HULL_PACKED = (\n' + '\n'.join(f"    '{pk[i:i + 92]}'" for i in range(0, len(pk), 92)) + '\n)' if pk else "HULL_PACKED = ''"
    cl = ['CAM_DELTAS: dict[str, tuple[float, ...]] = {'] + [f"    '{k}': ({', '.join(f'{x:.4f}' for x in v)})," for k, v in cd.items()] + ['}']
    p = pathlib.Path(__file__)
    s = re.sub(r'CAM_DELTAS:\s*dict\[[^\n]+\n(?:\s+[^\n]+\n)*\}', '\n'.join(cl), p.read_text(encoding='utf-8'), count=1)
    p.write_text(re.sub(r"HULL_PACKED\s*=\s*(?:''|\(\n(?:\s+'[^']*'\n)+\))", hp, s, count=1), encoding='utf-8', newline='\n')
    CAM_DELTAS, HULL_PACKED, _BAKED_CACHE[:], _HULL_CACHE[:] = cd, pk, [None, None], [None, None]


MOUTH_LIP_TEX = (
    'eNqtlI1OVDEQhTtt789eEpREfS5NJPEnoCECMRJlkRB8b9lNdtuO30zXN6BL2LvtzJkz50zv/f1jeI61Xj9qazGlEDRI'
    'iEE0hJhiq1WCiFiMqkaJPLTWghwSJUYSCVD/eX31k4ecWDH5amSl2M9FbZFjtUj0TTYI9sOmB5hwcX7JE0UIiznBYJzm'
    'cRwlSjIO2iONXkpgOkn+2VerxXrwgPPTM2BrbcQSlIY8zcs4T9M0pzzQpoGJlQ6ewO8EMTV6tVXthEP48fXaVAmaMs2J'
    'E5XtbltqnedltSwJklFqM5wYIRyMqbBT4QJg86Obi++11mQBhgYByhFovSISxcEfcg3uRTMjrBWaQmTwlRPr/e7mjvxS'
    'zB12vDntdohplMDFhpBERcyMjuPLqTQY0drFpy+Wor1vGJDslEzJA459pgF60Rd1Ug5qEFqQyHFO374jYxgm/lwxUrMc'
    'RkfpSIwG4k+CgjkPY/JiJjr5u13DJPo6O/2ATLv9fsNWMA2tcZEhZxNRWx4QS5AdmZajo+PjF8tyBOF5FSFS9o0jCJy9'
    '/0gPtAWIDQdI/2fUm2MSBljhGmMAW0x52jzVfXl5crJaraCHtuBcfv5m04GPtQ+nmnfRJCJxGEeG0/zOtsu3im43279P'
    'G2q+fvOK5mohU6+/XEGeJ+w1Z1W9+MgoorwNWdRSCltgcxJtLIMJmALjzFx1nN+//jAD8C+t+K10Jj5vTAs+40c32i9f'
    '9kttDccMFQWj49zePpiPKblHAfwe7HPLDWo+tGoT4fMc7TaL87dLvC/mFzjr9YO9KET6O8JYmFqWG/wDt2A74pfrEGYD'
    '2a0P2nW+f6b32D9KTnPQ'
)


def mouth_lip_albedo(nv=32, nu=40):
    """Decode and bilinearly upsample crisp 18x24 REF-calibrated OLED lip albedo."""
    np = fh.np_mod()
    ha = np.clip(np.cumsum(np.frombuffer(zlib.decompress(base64.b64decode(MOUTH_LIP_TEX)), np.int8).reshape(18, 24, 3).astype(int), 1) * 2.0, 0, 255)
    gv, gu = np.linspace(0, 17, nv), np.linspace(0, 23, nu)
    iv, iu = np.minimum(16, gv.astype(int))[:, None], np.minimum(22, gu.astype(int))[None, :]
    dv, du = (gv - iv[:, 0])[:, None, None], (gu - iu[0])[:, None]
    up = (1 - dv) * ((1 - du) * ha[iv, iu] + du * ha[iv, iu + 1]) + dv * ((1 - du) * ha[iv + 1, iu] + du * ha[iv + 1, iu + 1])
    return np.concatenate([up[:, :0:-1], up], 1)
