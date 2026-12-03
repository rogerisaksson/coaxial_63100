"""Full-resolution camera-ray 45-degree CAD plates, through-bores and native studio cameras."""
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import csg, face_facets as ff, face_honeycomb as fh  # noqa: E402

SCALE_M, HEAD_SX = 0.001292, 1.048
_SV = (SCALE_M * HEAD_SX, SCALE_M, SCALE_M)
HEAD_CENTER_Y, SURFACE_ARC_R, FRONT_MID_PX = 145.0, 68.0, 448.0
ORIGIN_HEAD_M = (0.0, -0.0798, 0.0390)

CANONICAL_CAMERAS = {
    'front': {'fov': 11.4, 'pos': (0.0, 125.0, 1180.0), 'target': (0.0, 121.0, -14.0), 'w': 896, 'h': 1200},
    'profile90': {'fov': 12.1, 'pos': (-1125.0, 148.0, -12.0), 'target': (8.0, 121.0, -12.0), 'w': 1200, 'h': 896},
    'threeQuarter': {'fov': 11.8, 'pos': (-948.64, 108.05, 586.46), 'target': (-2.0, 119.5, -12.0), 'w': 1200, 'h': 896},
    'rear': {'fov': 12.2, 'pos': (0.0, 134.0, -1125.0), 'target': (0.0, 117.0, -38.0), 'w': 896, 'h': 1200},
}
_SPEC_TO_PRESET = {id(v): k for k, v in CANONICAL_CAMERAS.items()}


def canon_to_head(pt_mm):
    return fh.np_mod().asarray(pt_mm, float) * _SV + ORIGIN_HEAD_M


def head_to_canon(pt_m):
    return (fh.np_mod().asarray(pt_m, float) - ORIGIN_HEAD_M) / _SV


def canon_tris_to_head(tris_mm):
    return [(fh.np_mod().asarray(t, float) * _SV + ORIGIN_HEAD_M, c) for t, c in tris_mm]


def stl_roundtrip_tris(tris_m):
    if not tris_m:
        return []
    q = (fh.np_mod().array([t for t, _ in tris_m], float) * 1e3).astype('f4').astype('f8') * 1e-3
    return [(q[i], tris_m[i][1]) for i in range(len(tris_m))]


_CAM_DELTA_FN: list[Any] = [None]


def _norm_delta(cam_delta, preset_id=None):
    cd = _CAM_DELTA_FN[0](preset_id) if (cam_delta is None and preset_id and _CAM_DELTA_FN[0]) else cam_delta
    t = tuple(float(x) for x in cd) if cd else ()
    return t + (0.0,) * max(0, 7 - len(t))


@functools.lru_cache(maxsize=64)
def _cam_basis_key(fov, pos, target, w, h, d7):
    dfov, dtx, dty, dtz, dcx, dcy, droll = d7
    ox, oy, oz = pos
    tx, ty, tz = target[0] + dtx, target[1] + dty, target[2] + dtz
    fx, fy, fz = tx - ox, ty - oy, tz - oz
    d = max(math.sqrt(fx * fx + fy * fy + fz * fz), 1e-12)
    fx, fy, fz = fx / d, fy / d, fz / d
    rl = max(math.hypot(fz, fx), 1e-12)
    rx0, rz0 = -fz / rl, fx / rl
    ux0, uy0, uz0 = -rz0 * fy, rz0 * fx - rx0 * fz, rx0 * fy
    cr, sr = math.cos(math.radians(droll)), math.sin(math.radians(droll))
    rx, ry, rz = cr * rx0 + sr * ux0, sr * uy0, cr * rz0 + sr * uz0
    ux, uy, uz = -sr * rx0 + cr * ux0, cr * uy0, -sr * rz0 + cr * uz0
    return ((ox, oy, oz), (tx, ty, tz), (fx, fy, fz), (rx, ry, rz), (ux, uy, uz),
            d, math.tan(math.radians(0.5 * (fov + dfov))), w / h, float(w), float(h), dcx, dcy)


def _cam_basis(spec, cam_delta=None, preset_id=None):
    return _cam_basis_key(float(spec['fov']), tuple(spec['pos']), tuple(spec['target']),
                          float(spec['w']), float(spec['h']), _norm_delta(cam_delta, preset_id or _SPEC_TO_PRESET.get(id(spec))))


def gpu_camera_for(preset_id, head_torso, mult=1.0, cam_delta=None):
    np, fm = fh.np_mod(), float(mult)
    _o, tc, fwd, right, up, dc, th, _a, w0, h0, dcx, dcy = _cam_basis(CANONICAL_CAMERAS[preset_id], cam_delta, preset_id)
    w, h, c = int(round(w0 * fm)), int(round(h0 * fm)), canon_to_head(tc) + np.asarray(head_torso, float)
    cam = {'width': w, 'height': h, 'cx': 0.5 * w - 0.5 + dcx * fm, 'cy': 0.5 * h - 0.5 + dcy * fm, 'scale': 0.5 * h / th, 'aspect': 1.0, 'distance': dc * SCALE_M}
    return (*right, *up, -fwd[0], -fwd[1], -fwd[2]), cam, (float(c[0]), float(c[1]), float(c[2]))


def project_uv_batch(pts_canon_mm, preset_id, cam_delta=None):
    np = fh.np_mod()
    (ox, oy, oz), _t, fwd, right, up, _d, th, _a, w, h, dcx, dcy = _cam_basis(CANONICAL_CAMERAS[preset_id], cam_delta, preset_id)
    pts = np.asarray(pts_canon_mm, float)
    vx, vy, vz = pts[:, 0] * HEAD_SX - ox, pts[:, 1] - oy, pts[:, 2] - oz
    sc_z = (0.5 * h / th) / np.maximum(1e-6, vx * fwd[0] + vy * fwd[1] + vz * fwd[2])
    return (0.5 * w - 0.5 + dcx) + sc_z * (vx * right[0] + vy * right[1] + vz * right[2]), (0.5 * h - 0.5 + dcy) - sc_z * (vx * up[0] + vy * up[1] + vz * up[2]), int(w), int(h)


def _ray_spec(px, py, cam_spec, cam_delta=None):
    (ox, oy, oz), _t, (fx, fy, fz), (rx, ry, rz), (ux, uy, uz), _d, th, _asp, w, h, dcx, dcy = _cam_basis(cam_spec, cam_delta)
    inv_sc = th / (0.5 * h)
    sx, sy = (float(px) - (0.5 * w - 0.5 + dcx)) * inv_sc, ((0.5 * h - 0.5 + dcy) - float(py)) * inv_sc
    dx, dy, dz_d = fx + rx * sx + ux * sy, fy + ry * sx + uy * sy, fz + rz * sx + uz * sy
    il = 1.0 / max(math.sqrt(dx * dx + dy * dy + dz_d * dz_d), 1e-12)
    return (ox, oy, oz), (dx * il, dy * il, dz_d * il)


def _secant_t(g_fn, lo, hi, lo2, hi2):
    glo, ghi = g_fn(lo), g_fn(hi)
    if glo * ghi > 0.0:
        lo, hi, glo, ghi = lo2, hi2, g_fn(lo2), g_fn(hi2)
    tm = 0.5 * (lo + hi)
    for _ in range(12):
        sec = (lo - glo * (hi - lo) / (ghi - glo)) if abs(ghi - glo) > 1e-9 else 0.5 * (lo + hi)
        tm = sec if (lo + 1e-4 < sec < hi - 1e-4) else 0.5 * (lo + hi)
        gm = g_fn(tm)
        if abs(gm) < 1e-6 or (hi - lo) < 1e-6:
            break
        lo, hi, glo, ghi = (lo, tm, glo, gm) if glo * gm <= 0.0 else (tm, hi, gm, ghi)
    return tm


def pixel_ray(px, py, preset_id, cam_delta=None):
    return _ray_spec(px, py, CANONICAL_CAMERAS[preset_id], _norm_delta(cam_delta, preset_id))


def project_ray_z(px, py, cam_spec, eval_z, dz=0.0, cam_delta=None):
    (ox, oy, oz), (dx, dy, dz_d) = _ray_spec(px, py, cam_spec, cam_delta)
    fdz, ez, isx = float(dz), lambda u, v: float(eval_z(u, v)), 1.0 / HEAD_SX
    tm = _secant_t(lambda t: (oz + t * dz_d) - (ez((ox + t * dx) * isx, oy + t * dy) + fdz), 900.0, 1320.0, 200.0, 2200.0)
    x, y = (ox + tm * dx) * isx, oy + tm * dy
    z, nx, ny = ez(x, y) + fdz, -(ez(x + 0.15, y) - ez(x - 0.15, y)) / 0.30, -(ez(x, y + 0.15) - ez(x, y - 0.15)) / 0.30
    nl = 1.0 / math.sqrt(nx * nx + ny * ny + 1.0)
    return (x, y, z), (nx * nl, ny * nl, nl)


def project_profile_ray_x(px, py, side, cam_spec, eval_abs_x, normal_off=0.0, cam_delta=None):
    (ox, oy, oz), (dx, dy, dz_d) = _ray_spec(px, py, cam_spec, cam_delta)
    ex = lambda u, v: float(eval_abs_x(u, v))
    tm = _secant_t(lambda t: (ox + t * dx) + HEAD_SX * ex(oy + t * dy, oz + t * dz_d), 940.0, 1220.0, 400.0, 1800.0)
    y, z = oy + tm * dy, oz + tm * dz_d
    ax, fs, fo = ex(y, z), float(side), float(normal_off)
    ny, nz = -(ex(y + 0.15, z) - ex(y - 0.15, z)) / 0.30, -(ex(y, z + 0.15) - ex(y, z - 0.15)) / 0.30
    nl = 1.0 / math.sqrt(fs * fs + ny * ny + nz * nz)
    return (fs * ax + fo * fs * nl, y + fo * ny * nl, z + fo * nz * nl), (fs * nl, ny * nl, nz * nl)


def fill_interior_holes(mask, max_area=900):
    from scipy import ndimage
    np = fh.np_mod()
    m = np.asarray(mask, dtype=bool)
    res_l: Any = ndimage.label(~m)
    lbl, num = np.asarray(res_l[0], dtype=np.int64), int(res_l[1])
    if num <= 0:
        return m.copy()
    brd = set(np.unique(np.r_[lbl[0], lbl[-1], lbl[:, 0], lbl[:, -1]]))
    cnt = np.bincount(lbl.ravel())
    return m | np.isin(lbl, [i for i in range(1, num + 1) if i not in brd and cnt[i] <= int(max_area)])


def _rdp_open(pts, eps):
    if len(pts) <= 2:
        return list(pts)
    (x1, y1), (x2, y2) = pts[0], pts[-1]
    dx, dy, max_d, split = x2 - x1, y2 - y1, 0.0, 0
    ln = math.hypot(dx, dy)
    for i in range(1, len(pts) - 1):
        px, py = pts[i]
        d = math.hypot(px - x1, py - y1) if ln < 1e-6 else abs(dy * px - dx * py + x2 * y1 - y2 * x1) / ln
        if d > max_d:
            max_d, split = d, i
    return (_rdp_open(pts[:split + 1], eps)[:-1] + _rdp_open(pts[split:], eps)) if max_d > eps else [pts[0], pts[-1]]


def simplify_closed_rdp(pts, eps):
    h = len(pts) // 2
    return list(pts) if (len(pts) < 6 or eps <= 0.0) else (_rdp_open(pts[:h + 1], eps)[:-1] + _rdp_open(list(pts[h:]) + [pts[0]], eps)[:-1])


def trace_exact_crack_polygon(mask, rdp_eps=0.52):
    np = fh.np_mod()
    m = np.asarray(mask, dtype=np.uint8)
    h, w, mp = m.shape[0], m.shape[1], np.pad(m, 1)
    ys_s, xs_s = np.nonzero(m & (~mp[:-2, 1:-1]))
    if not len(xs_s):
        return []
    sx, sy, dxy = int(xs_s[0]), int(ys_s[0]), ((1, 0), (0, 1), (-1, 0), (0, -1))
    io = ((1, 1, 1, 0), (0, 1, 1, 1), (0, 0, 0, 1), (1, 0, 0, 0))
    has_c = lambda vx, vy, d: mp[vy + io[d][1], vx + io[d][0]] == 1 and mp[vy + io[d][3], vx + io[d][2]] == 0
    raw, vx, vy, dr = [], sx, sy, 0
    for _ in range((w + h) * 24):
        raw.append((float(vx), float(vy)))
        nx, ny = vx + dxy[dr][0], vy + dxy[dr][1]
        nxt = -1 if (nx == sx and ny == sy) else next(((dr + t) % 4 for t in (3, 0, 1) if has_c(nx, ny, (dr + t) % 4)), -1)
        if nxt < 0:
            break
        vx, vy, dr = nx, ny, nxt
    nr = len(raw)
    if nr < 6:
        return raw
    mid = [(0.25 * raw[i - 1][0] + 0.5 * raw[i][0] + 0.25 * raw[(i + 1) % nr][0],
            0.25 * raw[i - 1][1] + 0.5 * raw[i][1] + 0.25 * raw[(i + 1) % nr][1])
           if (abs(raw[(i + 1) % nr][0] - raw[i - 1][0]) == 1.0 and abs(raw[(i + 1) % nr][1] - raw[i - 1][1]) == 1.0)
           else raw[i] for i in range(nr)]
    return simplify_closed_rdp(mid, rdp_eps)


def _miter_inset_same_len(poly_ccw, dist, h_loops=()):
    np = fh.np_mod()
    pts, fd = np.asarray(poly_ccw, float), float(dist)
    n, lim, h_all = len(pts), 1.48 * abs(fd), (np.vstack(h_loops) if (fd > 0.0 and h_loops) else None)
    out = np.zeros_like(pts)
    for i in range(n):
        e0, e1 = pts[i] - pts[(i - 1) % n], pts[(i + 1) % n] - pts[i]
        l0, l1 = max(float(np.linalg.norm(e0)), 1e-9), max(float(np.linalg.norm(e1)), 1e-9)
        n0, n1 = np.array([-e0[1] / l0, e0[0] / l0]), np.array([-e1[1] / l1, e1[0] / l1])
        mit = n0 + n1
        ml, nd = float(np.linalg.norm(mit)), float(np.dot(n0, n1))
        uv = n0 if ml < 1e-6 else (mit / ml)
        st = fd if ml < 1e-6 else max(-lim, min(lim, fd / max(0.58, float(np.dot(uv, n0)))))
        if fd > 0.0 and nd < 0.45:
            st = min(st, max(0.25, (0.28 if nd < 0.0 else 0.45) * min(l0, l1)))
        if h_all is not None and st > 0.8:
            st = min(st, max(0.8, float(np.sqrt(((h_all - pts[i]) ** 2).sum(axis=1)).min()) - 2.4))
        out[i] = pts[i] + st * uv
    return out


def _refine_delaunay_cap(v2, tris, out_uv, b_chain, hole_ce, max_edge=9.8, rim_edge=5.8, crease_segs=()):
    return ff.refine_cap_with_creases(v2, tris, out_uv, b_chain, hole_ce, crease_segs=crease_segs, max_edge=max_edge, rim_edge=rim_edge)


def _hole_loops_uv(holes_px, fn=20):
    np = fh.np_mod()
    out, m2_f, ang = [], [], np.linspace(0.0, 2.0 * math.pi, fn, endpoint=False)
    ca, sa = np.cos(ang), np.sin(ang)
    for h in holes_px:
        if len(h) >= 3 and isinstance(h[0], (tuple, list)):
            out.append(csg.oriented([(float(px), -float(py)) for px, py in h], ccw=False, clean=True))
            m2_f.append(True)
        elif len(h) >= 6:
            cx, cy, rx, ry, th, is_m2 = (*map(float, h[:5]), bool(h[5]))
            ct, st = math.cos(th), math.sin(th)
            out.append(csg.oriented(np.c_[cx + rx * ca * ct - ry * sa * st, -(cy + rx * ca * st + ry * sa * ct)], ccw=False, clean=False))
            m2_f.append(is_m2)
        else:
            out.append(csg.oriented(csg.circle2d(float(h[2]), fn=fn, at=(float(h[0]), -float(h[1]))), ccw=False, clean=False))
            m2_f.append(True)
    return out, m2_f


def _fillet_sharp_corners(pts, rad=6.8):
    n, out = len(pts), []
    for i in range(n):
        p0, p1, p2 = pts[(i - 1) % n], pts[i], pts[(i + 1) % n]
        v0x, v0y, v1x, v1y = p0[0] - p1[0], p0[1] - p1[1], p2[0] - p1[0], p2[1] - p1[1]
        l0, l1 = math.hypot(v0x, v0y), math.hypot(v1x, v1y)
        cos_a = (v0x * v1x + v0y * v1y) / max(l0 * l1, 1e-12)
        conc_acute = (v1x * v0y - v1y * v0x) < 0.0 and cos_a > 0.10
        if l0 > 2.2 and l1 > 2.2 and cos_a > -0.82 and not conc_acute:
            d = min(float(rad), 0.36 * min(l0, l1))
            a0, a1 = (p1[0] + v0x * d / l0, p1[1] + v0y * d / l0), (p1[0] + v1x * d / l1, p1[1] + v1y * d / l1)
            for t in (0.0, 0.25, 0.5, 0.75, 1.0):
                u = 1.0 - t
                out.append((u * u * a0[0] + 2.0 * u * t * p1[0] + t * t * a1[0], u * u * a0[1] + 2.0 * u * t * p1[1] + t * t * a1[1]))
        else:
            out.append((float(p1[0]), float(p1[1])))
    return out


def _simple2d(ps):
    n = len(ps)
    if n < 3:
        return False
    ccw = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    ov = lambda u, v, w, z: max(u, v) >= min(w, z) and max(w, z) >= min(u, v)
    for i in range(n):
        a, b = ps[i], ps[(i + 1) % n]
        for j in range(i + 2, n - (1 if i == 0 else 0)):
            c, d = ps[j], ps[(j + 1) % n]
            if ov(a[0], b[0], c[0], d[0]) and ov(a[1], b[1], c[1], d[1]) and ccw(a, b, c) * ccw(a, b, d) <= 0.0 and ccw(c, d, a) * ccw(c, d, b) <= 0.0:
                return False
    return True


def _smooth_arcs(pts, passes=2, min_seg=4.4):
    out = [(float(p[0]), float(p[1])) for p in pts]
    n = len(out)
    if n < 5:
        return out
    for _ in range(passes):
        nxt = []
        for i in range(n):
            p0, p1, p2 = out[(i - 1) % n], out[i], out[(i + 1) % n]
            v0x, v0y, v1x, v1y = p0[0] - p1[0], p0[1] - p1[1], p2[0] - p1[0], p2[1] - p1[1]
            l0, l1 = math.hypot(v0x, v0y), math.hypot(v1x, v1y)
            if l0 > 0.5 and l1 > 0.5 and (v0x * v1x + v0y * v1y) / (l0 * l1) < -0.76:
                nxt.append((0.25 * p0[0] + 0.50 * p1[0] + 0.25 * p2[0], 0.25 * p0[1] + 0.50 * p1[1] + 0.25 * p2[1]))
            else:
                nxt.append(p1)
        out = nxt
    if min_seg > 0.0 and len(out) > 24:
        res = [out[0]]
        for i in range(1, len(out)):
            p0, p1, p2 = res[-1], out[i], out[(i + 1) % len(out)]
            v0x, v0y, v1x, v1y = p0[0] - p1[0], p0[1] - p1[1], p2[0] - p1[0], p2[1] - p1[1]
            l0, l1 = math.hypot(v0x, v0y), math.hypot(v1x, v1y)
            sharp = l0 > 0.2 and l1 > 0.2 and (v0x * v1x + v0y * v1y) / (l0 * l1) > -0.82
            if sharp or l0 >= float(min_seg):
                res.append(p1)
        if len(res) >= 8:
            out = res
    return out


def _prepare_panel_poly(raw_uv, h_loops, m2_flags, corner_r_px, bevel_outset_px):
    np = fh.np_mod()
    pk = lambda pt: (round(float(pt[0]), 4), round(float(pt[1]), 4))
    uniq = lambda ps: len({pk(p) for p in ps}) == len(ps) and _simple2d(ps)
    area = lambda ps: 0.5 * sum(ps[i][0] * ps[(i + 1) % len(ps)][1] - ps[(i + 1) % len(ps)][0] * ps[i][1] for i in range(len(ps)))
    rdp_tol = 0.85 if float(corner_r_px) >= 8.0 else (0.65 if float(corner_r_px) > 1.2 else 0.0)
    ins_w = max(0.0, float(bevel_outset_px))
    for r_try in ((rdp_tol, 1.35, 2.2, 3.6) if rdp_tol > 0.0 else (0.0,)):
        base = simplify_closed_rdp(raw_uv, r_try) if r_try > 0.0 else raw_uv
        uv_outer = csg.oriented(csg.clean2d(_smooth_arcs(base, 2 if r_try > 0.0 else 1), eps=0.30), ccw=True, clean=True)
        if not uniq(uv_outer):
            uv_outer = csg.oriented(csg.clean2d(base, eps=0.30), ccw=True, clean=True)
        if not uniq(uv_outer):
            continue
        if float(corner_r_px) > 0.1 and len(uv_outer) >= 4:
            fil = csg.oriented(csg.clean2d(_fillet_sharp_corners(uv_outer, corner_r_px), eps=0.22), ccw=True, clean=True)
            if len(fil) >= 4 and uniq(fil):
                uv_outer = fil
        for ins in ((ins_w, 1.8, 0.9, 0.35, 0.0) if ins_w > 0.15 else (0.0,)):
            cand = csg.oriented(csg.clean2d(_miter_inset_same_len(uv_outer, ins, h_loops), eps=0.18), ccw=True, clean=True) if ins > 0.0 else uv_outer
            if len(cand) == len(uv_outer) and area(cand) > 12.0 and uniq(cand):
                ca_np, hl_safe = np.asarray(cand, float), []
                for hl in h_loops:
                    ha = np.asarray(hl, float)
                    hc, d_m = ha.mean(axis=0), float(np.sqrt(((ca_np[:, None, :] - ha[None, :, :]) ** 2).sum(axis=2)).min())
                    hl_safe.append((hc + 0.65 * (ha - hc)) if d_m < 1.8 else ha)
                tp, te = csg.bridge_holes(cand, holes=hl_safe, clean=False)
                if len(te) == len(tp) - 2:
                    return (uv_outer if ins > 0.0 else _miter_inset_same_len(cand, -0.30)), cand, tp, te, hl_safe, m2_flags
    uv_outer = csg.oriented(csg.clean2d(simplify_closed_rdp(raw_uv, 4.2), eps=0.45), ccw=True, clean=True)
    tp, te = csg.bridge_holes(uv_outer, holes=(), clean=False)
    return _miter_inset_same_len(uv_outer, -0.30), uv_outer, tp, te, [], []


def camera_ray_planar_panel(pixel_loop, cam_spec, eval_plane_z, crease_lines_px=(),
                            bevel_outset_px=2.8, bevel_depth_mm=0.68, thickness_mm=3.6,
                            col=fh.SHELL_CF, rim_col=fh.SEAM_SILVER, holes_px=(),
                            bolts_px=(), grid_subdiv=None, corner_r_px=6.6, inward_x=0.0):
    """Build watertight camera-ray panel with corner rounds and 45-deg bevel."""
    np, _, _ = fh.np_mod(), crease_lines_px, grid_subdiv
    raw_uv = [(float(px), -float(py)) for px, py in pixel_loop]
    h_loops, m2_flags = _hole_loops_uv(holes_px)
    uv_outer, uv_front, f_poly, f_ears, h_loops, m2_flags = _prepare_panel_poly(raw_uv, h_loops, m2_flags, corner_r_px, bevel_outset_px)
    pk_p = lambda pt: (round(float(pt[0]), 4), round(float(pt[1]), 4))
    front_v2, coord_to_idx = [], {}
    for p in f_poly:
        key = pk_p(p)
        if key not in coord_to_idx:
            coord_to_idx[key] = len(front_v2)
            front_v2.append((float(p[0]), float(p[1])))
    b_chain = [coord_to_idx[pk_p(p)] for p in uv_front]
    out_uv = [(float(p[0]), float(p[1])) for p in uv_outer]
    h_chains = [[coord_to_idx[pk_p(p)] for p in hl] for hl in h_loops]
    hole_ce = {(min(hc[i], hc[(i + 1) % len(hc)]), max(hc[i], hc[(i + 1) % len(hc)])) for hc in h_chains for i in range(len(hc))}
    f_tris = [(a, b, c) for i0, i1, i2 in f_ears
              for a, b, c in ((coord_to_idx[pk_p(f_poly[int(i0)])], coord_to_idx[pk_p(f_poly[int(i1)])], coord_to_idx[pk_p(f_poly[int(i2)])]),)
              if a != b and b != c and c != a]
    f_tris, b_chain, out_uv = _refine_delaunay_cap(front_v2, f_tris, out_uv, b_chain, hole_ce, max_edge=9.8, rim_edge=5.8, crease_segs=crease_lines_px)

    bd, th = float(bevel_depth_mm), float(thickness_mm)
    mid_d = max(bd + 0.05, th - 0.25)
    kx = lambda x, y: max(float(inward_x), min(0.68, max(0.0, (abs(x) - 12.5) / 22.0)) * (0.18 if (132.5 <= y <= 151.5 and abs(x) <= 36.5) else 1.0))
    off3 = lambda pt, n, d: canon_to_head((pt[0] - d * kx(pt[0], pt[1]) * math.copysign(abs(n[0]), pt[0]), pt[1] - 0.18 * d * n[1], pt[2] - d * max(0.66, n[2])))
    fpn = [project_ray_z(u, -v, cam_spec, eval_plane_z, 0.0) for u, v in front_v2]
    opn = [project_ray_z(u, -v, cam_spec, eval_plane_z, 0.0) for u, v in out_uv]
    f_all, b_all = np.array([canon_to_head(p) for p, _ in fpn]), np.array([off3(p, n, th) for p, n in fpn])
    o_per, m_per = np.array([off3(p, n, bd) for p, n in opn]), np.array([off3(p, n, mid_d) for p, n in opn])
    f_per, b_per = f_all[b_chain], b_all[b_chain]
    tris = ([(np.stack((f_all[a], f_all[b], f_all[c])), col) for a, b, c in f_tris]
            + [(np.stack((b_all[a], b_all[c], b_all[b])), rim_col) for a, b, c in f_tris])
    is_porc = col in (fh.SHELL_CF, fh.MOUTH_SCREEN)
    ch_col = (214, 217, 224) if col == fh.SHELL_CF else ((236, 238, 244) if col == fh.MOUTH_SCREEN else ((212, 144, 52) if col == fh.AMBER_GOLD else rim_col))
    wl_col = (64, 68, 76) if is_porc else ((118, 78, 28) if col == fh.AMBER_GOLD else rim_col)
    for p_a, p_b, pc in ((o_per, f_per, ch_col), (m_per, o_per, wl_col), (b_per, m_per, rim_col)):
        tris += fh._stitch_rings(p_a, p_b, pc)
    for hl, h_idx, is_m2 in zip(h_loops, h_chains, m2_flags):
        tris += fh._stitch_rings(b_all[h_idx], f_all[h_idx], fh.BOLT_SOCK)
        if is_m2 and len(h_idx) >= 8:
            pt_mm, nrm = project_ray_z(float(hl[:, 0].mean()), -float(hl[:, 1].mean()), cam_spec, eval_plane_z, 0.0)
            if fh.SCREW_FREE_PANELS:
                fh.FASTENER_LOG.append((tuple(float(v) for v in canon_to_head(pt_mm)), tuple(float(v) for v in nrm), 'M2'))
            else:
                tris += fh.socket_bolt(canon_to_head(tuple(pt_mm[k] + 0.04 * nrm[k] for k in range(3))), nrm, r_out=0.00325, h_out=0.00050, col_rim=fh.PANEL_RIM, fn=18)
    for bpx, bpy, bsc in bolts_px:
        pt_mm, nrm = project_ray_z(bpx, bpy, cam_spec, eval_plane_z, 0.0)
        tris += fh.socket_bolt(canon_to_head(tuple(pt_mm[k] + 0.05 * nrm[k] for k in range(3))), nrm, r_out=0.00270 * float(bsc), h_out=0.00058 * float(bsc))
    return tris


def _seat_bezel_bolt(bx, by, poly, fw):
    np = fh.np_mod()
    p, q, lo, hi = np.asarray(poly, float), np.array([float(bx), float(by)]), 0.44 * float(fw), 1.18 * float(fw)
    ab = np.roll(p, -1, 0) - p
    ab2 = np.maximum(np.sum(ab * ab, 1), 1e-12)
    for _ in range(14):
        cp = p + np.clip(np.sum((q - p) * ab, 1) / ab2, 0.0, 1.0)[:, None] * ab
        c = cp[int(np.argmin(np.sum((q - cp) ** 2, 1)))]
        ins = bool(fh._point_in_poly(q[None], p)[0])
        v = (q - c) if ins else (c - q)
        ln = float(np.linalg.norm(v))
        sd = ln if ins else -ln
        if ln < 1e-6 or lo <= sd <= hi:
            break
        q = q + (min(4.0, lo - sd + 0.3) if sd < lo else -min(4.0, sd - hi + 0.3)) * v / ln
    return float(q[0]), float(q[1])


def profile_ray_honeycomb(prof_loop_px, side, eval_abs_x, frame_w_px=14.5, pitch_px=14.5, fill=0.70,
                          bezel_mm=2.35, chamfer_mm=0.45, frame_col=fh.AMBER_GOLD, rim_col=fh.AMBER_DARK, bolts_px=()):
    """Build profile-ray honeycomb with rounded corner lugs and frame-seated bolts."""
    cam, sgn, fw = CANONICAL_CAMERAS['profile90'], 1.0 if side < 0 else -1.0, float(frame_w_px)
    uv = [(sgn * float(x), -float(y)) for x, y in prof_loop_px]
    sm = lambda u, v, w: canon_to_head(project_profile_ray_x(sgn * float(u), -float(v), side, cam, lambda y, z: max(6.0, float(eval_abs_x(y, z)) + float(w) / SCALE_M), 0.0)[0])
    sb = [(*_seat_bezel_bolt(bx, by, prof_loop_px, fw), float(bs)) for bx, by, bs in bolts_px]
    lugs = [(sgn * x, -y, 1.45 * fw) for x, y, _ in sb] if frame_col == fh.AMBER_GOLD else ()
    tris = fh.curved_honeycomb_bay(uv, sm, fw, bezel_mm * SCALE_M, chamfer_mm * SCALE_M, pitch_px, pitch_px, fill, 6.4, frame_col, rim_col, step=6.5, lugs_uv=lugs)
    rm = 0.00027 * fw
    for x, y, s in sb:
        pt, n = project_profile_ray_x(x, y, side, cam, eval_abs_x, 0.04)
        tris += (fh.socket_bolt(canon_to_head(pt), n, min(0.0052 * s, rm), 0.00022 * s, frame_col, rim_col, 18)
                 + fh.socket_bolt(canon_to_head(tuple(pt[k] + 0.22 * n[k] for k in range(3))), n, min(0.00295 * s, 0.72 * rm), 0.00056 * s, fh.PANEL_RIM, fh.BOLT_SOCK, 18))
    return tris


_MOUTH_HALF = ((449, 727), (416, 724.5), (382, 717.5), (348, 707.5), (316, 696), (289, 686.5), (277, 689), (272, 700), (271.5, 713), (282.5, 747.5), (294.5, 782), (307, 811.5), (319.5, 826), (339.5, 841), (363.5, 855.5), (383.5, 865.5), (396.5, 858.5), (412.5, 853.5), (430, 851), (449, 850.8))


def lift_mouth_corners(_loop_pts):
    return [(float(x), float(y)) for x, y in _MOUTH_HALF] + [(898.0 - x, float(y)) for x, y in reversed(_MOUTH_HALF[1:-1])]


def nose_tip_creases_px(sx):
    dc, da, dt = 14.5 * float(sx), 34.5 * float(sx), 17.2 * float(sx)
    return (((450 - dc, -475), (450 - dt, -646)), ((450 + dc, -475), (450 + dt, -646)), ((450 - dt, -646), (450 + dt, -646)), ((450 - dt, -646), (450 - da, -666.5)), ((450 + dt, -646), (450 + da, -666.5)))


def extend_jaw_front_to_chin(lp):
    return [(float(x), float(y)) for x, y in lp]


extend_jaw_rear_to_ear = extend_jaw_front_to_chin
