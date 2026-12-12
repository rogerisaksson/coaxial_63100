"""Conformal piecewise-planar architectural facets, crease recovery and sharp normals."""
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import face_honeycomb as fh  # noqa: E402
from tools.render.face_facet_specs import FACET_SPECS  # noqa: E402



_POLY_CACHE: dict[tuple, tuple] = {}



def _nostril_ao_cols(radius=2.44, depth=2.0, shrink=0.6, n=16, grid=160):
    """Cosine-weighted open-sky colour bands along a quarter-ellipse nostril vault."""
    import numpy as np
    g = (np.arange(grid) + 0.5) / grid
    u1, u2 = np.meshgrid(g, g)
    rr, ph = np.sqrt(u1.ravel()), 2.0 * math.pi * u2.ravel()
    lx, ly, lz = rr * np.cos(ph), rr * np.sin(ph), np.sqrt(1.0 - u1.ravel())
    out = []
    for k in range(1, n + 1):
        a = 0.5 * math.pi * (k - 0.5) / n
        rho, dd = radius * (1.0 - shrink * math.sin(a)), depth * (1.0 - math.cos(a))
        nr, nz = -depth * math.sin(a), shrink * radius * math.cos(a)
        ln = math.hypot(nr, nz)
        nr, nz = nr / ln, nz / ln
        dx, dy, dz = lx * nz + lz * nr, ly, -lx * nr + lz * nz
        up = dz > 1e-9
        tt = dd / dz[up]
        share = float((((rho + tt * dx[up]) ** 2 + (tt * dy[up]) ** 2) <= radius * radius).sum()) / float(len(dz))
        out.append(tuple(int(round(c * share)) for c in fh.SHELL_CF))
    return tuple(out)


#: Inward nostril vault depth (mm) and narrowing factor matching robot_face_1's rim luminance.
NOSTRIL_RIM_DEPTH_MM, NOSTRIL_RIM_SHRINK = 2.4, 0.42
NOSTRIL_AO_COLS = _nostril_ao_cols(depth=NOSTRIL_RIM_DEPTH_MM, shrink=NOSTRIL_RIM_SHRINK)
EYE_BLENDED, EYE_FLOORED = (), ('ocheek',)


def _eye_soft_w(ax, fy):
    fa, f_y = abs(float(ax)), float(fy)
    t = max(0.0, min(1.0, (1.38 - math.hypot((fa - 25.0) / 16.5, (f_y - 140.0) / 13.0)) / 0.58))
    return t * t * (3.0 - 2.0 * t)


def _plane_coeffs(p0, p1, p2):
    x0, y0, z0, x1, y1, z1, x2, y2, z2 = (*p0, *p1, *p2)
    det = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
    if abs(det) < 1e-12:
        return (0.0, 0.0, (z0 + z1 + z2) / 3.0)
    a = ((z1 - z0) * (y2 - y0) - (z2 - z0) * (y1 - y0)) / det
    b = ((x1 - x0) * (z2 - z0) - (x2 - x0) * (z1 - z0)) / det
    return (a, b, z0 - a * x0 - b * y0)


def _tri_d2(qx, qy, x0, y0, x1, y1, x2, y2):
    """Squared distance from `(qx, qy)` to the facet triangle's edges."""
    d2 = 1e18
    for ax, ay, bx, by in ((x0, y0, x1, y1), (x1, y1, x2, y2), (x2, y2, x0, y0)):
        dx, dy = bx - ax, by - ay
        t = min(1.0, max(0.0, ((qx - ax) * dx + (qy - ay) * dy) / max(dx * dx + dy * dy, 1e-12)))
        d2 = min(d2, (qx - ax - t * dx) ** 2 + (qy - ay - t * dy) ** 2)
    return d2


def _bary(pts3, tris, qx, qy):
    """Vertex weights of the facet plane holding `(qx, qy)`, else the nearest facet by edge distance."""
    best = None
    for a, b, c in tris:
        (x0, y0, _z0), (x1, y1, _z1), (x2, y2, _z2) = pts3[a], pts3[b], pts3[c]
        den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(den) < 1e-12:
            continue
        w0 = ((y1 - y2) * (qx - x2) + (x2 - x1) * (qy - y2)) / den
        w1 = ((y2 - y0) * (qx - x2) + (x0 - x2) * (qy - y2)) / den
        if w0 >= -1e-6 and w1 >= -1e-6 and 1.0 - w0 - w1 >= -1e-6:
            return ((a, w0), (b, w1), (c, 1.0 - w0 - w1))
        d2 = _tri_d2(qx, qy, x0, y0, x1, y1, x2, y2)
        if best is None or d2 < best[0]:
            best = (d2, ((a, w0), (b, w1), (c, 1.0 - w0 - w1)))
    return best[1] if best else ()


#: Weight pulling a facet vertex toward its surface height, against seam rows of weight 1 (mm).
FLUSH_REG = 1.0


def _flush(pts3, tris, abs_x, seams):
    """Facet vertex heights that meet the neighbours at `seams` (((x, y), z) edge targets) flush, least squares."""
    np = fh.np_mod()
    a, b = np.zeros((len(seams), len(pts3))), np.zeros(len(seams))
    for i, ((x, y), zt) in enumerate(seams):
        for k, w in _bary(pts3, tris, abs(x) if abs_x else x, y):
            a[i, k] += w
        b[i] = zt - float(a[i] @ np.array([p[2] for p in pts3]))
    dh = np.linalg.solve(a.T @ a + FLUSH_REG * np.eye(len(pts3)), a.T @ b)
    return [(p[0], p[1], p[2] + float(d)) for p, d in zip(pts3, dh)]


#: Plates faceted from the user's crease sketch (face_creases); laid=True reads their FACET_SPECS layout.
SKETCHED = ('brow', 'ocheek')


def _poly_data(pid, base_fn, cache_tok=None, seams=(), laid=False):
    key = (pid, cache_tok, hash(seams), laid)
    if cache_tok is not None and key in _POLY_CACHE:
        return _POLY_CACHE[key]
    if pid in SKETCHED and not laid:
        from tools.render import face_creases as fcr
        abs_x, (pts3, tris) = True, fcr.network(cache_tok, pid)
    else:
        abs_x, vspec, tris = FACET_SPECS[pid]
        pts3 = [(vx, vy, float(base_fn(vx, vy)) + dz) for vx, vy, dz in vspec]
        if not abs_x:
            by_xy = {(round(vx, 3), round(vy, 3)): i for i, (vx, vy, _dz) in enumerate(vspec)}
            pts3 = [(vx, vy, 0.5 * (pts3[i][2] + pts3[j][2])) if (j := by_xy.get((round(-vx, 3), round(vy, 3)))) is not None and j != i else pts3[i]
                    for i, (vx, vy, _dz) in enumerate(vspec)]
        if seams:
            pts3 = _flush(pts3, tris, abs_x, seams)
    t_info = []
    for a, b, c in tris:
        p0, p1, p2 = pts3[a], pts3[b], pts3[c]
        den = (p1[1] - p2[1]) * (p0[0] - p2[0]) + (p2[0] - p1[0]) * (p0[1] - p2[1])
        t_info.append((p0[0], p0[1], p1[0], p1[1], p2[0], p2[1], den, *_plane_coeffs(p0, p1, p2)))
    res = (abs_x, pts3, tris, tuple(t_info))
    if cache_tok is not None:
        if len(_POLY_CACHE) > 64:
            _POLY_CACHE.clear()
        _POLY_CACHE[key] = res
    return res


def _facet_only(pid, x, y, base_fn, cache_tok=None, seams=(), laid=False):
    """The facets' own z at `(x, y)` without eye-clearance floor; a sketched plate's with its soft rim (face_rim)."""
    if pid in SKETCHED and not laid:
        from tools.render import face_rim as frim
        own = _on_facets(pid, x, y, base_fn, cache_tok, seams, laid)
        return own + frim.lift(cache_tok, pid, x, y, own)
    return _on_facets(pid, x, y, base_fn, cache_tok, seams, laid)


def _on_facets(pid, x, y, base_fn, cache_tok=None, seams=(), laid=False):
    abs_x, _pts3, _tris, t_info = _poly_data(pid, base_fn, cache_tok, seams, laid)
    qx, qy = (abs(float(x)) if abs_x else float(x)), float(y)
    best_d2, z_f = 1e18, 0.0
    for x0, y0, x1, y1, x2, y2, den, pa, pb, pc in t_info:
        if abs(den) < 1e-12:
            continue
        w0 = ((y1 - y2) * (qx - x2) + (x2 - x1) * (qy - y2)) / den
        w1 = ((y2 - y0) * (qx - x2) + (x0 - x2) * (qy - y2)) / den
        if w0 >= -1e-6 and w1 >= -1e-6 and (1.0 - w0 - w1) >= -1e-6:
            return pa * qx + pb * qy + pc
        d2 = _tri_d2(qx, qy, x0, y0, x1, y1, x2, y2)
        if d2 < best_d2:
            best_d2, z_f = d2, pa * qx + pb * qy + pc
    return z_f


def eval_faceted_z(pid, x, y, base_fn, cache_tok=None, seams=(), laid=False):
    """Evaluate C0 piecewise-planar `Z(x, y)`, floored on the eye clearance shell when in `EYE_FLOORED`."""
    z_f = _facet_only(pid, x, y, base_fn, cache_tok, seams, laid)
    if pid in EYE_FLOORED:
        from tools.render import face_surfaces as fsurf
        z_f = max(z_f, fsurf.eye_floor_z(x, y, fsurf.ICHEEK_EYE_CLEAR))
    w = _eye_soft_w(abs(float(x)), float(y)) if pid in EYE_BLENDED else 0.0
    return (w * float(base_fn(x, y)) + (1.0 - w) * z_f) if w > 1e-4 else z_f


def crease_segments_px(pid, side, base_fn, project_uv_batch, head_sx, cache_tok=None, seams=()):
    """Return interior 3D crease segments outside the soft periorbital zone."""
    np = fh.np_mod()
    abs_x, pts3, tris, _t_info = _poly_data(pid, base_fn, cache_tok, seams)
    e_adj: dict[tuple[int, int], list[int]] = {}
    for ti, (a, b, c) in enumerate(tris):
        for u, v in ((a, b), (b, c), (c, a)):
            e_adj.setdefault((u, v) if u < v else (v, u), []).append(ti)
    p3 = np.asarray(pts3, float)
    nrms = [(n / ln if (ln := float(np.linalg.norm(n := np.cross(p3[b] - p3[a], p3[c] - p3[a])))) > 1e-12 else np.array([0.0, 0.0, 1.0]))
            for a, b, c in tris]
    sgn = float(side) if abs_x else 1.0
    us, vs, _w, _h = project_uv_batch(np.array([(sgn * x, y, z) for x, y, z in pts3], float), 'front')
    uv = [(float(us[i]), -float(vs[i])) for i in range(len(pts3))]
    keep = lambda u, v: pid not in EYE_BLENDED or _eye_soft_w(0.5 * (pts3[u][0] + pts3[v][0]), 0.5 * (pts3[u][1] + pts3[v][1])) < 0.35
    segs = tuple((uv[u], uv[v]) for (u, v), adj in e_adj.items()
                 if len(adj) == 2 and keep(u, v) and float(np.dot(nrms[adj[0]], nrms[adj[1]])) < 0.9985)
    return segs + (_floor_kinks(pid, side, base_fn, project_uv_batch, cache_tok, seams) if pid in EYE_FLOORED else ()) + _rim_lines(pid, side, base_fn, project_uv_batch, cache_tok, seams)


def _rim_lines(pid, side, base_fn, project_uv_batch, cache_tok, seams):
    """Where a sketched plate leaves its planes for its soft rim (face_rim.lines), as front px segments."""
    if pid not in SKETCHED:
        return ()
    from tools.render import face_rim as frim
    np, out = fh.np_mod(), []
    for line in frim.lines(cache_tok, pid):
        q = np.array([(float(side) * x, y, eval_faceted_z(pid, float(side) * x, y, base_fn, cache_tok, seams)) for x, y in line])
        us, vs, _w, _h = project_uv_batch(q, 'front')
        out += [((float(us[i]), -float(vs[i])), (float(us[i + 1]), -float(vs[i + 1]))) for i in range(len(q) - 1)]
    return tuple(out)


def _floor_kinks(pid, side, base_fn, project_uv_batch, cache_tok, seams):
    """The kink where a floored plate's facets meet the eye's clearance shell, as front px segments."""
    import contourpy
    from tools.render import face_surfaces as fsurf
    np = fh.np_mod()
    abs_x, pts3, _tris, _t = _poly_data(pid, base_fn, cache_tok, seams)
    p3 = np.asarray(pts3, float)
    xs = np.arange(float(p3[:, 0].min()) - 2.0, float(p3[:, 0].max()) + 2.0, 0.25)
    ys = np.arange(float(p3[:, 1].min()) - 2.0, float(p3[:, 1].max()) + 2.0, 0.25)
    sgn = float(side) if abs_x else 1.0
    gap = np.array([[_facet_only(pid, sgn * x, y, base_fn, cache_tok, seams) - fsurf.eye_floor_z(sgn * x, y, fsurf.ICHEEK_EYE_CLEAR)
                     for x in xs] for y in ys])
    gap = np.where(np.isfinite(gap), gap, 50.0)
    out = []
    for raw_line in contourpy.contour_generator(xs, ys, gap).lines(0.0):
        line = np.asarray(raw_line, float)
        arc = np.r_[0.0, np.cumsum(np.hypot(*np.diff(line, axis=0).T))]
        if arc[-1] < 1.5:
            continue
        s = np.linspace(0.0, arc[-1], int(arc[-1] // 1.5) + 2)
        q = np.c_[np.interp(s, arc, line[:, 0]), np.interp(s, arc, line[:, 1])]
        z = np.array([eval_faceted_z(pid, sgn * a, b, base_fn, cache_tok, seams) for a, b in q])
        us, vs, _w, _h = project_uv_batch(np.c_[sgn * q[:, 0], q[:, 1], z], 'front')
        out += [((float(us[i]), -float(vs[i])), (float(us[i + 1]), -float(vs[i + 1]))) for i in range(len(q) - 1)]
    return tuple(out)


def faceted_args(pid, side, base_fn, project_uv_batch, head_sx, cache_tok=None, seams=()):
    """Return `(eval_z, crease_segs_px)` pair for one faceted white panel; `seams` (edge targets) make it flush."""
    return ((lambda x, y: eval_faceted_z(pid, x, y, base_fn, cache_tok, seams)),
            crease_segments_px(pid, side, base_fn, project_uv_batch, head_sx, cache_tok, seams))


def _mesh_key(np, r, c):
    k = np.c_[np.round(r.reshape(-1, 3), 6), np.repeat(c.astype(np.float64), 3, axis=0)]
    _, inv = np.unique(k, axis=0, return_inverse=True)
    return r.reshape(-1, 3)[np.unique(inv, return_index=True)[1]], inv.reshape(-1, 3)


def _split_wh_smooth(r, c, cr, rw):
    from tools.render import face_ray as fr, face_surfaces as fsurf
    np = fh.np_mod()
    v, t = _mesh_key(np, r, c)
    if cr >= 20.0 or len(t) < 8:
        return rw._smooth_normals(v, t, cr)[2]
    n_sharp = rw._smooth_normals(v, t, cr)[2]
    n_round = rw._smooth_normals(v, t, 48.0)[2]
    vc = fr.head_to_canon(v)
    ef = np.array([fsurf.eye_floor_z(x, y, fsurf.ICHEEK_EYE_CLEAR) for x, y, _z in vc])
    on_d = np.isfinite(ef) & (vc[:, 2] <= ef + 0.08)
    td, tp = on_d[t].all(1), (~on_d)[t].all(1)
    ts, n_base = ~(td | tp), n_sharp.copy()
    if bool(on_d.any()):
        dm = td | ts
        vd_acc = np.zeros((len(v), 3), float)
        np.add.at(vd_acc, t[dm].ravel(), rw._smooth_normals(v, t[dm], 80.0)[2])
        vd_len = np.linalg.norm(vd_acc, axis=1, keepdims=True)
        has_vd, vd_nrm = (vd_len[:, 0] > 1e-12), vd_acc / np.maximum(vd_len, 1e-12)
        if bool(td.any()):
            dst_d = (np.nonzero(td)[0][:, None] * 3 + np.arange(3)[None, :]).ravel()
            tv = t[td].ravel()
            n_base[dst_d] = np.where(has_vd[tv, None], vd_nrm[tv], n_sharp[dst_d])
        if bool(tp.any()) and bool(ts.any()):
            np_tp = rw._smooth_normals(v, t[tp], cr)[2].reshape(-1, 3, 3)
            fn = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
            fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-12)
            v_to_p: dict[int, list] = {}
            for ti_p, tri_p in enumerate(t[tp]):
                for ci in range(3):
                    v_to_p.setdefault(int(tri_p[ci]), []).append(np_tp[ti_p, ci])
            for ti_s in np.nonzero(ts)[0]:
                for ci in range(3):
                    u = int(t[ti_s, ci])
                    if on_d[u] and has_vd[u]:
                        n_base[3 * ti_s + ci] = vd_nrm[u]
                    elif u in v_to_p:
                        n_base[3 * ti_s + ci] = max(v_to_p[u], key=lambda cn, f0=fn[ti_s]: float(np.dot(cn, f0)))
    bnd = np.zeros(len(v), float)
    ec: dict[tuple[int, int], int] = {}
    for a, b, d in t:
        for u, w in ((int(a), int(b)), (int(b), int(d)), (int(d), int(a))):
            e = (u, w) if u < w else (w, u)
            ec[e] = ec.get(e, 0) + 1
    for (u, w), cnt in ec.items():
        if cnt == 1:
            bnd[u] = bnd[w] = 1.0
    wt = bnd[t.ravel()][:, None]
    blended = wt * n_round + (1.0 - wt) * n_base
    n_len = np.linalg.norm(blended, axis=1, keepdims=True)
    return np.where(n_len > 1e-12, blended / np.maximum(n_len, 1e-12), n_sharp)


def porcelain_split_normals(raw, cols, crease_default, rw_mod, wh_crease=3.5):
    np = fh.np_mod()
    wh = (cols == fh.SHELL_CF).all(1) | (cols == fh.MOUTH_SCREEN).all(1)
    if not bool(wh.any()):
        return rw_mod._smooth_normals(*_mesh_key(np, raw, cols), crease_default)[2]
    out, fwc = np.zeros((len(raw) * 3, 3), np.float64), float(wh_crease)
    ao = np.logical_or.reduce([(cols == c).all(1) for c in NOSTRIL_AO_COLS]) if fwc >= 30.0 else np.zeros(len(cols), bool)
    m0, has_ao = wh | ao, bool(ao.any())
    for m, cr, sp in ((m0, 40.0 if has_ao else fwc, not has_ao), (~m0, crease_default, False)):
        ix = np.nonzero(m)[0]
        if not len(ix):
            continue
        dst = (ix[:, None] * 3 + np.arange(3)[None, :]).ravel()
        if has_ao and m is m0:
            rs = raw[ix].reshape(-1, 3)
            _, inv = np.unique(np.round(rs, 6), axis=0, return_inverse=True)
            out[dst] = rw_mod._smooth_normals(rs[np.unique(inv, return_index=True)[1]], inv.reshape(-1, 3), cr)[2]
        else:
            out[dst] = _split_wh_smooth(raw[ix], cols[ix], cr, rw_mod) if sp else rw_mod._smooth_normals(*_mesh_key(np, raw[ix], cols[ix]), cr)[2]
    return out


EYE_LASH_CURVES = (
    (((379.6, 535.1), (370.6, 514.4), (358.3, 495.8), (343.4, 483.3), (326.4, 474.6), (305.8, 471.0), (286.4, 472.3), (267.9, 477.0), (250.5, 487.0), (241.5, 498.5), (233.0, 505.4),),
     ((379.6, 535.1), (368.8, 518.3), (356.2, 502.5), (341.6, 490.5), (326.0, 482.7), (303.0, 479.0), (289.8, 480.3), (268.9, 486.4), (254.5, 494.0), (242.9, 502.4), (233.0, 505.4),), -0.3, -0.9),
    (((379.6, 535.1), (359.9, 539.5), (335.7, 546.4), (308.4, 549.2), (286.9, 545.0), (270.1, 537.3), (254.2, 524.3), (244.1, 510.0), (233.0, 505.4),),
     ((379.6, 535.1), (358.3, 536.0), (335.4, 541.8), (306.9, 544.8), (289.5, 541.4), (271.2, 532.9), (256.9, 521.9), (244.9, 508.0), (233.0, 505.4),), -0.3, -0.9),
)
_OC_EYE_ARC = (
    (291.6, 470.8), (287.9, 471.2), (277.8, 474.2), (267.8, 479.0), (258.5, 483.0), (250.5, 489.2), (244.0, 496.2), (240.0, 499.6), (236.0, 503.0), (232.8, 504.8), (230.4, 505.4), (234.5, 507.8), (239.5, 509.6), (244.5, 511.8), (248.8, 516.0), (253.6, 526.8), (262.5, 535.2), (271.5, 541.5), (281.3, 547.8), (290.9, 552.8),
)
_IC_UPPER_ARC = (
    (380.3, 534.9), (377.5, 524.0), (371.1, 512.4), (363.5, 500.8), (354.3, 490.7), (343.4, 483.3), (333.1, 476.1), (322.0, 472.3), (312.0, 469.9),
)


def _crossing(a, b, p, q):
    """Where the line through a, b crosses the segment p-q, else None."""
    d1, d2 = (b[0] - a[0], b[1] - a[1]), (q[0] - p[0], q[1] - p[1])
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-9:
        return None
    t = ((p[0] - a[0]) * d2[1] - (p[1] - a[1]) * d2[0]) / den
    u = ((p[0] - a[0]) * d1[1] - (p[1] - a[1]) * d1[0]) / den
    return (a[0] + t * d1[0], a[1] + t * d1[1]) if 0.0 <= u <= 1.0 else None


def round_eye_loop(ln, loop_pts):
    """Shape wasp-stinger eye and steep inner upper lid contours."""
    if not (ln.startswith('OCHEEK_') or ln.startswith('ICHEEK_')):
        return loop_pts
    pts = [(float(x), float(y)) for x, y in loop_pts]
    n, s = len(pts), (-1 if sum(p[0] for p in pts) < 450 * len(pts) else 1)
    arc = [(450 + s * (450 - ax), ay) for ax, ay in (_OC_EYE_ARC if ln.startswith('OCHEEK_') else _IC_UPPER_ARC)]
    arc = arc if s < 0 else list(reversed(arc))
    i0, i1 = (min(range(n), key=lambda i, q=q: math.hypot(pts[i][0] - q[0], pts[i][1] - q[1])) for q in (arc[0], arc[-1]))
    if (i1 - i0) % n > (i0 - i1) % n:
        i0, i1, arc = i1, i0, list(reversed(arc))
    return (pts[:i0] + arc + pts[i1 + 1:]) if i0 <= i1 else (arc + pts[i1 + 1:i0])


def eye_seam_mitre(ln, loop_pts):
    """Extend a cheek plate's lower-lid seam corner sharply to the lower lid line, trimming collinear bevel points."""
    if not (ln.startswith('OCHEEK_') or ln.startswith('ICHEEK_')):
        return loop_pts
    out = [(float(x), float(y)) for x, y in loop_pts]
    s = -1 if sum(p[0] for p in out) < 450 * len(out) else 1
    side = lambda a: [(450 + s * (450 - ax), ay) for ax, ay in a]
    oc, ic = side(_OC_EYE_ARC), side(_IC_UPPER_ARC)
    seam, lid = oc[-1], (max(ic[0], ic[-1], key=lambda q: q[1]), oc[-2])
    k = min(range(len(out)), key=lambda i: math.hypot(out[i][0] - seam[0], out[i][1] - seam[1]))
    if math.hypot(out[k][0] - seam[0], out[k][1] - seam[1]) < 15.0:
        a, b = out[k - 1], out[(k + 1) % len(out)]
        up, down = (a, b) if a[1] < b[1] else (b, a)
        c = _crossing(down, out[k], *lid)
        if c is not None and c[1] < out[k][1]:
            below = lambda q: q[1] > lid[0][1] + (q[0] - lid[0][0]) * (lid[1][1] - lid[0][1]) / (lid[1][0] - lid[0][0]) + 1.5
            collin = lambda ref, cur: (math.hypot(cur[0] - c[0], cur[1] - c[1]) < 9.0
                                       and abs((cur[0] - c[0]) * (ref[1] - c[1]) - (cur[1] - c[1]) * (ref[0] - c[0]))
                                       / max(math.hypot(ref[0] - c[0], ref[1] - c[1]), 1e-9) < 0.65)
            rot = out[k:] + out[:k]
            rot = [rot[0]] + (rot[1:][::-1] if up is a else rot[1:])
            rest = rot[1:]
            for _ in range(4):
                if rest and below(rest[0]) and math.hypot(rest[0][0] - c[0], rest[0][1] - c[1]) < 12.0:
                    rest = rest[1:]
            while len(rest) >= 2 and collin(rot[-1], rest[0]):
                rest = rest[1:]
            while len(rest) >= 2 and collin(rest[-2], rest[-1]):
                rest = rest[:-1]
            rot = [c] + rest
            out = [rot[0]] + rot[1:][::-1] if up is a else rot
    return out


LID_ROUND_MM, LID_NEAR_PX = (1.5, 3.0), (6.0, 12.0)


def lid_radius(ln):
    """Front `(u, v)` factor on a cheek plate's lower-lid fold radius (`None` for non-cheek plates)."""
    if not (ln.startswith('OCHEEK_') or ln.startswith('ICHEEK_')):
        return None
    from tools.render import face_fold as fold
    left = ln.endswith('_L_LOOP')
    side = lambda q: ((900.0 - q[0]) if left else q[0], q[1])
    pts = (side(max(_IC_UPPER_ARC[0], _IC_UPPER_ARC[-1], key=lambda q: q[1])), side(_OC_EYE_ARC[-1]),
           side(max(_OC_EYE_ARC, key=lambda q: abs(q[0] - 450.0))))
    lens, (r0, r1) = [math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1]) for k in range(2)], (m / fold.FOLD_MM for m in LID_ROUND_MM)

    def r(u, v):
        best = (1e18, 0, 0.0)
        for k in range(2):
            (ax, ay), (bx, by) = pts[k], pts[k + 1]
            t = min(1.0, max(0.0, ((u - ax) * (bx - ax) + (v - ay) * (by - ay)) / lens[k] ** 2))
            d = math.hypot(u - ax - t * (bx - ax), v - ay - t * (by - ay))
            best = min(best, (d, k, t))
        d, k, t = best
        q = (1.0 - t) if k == 0 else t           # 0 at the seam, 1 at its side's corner
        return 1.0 + (r0 + (r1 - r0) * q * q - 1.0) * min(1.0, max(0.0, (LID_NEAR_PX[1] - d) / (LID_NEAR_PX[1] - LID_NEAR_PX[0])))
    return r


#: The nostrils' openings (front px): centre off the midline, half-width, half-height and row; fitted to robot_face_1's
#: arched openings inside the narrowed nose so the alar wall stays intact in 3/4 view.
NOSTRIL_X, NOSTRIL_RX, NOSTRIL_RY, NOSTRIL_Y = 27.6, 15.1, 9.5, 678.7


def nose_width_px(v):
    """face_facet_specs.nose_width at the front picture's row v (px): the height its ray meets at the nose's depth."""
    from tools.render import face_facet_specs as ffs, face_ray as fr
    return ffs.nose_width(fr.project_ray_z(450.0, float(v), fr.CANONICAL_CAMERAS['front'], lambda x, y: 60.0)[0][1])


def _drawn_in(cx, cy):
    """A nose bore's column as the nose is drawn in (nose_width_px): as far in as the traced nose's edge on its side
    moves at its row, so it keeps its inset from the edge."""
    from tools.render import face_contours as fcon
    lp, sd = fcon.traced_loop('NOSE_LOOP'), (-1.0 if cx < 450.0 else 1.0)
    us = [a[0] + (cy - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) for a, b in zip(lp, lp[1:] + lp[:1]) if (a[1] - cy) * (b[1] - cy) <= 0.0 and a[1] != b[1]]
    half = max([sd * (u - 450.0) for u in us] or [0.0])
    return 450.0 + sd * max(0.0, abs(cx - 450.0) - half * (1.0 - nose_width_px(cy)))


def sculpt_nose_holes(raw_holes, sx):
    """Build nose bores (drawn in with the nose, _drawn_in) plus strictly two arched rounded elliptical nostrils."""
    return tuple((450 + (-1 if cx < 450 else 1) * NOSTRIL_X * sx, NOSTRIL_Y, NOSTRIL_RX * sx, NOSTRIL_RY,
                  (-1 if cx < 450 else 1) * 0.36, 0) if (cy > 662 and abs(cx - 450) > 10) else (_drawn_in(cx, cy), cy, h[2] * sx, h[3], h[4], h[5])
                 for h in raw_holes for cx, cy in ((450 + (h[0] - 450) * sx, float(h[1])),)
                 if not (cy > 662 and abs(cx - 450) <= 10))
