"""Conformal piecewise-planar architectural facets, crease recovery and sharp normals for white panels."""
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import face_honeycomb as fh  # noqa: E402
from tools.render.face_facet_specs import FACET_SPECS  # noqa: E402



_POLY_CACHE: dict[tuple, tuple] = {}



def _nostril_ao_cols(radius=2.44, depth=2.0, shrink=0.6, n=16, grid=160):
    """The light reaching each band of a nostril's rounded rim (quarter-ellipse profile: radius R (1 - s sin a), depth
    D (1 - cos a), a over a quarter turn; the design bore R 2.44 mm, the rim 2 mm deep): the cosine-weighted share of the
    directions about the band's normal that leave through the opening (a bowl: those crossing the rim's plane inside its
    radius), as the shell's colour that much darker."""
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


#: The nostrils' vault (mm deep, bored up into the nose: a pocket behind its 2.75 mm shell holds the floor) narrowing
#: to (1 - shrink) of the opening at its foot: a deep inward vault that reads dark as robot_face_1's (the user's ask).
NOSTRIL_RIM_DEPTH_MM, NOSTRIL_RIM_SHRINK = 4.0, 0.4
NOSTRIL_AO_COLS = _nostril_ao_cols(depth=NOSTRIL_RIM_DEPTH_MM, shrink=NOSTRIL_RIM_SHRINK)

#: The plates whose facets blend into their law about the eye; every other faceted plate stays planes there.
EYE_BLENDED = ()
#: Faceted plates that rest on the eye's display grown by its clearance where they would dip behind it (the inner
#: cheek's way): the facets stay planes, the clearance shell takes over past their kink, no blend.
EYE_FLOORED = ('ocheek',)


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
    """Vertex weights of the facet plane at `(qx, qy)`: the facet holding it, else the facet nearest it (by its edges:
    the nearest centre can be a far facet's, whose plane steps away from its neighbours' past the network)."""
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


def _poly_data(pid, base_fn, cache_tok=None, seams=()):
    key = (pid, cache_tok, hash(seams))
    if cache_tok is not None and key in _POLY_CACHE:
        return _POLY_CACHE[key]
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


def eval_faceted_z(pid, x, y, base_fn, cache_tok=None, seams=()):
    """Evaluate C0 piecewise-planar `Z(x, y)` blending smoothly into `base_fn` near eyes."""
    abs_x, _pts3, _tris, t_info = _poly_data(pid, base_fn, cache_tok, seams)
    qx, qy = (abs(float(x)) if abs_x else float(x)), float(y)
    best_d2, z_f = 1e18, 0.0
    for x0, y0, x1, y1, x2, y2, den, pa, pb, pc in t_info:
        if abs(den) < 1e-12:
            continue
        w0 = ((y1 - y2) * (qx - x2) + (x2 - x1) * (qy - y2)) / den
        w1 = ((y2 - y0) * (qx - x2) + (x0 - x2) * (qy - y2)) / den
        if w0 >= -1e-6 and w1 >= -1e-6 and (1.0 - w0 - w1) >= -1e-6:
            z_f = pa * qx + pb * qy + pc
            break
        d2 = _tri_d2(qx, qy, x0, y0, x1, y1, x2, y2)
        if d2 < best_d2:
            best_d2, z_f = d2, pa * qx + pb * qy + pc
    if pid in EYE_FLOORED:
        from tools.render import face_surfaces as fsurf
        z_f = max(z_f, fsurf.eye_floor_z(x, y, fsurf.ICHEEK_EYE_CLEAR))
    w = _eye_soft_w(qx, qy) if pid in EYE_BLENDED else 0.0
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
    return segs + (_floor_kinks(pid, side, base_fn, project_uv_batch, cache_tok, seams) if pid in EYE_FLOORED else ())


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
    for line in contourpy.contour_generator(xs, ys, gap).lines(0.0):
        q = np.asarray(line, float)[::8]
        if len(q) < 2:
            continue
        z = np.array([fsurf.eye_floor_z(sgn * a, b, fsurf.ICHEEK_EYE_CLEAR) for a, b in q])
        us, vs, _w, _h = project_uv_batch(np.c_[sgn * q[:, 0], q[:, 1], z], 'front')
        out += [((float(us[i]), -float(vs[i])), (float(us[i + 1]), -float(vs[i + 1]))) for i in range(len(q) - 1)]
    return tuple(out)


def _facet_only(pid, x, y, base_fn, cache_tok, seams):
    """The facets' own z at (x, y), no floor."""
    abs_x, _pts3, _tris, t_info = _poly_data(pid, base_fn, cache_tok, seams)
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


def faceted_args(pid, side, base_fn, project_uv_batch, head_sx, cache_tok=None, seams=()):
    """Return `(eval_z, crease_segs_px)` pair for one faceted white panel; `seams` (edge targets) make it flush."""
    return ((lambda x, y: eval_faceted_z(pid, x, y, base_fn, cache_tok, seams)),
            crease_segments_px(pid, side, base_fn, project_uv_batch, head_sx, cache_tok, seams))


def _mesh_key(np, r, c):
    k = np.c_[np.round(r.reshape(-1, 3), 6), np.repeat(c.astype(np.float64), 3, axis=0)]
    _, inv = np.unique(k, axis=0, return_inverse=True)
    return r.reshape(-1, 3)[np.unique(inv, return_index=True)[1]], inv.reshape(-1, 3)


def _split_wh_smooth(r, c, cr, rw):
    np = fh.np_mod()
    v, t = _mesh_key(np, r, c)
    if cr >= 20.0 or len(t) < 8:
        return rw._smooth_normals(v, t, cr)[2]
    p = list(range(len(v)))

    def find(i):
        while p[i] != i:
            p[i] = p[p[i]]; i = p[i]
        return i

    for a, b, d in t:
        p[find(int(b))] = p[find(int(d))] = find(int(a))
    rt = np.array([find(int(x[0])) for x in t], np.int64)
    uq, cnt = np.unique(rt, return_counts=True)
    if len(uq) < 2 or int(cnt.max()) < int(1.25 * cnt.min()):
        return rw._smooth_normals(v, t, cr)[2]
    big, out = int(uq[int(np.argmax(cnt))]), np.zeros((len(t) * 3, 3), np.float64)
    for is_b, deg in ((True, cr), (False, 48.0)):
        sub = np.nonzero((rt == big) if is_b else (rt != big))[0]
        if len(sub):
            out[(sub[:, None] * 3 + np.arange(3)[None, :]).ravel()] = rw._smooth_normals(*_mesh_key(np, r[sub], c[sub]), deg)[2]
    return out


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
    (287.9, 469.5), (277.8, 472.1), (267.8, 476.8), (258.5, 480.3), (250.5, 487.0), (244.7, 494.9), (241.5, 498.5), (237.7, 502.5), (235.1, 504.6), (233.0, 505.4), (236.8, 507.4), (241.1, 508.9), (245.3, 510.6), (249.0, 514.4), (253.6, 524.7), (262.5, 533.1), (271.5, 539.3), (281.3, 545.9), (290.9, 551.2),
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
    """A cheek plate's outline with its corner on the seam between the cheeks under the eye run straight on to the
    lower lid's line (from the inner cheek's arc's lower end to the outer cheek's arc point beside the seam, whose last
    point lies on the seam), the bevel's points under that line giving way: both cheeks' corners sharp on the eye's
    edge, as robot_face_1's, not bevelled 6 px short of it. The partition cuts the plain outlines; this is the plates'."""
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
            rot = out[k:] + out[:k]
            rot = [rot[0]] + (rot[1:][::-1] if up is a else rot[1:])       # the seam's corner, then toward the eye
            rest = rot[1:]
            for _ in range(4):                       # the bevel's points under the lid's line give way to the corner
                if rest and below(rest[0]) and math.hypot(rest[0][0] - c[0], rest[0][1] - c[1]) < 12.0:
                    rest = rest[1:]
            rot = [c] + rest                         # the seam's old corner on the line to it: the corner takes its place
            out = [rot[0]] + rot[1:][::-1] if up is a else rot
    return out


#: The lower lid rolls softly into the eye's socket (the user: a large round at either end, least at the panel gap):
#: the cheeks' fold round there grows from LID_ROUND_MM[0] at the seam between them to LID_ROUND_MM[1] (mm) at the
#: eye's corners, as the square of the way along the lid; past LID_NEAR_PX (front px, full to fading out) off the lid
#: the plain fold (face_fold.FOLD_MM).
LID_ROUND_MM, LID_NEAR_PX = (1.5, 3.0), (6.0, 12.0)


def lid_radius(ln):
    """(u, v) front px -> the factor on a cheek plate's fold round there (1 off the lower lid), None for other plates:
    the lid from the inner cheek arc's lower end through the seam (the outer cheek arc's last point) to the eye's tail
    (that arc's outermost point)."""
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


#: The nostrils' openings (front px): centre off the midline, half-width, half-height and row; larger, grown outward
#: as robot_face_1's reach further out, their inner ends 13.5 px off the midline as before (the columella's crease
#: lies at about 8.4).
NOSTRIL_X, NOSTRIL_RX, NOSTRIL_RY, NOSTRIL_Y = 29.3, 16.4, 11.0, 678.7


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
