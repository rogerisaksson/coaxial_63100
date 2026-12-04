"""Conformal piecewise-planar architectural facets, crease recovery and sharp normals for white panels."""
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import face_honeycomb as fh  # noqa: E402

FACET_SPECS = {
    'brow': (
        True,
        ((12, 182, 0), (25, 182, 0), (40, 179.5, 0), (53, 173, 0), (57, 162, 0), (55.5, 150, 0),
         (37.5, 149, 0), (25.5, 149, 0), (2, 152, 0), (25.5, 172.5, 0.14), (36.5, 166.5, 0.24), (46.5, 161.5, 0.14)),
        ((0, 8, 9), (0, 9, 1), (1, 9, 10), (1, 10, 2), (2, 10, 3), (3, 10, 11), (3, 11, 4),
         (4, 11, 5), (11, 6, 5), (10, 6, 11), (7, 6, 10), (7, 10, 9), (8, 7, 9)),
    ),
    'ocheek': (
        True,
        ((31, 163, 0), (49, 162, 0), (58, 152, 0), (58, 135, 0), (55, 121, 0), (49.5, 113, 0.08), (41, 106, 0.05),
         (27, 103, 0), (27, 124.5, 0), (35, 143, 0.90), (41.5, 152, 0.08), (50, 146, 0.16), (45.5, 134, 0.26), (41.5, 122, 0.30)),
        ((0, 9, 10), (0, 10, 1), (1, 10, 11), (1, 11, 2), (2, 11, 3), (9, 12, 10), (10, 12, 11), (11, 12, 3),
         (9, 8, 13), (9, 13, 12), (3, 12, 13), (3, 13, 4), (4, 13, 5), (5, 13, 6), (6, 13, 7), (7, 13, 8)),
    ),
    'nose': (
        True,
        ((0, 162, 0), (2.4, 162, 0), (5.8, 162, 0), (0, 148, 0), (2.8, 148, 0), (6.2, 148, 0),
         (0, 139, 0), (3.0, 139, 0), (9.6, 139, 0), (0, 132.5, 0), (3.2, 132.5, 0), (10.2, 132.5, 0),
         (0, 122, 0), (3.6, 122, 0), (10.4, 122, 0), (0, 113, 0), (4.0, 113, 0), (10.4, 113, 0),
         (0, 108.5, 0), (4.8, 108.5, 0), (10.5, 108.5, 0), (0, 103.2, 0), (5.2, 103.2, 0), (11.2, 103.2, 0),
         (0, 97.5, 0), (12.2, 97.5, 0)),
        ((0, 3, 4), (0, 4, 1), (1, 4, 5), (1, 5, 2), (3, 6, 7), (3, 7, 4), (4, 7, 8), (4, 8, 5),
         (6, 9, 10), (6, 10, 7), (7, 10, 11), (7, 11, 8), (9, 12, 13), (9, 13, 10), (10, 13, 14), (10, 14, 11),
         (12, 15, 16), (12, 16, 13), (13, 16, 17), (13, 17, 14), (15, 18, 19), (15, 19, 16), (16, 19, 20), (16, 20, 17),
         (18, 21, 22), (18, 22, 19), (19, 22, 23), (19, 23, 20), (21, 24, 22), (24, 25, 22), (22, 25, 23)),
    ),
}

NOSTRIL_AO_COLS = (
    (245, 245, 242), (238, 238, 236), (226, 226, 226), (208, 208, 210),
    (182, 183, 186), (148, 150, 154), (112, 114, 119), (80, 82, 87),
)

_POLY_CACHE: dict[tuple, tuple] = {}


def _eye_soft_w(ax, fy):
    fa, f_y = abs(float(ax)), float(fy)
    t = max(0.0, min(1.0, (1.38 - math.hypot((fa - 25.0) / 16.5, (f_y - 140.0) / 13.0)) / 0.58))
    w = t * t * (3.0 - 2.0 * t)
    if fa <= 13.5 and f_y <= 115.5:
        tn = max(0.0, min(1.0, (115.5 - f_y) / 7.5))
        return max(w, tn * tn * (3.0 - 2.0 * tn))
    return w


def _plane_coeffs(p0, p1, p2):
    x0, y0, z0, x1, y1, z1, x2, y2, z2 = (*p0, *p1, *p2)
    det = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
    if abs(det) < 1e-12:
        return (0.0, 0.0, (z0 + z1 + z2) / 3.0)
    a = ((z1 - z0) * (y2 - y0) - (z2 - z0) * (y1 - y0)) / det
    b = ((x1 - x0) * (z2 - z0) - (x2 - x0) * (z1 - z0)) / det
    return (a, b, z0 - a * x0 - b * y0)


def _poly_data(pid, base_fn, cache_tok=None):
    key = (pid, cache_tok)
    if cache_tok is not None and key in _POLY_CACHE:
        return _POLY_CACHE[key]
    abs_x, vspec, tris = FACET_SPECS[pid]
    pts3 = [(vx, vy, float(base_fn(vx, vy)) + dz) for vx, vy, dz in vspec]
    if not abs_x:
        by_xy = {(round(vx, 3), round(vy, 3)): i for i, (vx, vy, _dz) in enumerate(vspec)}
        pts3 = [(vx, vy, 0.5 * (pts3[i][2] + pts3[j][2])) if (j := by_xy.get((round(-vx, 3), round(vy, 3)))) is not None and j != i else pts3[i]
                for i, (vx, vy, _dz) in enumerate(vspec)]
    t_info = []
    for a, b, c in tris:
        p0, p1, p2 = pts3[a], pts3[b], pts3[c]
        den = (p1[1] - p2[1]) * (p0[0] - p2[0]) + (p2[0] - p1[0]) * (p0[1] - p2[1])
        t_info.append((p0[0], p0[1], p1[0], p1[1], p2[0], p2[1], den, *_plane_coeffs(p0, p1, p2),
                       (p0[0] + p1[0] + p2[0]) / 3.0, (p0[1] + p1[1] + p2[1]) / 3.0))
    res = (abs_x, pts3, tris, tuple(t_info))
    if cache_tok is not None:
        if len(_POLY_CACHE) > 64:
            _POLY_CACHE.clear()
        _POLY_CACHE[key] = res
    return res


def eval_faceted_z(pid, x, y, base_fn, cache_tok=None):
    """Evaluate C0 piecewise-planar `Z(x, y)` blending smoothly into `base_fn` near eyes."""
    abs_x, _pts3, _tris, t_info = _poly_data(pid, base_fn, cache_tok)
    qx, qy = (abs(float(x)) if abs_x else float(x)), float(y)
    best_d2, z_f = 1e18, 0.0
    for x0, y0, x1, y1, x2, y2, den, pa, pb, pc, cx, cy in t_info:
        if abs(den) < 1e-12:
            continue
        w0 = ((y1 - y2) * (qx - x2) + (x2 - x1) * (qy - y2)) / den
        w1 = ((y2 - y0) * (qx - x2) + (x0 - x2) * (qy - y2)) / den
        if w0 >= -1e-6 and w1 >= -1e-6 and (1.0 - w0 - w1) >= -1e-6:
            z_f = pa * qx + pb * qy + pc
            break
        d2 = (qx - cx) ** 2 + (qy - cy) ** 2
        if d2 < best_d2:
            best_d2, z_f = d2, pa * qx + pb * qy + pc
    w = _eye_soft_w(qx, qy)
    return (w * float(base_fn(x, y)) + (1.0 - w) * z_f) if w > 1e-4 else z_f


def crease_segments_px(pid, side, base_fn, project_uv_batch, head_sx, cache_tok=None):
    """Return interior 3D crease segments outside the soft periorbital zone."""
    np = fh.np_mod()
    abs_x, pts3, tris, _t_info = _poly_data(pid, base_fn, cache_tok)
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
    keep = lambda u, v: _eye_soft_w(0.5 * (pts3[u][0] + pts3[v][0]), 0.5 * (pts3[u][1] + pts3[v][1])) < 0.35
    return tuple((uv[u], uv[v]) for (u, v), adj in e_adj.items()
                 if len(adj) == 2 and keep(u, v) and float(np.dot(nrms[adj[0]], nrms[adj[1]])) < 0.9985)


def faceted_args(pid, side, base_fn, project_uv_batch, head_sx, cache_tok=None):
    """Return `(eval_z, crease_segs_px)` pair for one faceted white panel."""
    return (lambda x, y: eval_faceted_z(pid, x, y, base_fn, cache_tok)), crease_segments_px(pid, side, base_fn, project_uv_batch, head_sx, cache_tok)


def _q2d(v, a, b, c):
    ax, ay, bx, by, cx, cy = v[a][0], v[a][1], v[b][0], v[b][1], v[c][0], v[c][1]
    return ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) / max(
        (bx - ax) ** 2 + (by - ay) ** 2 + (cx - bx) ** 2 + (cy - by) ** 2 + (ax - cx) ** 2 + (ay - cy) ** 2, 1e-18)


def _ccw2(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _seg_hit(p0, p1, q0, q1):
    dx, dy, ex, ey = p1[0] - p0[0], p1[1] - p0[1], q1[0] - q0[0], q1[1] - q0[1]
    den = dx * ey - dy * ex
    if abs(den) < 1e-12:
        return None
    rx, ry = q0[0] - p0[0], q0[1] - p0[1]
    t, u = (rx * ey - ry * ex) / den, (rx * dy - ry * dx) / den
    return (t, u, (p0[0] + t * dx, p0[1] + t * dy)) if (1e-5 < t < 1.0 - 1e-5 and 1e-5 < u < 1.0 - 1e-5) else None


def _earclip_chain(v2, chain):
    pts, out = list(chain), []
    if len(pts) < 3:
        return out
    if sum(v2[pts[i]][0] * v2[pts[(i + 1) % len(pts)]][1] - v2[pts[(i + 1) % len(pts)]][0] * v2[pts[i]][1] for i in range(len(pts))) < 0.0:
        pts.reverse()
    guard = len(pts) * len(pts) + 8
    while len(pts) > 3 and guard > 0:
        guard -= 1
        n, best_i, best_q = len(pts), -1, -1e9
        for i in range(n):
            a, b, c = pts[(i - 1) % n], pts[i], pts[(i + 1) % n]
            if _ccw2(v2[a], v2[b], v2[c]) <= 1e-7:
                continue
            pa, pb, pc = v2[a], v2[b], v2[c]
            if not any(_ccw2(pa, pb, v2[k]) >= -1e-7 and _ccw2(pb, pc, v2[k]) >= -1e-7 and _ccw2(pc, pa, v2[k]) >= -1e-7 for k in pts if k not in (a, b, c)):
                if (q := _q2d(v2, a, b, c)) > best_q:
                    best_q, best_i = q, i
        if best_i < 0:
            break
        out.append((pts[(best_i - 1) % n], pts[best_i], pts[(best_i + 1) % n]))
        pts.pop(best_i)
    if len(pts) == 3 and _ccw2(v2[pts[0]], v2[pts[1]], v2[pts[2]]) > 1e-9:
        out.append((pts[0], pts[1], pts[2]))
    return out


def _ek(u, v):
    return (u, v) if u < v else (v, u)


def _insert_point(v2, tris, out_uv, bc, lck, hce, pt, snap_r=2.1):
    bi, bd = -1, snap_r
    for i, p in enumerate(v2):
        if (d := math.hypot(p[0] - pt[0], p[1] - pt[1])) < bd:
            bd, bi = d, i
    if bi >= 0:
        return bi, tris, bc, out_uv
    for ti, (a, b, c) in enumerate(tris):
        pa, pb, pc = v2[a], v2[b], v2[c]
        ar = _ccw2(pa, pb, pc)
        if ar <= 1e-9:
            continue
        w0, w1, w2 = _ccw2(pb, pc, pt) / ar, _ccw2(pc, pa, pt) / ar, _ccw2(pa, pb, pt) / ar
        if w0 >= -1e-4 and w1 >= -1e-4 and w2 >= -1e-4:
            for ea, eb, wo in ((a, b, w2), (b, c, w0), (c, a, w1)):
                if _ek(ea, eb) in hce:
                    continue
                p0, p1 = v2[ea], v2[eb]
                dx, dy = p1[0] - p0[0], p1[1] - p0[1]
                el = math.hypot(dx, dy)
                if el > 1e-6 and abs(wo * ar) / el < 0.65:
                    tp = max(0.08, min(0.92, ((pt[0] - p0[0]) * dx + (pt[1] - p0[1]) * dy) / (el * el)))
                    nid = len(v2)
                    v2.append((p0[0] + tp * dx, p0[1] + tp * dy))
                    nb = len(bc)
                    for k in range(nb):
                        u0, u1 = bc[k], bc[(k + 1) % nb]
                        if {u0, u1} == {ea, eb}:
                            fb, o0, o1 = (tp if u0 == ea else 1.0 - tp), out_uv[k], out_uv[(k + 1) % nb]
                            bc = bc[:k + 1] + [nid] + bc[k + 1:]
                            out_uv = out_uv[:k + 1] + [(o0[0] + fb * (o1[0] - o0[0]), o0[1] + fb * (o1[1] - o0[1]))] + out_uv[k + 1:]
                            break
                    if (ke := _ek(ea, eb)) in lck:
                        lck.discard(ke); lck.update((_ek(ea, nid), _ek(nid, eb)))
                    nxt = []
                    for ta, tb, tc in tris:
                        if {ea, eb} <= {ta, tb, tc}:
                            nxt += [(ta, nid, tc), (nid, tb, tc)] if {ta, tb} == {ea, eb} else ([(ta, tb, nid), (ta, nid, tc)] if {tb, tc} == {ea, eb} else [(ta, tb, nid), (nid, tb, tc)])
                        else:
                            nxt.append((ta, tb, tc))
                    return nid, nxt, bc, out_uv
            nid = len(v2)
            v2.append((float(pt[0]), float(pt[1])))
            return nid, tris[:ti] + [(a, b, nid), (b, c, nid), (c, a, nid)] + tris[ti + 1:], bc, out_uv
    return -1, tris, bc, out_uv


def _recover_edge(v2, tris, lck, u, v):
    if u == v or any({u, v} <= {a, b, c} for a, b, c in tris):
        if u != v:
            lck.add(_ek(u, v))
        return tris
    pu, pv = v2[u], v2[v]
    dx, dy = pv[0] - pu[0], pv[1] - pu[1]
    sl = math.hypot(dx, dy)
    if sl < 1e-6:
        return tris
    mids = sorted((t, i) for i, p in enumerate(v2) if i not in (u, v)
                  and 1e-4 < (t := ((p[0] - pu[0]) * dx + (p[1] - pu[1]) * dy) / (sl * sl)) < 1.0 - 1e-4
                  and abs((p[0] - pu[0]) * dy - (p[1] - pu[1]) * dx) / sl < 0.45)
    if mids:
        ch = [u] + [i for _, i in mids] + [v]
        for a, b in zip(ch[:-1], ch[1:]):
            tris = _recover_edge(v2, tris, lck, a, b)
        return tris
    xe, bt = set(), set()
    for ti, (a, b, c) in enumerate(tris):
        for ea, eb in ((a, b), (b, c), (c, a)):
            if u not in (ea, eb) and v not in (ea, eb) and _seg_hit(pu, pv, v2[ea], v2[eb]) is not None:
                if _ek(ea, eb) in lck:
                    return tris
                xe.add(_ek(ea, eb)); bt.add(ti)
    if not bt:
        return tris
    for ti, (a, b, c) in enumerate(tris):
        if any(_ek(ea, eb) in xe for ea, eb in ((a, b), (b, c), (c, a))):
            bt.add(ti)
    de: dict[tuple[int, int], int] = {}
    for ti in bt:
        a, b, c = tris[ti]
        for ea, eb in ((a, b), (b, c), (c, a)):
            if (eb, ea) in de:
                del de[(eb, ea)]
            else:
                de[(ea, eb)] = 1
    nv = {a: b for a, b in de}
    if u not in nv or v not in nv:
        return tris
    def _walk(s, e):
        ch, cur = [s], s
        for _ in range(len(nv) + 2):
            if (cur := nv.get(cur, -1)) < 0:
                return []
            ch.append(cur)
            if cur == e:
                return ch
        return []
    c1, c2 = _walk(u, v), _walk(v, u)
    if not c1 or not c2 or len(c1) + len(c2) - 2 != len(nv):
        return tris
    t1, t2 = _earclip_chain(v2, c1), _earclip_chain(v2, c2)
    if len(t1) != len(c1) - 2 or len(t2) != len(c2) - 2:
        return tris
    lck.add(_ek(u, v))
    return [t for ti, t in enumerate(tris) if ti not in bt] + t1 + t2


def refine_cap_with_creases(v2, tris, out_uv, b_chain, hole_ce, crease_segs=(), max_edge=10.5, rim_edge=5.2):
    """Adaptive constrained Delaunay refinement: fine along rims, eye slits and nose tip."""
    d2 = lambda a, b: (v2[a][0] - v2[b][0]) ** 2 + (v2[a][1] - v2[b][1]) ** 2
    lim2, rlim2 = float(max_edge) ** 2, float(rim_edge) ** 2
    lck = set(hole_ce) | {_ek(b_chain[k], b_chain[(k + 1) % len(b_chain)]) for k in range(len(b_chain))}
    is_e = lambda p: 222.0 <= p[0] <= 678.0 and 470.0 <= -p[1] <= 550.0
    is_n = lambda p: 404.0 <= p[0] <= 496.0 and 636.0 <= -p[1] <= 692.0

    def flip_all():
        lk = lck | {_ek(b_chain[k], b_chain[(k + 1) % len(b_chain)]) for k in range(len(b_chain))}
        for _ in range(50):
            he = {e: v for ti, (a, b, c) in enumerate(tris) for e, v in (((a, b), (ti, c)), ((b, c), (ti, a)), ((c, a), (ti, b)))}
            ue, used, fl = {_ek(u, v) for u, v in he}, set(), 0
            for (a, b), (t1, c) in list(he.items()):
                if a < b and (a, b) not in lk and (b, a) in he:
                    t2, d = he[(b, a)]
                    cd = _ek(c, d)
                    if t1 not in used and t2 not in used and c != d and cd not in ue and min(
                            _q2d(v2, d, c, a), _q2d(v2, c, d, b)) > max(1e-5, min(_q2d(v2, a, b, c), _q2d(v2, b, a, d)) + 1e-5):
                        tris[t1], tris[t2], fl = (d, c, a), (c, d, b), fl + 1
                        used.update((t1, t2)); ue.discard((a, b)); ue.add(cd)
            if not fl:
                break

    def relax_in():
        fxd = set(b_chain) | {u for e in lck for u in e}
        for _ in range(3):
            adj, inc = {}, {}
            for ti, t in enumerate(tris):
                for u in t:
                    adj.setdefault(u, set()).update(t); inc.setdefault(u, []).append(ti)
            for u, nb in adj.items():
                nb.discard(u)
                if u not in fxd and len(nb) > 2:
                    p0, n = v2[u], len(nb)
                    v2[u] = (0.45 * p0[0] + 0.55 * sum(v2[w][0] for w in nb) / n, 0.45 * p0[1] + 0.55 * sum(v2[w][1] for w in nb) / n)
                    if any(_q2d(v2, *tris[ti]) <= 1e-4 for ti in inc[u]):
                        v2[u] = p0

    flip_all()
    if crease_segs:
        clipped, nb = [], len(b_chain)
        for p0, p1 in crease_segs:
            hits = [(h[0], h[2]) for k in range(nb) if (h := _seg_hit(p0, p1, v2[b_chain[k]], v2[b_chain[(k + 1) % nb]])) is not None]
            pts_c = [(0.0, p0)] + sorted(hits, key=lambda x: x[0]) + [(1.0, p1)]
            for (_, a_pt), (_, b_pt) in zip(pts_c[:-1], pts_c[1:]):
                if math.hypot(b_pt[0] - a_pt[0], b_pt[1] - a_pt[1]) < 2.2:
                    continue
                mid = (0.5 * (a_pt[0] + b_pt[0]), 0.5 * (a_pt[1] + b_pt[1]))
                if any(_ccw2(v2[b], v2[c], mid) >= -1e-4 and _ccw2(v2[c], v2[a], mid) >= -1e-4 and _ccw2(v2[a], v2[b], mid) >= -1e-4 for a, b, c in tris):
                    clipped.append((a_pt, b_pt))
        for a_pt, b_pt in clipped:
            ia, tris, b_chain, out_uv = _insert_point(v2, tris, out_uv, b_chain, lck, hole_ce, a_pt, 2.2)
            ib, tris, b_chain, out_uv = _insert_point(v2, tris, out_uv, b_chain, lck, hole_ce, b_pt, 2.2)
            if ia >= 0 and ib >= 0 and ia != ib:
                tris = _recover_edge(v2, tris, lck, ia, ib)
        flip_all()

    for _ in range(3):
        mids, nb_c, no_v, nb, nlck = {}, [], [], len(b_chain), set(lck)
        def _mid(u, v):
            key = _ek(u, v)
            if key not in mids:
                mids[key] = len(v2)
                v2.append((0.5 * (v2[u][0] + v2[v][0]), 0.5 * (v2[u][1] + v2[v][1])))
                if key in nlck:
                    nlck.discard(key); nlck.update((_ek(u, mids[key]), _ek(mids[key], v)))
            return mids[key]
        for k in range(nb):
            u, v = b_chain[k], b_chain[(k + 1) % nb]
            nb_c.append(u); no_v.append(out_uv[k])
            bl2 = rlim2 if (is_e(v2[u]) or is_e(v2[v]) or is_n(v2[u]) or is_n(v2[v])) else 64.0
            if _ek(u, v) not in hole_ce and d2(u, v) > bl2:
                nb_c.append(_mid(u, v))
                no_v.append((0.5 * (out_uv[k][0] + out_uv[(k + 1) % nb][0]), 0.5 * (out_uv[k][1] + out_uv[(k + 1) % nb][1])))
        b_chain, out_uv = nb_c, no_v
        for a, b, c in tris:
            for u, v in ((a, b), (b, c), (c, a)):
                if _ek(u, v) not in hole_ce and d2(u, v) > (42.0 if (is_n(v2[u]) and is_n(v2[v])) else lim2):
                    _mid(u, v)
        if not mids:
            break
        lck, nxt = nlck, []
        for a, b, c in tris:
            m0, m1, m2 = mids.get(_ek(a, b)), mids.get(_ek(b, c)), mids.get(_ek(c, a))
            cnt = (m0 is not None) + (m1 is not None) + (m2 is not None)
            if cnt == 0:
                nxt.append((a, b, c))
            elif cnt == 3:
                assert m0 is not None and m1 is not None and m2 is not None
                nxt += [(a, m0, m2), (m0, b, m1), (m2, m1, c), (m0, m1, m2)]
            elif cnt == 1:
                x, y, z, m = (a, b, c, m0) if m0 is not None else ((b, c, a, m1) if m1 is not None else (c, a, b, m2))
                assert m is not None
                nxt += [(x, m, z), (m, y, z)]
            else:
                x, y, z, ma, mb = (a, b, c, m0, m1) if m2 is None else ((b, c, a, m1, m2) if m0 is None else (c, a, b, m2, m0))
                assert ma is not None and mb is not None
                nxt += [(ma, y, mb)] + ([(x, ma, mb), (x, mb, z)] if d2(x, mb) <= d2(z, ma) else [(x, ma, z), (ma, mb, z)])
        tris = nxt
        flip_all(); relax_in(); flip_all()
    return tris, b_chain, out_uv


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
    (((373.5, 535), (367.5, 513.5), (356.5, 494.5), (341.5, 482.5), (324, 475.5), (303.5, 474), (284, 475.5), (265.5, 479.2), (249, 490.2), (233, 502.4), (213.5, 501.8)),
     ((373.5, 535), (365, 517), (353.5, 501), (339, 489.5), (323, 483.5), (303.5, 482.5), (285.5, 484), (268.5, 488.2), (252.5, 497.5), (236.5, 505.8), (213.5, 501.8)), -0.3, -0.9),
    (((373.5, 535), (354, 540.5), (330, 543.8), (303.5, 543.8), (282.5, 538.8), (266, 532), (252, 518), (236.5, 508.8), (213.5, 501.8)),
     ((373.5, 535), (353, 536.8), (330, 539.2), (303.5, 539.2), (284.5, 534.8), (268, 528), (254, 515), (238.5, 506.8), (213.5, 501.8)), -0.3, -0.9),
)
_OC_EYE_ARC = (
    (286, 473), (275.5, 475.2), (265.5, 479), (257, 483.8), (249, 490.2),
    (241.5, 497.2), (233, 502.4), (224.5, 503.8), (217, 502.4), (213.5, 501.8),
    (219.5, 505), (228.5, 507.6), (237, 509), (244.5, 512), (251.5, 518.5),
    (259.5, 526.8), (267.5, 533.8), (277, 539.5), (287.5, 544),
)
_IC_UPPER_ARC = (
    (374.5, 536), (372.5, 524), (368, 511.5), (361, 500), (352, 490),
    (341.5, 482.5), (330.5, 477), (319.5, 473.8), (309.5, 472.2),
)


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


def sculpt_nose_holes(raw_holes, sx):
    """Build nose bores plus strictly two arched rounded elliptical nostrils."""
    return tuple((450 + (-1 if cx < 450 else 1) * 27.6 * sx, 673.0, 14.6 * sx, 8.6,
                  (-1 if cx < 450 else 1) * 0.36, 0) if (cy > 662 and abs(cx - 450) > 10) else (cx, cy, h[2] * sx, h[3], h[4], h[5])
                 for h in raw_holes for cx, cy in ((450 + (h[0] - 450) * sx, float(h[1])),)
                 if not (cy > 662 and abs(cx - 450) <= 10))
