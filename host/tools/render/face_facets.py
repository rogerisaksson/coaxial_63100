"""Conformal piecewise-planar architectural facets, crease recovery and sharp normals for white panels."""
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import face_honeycomb as fh  # noqa: E402

#: Raytrace-matched Hough facet polyhedra `(abs_x, verts_xy_dz, tris)` in canonical mm.
#: Outer loops strictly enclose panel bboxes (0 fallback cliffs); interior vertices lie on the hull.
FACET_SPECS = {
    'brow': (
        True,
        (
            (2.0, 182.0, 0.0), (23.0, 182.0, 0.0), (47.0, 178.0, 0.0), (57.0, 166.0, 0.0),
            (55.5, 150.0, 0.0), (33.5, 149.0, 0.0), (21.0, 149.0, 0.0), (2.0, 149.0, 0.0),
            (31.5, 168.5, 0.0),
        ),
        (
            (0, 7, 8), (0, 8, 1), (1, 8, 2), (2, 8, 3),
            (8, 4, 3), (8, 5, 4), (8, 6, 5), (7, 6, 8),
        ),
    ),
    'ocheek': (
        True,
        (
            (27.0, 163.0, 0.0), (50.0, 162.0, 0.0), (58.0, 152.0, 0.0), (58.0, 134.0, 0.0),
            (55.0, 121.0, 0.0), (49.5, 113.0, 0.15), (41.0, 106.0, 0.10), (27.0, 103.0, 0.0),
            (27.0, 124.5, 0.0), (27.0, 145.5, 0.0),
            (37.5, 151.5, 0.0), (48.0, 138.5, 0.10), (42.5, 124.0, 0.30),
        ),
        (
            (0, 9, 10), (0, 10, 1), (10, 9, 11), (10, 11, 1), (1, 11, 2), (2, 11, 3),
            (9, 8, 12), (9, 12, 11), (3, 11, 12), (3, 12, 4), (4, 12, 5),
            (5, 12, 6), (6, 12, 7), (7, 12, 8),
        ),
    ),
}

_POLY_CACHE: dict[tuple, tuple] = {}


def _eye_soft_w(ax, fy):
    """Smooth `[0, 1]` weight keeping the periorbital eye zone organic with zero Hough facets."""
    r = math.hypot((abs(float(ax)) - 24.5) / 14.5, (float(fy) - 140.0) / 11.8)
    t = max(0.0, min(1.0, (1.35 - r) / 0.55))
    return t * t * (3.0 - 2.0 * t)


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
    """Evaluate C0 raytrace-matched piecewise-planar `Z(x, y)` fitted to `base_fn` for panel `pid`."""
    abs_x, _pts3, _tris, t_info = _poly_data(pid, base_fn, cache_tok)
    qx, qy = (abs(float(x)) if abs_x else float(x)), float(y)
    best_d2, best_z = 1e18, 0.0
    for x0, y0, x1, y1, x2, y2, den, pa, pb, pc, cx, cy in t_info:
        if abs(den) < 1e-12:
            continue
        w0 = ((y1 - y2) * (qx - x2) + (x2 - x1) * (qy - y2)) / den
        w1 = ((y2 - y0) * (qx - x2) + (x0 - x2) * (qy - y2)) / den
        if w0 >= -1e-6 and w1 >= -1e-6 and (1.0 - w0 - w1) >= -1e-6:
            return pa * qx + pb * qy + pc
        d2 = (qx - cx) ** 2 + (qy - cy) ** 2
        if d2 < best_d2:
            best_d2, best_z = d2, pa * qx + pb * qy + pc
    return best_z


def crease_segments_px(pid, side, base_fn, project_uv_batch, head_sx, cache_tok=None):
    """Return interior 3D crease segments outside the soft periorbital zone in `project_ray_z` `(u, -v)` space."""
    np = fh.np_mod()
    abs_x, pts3, tris, _t_info = _poly_data(pid, base_fn, cache_tok)
    e_adj: dict[tuple[int, int], list[int]] = {}
    for ti, (a, b, c) in enumerate(tris):
        for u, v in ((a, b), (b, c), (c, a)):
            e_adj.setdefault((u, v) if u < v else (v, u), []).append(ti)
    p3 = np.asarray(pts3, float)
    nrms = [(n / ln if (ln := float(np.linalg.norm(n := np.cross(p3[b] - p3[a], p3[c] - p3[a])))) > 1e-12 else np.array([0.0, 0.0, 1.0]))
            for a, b, c in tris]
    sgn, inv_sx = (float(side) if abs_x else 1.0), 1.0 / float(head_sx)
    us, vs, _w, _h = project_uv_batch(np.array([(sgn * x * inv_sx, y, z) for x, y, z in pts3], float), 'front')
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


def _insert_point(v2, tris, out_uv, b_chain, locked_e, hole_ce, pt, snap_r=2.1):
    ek = lambda u, v: (u, v) if u < v else (v, u)
    best_i, best_d = -1, snap_r
    for i, p in enumerate(v2):
        if (d := math.hypot(p[0] - pt[0], p[1] - pt[1])) < best_d:
            best_d, best_i = d, i
    if best_i >= 0:
        return best_i, tris, b_chain, out_uv
    for ti, (a, b, c) in enumerate(tris):
        pa, pb, pc = v2[a], v2[b], v2[c]
        ar = _ccw2(pa, pb, pc)
        if ar <= 1e-9:
            continue
        w0, w1, w2 = _ccw2(pb, pc, pt) / ar, _ccw2(pc, pa, pt) / ar, _ccw2(pa, pb, pt) / ar
        if w0 >= -1e-4 and w1 >= -1e-4 and w2 >= -1e-4:
            for ea, eb, w_opp in ((a, b, w2), (b, c, w0), (c, a, w1)):
                if ek(ea, eb) in hole_ce:
                    continue
                pe0, pe1 = v2[ea], v2[eb]
                elen = math.hypot(pe1[0] - pe0[0], pe1[1] - pe0[1])
                if elen > 1e-6 and abs(w_opp * ar) / elen < 0.65:
                    t_p = max(0.08, min(0.92, ((pt[0] - pe0[0]) * (pe1[0] - pe0[0]) + (pt[1] - pe0[1]) * (pe1[1] - pe0[1])) / (elen * elen)))
                    nid = len(v2)
                    v2.append((pe0[0] + t_p * (pe1[0] - pe0[0]), pe0[1] + t_p * (pe1[1] - pe0[1])))
                    nb = len(b_chain)
                    for k in range(nb):
                        u0, u1 = b_chain[k], b_chain[(k + 1) % nb]
                        if (u0 == ea and u1 == eb) or (u0 == eb and u1 == ea):
                            fb, ou0, ou1 = (t_p if u0 == ea else 1.0 - t_p), out_uv[k], out_uv[(k + 1) % nb]
                            b_chain = b_chain[:k + 1] + [nid] + b_chain[k + 1:]
                            out_uv = out_uv[:k + 1] + [(ou0[0] + fb * (ou1[0] - ou0[0]), ou0[1] + fb * (ou1[1] - ou0[1]))] + out_uv[k + 1:]
                            break
                    if (ke := ek(ea, eb)) in locked_e:
                        locked_e.discard(ke)
                        locked_e.update((ek(ea, nid), ek(nid, eb)))
                    nxt = []
                    for ta, tb, tc in tris:
                        if {ea, eb} <= {ta, tb, tc}:
                            nxt += ([(ta, nid, tc), (nid, tb, tc)] if {ta, tb} == {ea, eb}
                                    else ([(ta, tb, nid), (ta, nid, tc)] if {tb, tc} == {ea, eb} else [(ta, tb, nid), (nid, tb, tc)]))
                        else:
                            nxt.append((ta, tb, tc))
                    return nid, nxt, b_chain, out_uv
            nid = len(v2)
            v2.append((float(pt[0]), float(pt[1])))
            return nid, tris[:ti] + [(a, b, nid), (b, c, nid), (c, a, nid)] + tris[ti + 1:], b_chain, out_uv
    return -1, tris, b_chain, out_uv


def _recover_edge(v2, tris, locked_e, u_id, v_id):
    ek = lambda a, b: (a, b) if a < b else (b, a)
    if u_id == v_id or any({u_id, v_id} <= {a, b, c} for a, b, c in tris):
        if u_id != v_id:
            locked_e.add(ek(u_id, v_id))
        return tris
    pu, pv = v2[u_id], v2[v_id]
    dx, dy = pv[0] - pu[0], pv[1] - pu[1]
    sl = math.hypot(dx, dy)
    if sl < 1e-6:
        return tris
    mids = sorted((t, i) for i, p in enumerate(v2) if i not in (u_id, v_id)
                  and 1e-4 < (t := ((p[0] - pu[0]) * dx + (p[1] - pu[1]) * dy) / (sl * sl)) < 1.0 - 1e-4
                  and abs((p[0] - pu[0]) * dy - (p[1] - pu[1]) * dx) / sl < 0.45)
    if mids:
        chain = [u_id] + [i for _, i in mids] + [v_id]
        for a, b in zip(chain[:-1], chain[1:]):
            tris = _recover_edge(v2, tris, locked_e, a, b)
        return tris
    crossed_e, bad_t = set(), set()
    for ti, (a, b, c) in enumerate(tris):
        for ea, eb in ((a, b), (b, c), (c, a)):
            if u_id not in (ea, eb) and v_id not in (ea, eb) and _seg_hit(pu, pv, v2[ea], v2[eb]) is not None:
                if ek(ea, eb) in locked_e:
                    return tris
                crossed_e.add(ek(ea, eb))
                bad_t.add(ti)
    if not bad_t:
        return tris
    for ti, (a, b, c) in enumerate(tris):
        if any(ek(ea, eb) in crossed_e for ea, eb in ((a, b), (b, c), (c, a))):
            bad_t.add(ti)
    de: dict[tuple[int, int], int] = {}
    for ti in bad_t:
        a, b, c = tris[ti]
        for ea, eb in ((a, b), (b, c), (c, a)):
            if (eb, ea) in de:
                del de[(eb, ea)]
            else:
                de[(ea, eb)] = 1
    nxt_v = {a: b for a, b in de}
    if u_id not in nxt_v or v_id not in nxt_v:
        return tris
    def _walk(s, e):
        ch, cur = [s], s
        for _ in range(len(nxt_v) + 2):
            if (cur := nxt_v.get(cur, -1)) < 0:
                return []
            ch.append(cur)
            if cur == e:
                return ch
        return []
    c1, c2 = _walk(u_id, v_id), _walk(v_id, u_id)
    if not c1 or not c2 or len(c1) + len(c2) - 2 != len(nxt_v):
        return tris
    t1, t2 = _earclip_chain(v2, c1), _earclip_chain(v2, c2)
    if len(t1) != len(c1) - 2 or len(t2) != len(c2) - 2:
        return tris
    locked_e.add(ek(u_id, v_id))
    return [t for ti, t in enumerate(tris) if ti not in bad_t] + t1 + t2


def refine_cap_with_creases(v2, tris, out_uv, b_chain, hole_ce, crease_segs=(), max_edge=10.2):
    """Constrained Delaunay cap refinement preserving hole edges, outer rim, and interior crease lines."""
    ek = lambda u, v: (u, v) if u < v else (v, u)
    d2 = lambda a, b: (v2[a][0] - v2[b][0]) ** 2 + (v2[a][1] - v2[b][1]) ** 2
    lim2 = float(max_edge) ** 2
    locked_e = set(hole_ce) | {ek(b_chain[k], b_chain[(k + 1) % len(b_chain)]) for k in range(len(b_chain))}

    def flip_all():
        lck = locked_e | {ek(b_chain[k], b_chain[(k + 1) % len(b_chain)]) for k in range(len(b_chain))}
        for _ in range(50):
            he = {e: v for ti, (a, b, c) in enumerate(tris) for e, v in (((a, b), (ti, c)), ((b, c), (ti, a)), ((c, a), (ti, b)))}
            ue, used, fl = {ek(u, v) for u, v in he}, set(), 0
            for (a, b), (t1, c) in list(he.items()):
                if a < b and (a, b) not in lck and (b, a) in he:
                    t2, d = he[(b, a)]
                    cd = ek(c, d)
                    if t1 not in used and t2 not in used and c != d and cd not in ue and min(
                            _q2d(v2, d, c, a), _q2d(v2, c, d, b)) > max(1e-5, min(_q2d(v2, a, b, c), _q2d(v2, b, a, d)) + 1e-5):
                        tris[t1], tris[t2] = (d, c, a), (c, d, b)
                        used.update((t1, t2))
                        ue.discard((a, b))
                        ue.add(cd)
                        fl += 1
            if not fl:
                break

    def relax_in():
        fxd = set(b_chain) | {u for e in locked_e for u in e}
        for _ in range(3):
            adj, inc = {}, {}
            for ti, t in enumerate(tris):
                for u in t:
                    adj.setdefault(u, set()).update(t)
                    inc.setdefault(u, []).append(ti)
            for u, nb in adj.items():
                nb.discard(u)
                if u not in fxd and len(nb) > 2:
                    p0, n = v2[u], len(nb)
                    v2[u] = (0.45 * p0[0] + 0.55 * sum(v2[w][0] for w in nb) / n,
                             0.45 * p0[1] + 0.55 * sum(v2[w][1] for w in nb) / n)
                    if any(_q2d(v2, *tris[ti]) <= 1e-4 for ti in inc[u]):
                        v2[u] = p0

    flip_all()
    if crease_segs:
        clipped, nb = [], len(b_chain)
        for p0, p1 in crease_segs:
            hits = [(h[0], h[2]) for k in range(nb) if (h := _seg_hit(p0, p1, v2[b_chain[k]], v2[b_chain[(k + 1) % nb]])) is not None]
            pts_c = [(0.0, p0)] + sorted(hits, key=lambda x: x[0]) + [(1.0, p1)]
            for (_, a_pt), (_, b_pt) in zip(pts_c[:-1], pts_c[1:]):
                if math.hypot(b_pt[0] - a_pt[0], b_pt[1] - a_pt[1]) < 3.0:
                    continue
                mid = (0.5 * (a_pt[0] + b_pt[0]), 0.5 * (a_pt[1] + b_pt[1]))
                if any(_ccw2(v2[b], v2[c], mid) >= -1e-4 and _ccw2(v2[c], v2[a], mid) >= -1e-4 and _ccw2(v2[a], v2[b], mid) >= -1e-4 for a, b, c in tris):
                    clipped.append((a_pt, b_pt))
        for a_pt, b_pt in clipped:
            ia, tris, b_chain, out_uv = _insert_point(v2, tris, out_uv, b_chain, locked_e, hole_ce, a_pt)
            ib, tris, b_chain, out_uv = _insert_point(v2, tris, out_uv, b_chain, locked_e, hole_ce, b_pt)
            if ia >= 0 and ib >= 0 and ia != ib:
                tris = _recover_edge(v2, tris, locked_e, ia, ib)
        flip_all()

    for _ in range(3):
        mids, nb_c, no_v, nb, new_lck = {}, [], [], len(b_chain), set(locked_e)

        def _mid(u, v):
            key = ek(u, v)
            if key not in mids:
                mids[key] = len(v2)
                v2.append((0.5 * (v2[u][0] + v2[v][0]), 0.5 * (v2[u][1] + v2[v][1])))
                if key in new_lck:
                    new_lck.discard(key)
                    new_lck.update((ek(u, mids[key]), ek(mids[key], v)))
            return mids[key]

        for k in range(nb):
            u, v = b_chain[k], b_chain[(k + 1) % nb]
            nb_c.append(u)
            no_v.append(out_uv[k])
            if ek(u, v) not in hole_ce and d2(u, v) > lim2:
                nb_c.append(_mid(u, v))
                no_v.append((0.5 * (out_uv[k][0] + out_uv[(k + 1) % nb][0]), 0.5 * (out_uv[k][1] + out_uv[(k + 1) % nb][1])))
        b_chain, out_uv = nb_c, no_v
        for a, b, c in tris:
            for u, v in ((a, b), (b, c), (c, a)):
                if ek(u, v) not in hole_ce and d2(u, v) > lim2:
                    _mid(u, v)
        if not mids:
            break
        locked_e = new_lck
        nxt = []
        for a, b, c in tris:
            m0, m1, m2 = mids.get(ek(a, b)), mids.get(ek(b, c)), mids.get(ek(c, a))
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
        flip_all()
        relax_in()
        flip_all()
    return tris, b_chain, out_uv


def _mesh_key(np, r, c):
    k = np.c_[np.round(r.reshape(-1, 3), 6), np.repeat(c.astype(np.float64), 3, axis=0)]
    _, inv = np.unique(k, axis=0, return_inverse=True)
    return r.reshape(-1, 3)[np.unique(inv, return_index=True)[1]], inv.reshape(-1, 3)


def _split_wh_smooth(r, c, cr, rw):
    """Shade smaller disconnected white shells (inner cheeks) smoothly at 48 deg."""
    np = fh.np_mod()
    v, t = _mesh_key(np, r, c)
    if cr >= 20.0 or len(t) < 8:
        return rw._smooth_normals(v, t, cr)[2]
    p = list(range(len(v)))

    def find(i):
        while p[i] != i:
            p[i] = p[p[i]]
            i = p[i]
        return i

    for a, b, d in t:
        ra = find(int(a))
        p[find(int(b))] = p[find(int(d))] = ra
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
    """Compute crease-grouped normals with smooth inner cheeks and crisp white facets."""
    np = fh.np_mod()
    wh = (cols == fh.SHELL_CF).all(1) | (cols == fh.MOUTH_SCREEN).all(1)
    if not bool(wh.any()):
        return rw_mod._smooth_normals(*_mesh_key(np, raw, cols), crease_default)[2]
    out = np.zeros((len(raw) * 3, 3), np.float64)
    for m, cr, sp in ((wh, float(wh_crease), True), (~wh, crease_default, False)):
        ix = np.nonzero(m)[0]
        if len(ix):
            vn = _split_wh_smooth(raw[ix], cols[ix], cr, rw_mod) if sp else rw_mod._smooth_normals(*_mesh_key(np, raw[ix], cols[ix]), cr)[2]
            out[(ix[:, None] * 3 + np.arange(3)[None, :]).ravel()] = vn
    return out


def _s01(x):
    t = max(0.0, min(1.0, x))
    return t * t * (3.0 - 2.0 * t)


def lift_mouth_corners(loop_pts):
    """Lift outer-lower corners of `MOUTH_LOOP` to align with `SIDE` and `PERSP`."""
    return [(float(x), float(y) - (10.5 * _s01((abs(float(x) - 450.0) - 64.0) / 58.0) * _s01((float(y) - 755.0) / 55.0)
                                   if float(y) >= 755.0 and abs(float(x) - 450.0) >= 64.0 else 0.0)) for x, y in loop_pts]


def extend_jaw_front_to_chin(loop_pts):
    """Lift the front-mouth rail and flatten the front-lower chin abutment edge."""
    return [(772.0, 595.0) if 585.0 <= float(y) <= 612.0 and 755.0 <= float(x) <= 776.0 else (
        ((819.5, 649.0) if float(y) < 660.0 else (804.0, 674.5)) if float(y) >= 635.0 and float(x) >= 770.0 else (float(x), float(y)))
        for x, y in loop_pts]


def extend_jaw_rear_to_ear(loop_pts):
    """Extend the rear-upper lobe of `PROF_JAW_REAR_LOOP` toward the ear pod."""
    out = []
    for px, py in loop_pts:
        fx, fy = float(px), float(py)
        if fy <= 455.0 and fx <= 660.0:
            out.append((596.0, 444.0) if fx <= 642.0 else (651.0, 454.0))
        elif fx <= 585.0 and 510.0 <= fy <= 545.0:
            out.extend(((556.0, 510.0), (572.0, 470.0)))
        else:
            out.append((fx, fy))
    return out


#: Compact rounded eye lash ribbons flush with shortened outer porcelain rim (`x < 450`).
EYE_LASH_CURVES = (
    (((375.5, 533.5), (364.5, 513.0), (348.0, 493.0), (326.5, 480.5), (303.0, 478.0), (280.5, 482.5), (261.0, 493.0), (246.5, 502.5), (236.0, 507.5)),
     ((375.5, 533.5), (362.0, 518.5), (346.0, 500.5), (325.5, 489.0), (303.0, 486.5), (282.0, 490.5), (264.0, 499.5), (250.0, 506.5), (236.0, 507.5)), 0.16, -0.54),
    (((375.5, 533.5), (355.0, 539.5), (330.0, 542.5), (303.0, 541.5), (279.0, 535.0), (260.0, 524.0), (246.5, 514.5), (236.0, 507.5)),
     ((375.5, 533.5), (354.0, 536.0), (330.0, 538.0), (303.0, 537.0), (281.0, 531.0), (263.5, 521.0), (250.0, 512.5), (236.0, 507.5)), 0.12, -0.52),
)


def round_eye_loop(ln, loop_pts):
    """Shorten outer eye notch and round periorbital cheek borders cleanly."""
    if not (ln.startswith('OCHEEK_') or ln.startswith('ICHEEK_')):
        return loop_pts
    oc, out = ln.startswith('OCHEEK_'), []
    for px, py in loop_pts:
        fx, fy = float(px), float(py)
        s, mx = (-1.0 if fx < 450.0 else 1.0), 450.0 - abs(fx - 450.0)
        if oc and 221.0 <= mx <= 290.5 and 472.0 <= fy <= 546.0:
            w = _s01((290.5 - mx) / 14.0)
            mx += w * 0.175 * (303.0 - mx)
            fy += w * 0.11 * (509.5 - fy)
            fx = 450.0 + s * (450.0 - mx)
        elif not oc and 308.0 <= mx <= 375.0 and 472.0 <= fy <= 549.0:
            fy += _s01(min((mx - 308.0) / 10.0, (375.0 - mx) / 10.0)) * 0.08 * (509.5 - fy)
        out.append((fx, fy))
    return out


def sculpt_nose_holes(raw_holes, sx):
    """Build nose bolt bores plus dark teardrop nostrils without screws."""
    out = []
    for h in raw_holes:
        cx, cy = 450.0 + (h[0] - 450.0) * sx, float(h[1])
        if cy > 678.0 and abs(cx - 450.0) < 12.0:
            continue
        out.append((450.0 + (-1.0 if cx < 450.0 else 1.0) * 24.0 * sx, 675.2, 8.6 * sx, 4.9, (-1.0 if cx < 450.0 else 1.0) * -0.34, 0.0)
                   if cy > 662.0 else (cx, cy, h[2] * sx, h[3], h[4], h[5]))
    return tuple(out)
