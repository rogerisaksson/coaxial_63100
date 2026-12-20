"""The cap triangulation's crease lines: segments laid in as edges, micro-edges collapsed."""
import math


#: What stands in for the sides' squares of a triangle shrunk to a point.
TINY = 1e-18


def _q2d(v, a, b, c):
    ax, ay, bx, by, cx, cy = v[a][0], v[a][1], v[b][0], v[b][1], v[c][0], v[c][1]
    return ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) / max(
        (bx - ax) ** 2 + (by - ay) ** 2 + (cx - bx) ** 2 + (cy - by) ** 2 + (ax - cx) ** 2 + (ay - cy) ** 2, TINY)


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


#: A point this near an edge (px) splits the edge, no nearer its ends than these shares of it.
ON_EDGE_PX, SPLIT_FROM, SPLIT_TO = 0.65, 0.08, 0.92


def _insert_point(v2, tris, out_uv, bc, lck, hce, pt, *, snap_r=2.1):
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
                if el > 1e-6 and abs(wo * ar) / el < ON_EDGE_PX:
                    tp = max(SPLIT_FROM, min(SPLIT_TO, ((pt[0] - p0[0]) * dx + (pt[1] - p0[1]) * dy) / (el * el)))
                    if min(tp, 1.0 - tp) * el < 0.5 * snap_r:      # the split would sit on an end: that end, no micro-edge
                        return (ea if tp < 0.5 else eb), tris, bc, out_uv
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


#: A vertex this near a crease (px) lies on it.
ON_CREASE_PX = 0.45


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
                  and abs((p[0] - pu[0]) * dy - (p[1] - pu[1]) * dx) / sl < ON_CREASE_PX)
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


#: Passes the diagonals' flipping takes at most; what an inner vertex keeps of its place as it is drawn to its neighbours'
#: mean, and the mean's share; the crease too short to lay and how near a vertex it ends on that (px); an edge's square
#: (px^2) in the nose's tip over which it is halved, and a plain rim's.
FLIPS, KEEP, DRAWN, CREASE_PX, TIP_PX2, RIM_PX2 = 50, 0.45, 0.55, 2.2, 42.0, 64.0


def refine_cap_with_creases(v2, tris, out_uv, b_chain, hole_ce, crease_segs=(), max_edge=10.5, *, rim_edge=5.2):
    """Adaptive constrained Delaunay refinement: fine along rims, eye slits and nose tip; known(form: the boxes about
    both eyes and about the nose's tip, front px)."""
    d2 = lambda a, b: (v2[a][0] - v2[b][0]) ** 2 + (v2[a][1] - v2[b][1]) ** 2
    lim2, rlim2 = float(max_edge) ** 2, float(rim_edge) ** 2
    lck = set(hole_ce) | {_ek(b_chain[k], b_chain[(k + 1) % len(b_chain)]) for k in range(len(b_chain))}
    is_e = lambda p: 222.0 <= p[0] <= 678.0 and 470.0 <= -p[1] <= 550.0
    is_n = lambda p: 404.0 <= p[0] <= 496.0 and 636.0 <= -p[1] <= 692.0

    def flip_all():
        lk = lck | {_ek(b_chain[k], b_chain[(k + 1) % len(b_chain)]) for k in range(len(b_chain))}
        for _ in range(FLIPS):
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
                    v2[u] = (KEEP * p0[0] + DRAWN * sum(v2[w][0] for w in nb) / n, KEEP * p0[1] + DRAWN * sum(v2[w][1] for w in nb) / n)
                    if any(_q2d(v2, *tris[ti]) <= 1e-4 for ti in inc[u]):
                        v2[u] = p0

    flip_all()
    if crease_segs:
        clipped, nb = [], len(b_chain)
        for p0, p1 in crease_segs:
            hits = [(h[0], h[2]) for k in range(nb) if (h := _seg_hit(p0, p1, v2[b_chain[k]], v2[b_chain[(k + 1) % nb]])) is not None]
            pts_c = [(0.0, p0)] + sorted(hits, key=lambda x: x[0]) + [(1.0, p1)]
            for (_, a_pt), (_, b_pt) in zip(pts_c[:-1], pts_c[1:]):
                if math.hypot(b_pt[0] - a_pt[0], b_pt[1] - a_pt[1]) < CREASE_PX:
                    continue
                mid = (0.5 * (a_pt[0] + b_pt[0]), 0.5 * (a_pt[1] + b_pt[1]))
                if any(_ccw2(v2[b], v2[c], mid) >= -1e-4 and _ccw2(v2[c], v2[a], mid) >= -1e-4 and _ccw2(v2[a], v2[b], mid) >= -1e-4 for a, b, c in tris):
                    clipped.append((a_pt, b_pt))
        for a_pt, b_pt in clipped:
            ia, tris, b_chain, out_uv = _insert_point(v2, tris, out_uv, b_chain, lck, hole_ce, a_pt, snap_r=CREASE_PX)
            ib, tris, b_chain, out_uv = _insert_point(v2, tris, out_uv, b_chain, lck, hole_ce, b_pt, snap_r=CREASE_PX)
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
            bl2 = rlim2 if (is_e(v2[u]) or is_e(v2[v]) or is_n(v2[u]) or is_n(v2[v])) else RIM_PX2
            if _ek(u, v) not in hole_ce and d2(u, v) > bl2:
                nb_c.append(_mid(u, v))
                no_v.append((0.5 * (out_uv[k][0] + out_uv[(k + 1) % nb][0]), 0.5 * (out_uv[k][1] + out_uv[(k + 1) % nb][1])))
        b_chain, out_uv = nb_c, no_v
        for a, b, c in tris:
            for u, v in ((a, b), (b, c), (c, a)):
                if _ek(u, v) not in hole_ce and d2(u, v) > (TIP_PX2 if (is_n(v2[u]) and is_n(v2[v])) else lim2):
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


def collapse_micro_edges(v2, tris, b_chain, out_uv, min_px=0.25):
    """`(tris, b_chain, out_uv)` with every edge shorter than `min_px` collapsed (a rim vertex kept over an inner one; of
    two rim vertices the second leaves the rim with its outline point) and the triangles it flattens dropped."""
    rim = {u: k for k, u in enumerate(b_chain)}
    rep = list(range(len(v2)))
    find = lambda u: u if rep[u] == u else find(rep[u])
    for a, b, c in tris:
        for u, v in ((a, b), (b, c), (c, a)):
            ru, rv = find(u), find(v)
            if ru != rv and math.hypot(v2[ru][0] - v2[rv][0], v2[ru][1] - v2[rv][1]) < min_px:
                keep, gone = (rv, ru) if (rv in rim and ru not in rim) else (ru, rv)
                rep[gone] = keep
    if all(rep[u] == u for u in range(len(rep))):
        return tris, b_chain, out_uv
    nt = [(find(a), find(b), find(c)) for a, b, c in tris]
    nt = [t for t in nt if len(set(t)) == 3]
    kept = [k for k, u in enumerate(b_chain) if find(u) == u]
    return nt, [b_chain[k] for k in kept], [out_uv[k] for k in kept]
