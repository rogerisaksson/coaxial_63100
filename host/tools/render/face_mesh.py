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


def _ek(u, v):
    return (u, v) if u < v else (v, u)


def _ear(v2, pts):
    """The index in ring `pts` of its best shaped ear, -1 where it has none."""
    n, best_i, best_q = len(pts), -1, -1e9
    for i in range(n):
        a, b, c = pts[(i - 1) % n], pts[i], pts[(i + 1) % n]
        if _ccw2(v2[a], v2[b], v2[c]) <= 1e-7:
            continue
        pa, pb, pc = v2[a], v2[b], v2[c]
        if any(_ccw2(pa, pb, v2[k]) >= -1e-7 and _ccw2(pb, pc, v2[k]) >= -1e-7 and _ccw2(pc, pa, v2[k]) >= -1e-7 for k in pts if k not in (a, b, c)):
            continue
        if (q := _q2d(v2, a, b, c)) > best_q:
            best_q, best_i = q, i
    return best_i


def _earclip_chain(v2, chain):
    """The triangles that fill ring `chain` of vertices `v2`, its best ear cut off first."""
    pts, out = list(chain), []
    if len(pts) < 3:
        return out
    if sum(v2[pts[i]][0] * v2[pts[(i + 1) % len(pts)]][1] - v2[pts[(i + 1) % len(pts)]][0] * v2[pts[i]][1] for i in range(len(pts))) < 0.0:
        pts.reverse()
    guard = len(pts) * len(pts) + 8
    while len(pts) > 3 and guard > 0:
        guard -= 1
        n, best_i = len(pts), _ear(v2, pts)
        if best_i < 0:
            break
        out.append((pts[(best_i - 1) % n], pts[best_i], pts[(best_i + 1) % n]))
        pts.pop(best_i)
    if len(pts) == 3 and _ccw2(v2[pts[0]], v2[pts[1]], v2[pts[2]]) > 1e-9:
        out.append((pts[0], pts[1], pts[2]))
    return out


def _rim(chain):
    """The edges of closed ring `chain`."""
    return {_ek(chain[k], chain[(k + 1) % len(chain)]) for k in range(len(chain))}


def _nearest(v2, pt, snap_r):
    """The vertex nearest `pt` within `snap_r`, -1 where there is none."""
    bi, bd = -1, snap_r
    for i, p in enumerate(v2):
        if (d := math.hypot(p[0] - pt[0], p[1] - pt[1])) < bd:
            bd, bi = d, i
    return bi


def _shares(pa, pb, pc, pt):
    """(the triangle's doubled area, `pt`'s shares of its corners), None where it is flat or `pt` lies outside it."""
    ar = _ccw2(pa, pb, pc)
    if ar <= 1e-9:
        return None
    w0, w1, w2 = _ccw2(pb, pc, pt) / ar, _ccw2(pc, pa, pt) / ar, _ccw2(pa, pb, pt) / ar
    return (ar, w0, w1, w2) if w0 >= -1e-4 and w1 >= -1e-4 and w2 >= -1e-4 else None


#: A point this near an edge (px) splits the edge, no nearer its ends than these shares of it.
ON_EDGE_PX, SPLIT_FROM, SPLIT_TO = 0.65, 0.08, 0.92


def _on_edge(p0, p1, doubled, pt):
    """Where `pt`, `doubled` area off edge p0-p1, splits it (its share from p0), None where it lies too far off it."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    el = math.hypot(dx, dy)
    if not (el > 1e-6 and abs(doubled) / el < ON_EDGE_PX):
        return None
    return max(SPLIT_FROM, min(SPLIT_TO, ((pt[0] - p0[0]) * dx + (pt[1] - p0[1]) * dy) / (el * el)))


def _split_rim(bc, out_uv, edge, nid, tp):
    """The rim `bc` and its outline with vertex `nid` laid into `edge` at share `tp`, where the edge is the rim's."""
    nb = len(bc)
    for k in range(nb):
        u0, u1 = bc[k], bc[(k + 1) % nb]
        if {u0, u1} == set(edge):
            fb, o0, o1 = (tp if u0 == edge[0] else 1.0 - tp), out_uv[k], out_uv[(k + 1) % nb]
            return (bc[:k + 1] + [nid] + bc[k + 1:],
                    out_uv[:k + 1] + [(o0[0] + fb * (o1[0] - o0[0]), o0[1] + fb * (o1[1] - o0[1]))] + out_uv[k + 1:])
    return bc, out_uv


def _split_edge(v2, tris, out_uv, bc, lck, edge, tp, *, snap_r):
    """`edge` split at share `tp` in its triangles, the rim and the locked edges: (the vertex, triangles, rim, outline)."""
    ea, eb = edge
    p0, p1 = v2[ea], v2[eb]
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    if min(tp, 1.0 - tp) * math.hypot(dx, dy) < 0.5 * snap_r:      # the split would sit on an end: that end, no micro-edge
        return (ea if tp < 0.5 else eb), tris, bc, out_uv
    nid = len(v2)
    v2.append((p0[0] + tp * dx, p0[1] + tp * dy))
    bc, out_uv = _split_rim(bc, out_uv, edge, nid, tp)
    if (ke := _ek(ea, eb)) in lck:
        lck.discard(ke)
        lck.update((_ek(ea, nid), _ek(nid, eb)))
    nxt = []
    for ta, tb, tc in tris:
        if {ea, eb} <= {ta, tb, tc}:
            nxt += [(ta, nid, tc), (nid, tb, tc)] if {ta, tb} == {ea, eb} else ([(ta, tb, nid), (ta, nid, tc)] if {tb, tc} == {ea, eb} else [(ta, tb, nid), (nid, tb, tc)])
        else:
            nxt.append((ta, tb, tc))
    return nid, nxt, bc, out_uv


def _insert_point(v2, tris, out_uv, bc, lck, hce, pt, *, snap_r=2.1):
    """`pt` as a vertex: the one within `snap_r`, else laid into the edge or the triangle it lies on; -1 outside them all."""
    bi = _nearest(v2, pt, snap_r)
    if bi >= 0:
        return bi, tris, bc, out_uv
    for ti, (a, b, c) in enumerate(tris):
        got = _shares(v2[a], v2[b], v2[c], pt)
        if got is None:
            continue
        ar, w0, w1, w2 = got
        for ea, eb, wo in ((a, b, w2), (b, c, w0), (c, a, w1)):
            tp = None if _ek(ea, eb) in hce else _on_edge(v2[ea], v2[eb], wo * ar, pt)
            if tp is not None:
                return _split_edge(v2, tris, out_uv, bc, lck, (ea, eb), tp, snap_r=snap_r)
        nid = len(v2)
        v2.append((float(pt[0]), float(pt[1])))
        return nid, tris[:ti] + [(a, b, nid), (b, c, nid), (c, a, nid)] + tris[ti + 1:], bc, out_uv
    return -1, tris, bc, out_uv


#: A vertex this near a crease (px) lies on it.
ON_CREASE_PX = 0.45


def _between(v2, u, v):
    """The vertices on the way from `u` to `v`, the nearest `u` first."""
    pu, pv = v2[u], v2[v]
    dx, dy = pv[0] - pu[0], pv[1] - pu[1]
    sl = math.hypot(dx, dy)
    on = sorted((t, i) for i, p in enumerate(v2) if i not in (u, v)
                and 1e-4 < (t := ((p[0] - pu[0]) * dx + (p[1] - pu[1]) * dy) / (sl * sl)) < 1.0 - 1e-4
                and abs((p[0] - pu[0]) * dy - (p[1] - pu[1]) * dx) / sl < ON_CREASE_PX)
    return [i for _, i in on]


def _crossed(v2, tris, lck, u, v):
    """The triangles the way from `u` to `v` runs through, none where it crosses no edge or a locked one."""
    pu, pv, xe, bt = v2[u], v2[v], set(), set()
    for ti, (a, b, c) in enumerate(tris):
        for ea, eb in ((a, b), (b, c), (c, a)):
            if u in (ea, eb) or v in (ea, eb) or _seg_hit(pu, pv, v2[ea], v2[eb]) is None:
                continue
            if _ek(ea, eb) in lck:
                return set()
            xe.add(_ek(ea, eb))
            bt.add(ti)
    if not bt:
        return bt
    for ti, (a, b, c) in enumerate(tris):
        if any(_ek(ea, eb) in xe for ea, eb in ((a, b), (b, c), (c, a))):
            bt.add(ti)
    return bt


def _outside(tris, bt):
    """{a vertex: the next} round the outside of the triangles `bt` of `tris`."""
    de: dict[tuple[int, int], int] = {}
    for ti in bt:
        a, b, c = tris[ti]
        for ea, eb in ((a, b), (b, c), (c, a)):
            if (eb, ea) in de:
                del de[(eb, ea)]
            else:
                de[(ea, eb)] = 1
    return {a: b for a, b in de}


def _way(nv, s, e):
    """The vertices from `s` to `e` along `nv` (_outside), none where it does not lead there."""
    ch, cur = [s], s
    for _ in range(len(nv) + 2):
        if (cur := nv.get(cur, -1)) < 0:
            return []
        ch.append(cur)
        if cur == e:
            return ch
    return []


def _refilled(v2, nv, u, v):
    """The triangles that fill the hole round which `nv` (_outside) leads, an edge from `u` to `v` parting it, none where it
    cannot be."""
    if u not in nv or v not in nv:
        return []
    c1, c2 = _way(nv, u, v), _way(nv, v, u)
    if not c1 or not c2 or len(c1) + len(c2) - 2 != len(nv):
        return []
    t1, t2 = _earclip_chain(v2, c1), _earclip_chain(v2, c2)
    return t1 + t2 if len(t1) == len(c1) - 2 and len(t2) == len(c2) - 2 else []


def _recover_edge(v2, tris, lck, u, v):
    """`tris` with an edge from `u` to `v`, locked: the triangles between cut out and the two sides filled anew."""
    there = u == v or any({u, v} <= {a, b, c} for a, b, c in tris)
    if there and u != v:
        lck.add(_ek(u, v))
    if there:
        return tris
    if math.hypot(v2[v][0] - v2[u][0], v2[v][1] - v2[u][1]) < 1e-6:
        return tris
    mids = _between(v2, u, v)
    if mids:
        ch = [u] + mids + [v]
        for a, b in zip(ch[:-1], ch[1:]):
            tris = _recover_edge(v2, tris, lck, a, b)
        return tris
    bt = _crossed(v2, tris, lck, u, v)
    new = _refilled(v2, _outside(tris, bt), u, v)
    if not new:
        return tris
    lck.add(_ek(u, v))
    return [t for ti, t in enumerate(tris) if ti not in bt] + new


def _flip_pass(tris, lck, quality):
    """Each free diagonal of `tris` flipped, in place, where both triangles gain by it; how many were."""
    he = {e: v for ti, (a, b, c) in enumerate(tris) for e, v in (((a, b), (ti, c)), ((b, c), (ti, a)), ((c, a), (ti, b)))}
    ue, used, fl = {_ek(u, v) for u, v in he}, set(), 0
    for (a, b), (t1, c) in list(he.items()):
        if not (a < b and (a, b) not in lck and (b, a) in he):
            continue
        t2, d = he[(b, a)]
        cd = _ek(c, d)
        if t1 not in used and t2 not in used and c != d and cd not in ue and min(
                quality(d, c, a), quality(c, d, b)) > max(1e-5, min(quality(a, b, c), quality(b, a, d)) + 1e-5):
            tris[t1], tris[t2], fl = (d, c, a), (c, d, b), fl + 1
            used.update((t1, t2))
            ue.discard((a, b))
            ue.add(cd)
    return fl


def _flip(tris, lck, quality, passes):
    """The diagonals of `tris` flipped, the edges `lck` held, until none gains, `passes` times at most."""
    for _ in range(passes):
        if not _flip_pass(tris, lck, quality):
            break


#: What a relaxed vertex keeps of its place as it is drawn to its neighbours' mean, and the mean's share.
KEEP, DRAWN = 0.45, 0.55


def _relax(v2, tris, held, quality):
    """Each vertex not in `held` drawn toward its neighbours' mean, three times, none where a triangle would go flat."""
    for _ in range(3):
        adj, inc = {}, {}
        for ti, t in enumerate(tris):
            for u in t:
                adj.setdefault(u, set()).update(t)
                inc.setdefault(u, []).append(ti)
        for u, nb in adj.items():
            nb.discard(u)
            if u in held or len(nb) <= 2:
                continue
            p0, n = v2[u], len(nb)
            v2[u] = (KEEP * p0[0] + DRAWN * sum(v2[w][0] for w in nb) / n, KEEP * p0[1] + DRAWN * sum(v2[w][1] for w in nb) / n)
            if any(quality(*tris[ti]) <= 1e-4 for ti in inc[u]):
                v2[u] = p0


def _d2(v2, a, b):
    """The square of the way from vertex `a` to `b`."""
    return (v2[a][0] - v2[b][0]) ** 2 + (v2[a][1] - v2[b][1]) ** 2


def _parted(v2, tris, mids):
    """`tris` split at their edges' middles `mids` {edge: vertex}, the shorter diagonal laid where two are split."""
    nxt = []
    for a, b, c in tris:
        m0, m1, m2 = mids.get(_ek(a, b)), mids.get(_ek(b, c)), mids.get(_ek(c, a))
        cnt = (m0 is not None) + (m1 is not None) + (m2 is not None)
        if cnt == 0:
            nxt.append((a, b, c))
        elif cnt == 3:
            nxt += [(a, m0, m2), (m0, b, m1), (m2, m1, c), (m0, m1, m2)]
        elif cnt == 1:
            x, y, z, m = (a, b, c, m0) if m0 is not None else ((b, c, a, m1) if m1 is not None else (c, a, b, m2))
            nxt += [(x, m, z), (m, y, z)]
        else:
            x, y, z, ma, mb = (a, b, c, m0, m1) if m2 is None else ((b, c, a, m1, m2) if m0 is None else (c, a, b, m2, m0))
            nxt += [(ma, y, mb)] + ([(x, ma, mb), (x, mb, z)] if _d2(v2, x, mb) <= _d2(v2, z, ma) else [(x, ma, z), (ma, mb, z)])
    return nxt


def _by_eyes(p):
    """Whether cap point `p` (u, -v) lies by the eyes; known(form: the box about both, front px)."""
    return 222.0 <= p[0] <= 678.0 and 470.0 <= -p[1] <= 550.0


def _at_tip(p):
    """Whether cap point `p` (u, -v) lies on the nose's tip; known(form: the box about it, front px)."""
    return 404.0 <= p[0] <= 496.0 and 636.0 <= -p[1] <= 692.0


#: Passes the diagonals' flipping takes at most; the crease too short to lay and how near a vertex it ends on that (px);
#: an edge's square (px^2) in the nose's tip over which it is halved, and a plain rim's.
FLIPS, CREASE_PX, TIP_PX2, RIM_PX2 = 50, 2.2, 42.0, 64.0


def _halved(v2, tris, out_uv, b_chain, lck, hole_ce, lims):
    """Every edge too long halved, the rim's first (`lims`: an edge's square over which it is, a fine rim's): ({edge: its
    middle}, the rim, its outline, the locked edges), the holes' edges held."""
    mids, nb_c, no_v, nb, nlck = {}, [], [], len(b_chain), set(lck)

    def _mid(u, v):
        key = _ek(u, v)
        if key in mids:
            return mids[key]
        mids[key] = len(v2)
        v2.append((0.5 * (v2[u][0] + v2[v][0]), 0.5 * (v2[u][1] + v2[v][1])))
        if key in nlck:
            nlck.discard(key)
            nlck.update((_ek(u, mids[key]), _ek(mids[key], v)))
        return mids[key]
    for k in range(nb):
        u, v = b_chain[k], b_chain[(k + 1) % nb]
        nb_c.append(u)
        no_v.append(out_uv[k])
        bl2 = lims[1] if any(near(v2[w]) for near in (_by_eyes, _at_tip) for w in (u, v)) else RIM_PX2
        if _ek(u, v) not in hole_ce and _d2(v2, u, v) > bl2:
            nb_c.append(_mid(u, v))
            no_v.append((0.5 * (out_uv[k][0] + out_uv[(k + 1) % nb][0]), 0.5 * (out_uv[k][1] + out_uv[(k + 1) % nb][1])))
    for a, b, c in tris:
        for u, v in ((a, b), (b, c), (c, a)):
            if _ek(u, v) not in hole_ce and _d2(v2, u, v) > (TIP_PX2 if (_at_tip(v2[u]) and _at_tip(v2[v])) else lims[0]):
                _mid(u, v)
    return mids, nb_c, no_v, nlck


def _clipped(v2, tris, b_chain, crease_segs):
    """The pieces of `crease_segs` inside the cap, cut at its rim, those too short left out."""
    out, nb = [], len(b_chain)
    for p0, p1 in crease_segs:
        hits = [(h[0], h[2]) for k in range(nb) if (h := _seg_hit(p0, p1, v2[b_chain[k]], v2[b_chain[(k + 1) % nb]])) is not None]
        pts_c = [(0.0, p0)] + sorted(hits, key=lambda x: x[0]) + [(1.0, p1)]
        for (_, a_pt), (_, b_pt) in zip(pts_c[:-1], pts_c[1:]):
            if math.hypot(b_pt[0] - a_pt[0], b_pt[1] - a_pt[1]) < CREASE_PX:
                continue
            mid = (0.5 * (a_pt[0] + b_pt[0]), 0.5 * (a_pt[1] + b_pt[1]))
            if any(_ccw2(v2[b], v2[c], mid) >= -1e-4 and _ccw2(v2[c], v2[a], mid) >= -1e-4 and _ccw2(v2[a], v2[b], mid) >= -1e-4 for a, b, c in tris):
                out.append((a_pt, b_pt))
    return out


def _creased(v2, cap, crease_segs, lck, hole_ce, quality):
    """The creases cut into the `cap` (its triangles, its rim's chain, its points' uv), each an edge of its triangles."""
    tris, b_chain, out_uv = cap
    for a_pt, b_pt in _clipped(v2, tris, b_chain, crease_segs):
        ia, tris, b_chain, out_uv = _insert_point(v2, tris, out_uv, b_chain, lck, hole_ce, a_pt, snap_r=CREASE_PX)
        ib, tris, b_chain, out_uv = _insert_point(v2, tris, out_uv, b_chain, lck, hole_ce, b_pt, snap_r=CREASE_PX)
        if ia >= 0 and ib >= 0 and ia != ib:
            tris = _recover_edge(v2, tris, lck, ia, ib)
    _flip(tris, lck | _rim(b_chain), quality, FLIPS)
    return tris, b_chain, out_uv


def refine_cap_with_creases(v2, tris, out_uv, b_chain, hole_ce, crease_segs=(), max_edge=10.5, *, rim_edge=5.2):
    """Adaptive constrained Delaunay refinement: fine along rims, eye slits and nose tip."""
    lims, lck = (float(max_edge) ** 2, float(rim_edge) ** 2), set(hole_ce) | _rim(b_chain)
    quality = lambda a, b, c: _q2d(v2, a, b, c)
    _flip(tris, lck | _rim(b_chain), quality, FLIPS)
    if crease_segs:
        tris, b_chain, out_uv = _creased(v2, (tris, b_chain, out_uv), crease_segs, lck, hole_ce, quality)
    for _ in range(3):
        mids, b_chain, out_uv, nlck = _halved(v2, tris, out_uv, b_chain, lck, hole_ce, lims)
        if not mids:
            break
        lck, tris = nlck, _parted(v2, tris, mids)
        _flip(tris, lck | _rim(b_chain), quality, FLIPS)
        _relax(v2, tris, set(b_chain) | {u for e in lck for u in e}, quality)
        _flip(tris, lck | _rim(b_chain), quality, FLIPS)
    return tris, b_chain, out_uv


def _merged(v2, tris, rim, min_px):
    """Every vertex's stand-in once each edge shorter than `min_px` is drawn to a point, one on the `rim` kept first."""
    rep = list(range(len(v2)))
    find = lambda u: u if rep[u] == u else find(rep[u])
    for a, b, c in tris:
        for u, v in ((a, b), (b, c), (c, a)):
            ru, rv = find(u), find(v)
            if ru != rv and math.hypot(v2[ru][0] - v2[rv][0], v2[ru][1] - v2[rv][1]) < min_px:
                keep, gone = (rv, ru) if (rv in rim and ru not in rim) else (ru, rv)
                rep[gone] = keep
    return [find(u) for u in range(len(v2))]


def collapse_micro_edges(v2, tris, b_chain, out_uv, min_px=0.25):
    """`(tris, b_chain, out_uv)` with every edge shorter than `min_px` collapsed (a rim vertex kept over an inner one; of
    two rim vertices the second leaves the rim with its outline point) and the triangles it flattens dropped."""
    to = _merged(v2, tris, {u: k for k, u in enumerate(b_chain)}, min_px)
    if all(to[u] == u for u in range(len(to))):
        return tris, b_chain, out_uv
    nt = [(to[a], to[b], to[c]) for a, b, c in tris]
    nt = [t for t in nt if len(set(t)) == 3]
    kept = [k for k, u in enumerate(b_chain) if to[u] == u]
    return nt, [b_chain[k] for k in kept], [out_uv[k] for k in kept]


#: Passes the diagonals of a plain plate's cap are flipped in at most.
PLAIN_FLIPS = 30


def _halved_plain(verts, out_v, tris, b_chain, lim2):
    """Every edge whose square is over `lim2` halved, the rim's first: ({edge: its middle}, the rim)."""
    mids, new_chain, nb = {}, [], len(b_chain)

    def _mid(u, v, ov):
        key = _ek(u, v)
        if key not in mids:
            mids[key] = len(verts)
            verts.append((0.5 * (verts[u][0] + verts[v][0]), 0.5 * (verts[u][1] + verts[v][1])))
            out_v.append(ov)
        return mids[key]
    for k in range(nb):
        u, v = b_chain[k], b_chain[(k + 1) % nb]
        new_chain.append(u)
        if _d2(verts, u, v) > lim2:
            new_chain.append(_mid(u, v, (0.5 * (out_v[u][0] + out_v[v][0]), 0.5 * (out_v[u][1] + out_v[v][1]))))
    for a, b, c in tris:
        for u, v in ((a, b), (b, c), (c, a)):
            if _d2(verts, u, v) > lim2:
                _mid(u, v, (0.0, 0.0))
    return mids, new_chain


def subdiv_cap_and_rim(p_out, p_ch, max_edge):
    """Ear-clip `p_ch`, Delaunay-flip interior diagonals, and subdivide edges > `max_edge`."""
    import numpy as np
    from tools.render import foot
    verts, out_v = [(float(p[0]), float(p[1])) for p in p_ch], [(float(p[0]), float(p[1])) for p in p_out]
    b_chain, lim2 = list(range(len(verts))), float(max_edge) ** 2
    tris = [(int(t[0]), int(t[1]), int(t[2])) for t in foot.ears(np.asarray(verts, float))]
    d2 = lambda a, b: _d2(verts, a, b)
    quality = lambda a, b, c: ((verts[b][0] - verts[a][0]) * (verts[c][1] - verts[a][1]) - (verts[b][1] - verts[a][1]) * (verts[c][0] - verts[a][0])) / max(d2(a, b) + d2(b, c) + d2(c, a), TINY)
    _flip(tris, _rim(b_chain), quality, PLAIN_FLIPS)
    for _ in range(5):
        mids, b_chain = _halved_plain(verts, out_v, tris, b_chain, lim2)
        if not mids:
            break
        tris = _parted(verts, tris, mids)
        _flip(tris, _rim(b_chain), quality, PLAIN_FLIPS)
        _relax(verts, tris, set(b_chain), quality)
        _flip(tris, _rim(b_chain), quality, PLAIN_FLIPS)
    return np.asarray(verts, float), tris, b_chain, np.asarray([out_v[i] for i in b_chain], float)
