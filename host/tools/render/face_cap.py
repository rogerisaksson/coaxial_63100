"""A panel's cap outline as built: trace simplified, eased, filleted, holes looped, fold inset."""
import math

from tools.render import csg_flat, face_fold as fold, face_honeycomb as fh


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


def hole_loops_uv(holes_px, fn=20):
    """(the holes' outlines (u, -v), whether each is a screw's) of `holes_px`; known(form: the points a small hole is
    drawn in)."""
    np = fh.np_mod()
    out, m2_f = [], []
    ang, ang_s = np.linspace(0, 2 * math.pi, fn, endpoint=False), np.linspace(0, 2 * math.pi, 32, endpoint=False)
    for h in holes_px:
        if len(h) >= 3 and isinstance(h[0], (tuple, list)):
            out.append(csg_flat.oriented([(float(px), -float(py)) for px, py in h], ccw=False, clean=True)); m2_f.append(True)
        elif len(h) >= 6:
            cx, cy, rx, ry, th, is_m2 = (*map(float, h[:5]), bool(h[5]))
            a = ang if is_m2 else ang_s
            ca, sa, ct, st = np.cos(a), np.sin(a), math.cos(th), math.sin(th)
            out.append(csg_flat.oriented(np.c_[cx + rx * ca * ct - ry * sa * st, -(cy + rx * ca * st + ry * sa * ct)], ccw=False, clean=False)); m2_f.append(is_m2)
        else:
            out.append(csg_flat.oriented(csg_flat.circle2d(float(h[2]), fn=fn, at=(float(h[0]), -float(h[1]))), ccw=False, clean=False)); m2_f.append(True)
    return out, m2_f


#: A corner is rounded where its sides are longer than SIDE_PX and it turns: its cosine over STRAIGHT (none is nearly
#: straight), and under INWARD where it turns in; its round takes no more than ROUND_SHARE of its shorter side.
SIDE_PX, STRAIGHT, INWARD, ROUND_SHARE = 2.2, -0.82, 0.10, 0.36


def _fillet_sharp_corners(pts, rad=6.8):
    n, out = len(pts), []
    for i in range(n):
        p0, p1, p2 = pts[(i - 1) % n], pts[i], pts[(i + 1) % n]
        v0x, v0y, v1x, v1y = p0[0] - p1[0], p0[1] - p1[1], p2[0] - p1[0], p2[1] - p1[1]
        l0, l1 = math.hypot(v0x, v0y), math.hypot(v1x, v1y)
        ca = (v0x * v1x + v0y * v1y) / max(l0 * l1, 1e-12)
        if l0 > SIDE_PX and l1 > SIDE_PX and ca > STRAIGHT and not ((v1x * v0y - v1y * v0x) < 0 and ca > INWARD):
            d = min(float(rad), ROUND_SHARE * min(l0, l1))
            a0, a1 = (p1[0] + v0x * d / l0, p1[1] + v0y * d / l0), (p1[0] + v1x * d / l1, p1[1] + v1y * d / l1)
            out.extend(((1 - t) ** 2 * a0[0] + 2 * (1 - t) * t * p1[0] + t * t * a1[0], (1 - t) ** 2 * a0[1] + 2 * (1 - t) * t * p1[1] + t * t * a1[1]) for t in (0, 0.25, 0.5, 0.75, 1))
        else:
            out.append((float(p1[0]), float(p1[1])))
    return out


def simple2d(ps):
    n = len(ps)
    if n < 3:
        return False
    ccw = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    ov = lambda u, v, w, z: max(u, v) >= min(w, z) and max(w, z) >= min(u, v)
    for i in range(n):
        a, b = ps[i], ps[(i + 1) % n]
        for j in range(i + 2, n - (i == 0)):
            c, d = ps[j], ps[(j + 1) % n]
            if ov(a[0], b[0], c[0], d[0]) and ov(a[1], b[1], c[1], d[1]) and ccw(a, b, c) * ccw(a, b, d) <= 0.0 and ccw(c, d, a) * ccw(c, d, b) <= 0.0:
                return False
    return True


#: A point is eased toward its neighbours where the outline hardly turns there (the cosine between its sides under EASED);
#: an outline of many points keeps one only where it turns and stands KEPT_PX off the last, or far enough along.
EASED, KEPT_PX = -0.76, 0.2


def _corner(p0, p1, p2):
    """(the way from p1 to p0, to p2, the cosine between them)."""
    v0x, v0y, v1x, v1y = p0[0] - p1[0], p0[1] - p1[1], p2[0] - p1[0], p2[1] - p1[1]
    l0, l1 = math.hypot(v0x, v0y), math.hypot(v1x, v1y)
    return l0, l1, (v0x * v1x + v0y * v1y) / max(l0 * l1, 1e-12)


def _eased(out):
    """Ring `out` with each point that hardly turns drawn toward its neighbours."""
    n = len(out)
    return [((0.25 * out[i - 1][0] + 0.5 * out[i][0] + 0.25 * out[(i + 1) % n][0], 0.25 * out[i - 1][1] + 0.5 * out[i][1] + 0.25 * out[(i + 1) % n][1])
             if (a := _corner(out[i - 1], out[i], out[(i + 1) % n]))[0] > 0.5 and a[1] > 0.5 and a[2] < EASED else out[i]) for i in range(n)]


def _smooth_arcs(pts, passes=2, min_seg=4.4):
    """Outline `pts` eased `passes` times, of one of many points only those kept that turn or stand `min_seg` px apart."""
    out, n = [(float(p[0]), float(p[1])) for p in pts], len(pts)
    if n < 5:
        return out
    for _ in range(passes):
        out = _eased(out)
    if not (min_seg > 0 and n > 24):
        return out
    res = [out[0]]
    for i in range(1, n):
        l0, l1, c = _corner(res[-1], out[i], out[(i + 1) % n])
        if (l0 > KEPT_PX and l1 > KEPT_PX and c > STRAIGHT) or l0 >= float(min_seg):
            res.append(out[i])
    if len(res) >= 8:
        out = res
    return out


#: An outline's points nearer each other than these (px) are one: as it is laid, once its corners are rounded, and in the
#: plain outline left where nothing else is simple.
CLEAN_PX, CLEAN_ROUND_PX, CLEAN_PLAIN_PX = 0.3, 0.22, 0.45
#: How far (px) an outline may be drawn off its trace by straight lines: for corners of ROUND_R_PX and more, for those
#: over SHARP_R_PX, then, where the cut crosses itself, looser by these; the plain outline's.
ROUND_R_PX, SHARP_R_PX, TRACE_ROUND_PX, TRACE_SHARP_PX = 8, 1.2, 0.85, 0.65
LOOSER_PX, LOOSEST_PX, LAST_PX, PLAIN_PX = 1.35, 2.2, 3.6, 4.2
#: A fold that does not fit is tried at this share of its width, then at half, then at these insets (px) and at none; one
#: under FOLD_LEAST px is none.
FOLD_SHARE, WIDE_PX, SLIM_PX, THIN_PX, FOLD_LEAST = 0.7, 1.8, 0.9, 0.35, 0.15
#: A cap's least area (px); a hole nearer its edge than NEAR_EDGE_PX is drawn at SHRUNK of its size; how far out the
#: outline stands where the cap has no fold (px).
CAP_LEAST, NEAR_EDGE_PX, SHRUNK, NO_FOLD_PX = 12.0, 1.8, 0.65, -0.30


def _clean(ps, eps=CLEAN_PX):
    """Ring `ps` turning left, its points nearer than `eps` (px) to each other one."""
    return csg_flat.oriented(csg_flat.clean2d(ps, eps=eps), ccw=True, clean=True)


def _sound(ps):
    """Whether no two points of ring `ps` are one and it nowhere crosses itself."""
    return len({(round(float(p[0]), 4), round(float(p[1]), 4)) for p in ps}) == len(ps) and simple2d(ps)


def _area(ps):
    """The area inside ring `ps`, less than nothing where it turns right."""
    return 0.5 * sum(ps[i][0] * ps[(i + 1) % len(ps)][1] - ps[(i + 1) % len(ps)][0] * ps[i][1] for i in range(len(ps)))


def _outline(raw_uv, r_try, corner_r_px):
    """The outline drawn within `r_try` px of `raw_uv` and eased, its sharp corners filleted; None where it crosses itself."""
    base = simplify_closed_rdp(raw_uv, r_try) if r_try > 0 else raw_uv
    uv_outer = _clean(_smooth_arcs(base, 2 if r_try > 0 else 1))
    if not _sound(uv_outer):
        uv_outer = _clean(base)
    if not _sound(uv_outer):
        return None
    if not (float(corner_r_px) > 0.1 and len(uv_outer) >= 4):
        return uv_outer
    fil = _clean(_fillet_sharp_corners(uv_outer, corner_r_px), CLEAN_ROUND_PX)
    if len(fil) >= 4 and _sound(fil):
        return fil
    return uv_outer


def _cap_at(uv_outer, ins, dist, h_loops):
    """(the outline, what its cap inset by `dist` is cut to - (outline, cap, points, triangles, holes) - or None where it
    cannot be); `ins` the inset's width, none at 0."""
    np, cand = fh.np_mod(), uv_outer
    if ins > 0.0:
        uv_outer, cand = fold.drop_flat_close(uv_outer, [tuple(q) for q in fold.clamped_inset(uv_outer, dist, h_loops)])
    if not (len(cand) == len(uv_outer) and _area(cand) > CAP_LEAST and _sound(cand)):
        return uv_outer, None
    ca_np, hl_safe = np.asarray(cand, float), []
    for hl in h_loops:
        ha = np.asarray(hl, float)
        hc, dm = ha.mean(0), float(np.sqrt(((ca_np[:, None] - ha[None]) ** 2).sum(2)).min())
        hl_safe.append((hc + SHRUNK * (ha - hc)) if dm < NEAR_EDGE_PX else ha)
    tp, te = csg_flat.bridge_holes(cand, holes=hl_safe, clean=False)
    if len(te) != len(tp) - 2:
        return uv_outer, None
    return uv_outer, ((uv_outer if ins > 0.0 else fold.miter_inset_same_len(cand, NO_FOLD_PX)), cand, tp, te, hl_safe)


def prepare_panel_poly(raw_uv, h_loops, m2_flags, corner_r_px, bevel_outset_px, inset_fn=None, traced=True):
    """The panel's outline as cut: a `traced` one simplified (its pixel steps drawn by straight lines) and eased, one
    already laid in lines (face_cut's) eased by its near neighbours alone (simplified, a straight side's corner was left
    only the side's far ends to be eased with, and was cut 24 px in); both filleted at their sharp corners; the cap
    inset by the fold."""
    rdp_tol = 0.0 if not traced else TRACE_ROUND_PX if float(corner_r_px) >= ROUND_R_PX else (TRACE_SHARP_PX if float(corner_r_px) > SHARP_R_PX else 0)
    ins_w = max(0, float(bevel_outset_px))
    for r_try in ((rdp_tol, LOOSER_PX, LOOSEST_PX, LAST_PX) if rdp_tol > 0 else (0,)):
        uv_outer = _outline(raw_uv, r_try, corner_r_px)
        if uv_outer is None:
            continue
        fn_tries = (ins_w, FOLD_SHARE * ins_w, 0.5 * ins_w) if inset_fn is not None else (ins_w,)   # less fold where it won't fit
        for ins in ((*fn_tries, WIDE_PX, SLIM_PX, THIN_PX, 0.0) if ins_w > FOLD_LEAST else (0.0,)):
            dist = inset_fn(uv_outer) * (ins / ins_w) if (inset_fn is not None and ins in fn_tries) else ins
            uv_outer, got = _cap_at(uv_outer, ins, dist, h_loops)
            if got is not None:
                return (*got, m2_flags)
    uv_outer = _clean(simplify_closed_rdp(raw_uv, PLAIN_PX), CLEAN_PLAIN_PX)
    tp, te = csg_flat.bridge_holes(uv_outer, holes=(), clean=False)
    return fold.miter_inset_same_len(uv_outer, NO_FOLD_PX), uv_outer, tp, te, [], []
