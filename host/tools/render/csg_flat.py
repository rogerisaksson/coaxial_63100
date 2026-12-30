"""Flat outlines, a solid's before it is drawn out: cleaned, wound, rounded, inset, bridged."""
import math

#: How many corners a round has where none is asked; an outline's corners' round, m.
ROUND_N, SOFT_M = 48, 0.002

#: The least cosine of half a corner its mitre is drawn out by: a sharper corner's is cut there; the share of an inset that
#: would take an edge to nothing it stops at.
MITRE_LEAST, EDGE_SHARE = 0.40, 0.80


def _signed_area(pts):
    """Signed 2D area of closed polygon `pts` (CCW positive)."""
    import numpy as np
    p = np.asarray(pts, float)
    return 0.5 * float(np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]))


def clean2d(pts, eps=1e-7):
    """Remove duplicate and nearly collinear vertices from 2D polygon `pts`."""
    import numpy as np
    p = np.asarray(pts, float)
    keep = [p[0]]
    for pt in p[1:]:
        if float(np.linalg.norm(pt - keep[-1])) > eps:
            keep.append(pt)
    if len(keep) > 2 and float(np.linalg.norm(keep[0] - keep[-1])) <= eps:
        keep.pop()
    p = np.asarray(keep, float)
    out = []
    n = len(p)
    for i in range(n):
        u, v = p[i] - p[i - 1], p[(i + 1) % n] - p[i]
        lu, lv = float(np.linalg.norm(u)), float(np.linalg.norm(v))
        if lu > eps and lv > eps and abs(float(u[0] * v[1] - u[1] * v[0])) > 1e-11 * lu * lv:
            out.append(p[i])
    return np.asarray(out, float) if len(out) >= 3 else p


def oriented(pts, ccw=True, clean=True):
    """Return 2D loop wound CCW (`ccw=True`) or CW (`ccw=False`), removing collinear vertices when `clean`."""
    import numpy as np
    p = clean2d(pts) if clean else np.asarray(pts, float)
    return p if (_signed_area(p) >= 0.0) == ccw else p[::-1].copy()


def box2d(u, v):
    """CCW 2D rectangle over `u = (u0, u1)` and `v = (v0, v1)`."""
    import numpy as np
    return np.array([(u[0], v[0]), (u[1], v[0]), (u[1], v[1]), (u[0], v[1])], float)


def circle2d(r, fn=ROUND_N, at=(0.0, 0.0)):
    """CCW 2D circle of radius `r` centred at `at`."""
    import numpy as np
    t = np.arange(fn) * 2.0 * math.pi / fn
    return np.c_[at[0] + r * np.cos(t), at[1] + r * np.sin(t)]


def crossing(pts):
    """(i, j): the first two sides of the closed outline `pts` (k, 2), from corner i and from corner j on, that cross each other; None
    where none do. A face of such an outline is none: the kernel stands a solid on it and tells no triangles of its ends."""
    import numpy as np
    p = np.asarray(pts, float)
    q = np.roll(p, -1, axis=0)
    i, j = np.triu_indices(len(p), 2)
    aside = lambda a, b, c: (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    met = np.flatnonzero((aside(p[i], q[i], p[j]) * aside(p[i], q[i], q[j]) < 0.0) & (aside(p[j], q[j], p[i]) * aside(p[j], q[j], q[i]) < 0.0))
    return (int(i[met[0]]), int(j[met[0]])) if len(met) else None


def teardrop2d(r, up=1.0, fn=ROUND_N, at=(0.0, 0.0)):
    """CCW 2D teardrop: circle `r` with a circumscribed 45-deg roof apex along `up` (+1 or -1 on coord 1):
    known(form: three quarters of a circle, its ends where the roof is tangent)."""
    import numpy as np
    s = 1.0 if up >= 0.0 else -1.0
    k = max(12, (3 * fn) // 4)
    angs = np.linspace(0.75 * math.pi, 2.25 * math.pi, k) if s > 0.0 else np.linspace(-0.25 * math.pi, 1.25 * math.pi, k)
    pts = [(at[0] + r * math.cos(a), at[1] + r * math.sin(a)) for a in angs]
    pts.append((at[0], at[1] + s * r * math.sqrt(2.0)))
    return oriented(pts, ccw=True)


def filleted2d(outline, r=SOFT_M, n=6, straight=168.0):
    """Round corners of 2D `outline` sharper than `straight` deg using radius `r`."""
    from tools.render import clamped as cl
    pts = clean2d(outline)
    return cl.filleted(pts, r=r, n=n, straight=straight) if len(pts) >= 3 else pts


def inset2d(pts, amount, outer=True):
    """Return closed 2D loop `pts` with equal vertex count offset into solid by `amount` m (`outer` vs hole)."""
    import numpy as np
    p = np.asarray(pts, float)
    if abs(float(amount)) <= 1e-9 or len(p) < 3:
        return p.copy()
    e_prev = p - np.roll(p, 1, axis=0)
    e_next = np.roll(p, -1, axis=0) - p
    l_prev = np.linalg.norm(e_prev, axis=1)
    l_next = np.linalg.norm(e_next, axis=1)
    t1 = e_prev / np.maximum(l_prev[:, None], 1e-12)
    t2 = e_next / np.maximum(l_next[:, None], 1e-12)
    ccw_poly = _signed_area(p) >= 0.0
    # Left normal (-ty, tx) points inward for a CCW loop, outward for a CW loop.
    sgn = (1.0 if ccw_poly else -1.0) * (1.0 if outer else -1.0)
    n1 = sgn * np.c_[-t1[:, 1], t1[:, 0]]
    n2 = sgn * np.c_[-t2[:, 1], t2[:, 0]]
    m = n1 + n2
    m_len = np.linalg.norm(m, axis=1)
    safe = np.where(m_len[:, None] > 1e-9, m / np.maximum(m_len[:, None], 1e-12), n1)
    cos_half = np.maximum(np.sum(safe * n1, axis=1), MITRE_LEAST)
    disp = (float(amount) / cos_half)[:, None] * safe
    edge = np.roll(p, -1, axis=0) - p
    d_edge = np.roll(disp, -1, axis=0) - disp
    e2 = np.sum(edge * edge, axis=1)
    de = np.sum(edge * d_edge, axis=1)
    bad = de < -1e-12
    alpha = float(np.min(EDGE_SHARE * e2[bad] / (-de[bad]))) if np.any(bad) else 1.0
    out = p + min(1.0, alpha) * disp
    while _signed_area(out) * _signed_area(p) <= 0.0 and alpha > 1e-3:
        alpha *= 0.5
        out = p + alpha * disp
    return out


def offset2d(pts, delta):
    """Return cleaned closed 2D polygon `pts` expanded outward by `delta` m (negative shrinks inward)."""
    return clean2d(inset2d(pts, -float(delta), outer=True))


def _segments_cross(a, b, c, d, eps=1e-9):
    """True when open segments (a, b) and (c, d) intersect properly or pass near an endpoint."""
    def cr(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    d1, d2 = cr(c, d, a), cr(c, d, b)
    d3, d4 = cr(a, b, c), cr(a, b, d)
    if (d1 * d2 < -eps) and (d3 * d4 < -eps):
        return True
    for pt, s, e in ((a, c, d), (b, c, d), (c, a, b), (d, a, b)):
        seg = e - s
        l2 = float(seg @ seg)
        if l2 > eps and 0.0 <= float((pt - s) @ seg) <= l2 and abs(cr(s, e, pt)) / math.sqrt(l2) < 1e-8:
            return True
    return False


def _visible(m, poly, all_loops, forbid):
    """Find vertex index in `poly` visible from hole vertex `m` without crossing any edge of `all_loops`."""
    import numpy as np
    order = sorted(range(len(poly)), key=lambda i: float(np.linalg.norm(poly[i] - m)))
    for i in order:
        if i in forbid:
            continue
        v = poly[i]
        d = v - m
        if float(d @ d) < 1e-14:
            continue
        blocked = False
        for loop in all_loops:
            n = len(loop)
            for k in range(n):
                p, q = loop[k], loop[(k + 1) % n]
                if (float(np.linalg.norm(p - v)) < 1e-9 or float(np.linalg.norm(q - v)) < 1e-9
                        or float(np.linalg.norm(p - m)) < 1e-9 or float(np.linalg.norm(q - m)) < 1e-9):
                    continue
                if _segments_cross(m, v, p, q):
                    blocked = True
                    break
            if blocked:
                break
        if not blocked:
            return i
    return order[0]


def bridge_holes(outer, holes=(), clean=True):
    """Bridge CW `holes` into CCW `outer` via mutually visible cut edges, returning `(simple_2d, tri_idx)`."""
    import numpy as np
    from tools.render import foot
    poly = oriented(outer, ccw=True, clean=clean)
    if not holes:
        return poly, foot.ears(poly)
    cw_holes = sorted((oriented(h, ccw=False, clean=clean) for h in holes), key=lambda h: -float(h[:, 0].max()))
    forbid = set()
    for idx_h, hole in enumerate(cw_holes):
        m_i = int(np.argmax(hole[:, 0]))
        m = hole[m_i]
        all_loops = [poly] + cw_holes[idx_h:]
        v_i = _visible(m, poly, all_loops, forbid)
        rolled = np.roll(hole, -m_i, axis=0)
        v_pt = poly[v_i]
        poly = np.vstack([poly[:v_i + 1], rolled, [rolled[0], v_pt], poly[v_i + 1:]])
        forbid = set()
    return poly, foot.ears(poly)


def lay2d(pts, h, axis):
    """Map 2D coordinates `pts` onto plane `axis = h` preserving cyclic right-handed orientation `(i0, i1, axis)`."""
    import numpy as np
    p = np.asarray(pts, float)
    hs = np.full(len(p), float(h))
    if axis == 0:
        return np.c_[hs, p[:, 0], p[:, 1]]
    if axis == 1:
        return np.c_[p[:, 1], hs, p[:, 0]]
    return np.c_[p[:, 0], p[:, 1], hs]
