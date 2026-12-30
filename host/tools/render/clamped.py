"""The printed clamps' shapes: turned slit bands, cages, blocks cupped round a drum.

Each laid along x and printable from a face across it, nothing past 45 degrees: the knee's and the leg's sketches
(knee_clamped, leg_clamped) build their pieces of them.
"""
import math

from tools.render import elbow_mount as em
from tools.render import mounting as m

#: The 45-degree chamfer on each printed edge, and the round on a block's upright corners, m.
EDGE_M, FILLET_M = 0.0015, 0.005
#: A cage's honeycomb: a cell's width round and its upright sides' length, the struts' width, the solid rims at its
#: ends, m.
CELL_M, SIDE_M, STRUT_M, RIM_M = 0.008, 0.004, 0.0018, 0.003
#: The most of a band's end step and of its wall a chamfer takes.
STEP_SHARE, WALL_SHARE = 0.45, 0.4
#: How many corners a drum and an oval are drawn with, and a slotted cage between its slots.
ROUND_N, OVAL_N, CAGE_N = 48, 96, 192
#: Where the saddle's lower edge stands round its band, deg under the axis; how far it eases from the cover's radius to
#: the band's for their difference.
SADDLE_DEG, EASE = 75.0, 1.25


def hull(stations, step=0.0005):
    """The drums [(x0, x1, r)] a band's profile [(x, bore, outside)] stays inside, its cones cut `step` long."""
    out = []
    for (xa, _ia, oa), (xb, _ib, ob) in zip(stations[:-1], stations[1:]):
        n = max(1, int(math.ceil((xb - xa) / step))) if xb > xa else 0
        out += [(xa + (xb - xa) * i / n, xa + (xb - xa) * (i + 1) / n,
                 max(oa + (ob - oa) * i / n, oa + (ob - oa) * (i + 1) / n)) for i in range(n)]
    return out


def _ended(end, near, way):
    """A turned profile's end laid anew: the station `end` (x, bore, outside) and the one `near` it along x, `way` (+1 the
    first end, -1 the last) toward that - the two stations its chamfer stands between, from the end in, where the bore
    or the outside runs straight on from it, else the end as it is."""
    (xa, ia, oa), (x1, i1, o1) = end, near
    long = x1 - xa if way > 0 else xa - x1
    if not long > 1e-9:
        return [end]
    edge = min(EDGE_M, STEP_SHARE * long, WALL_SHARE * (oa - ia))
    ci, co = abs(i1 - ia) <= 1e-6, abs(o1 - oa) <= 1e-6
    if not (ci or co):
        return [end]
    if way > 0:
        inside, outside = ia + (i1 - ia) * edge / long, oa + (o1 - oa) * edge / long
    else:
        inside, outside = ia - (ia - i1) * edge / long, oa - (oa - o1) * edge / long
    return [(xa, ia + (edge if ci else 0.0), oa - (edge if co else 0.0)),
            (xa + way * edge, ia if ci else inside, oa if co else outside)]


def turned(stations, slit, colour=em.FRAME, k=ROUND_N, gap=None):
    """A slit clamp band turned to a profile [(x, bore, outside)] rising along x - a step where two stations share an
    x, a cone between two that don't - its straight ends chamfered EDGE_M at 45 degrees without steepening an
    adjacent cone, and only its slit at `slit` (y = r cos) showing; whole round, a ring, with `slit` None; open
    `gap` rad about `slit` where told - a window, no slit."""
    from tools.render import primitives                  # the profile revolved, a CAD solid
    laid_out = (_ended(stations[0], stations[1], 1.0) + list(stations[1:-1])
                + _ended(stations[-1], stations[-2], -1.0)[::-1])
    gap = (0.0 if slit is None else em.SLIT_M / min(r for _x, r, _o in stations)) if gap is None else gap
    solid = primitives.turned(laid_out, (slit or 0.0) + 0.5 * gap, 2.0 * math.pi - gap)
    return [(t, colour) for t in solid]


def honeycomb(inner, outer, x0, x1, colour=em.FRAME, gap=None):
    """A cage's wall round x between radii from x0 to x1: a gabled solid rim at each end, and between them whole rows
    of honeycomb cells with upright sides and 45-degree roofs at `outer` - printable along x either way with zero
    bridges; open over `gap` (rad, rad, from +y toward +z), framed by upright border posts: a CAD solid
    (`honeycombs.caged`)."""
    from tools.render import honeycombs
    return [(t, colour) for t in honeycombs.caged(inner, outer, x0, x1, CELL_M, SIDE_M, STRUT_M, edge=0.0015, gap=gap)]


def _cuts(slots, inner):
    """(the bearing the wall is told from, the widest gap's middle between two `slots`, [(its middle from there, a, b, its
    half width rad)] in order round) of slots [(bearing rad, a, b, width m)] in a wall whose bore is `inner`."""
    parsed = sorted((b % (2.0 * math.pi), s0, s1, math.asin(min(1.0, 0.5 * w / inner))) for b, s0, s1, w in slots)
    mids = [b for b, *_r in parsed]
    gaps = [((mids[(i + 1) % len(mids)] - mids[i]) % (2.0 * math.pi), mids[i]) for i in range(len(mids))]
    span, after = max(gaps)
    origin = (after + 0.5 * span) % (2.0 * math.pi)
    return origin, sorted(((b - origin) % (2.0 * math.pi), s0, s1, h) for b, s0, s1, h in parsed)


def _standing(cuts, u0, u1, x0, x1, outer):
    """[(from at `u0`, from at `u1`, to at `u0`, to at `u1`)]: what a slotted wall from `x0` to `x1` leaves standing between
    two of its bearings: whole, or either side of the one of `cuts` there, its inner end a 45-degree gable."""
    um = 0.5 * (u0 + u1)
    hit = next(((c, s0, s1, h) for c, s0, s1, h in cuts if c - h - 1e-12 <= um <= c + h + 1e-12), None)
    if hit is None:
        return [(x0, x0, x1, x1)]
    c, s0, s1, h = hit
    rise = outer * h
    lo0, lo1 = (max(x0, s0 - rise * (1.0 - min(abs(u - c) / h, 1.0))) for u in (u0, u1))
    hi0, hi1 = (min(x1, s1 + rise * (1.0 - min(abs(u - c) / h, 1.0))) for u in (u0, u1))
    return ([(x0, x0, lo0, lo1)] if s0 > x0 + 1e-9 else []) + ([(hi0, hi1, x1, x1)] if s1 < x1 - 1e-9 else [])


def slotted(inner, outer, x0, x1, slots=(), colour=em.FRAME, k=CAGE_N):
    """A solid cage wall round x between `inner` and `outer` from `x0` to `x1`, cut by `slots` [(bearing rad, a, b,
    width m)]: each slot open where `a` reaches `x0` or `b` reaches `x1`, and closed with a 45-degree gable at its
    inner end so nothing bridges along x either way."""
    import numpy as np
    if not slots:
        return m.band_x(inner, outer, x0, x1, colour, k=k)
    origin, cuts = _cuts(slots, inner)
    pts = set(np.linspace(0.0, 2.0 * math.pi, k + 1).tolist())
    for c, _s0, _s1, h in cuts:
        pts.update(np.linspace(c - h, c, 5).tolist() + np.linspace(c, c + h, 5).tolist())
    turns = sorted(pts)

    def pt(x, r, u):
        a = origin + u
        return np.array([x, r * math.cos(a), r * math.sin(a)])

    def quad(p0, p1, p2, p3):
        return [(np.array((p0, p1, p2)), colour), (np.array((p0, p2, p3)), colour)]
    tris = []
    for u0, u1 in zip(turns[:-1], turns[1:]):
        for a0, a1, b0, b1 in _standing(cuts, u0, u1, x0, x1, outer):
            tris += quad(pt(a0, outer, u0), pt(a1, outer, u1), pt(b1, outer, u1), pt(b0, outer, u0))
            tris += quad(pt(a0, inner, u0), pt(b0, inner, u0), pt(b1, inner, u1), pt(a1, inner, u1))
            tris += quad(pt(a0, inner, u0), pt(a1, inner, u1), pt(a1, outer, u1), pt(a0, outer, u0))
            tris += quad(pt(b0, inner, u0), pt(b0, outer, u0), pt(b1, outer, u1), pt(b1, inner, u1))
    for c, s0, s1, h in cuts:
        xa, xb = (s0 if s0 > x0 + 1e-9 else x0), (s1 if s1 < x1 - 1e-9 else x1)
        tris += quad(pt(xa, inner, c - h), pt(xb, inner, c - h), pt(xb, outer, c - h), pt(xa, outer, c - h))
        tris += quad(pt(xa, inner, c + h), pt(xa, outer, c + h), pt(xb, outer, c + h), pt(xb, inner, c + h))
    return tris



def saddled(xs, over, top, zs, on, wide):
    """[(tri, colour)]: a saddle along x over `xs` (from, to), on a band `over` round up to its seat at `top` (y), over z to
    `zs`[1]: `wide` round as far as `on` - a cover under it -, then eased down onto the band, C1 smooth, 37.6-deg
    chamfers at its ends. known(form: its outline's corners (y, z), its rings' places and its ends' chamfer, m)"""
    import numpy as np
    from tools.render import csg_flat, primitives
    angs = np.radians(np.linspace(90.0, -SADDLE_DEG, 37))

    def ring_2d(r):
        arc = [(r * math.cos(a), r * math.sin(a)) for a in angs]
        pts = [(top, -wide * math.sin(math.radians(SADDLE_DEG))), (top, zs[1] + 0.004), (0.0, wide + 0.008)] + arc
        return csg_flat.filleted2d(pts, r=0.003)

    step = on + EASE * max(0.0, wide - over)
    stations = sorted({xs[0], xs[0] + 0.00156, min(on, xs[1] - 0.002),
                       *np.linspace(min(on, xs[1] - 0.002), min(step, xs[1] - 0.002), 8)[1:],
                       xs[1] - 0.00156, xs[1]})
    rings = []
    for k, x in enumerate(stations):
        t = 0.0 if x <= on or step <= on + 1e-9 else float(np.clip((x - on) / (step - on), 0.0, 1.0))
        p2 = ring_2d(wide - (wide - over) * 0.5 * (1.0 - math.cos(math.pi * t)))
        if k in (0, len(stations) - 1):
            p2 = csg_flat.inset2d(p2, 0.0012, outer=True)
        rings.append(np.c_[np.full(len(p2), x), p2])
    return [(t, em.FRAME) for t in primitives.lofted(rings)]   # a CAD loft through the rings


def box(xs, zs):
    """A rectangle's outline in (x, z)."""
    import numpy as np
    return np.array([(xs[0], zs[0]), (xs[1], zs[0]), (xs[1], zs[1]), (xs[0], zs[1])])


def cupped(centre, r, y, zs, below=True):
    """The outline in (y, z) of a block from the level `y` to a circle round `centre` (y, z) of radius `r`, hugging
    it from below (or above) over z in `zs`, straight up its side (or down) past it."""
    import numpy as np
    way = -1.0 if below else 1.0
    arc = []
    for z in np.linspace(zs[1], zs[0], 33):
        d = z - centre[1]
        arc.append((centre[0] + way * math.sqrt(r * r - d * d) if abs(d) < r else centre[0], z))
    return np.array([(y, zs[0]), (y, zs[1])] + arc)


def necked(centre, r, y, zs, depth):
    """The outline in (y, z) of a block from its seat's edge - the level `y` over z in `zs` - tapering to a neck
    `depth` across where it meets a circle round `centre` (y, z) of radius `r`, aimed at the circle's middle, and
    hugging the circle between: a saddle's waist on its drum, or a foot's under it."""
    import numpy as np
    way = math.atan2(0.5 * (zs[0] + zs[1]) - centre[1], y - centre[0])          # toward the seat's middle
    half = math.asin(min(0.5 * depth / r, 1.0))
    arc = [(centre[0] + r * math.cos(t), centre[1] + r * math.sin(t)) for t in np.linspace(way - half, way + half, 17)]
    arc = arc if arc[0][1] >= arc[-1][1] else arc[::-1]                        # from the seat's far side back
    return np.array([(y, zs[0]), (y, zs[1])] + arc)


def bridged(a, ra, b, rb, depth):
    """The outline in (y, z) of a web `depth` across between two circles - round `a` (y, z) of radius `ra` and round
    `b` of radius `rb` - hugging each where it meets it."""
    import numpy as np
    out = []
    for c, r, o in ((a, ra, b), (b, rb, a)):
        way, half = math.atan2(o[1] - c[1], o[0] - c[0]), math.asin(min(0.5 * depth / r, 1.0))
        out += [(c[0] + r * math.cos(t), c[1] + r * math.sin(t)) for t in np.linspace(way - half, way + half, 17)]
    return np.array(out)


def oval(a, b, centre=(0.0, 0.0), n=OVAL_N):
    """A seat's or a yoke's outline: the flanges' rounded oval (`elbow_mount.POWER`), half-widths `a` and `b`."""
    import numpy as np
    t = np.arange(n) * 2.0 * math.pi / n
    c, s = np.cos(t), np.sin(t)
    p = 2.0 / em.POWER
    return np.c_[centre[0] + np.sign(c) * np.abs(c) ** p * a, centre[1] + np.sign(s) * np.abs(s) ** p * b]


def tilted(tris, angle, centre):
    """`tris` turned `angle` rad about x round `centre` (y, z), +y toward +z."""
    import numpy as np
    c, s = math.cos(angle), math.sin(angle)
    turn, pivot = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]), np.array([0.0, centre[0], centre[1]])
    return [((tri - pivot) @ turn.T + pivot, col) for tri, col in tris]


def filleted(outline, r=FILLET_M, n=6, straight=165.0):
    """`outline` (2-d, in order round) with each corner sharper than `straight` degrees rounded `r` round, tangent to
    both its edges, a round taking at most half of each edge: an upright edge in print, so as printable rounded."""
    import numpy as np
    pts = np.asarray(outline, float)
    out = []
    for i in range(len(pts)):
        p, a, b = pts[i], pts[i - 1], pts[(i + 1) % len(pts)]
        ua, ub = a - p, b - p
        la, lb = float(np.linalg.norm(ua)), float(np.linalg.norm(ub))
        if la < 1e-9 or lb < 1e-9:
            continue
        ua, ub = ua / la, ub / lb
        angle = math.acos(max(-1.0, min(1.0, float(ua @ ub))))
        if math.degrees(angle) > straight:
            out.append(p)
            continue
        half = 0.5 * angle
        d = min(r / math.tan(half), 0.5 * la, 0.5 * lb)
        rr = d * math.tan(half)
        t1, t2 = p + ua * d, p + ub * d
        c = p + (ua + ub) / float(np.linalg.norm(ua + ub)) * (rr / math.sin(half))
        a1 = math.atan2(t1[1] - c[1], t1[0] - c[0])
        sweep = (math.atan2(t2[1] - c[1], t2[0] - c[0]) - a1 + math.pi) % (2.0 * math.pi) - math.pi
        out += [c + rr * np.array([math.cos(a1 + s * sweep), math.sin(a1 + s * sweep)])
                for s in np.linspace(0.0, 1.0, n + 1)]
    return np.array([p for i, p in enumerate(out) if float(np.linalg.norm(p - out[i - 1])) > 1e-9])  # rounds met
