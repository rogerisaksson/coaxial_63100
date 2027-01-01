"""The printed clamps' shapes: turned slit bands, cages, blocks cupped round a drum.

Each laid along x and printable from a face across it, nothing past 45 degrees: the knee's and the leg's sketches
(knee_clamped, leg_clamped) build their pieces of them.
"""
import math

from tools.render import elbow_mount as em
from tools.render import knee_loads as kl

#: The 45-degree chamfer on each printed edge, and the round on a block's upright corners, m.
EDGE_M, FILLET_M = 0.0015, 0.005
#: The least of a side that stands between two rounds, and what is none, m.
LEAST_M, NONE_M = 0.0002, 1e-9
#: A cage's honeycomb: a cell's width round and its upright sides' length, the struts' width, the solid rims at its
#: ends, m.
CELL_M, SIDE_M, STRUT_M, RIM_M = 0.008, 0.004, 1e-3 * kl.THIN, 0.003
#: The most of a band's end step and of its wall a chamfer takes.
STEP_SHARE, WALL_SHARE = 0.45, 0.4
#: How many corners a drum and an oval are drawn with.
ROUND_N, OVAL_N = 48, 96
#: A saddle's shell, how deep in its band, its round off the socket, m; that one's corners, arc's.
SHELL_M, IN_BAND_M, SOFT_M, SOFT_N, HUG_N = 0.012, 0.002, 0.012, 8, 37
#: A saddle's foot's rounds, m: behind, on its band, their share, short of the front, sunk; rings.
STEP_M, FOOT_M, FOOT_SHARE, FOOT_IN_M, SUNK_M, FOOT_N = 0.004, 0.008, 0.8, 0.003, 0.0008, 6
#: What is off such a foot's edge where it begins, m, and over how much of its length, times that.
FOOT_OUT_M, FOOT_RISE = 0.0012, 1.3
#: How far round its circle a saddle's flank goes on at the most, rad.
ENDS = math.radians(85.0)
#: How far a saddle's shell goes on round past its flank, rad, and that arc's corners.
PAST_RAD, PAST_N = 0.5, 9
#: How little past its flank the shell goes on behind the band, rad.
PAST_BACK_RAD = 0.02
#: The least round a web leaves its circles by, m, and what it shrinks by at a time.
SOFT_LEAST_M, SOFT_LESS = 0.002, 0.9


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
    from tools.render import rings                       # the profile revolved, a CAD solid
    laid_out = (_ended(stations[0], stations[1], 1.0) + list(stations[1:-1])
                + _ended(stations[-1], stations[-2], -1.0)[::-1])
    gap = (0.0 if slit is None else em.SLIT_M / min(r for _x, r, _o in stations)) if gap is None else gap
    solid = rings.turned(laid_out, (slit or 0.0) + 0.5 * gap, 2.0 * math.pi - gap)
    return [(t, colour) for t in solid]


def honeycomb(inner, outer, x0, x1, colour=em.FRAME, gap=None):
    """A cage's wall round x between radii from x0 to x1: a gabled solid rim at each end, and between them whole rows
    of honeycomb cells with upright sides and 45-degree roofs at `outer` - printable along x either way with zero
    bridges; open over `gap` (rad, rad, from +y toward +z), framed by upright border posts: a CAD solid
    (`honeycombs.caged`)."""
    from tools.render import honeycombs
    return [(t, colour) for t in honeycombs.caged(inner, outer, x0, x1, CELL_M, SIDE_M, STRUT_M, edge=0.0015, gap=gap)]


def slotted(inner, outer, x0, x1, slots=(), colour=em.FRAME):
    """A solid cage wall round x between `inner` and `outer` from `x0` to `x1`."""
    from tools.render import honeycombs
    return [(t, colour) for t in honeycombs.slotted(inner, outer, x0, x1, slots)]


def _hugging(r, y, zs, thick, past=None):
    """([(y, z)] m, its two flanks' bearings on the circle, rad)."""
    import numpy as np
    shell, halves, ends = r + thick, [], []
    for z, way in ((zs[1], 1.0), (zs[0], -1.0)):
        bearing = math.atan2(z, y) + way * math.acos(min(shell / math.hypot(y, z), 1.0))
        meets = shell * np.array((math.cos(bearing), math.sin(bearing)))
        down = (meets - (y, z)) / np.linalg.norm(meets - (y, z))
        if abs(bearing) > ENDS:                          # no further round than that: what went on bore only at its own tip, the clamp's weakest place
            bearing = way * ENDS
            meets = np.array((y, z)) + down * (math.tan(bearing) * y - z) / (down[1] - math.tan(bearing) * down[0])
        end = way * min(abs(bearing + way * (PAST_RAD if past is None else past)), max(ENDS, abs(bearing)))
        on = [(shell * math.cos(t), shell * math.sin(t)) for t in np.linspace(bearing, end, PAST_N)[1:]] if abs(end - bearing) > 1e-3 else []
        bearing = end if on else bearing
        turn = math.acos(max(-1.0, min(1.0, -float(down[0]))))               # from straight down the socket's side to that tangent
        off = SOFT_M * math.tan(0.5 * turn)
        halves.append([(y + off - SOFT_M * math.sin(k * turn / SOFT_N), z + way * SOFT_M * (1.0 - math.cos(k * turn / SOFT_N)))
                       for k in range(SOFT_N + 1)] + [tuple(meets), *on, (r * math.cos(bearing), r * math.sin(bearing))])
        ends.append(bearing)
    inner = [(r * math.cos(t), r * math.sin(t)) for t in np.linspace(ends[0], ends[1], HUG_N)]
    return np.array(halves[0] + inner[1:-1] + halves[1][::-1]), ends


def _footed(xs, out, ends, band):
    """[[(k, 3)], [(k, 3)]] m: the lofts of the hollow rounds a shell's flanks stand on a band by."""
    import numpy as np
    from tools.render import csg_flat
    lofts, turns = [], np.linspace(0.0, 0.5 * math.pi, SOFT_N + 1)
    for side, way in ((0, 1.0), (1, -1.0)):
        rings = []
        for k, x in enumerate((xs[0], xs[0] + FOOT_RISE * FOOT_OUT_M, *np.linspace(xs[0], xs[1], FOOT_N)[1:])):
            at, r = ends(x)[side], min(FOOT_M, FOOT_SHARE * (out(x) - band))
            # known(form: a quarter of a circle from the flank out to the band, and back under both)
            rows = [(band + r, -SUNK_M), *((band + r * (1.0 - math.sin(t)), r * (1.0 - math.cos(t))) for t in turns), (band - SUNK_M, r), (band - SUNK_M, -SUNK_M)]
            p2 = np.array([(far * math.cos(at + way * u / band), far * math.sin(at + way * u / band)) for far, u in rows])
            rings.append(np.c_[np.full(len(p2), x), p2 if k else csg_flat.inset2d(p2, FOOT_OUT_M, outer=True)])
        lofts.append(rings)
    return lofts


def saddled(xs, over, y, zs, on, wide):
    """(a saddle's lofts, its turned band, its flanks' bearings). known(form: its rings' places, m)"""
    import numpy as np
    from tools.render import csg_flat
    band = over + IN_BAND_M
    out = lambda x: float(np.interp(x, (on, xs[1]), (wide + SHELL_M, band))) if wide > over else band
    ends = lambda x: _hugging(over, y, zs, out(x) - over)[1]
    rise = FOOT_RISE * FOOT_OUT_M
    stations = sorted({xs[0], xs[0] + rise, *((on,) if wide > over else ()), xs[1] - rise, xs[1]})
    body = []
    for k, x in enumerate(stations):
        p2, _ends = _hugging(over, y, zs, out(x) - over, float(np.interp(x, (xs[0], on), (PAST_BACK_RAD, PAST_RAD))) if wide > over else None)
        if k in (0, len(stations) - 1):
            p2 = csg_flat.inset2d(p2, FOOT_OUT_M, outer=True)
        body.append(np.c_[np.full(len(p2), x), p2])
    if wide <= over:
        return [body], [], ends(on)
    step = [(on - STEP_M * (1.0 - math.sin(t)), wide - STEP_M * (1.0 - math.cos(t))) for t in np.linspace(0.0, 0.5 * math.pi, SOFT_N + 1)]
    behind = [(xs[0] - STEP_M, wide), *step, (on, over - STEP_M), (xs[0] - STEP_M, over - STEP_M)]
    return [body, *_footed((on, xs[1] - FOOT_IN_M), out, ends, band)], behind, ends(on)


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


def cradled(centre, runs, low, zs, colour=em.FRAME):
    """[(tri, colour)]: a block from the level `low` straight up to the drums it cradles (`runs`)."""
    from tools.render import primitives
    first, last = min(x0 for _r, x0, _x1 in runs), max(x1 for _r, _x0, x1 in runs)

    def make():
        import cadquery as cq
        mm, ahead = 1e3, cq.Vector(1.0, 0.0, 0.0)
        box = cq.Solid.makeBox(mm * (last - first), mm * (centre[0] - low), mm * (zs[1] - zs[0]), cq.Vector(mm * first, mm * low, mm * zs[0]))
        ends = [e for e in box.Edges() if abs(e.startPoint().x - e.endPoint().x) < primitives.NEAR and e.Center().y < mm * centre[0] - primitives.NEAR]
        drums = [cq.Solid.makeCylinder(mm * r, mm * (x1 - x0), cq.Vector(mm * x0, mm * centre[0], mm * centre[1]), ahead) for r, x0, x1 in runs]
        return primitives.worn(box, mm * EDGE_M, ('chamfer', ends)).cut(*drums)
    told = repr([tuple(round(float(v), 9) for v in row) for row in (*runs, centre, zs, (low,))])
    return [(t, colour) for t in primitives.kept('cradled', make, told)]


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


def bridged(a, ra, b, rb, depth, soft):
    """The outline in (y, z) of a web `depth` across between two circles."""
    import numpy as np
    a, b, half = np.asarray(a, float), np.asarray(b, float), 0.5 * depth
    far = float(np.linalg.norm(b - a))
    along = (b - a) / far
    aside = np.array((-along[1], along[0]))
    reach = lambda r, q: math.sqrt(max((r + q) ** 2 - (half + q) ** 2, 0.0))     # how far off a circle's middle its round's stands along the web
    while soft > SOFT_LEAST_M and reach(ra, soft) + reach(rb, soft) > far:
        soft *= SOFT_LESS
    sides = []
    for s, way in ((reach(ra, soft), 1.0), (far - reach(rb, soft), -1.0)):                 # one side's two rounds, each from its circle on
        middle = np.array((s, half + soft))
        off = np.array((0.0, 0.0) if way > 0.0 else (far, 0.0))
        start = math.atan2(*(off - middle)[::-1])
        turn = math.remainder(-0.5 * math.pi - start, 2.0 * math.pi)
        arc = [middle + soft * np.array((math.cos(start + turn * k / SOFT_N), math.sin(start + turn * k / SOFT_N))) for k in range(SOFT_N + 1)]
        sides.append(arc if way > 0.0 else arc[::-1])
    one = sides[0] + sides[1]

    def hugged(r, end, off):                             # round a circle from this side of the web to the other, facing the other circle
        turn = math.atan2(end[1], abs(end[0] - off))
        toward = 1.0 if off == 0.0 else -1.0
        return [np.array((off + toward * r * math.cos(t), r * math.sin(t))) for t in np.linspace(turn, -turn, 17)[1:-1]]
    ring = one + hugged(rb, one[-1], far) + [q * (1.0, -1.0) for q in one[::-1]] + hugged(ra, one[0], 0.0)[::-1]
    return np.array([a + q[0] * along + q[1] * aside for q in ring])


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


def _asked(corner, before, after, r, straight):
    """How far down either of its sides a `corner` (u, v) is rounded off by a round `r`, m."""
    (u, v), (au, av), (bu, bv) = corner, before, after
    behind, ahead = math.hypot(au - u, av - v), math.hypot(bu - u, bv - v)
    angle = math.acos(max(-1.0, min(1.0, ((au - u) * (bu - u) + (av - v) * (bv - v)) / (behind * ahead))))
    return 0.0 if math.degrees(angle) > straight else min(r / math.tan(0.5 * angle), 0.5 * behind, 0.5 * ahead)


def _next(ring):
    """A closed `ring` told from its second on: beside each, the one after it."""
    return [*ring[1:], ring[0]]


def _before(ring):
    """A closed `ring` told from its last on: beside each, the one before it."""
    return [ring[-1], *ring[:-1]]


def _bare(side, one, other):
    """What two rounds leave of a side short of LEAST_M, m; nought where they leave that or nothing."""
    left = side - one - other
    return LEAST_M - left if NONE_M < left < min(LEAST_M, side) - NONE_M else 0.0


def _rounded_off(pts, r, straight):
    """[m]: how far down its sides each corner of the closed `pts` is rounded off, no sliver left."""
    sides = list(map(math.dist, pts, _next(pts)))        # each corner's: the one ahead of it
    off = [_asked(corner, before, after, r, straight) for corner, before, after in zip(pts, _before(pts), _next(pts))]
    for _pass in pts:
        short = list(map(_bare, sides, off, _next(off)))
        if not any(short):
            break
        off = [max(own - max(after, behind), 0.0) for own, after, behind in zip(off, short, _before(short))]
    return off


def filleted(outline, r=FILLET_M, n=6, straight=165.0):
    """`outline` (2-d, in order round) with each corner sharper than `straight` degrees rounded `r` round."""
    import numpy as np
    told = np.asarray(outline, float)
    pts = [p for i, p in enumerate(told) if math.dist(p, told[i - 1]) > NONE_M]
    out = []
    for i, d in enumerate(_rounded_off(pts, r, straight)):
        p, a, b = pts[i], pts[i - 1], pts[(i + 1) % len(pts)]
        if d <= 0.0:
            out.append(p)
            continue
        ua, ub = (a - p) / float(np.linalg.norm(a - p)), (b - p) / float(np.linalg.norm(b - p))
        half = 0.5 * math.acos(max(-1.0, min(1.0, float(ua @ ub))))
        rr = d * math.tan(half)
        t1, t2 = p + ua * d, p + ub * d
        c = p + (ua + ub) / float(np.linalg.norm(ua + ub)) * (rr / math.sin(half))
        a1 = math.atan2(t1[1] - c[1], t1[0] - c[0])
        sweep = (math.atan2(t2[1] - c[1], t2[0] - c[0]) - a1 + math.pi) % (2.0 * math.pi) - math.pi
        out += [c + rr * np.array([math.cos(a1 + s * sweep), math.sin(a1 + s * sweep)])
                for s in np.linspace(0.0, 1.0, n + 1)]
    return np.array([p for i, p in enumerate(out) if float(np.linalg.norm(p - out[i - 1])) > 1e-9])  # rounds met
