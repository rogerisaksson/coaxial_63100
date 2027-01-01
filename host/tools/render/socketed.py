"""A limb's tube's socket, one with the print it stands in: the tube bonded into it, no flange.

    wall = socketed.walled(r, ld, bed, roof)             # m: the least wall round a tube that carries `ld`, printed lying
    tris = socketed.lying(r, wall, long, way, ...)       # about the tube's axis, y up it, its floor at y = 0
    tris = socketed.standing(r, wall, long, way, ...)    # printed on its mouth, a flare from it out to what it stands on

A tube stood on a flange, a shim under it and four screws through both into a saddle: of the robot's 32 such screws 12 met no
print or less of it than their insert is long, and an insert in the print bears less than the knee asks of each. The tube's
socket is part of the saddle instead, DEEP of the tube's width deep, the bond all round it: three prints are one, and what
bends the tube bends the socket along its layers where it is printed lying.

Printed so, its layers across x and grown the way `grow` tells, nothing hangs: the bore is the tube's round but for its roof, two flats at 45
degrees that run out in a round over the tube (`hollow`), a channel along it; the outside runs straight down to the bed from its widest and in at 45 degrees
over the roof. A socket that stands out past the print's foot on the bed comes in from the bed at 45 degrees
(`foot`). Printed standing, on its mouth, what bends the tube runs across its layers: its wall is held to `knee_loads.ACROSS` of the
polymer's allowable. Over a tube's end its bore closes in a cone, for a flat floor would hang: the well its cable turns out by.
"""
import functools
import inspect
import math
from typing import Any

from tools.render import elbow_mount as em
from tools.render import knee_loads as kl
from tools.render import outlines, primitives

#: How deep a tube stands in its socket, a share of its width; the print left under its end, m.
DEEP, FLOOR_M = 1.1, 0.003
#: The print left over the line a bore's roof's two flats would meet in, the thinnest a print has, m: more of it over the round they end in; the chamfer along the bed, the mouth's outside and in, m; what
#: a wall grows by at a time till it holds, a line, and the most of it, m.
RIDGE_M, BED_M, EDGE_M, LEAD_M, STEP_M, MOST_M = 1e-3 * kl.THIN, 0.004, 0.001, 0.0008, 1e-3 * kl.LINE, 0.020
#: How much narrower than its tube a lying socket's well is, m: the ledge the tube's end stands on.
LEDGE_M = 0.004
#: How far past a socket's mouth what cuts its bore reaches, times its length.
PAST = 1.1
#: The rise for a length out of what comes in from the bed, flares to it or roofs a hole: a little steeper than 45 degrees; the bearing off up
#: the layers at which a round's skin stands so, rad.
STEEP = 1.06
ROOFED = math.atan(STEEP)
#: The round the roof of a hole that lies across the layers ends in, its radius, m: what of it leans more than 45 degrees is 6.7 mm broad, no more than a
#: printer bridges over nothing (`overhung.BRIDGED`). Run on to a point the roof was a notch of 87 degrees, the thinnest print there is over it.
CROWN_M = 0.0048
#: How near that a round is as wide, m; how much narrower than its hole the round is at the least a roof ends in, m: by less its flats were a quarter of a millimetre long and took no edge off.
SAME_M, FLAT_M = 1e-7, 0.0015
#: How many sides an eighth of a round is drawn with: a true arc's in the solid (`primitives`); how many a standing socket's flare, and how
#: far its top stands proud of the socket, m: flush with it, the flare's sides ran into its round in slivers of no width.
ARC_N, FLARE_N, FLARE_M = 8, 64, 1e-4


def bore_r(r):
    """A socket's bore's radius round a tube `r`, m: the bond's line round it."""
    return r + em.BOND_M


def deep(r):
    """How deep a tube `r` round stands in its socket, m: to the millimetre."""
    return round(DEEP * 2.0 * r, 3)


def roofed(r):
    """How far over the axis of a tube `r` round its lying socket reaches at the least, m: to where its bore's roof's flats would meet and RIDGE_M on."""
    return round(bore_r(r) / math.cos(ROOFED) + RIDGE_M, 6)


def _arc(r, a0, a1):
    """[(u, v)] on a circle `r` from the bearing `a0` to `a1`, rad off up the layers."""
    n = max(1, round(abs(a1 - a0) / (0.25 * math.pi) * ARC_N))
    return [(r * math.cos(a0 + (a1 - a0) * k / n), r * math.sin(a0 + (a1 - a0) * k / n)) for k in range(n + 1)]


def gabled(r):
    """Whether a hole `r` m round that lies across the layers is too wide for its own round to be bridged: it wants a roof (`hollow`)."""
    return r > CROWN_M + SAME_M


def crown(r):
    """The round the roof of a hole `r` round that lies across the layers ends in, its radius, m: its own where it wants none."""
    return min(CROWN_M, r - FLAT_M) if gabled(r) else r


def drawn_by():
    """What such a hole is drawn by, told: for what is kept of a print with one in it (`primitives.kept`)."""
    return ''.join(inspect.getsource(part) for part in (gabled, crown, crest, holed)) + repr((CROWN_M, FLAT_M, STEEP))


def rimmed(r, u, v, near=2e-6):
    """Whether (u, v) m, u up the layers from the axis of a hole `r` round that lies across them, is on that one's outline (`hollow`), to `near` m."""
    if not gabled(r):
        return abs(math.hypot(u, v) - r) < near
    over = crest(r) - crown(r)
    if math.atan2(abs(v), u) >= ROOFED:
        return abs(math.hypot(u, v) - r) < near
    crowned = math.atan2(abs(v), u - over) < ROOFED
    return abs(math.hypot(u - over, v) - crown(r)) < near if crowned else abs(u * math.cos(ROOFED) + abs(v) * math.sin(ROOFED) - r) < near


def crest(r):
    """How far over its axis the roof of a hole `r` round that lies across the layers comes, m."""
    return (r - crown(r)) / math.cos(ROOFED) + crown(r)


def hollow(r):
    """[(u, v)] m: the outline of a hole `r` round that lies across a print's layers, u up them from its axis: round but for its roof, two flats at 45
    degrees that run out in a round (`crown`); all of it round where it is no wider than CROWN_M."""
    if not gabled(r):
        return _arc(r, 0.0, 2.0 * math.pi)[:-1]
    over = crest(r) - crown(r)                           # known(a round that touches the two lines another round touches)
    return _arc(r, ROOFED, 2.0 * math.pi - ROOFED) + [(over + u, v) for u, v in _arc(crown(r), -ROOFED, ROOFED)]


def holed(r, at, up, side) -> Any:
    """The CadQuery face, mm, of a hole `r` m round that lies across a print's layers (`hollow`): its middle at `at` (3,) m, `up` the layers and `side` across them, (3,) each. Laid by its own arcs and lines: told by its
    corners the outline was taken for one curve, its flats a spline's, and what was cut across it next lost its way."""
    import cadquery as cq
    import numpy as np
    at, up, side = (np.asarray(v, float) for v in (at, up, side))
    spot = lambda middle, wide, turn: cq.Vector(*(1e3 * (at + (middle + wide * math.cos(turn)) * up + wide * math.sin(turn) * side)))
    if not gabled(r):
        return cq.Face.makeFromWires(cq.Wire.makeCircle(1e3 * r, cq.Vector(*(1e3 * at)), cq.Vector(*np.cross(up, side))))
    over, small = crest(r) - crown(r), crown(r)
    a, b, c, d = spot(0.0, r, ROOFED), spot(0.0, r, -ROOFED), spot(over, small, -ROOFED), spot(over, small, ROOFED)
    round_ = cq.Edge.makeThreePointArc
    return cq.Face.makeFromWires(cq.Wire.assembleEdges([round_(a, spot(0.0, r, math.pi), b), cq.Edge.makeLine(b, c), round_(c, spot(over, small, 0.0), d), cq.Edge.makeLine(d, a)]))


def section(r, wall, bed, roof):
    """(the outside, the bore) of a lying socket's section across its tube, (u, v) m each, u up its layers from the tube's axis: `wall` round the
    bore, its flat on the bed `bed` under the axis, its top cut flat `roof` over it - or where its two 45 degree flanks leave a line each."""
    inner, outer = bore_r(r), bore_r(r) + wall
    top = min(roof, outer * math.sqrt(2.0) - RIDGE_M)
    side = outer * math.sqrt(2.0) - top
    outside = [(BED_M - bed, outer), (-bed, outer - BED_M), (-bed, BED_M - outer), (BED_M - bed, -outer)] + _arc(
        outer, -0.5 * math.pi, -0.25 * math.pi) + [(top, -side), (top, side)] + _arc(outer, 0.25 * math.pi, 0.5 * math.pi)
    return outside, hollow(inner)


def stressed(r, wall, ld, bed, roof):
    """(the most principal stress, the most stress along the tube) MPa in a lying socket where its tube ends: all of the joint's moment and
    pull (`knee_loads.loads`' keys, N mm and N) in the ring that is left there, its corners and its twist told as `sized.borne` tells a
    solid section's."""
    from tools.render import sized
    outside, bore = ([(1e3 * u, 1e3 * v) for u, v in ring] for ring in section(r, wall, bed, roof))
    a1, m1, (uu1, vv1, _), _w = sized.section(outside)
    a0, m0, (uu0, vv0, _), _w = sized.section(bore)
    area = a1 - a0
    mid = (a1 * m1[0] - a0 * m0[0]) / area
    uu = uu1 + a1 * (m1[0] - mid) ** 2 - uu0 - a0 * (m0[0] - mid) ** 2
    vv = vv1 - vv0
    most = along = 0.0
    for u, v in outside:
        normal = ld['lateral'] * abs(u - mid) / uu + ld['swing'] * abs(v) / vv + ld['axial'] / area
        shear = ld['torsion'] * math.hypot(u - mid, v) / (uu + vv)
        most, along = max(most, normal / 2.0 + math.hypot(normal / 2.0, shear)), max(along, normal)
    return most, along


@functools.lru_cache(maxsize=None)
def _walled(r, ld, bed, roof):
    from machine.body import structural
    wall, told = 1e-3 * kl.BEARING, dict(ld)
    while stressed(r, wall, told, bed, roof)[0] > structural.PAHT_CF[2] and wall < MOST_M:
        wall = round(wall + STEP_M, 6)
    return wall


def walled(r, ld, bed, roof):
    """The least wall, m, round a tube `r` round that carries `ld` where the tube ends in it (`stressed`), printed lying: its bending along its
    layers."""
    return _walled(r, tuple(sorted(ld.items())), bed, roof)


def footed(r, wall, long, bed):
    """How much of a lying socket's length stands on the bed `bed` under its axis, m: the rest comes in from there, its mouth's wall whole."""
    return max(long - (bed - bore_r(r) - wall) / STEEP, 0.0)


def lying(r, wall, long, way, *, grow, bed, roof, foot=None, on=(), off=()):
    """[(tri, colour)]: a socket about the tube's axis, its floor at y = 0 and its mouth `long` off toward `way` (+1 up, -1 down), its layers across x
    and grown toward `grow` (+1 or -1): `section`'s, its mouth chamfered outside and in; its foot on the bed `foot` m from the floor,
    from there in at STEEP - all of it on the bed where none is told; one solid with the lofts it stands `on`, each through its rings [(k, 3)] m, less what
    is turned out of the first: `off`, the axis' middle (y, z) and the outline [(x, r)] turned round it; the bore through all."""
    outside, bore = section(r, wall, bed, roof)
    laid = lambda ring: [(round(grow * u, 9), round(v, 9)) for u, v in ring][::int(grow)]
    outer, inner, tall = laid(outside), laid(bore), round(long, 9)
    reach = round(2.0 * (bed + roof + bore_r(r) + wall), 9)                  # past all of it: what cuts its foot in

    def make():
        import cadquery as cq
        up = cq.Vector(0.0, 1e3 * way * tall, 0.0)
        body: Any = cq.Solid.extrudeLinear(outlines.face(outer, 0.0, 1), up)
        if foot is not None and foot < tall:
            x0, y0, far = -1e3 * grow * bed, 1e3 * way * foot, 1e3 * reach
            side = [(x0 - grow * STEEP * far, y0 - way * far), (x0 + grow * STEEP * far, y0 + way * far), (x0 - grow * STEEP * far, y0 + way * far)]
            wedge = cq.Workplane('XY', origin=(0.0, 0.0, -far)).polyline(side).close().extrude(2.0 * far).val()
            body = body.cut(wedge)
        mouth = 1e3 * way * tall
        body = primitives.worn(body, 1e3 * EDGE_M, ('chamfer', _at(body, mouth)))
        if len(on):
            first, *more = [cq.Solid.makeLoft([outlines.wire(ring) for ring in rings], True) for rings in on]
            body = body.fuse(first.cut(_turned(*off)) if off else first, *more)
        hole = cq.Solid.extrudeLinear(outlines.face(inner, 0.0, 1), up * PAST)
        body = body.cut(hole)
        rim = [e for e in _at(body, mouth) if max(abs(e.Center().x), abs(e.Center().z)) < 1e3 * bore_r(r) * math.sqrt(2.0)
               and _within(e, 1e3 * bore_r(r) * math.sqrt(2.0) + 1e-3)]
        return primitives.worn(body, 1e3 * LEAD_M, ('chamfer', rim))
    tris = primitives.kept('socket', make, *(inspect.getsource(f) for f in (_at, _within, _turned)), repr((outer, inner, off)),
                           tall, way, foot, reach, *(ring.tobytes() for rings in on for ring in rings))
    return [(t, em.FRAME) for t in tris]


def ringed(r, ld):
    """The least wall, m, of a standing socket round a tube `r` round that carries `ld` where the tube ends in it: its bending across its
    layers (`sockets.collared`, no spigot in the tube)."""
    from machine.body import structural
    wall, allow = kl.BEARING, structural.PAHT_CF[2]
    inner, moment = 1e3 * bore_r(r), math.hypot(ld['swing'], ld['lateral'])
    while wall < 1e3 * MOST_M:
        outer = inner + wall
        second, area = 0.25 * math.pi * (outer ** 4 - inner ** 4), math.pi * (outer ** 2 - inner ** 2)
        along, shear = moment * outer / second + ld['axial'] / area, 0.5 * ld['torsion'] * outer / second
        if along <= kl.ACROSS * allow and 0.5 * along + math.hypot(0.5 * along, shear) <= allow:
            break
        wall += 1e3 * STEP_M
    return round(1e-3 * wall, 6)


def coned(r):
    """How deep the cone is that closes a standing socket's bore round a tube `r`, m: its point at the socket's foot."""
    return round(STEEP * bore_r(r), 6)


def standing(r, wall, long, way, *, base):
    """[(tri, colour)]: a socket about the tube's axis, printed on its mouth: it stands at y = 0 on what `base` [(x, z)] m outlines there - convex,
    the axis in it -, its flare coming in from that at STEEP where it is widest, the tube's end `coned` off it and the tube `long` in it
    toward `way` (+1 up, -1 down)."""
    import numpy as np
    outer, inner, well = bore_r(r) + wall, bore_r(r), coned(r)
    tall = round(long + well, 9)
    turns = np.linspace(0.0, 2.0 * math.pi, FLARE_N, endpoint=False)
    ways, ring = np.c_[np.cos(turns), np.sin(turns)], np.asarray(base, float)
    side = np.roll(ring, -1, axis=0) - ring              # how far off the axis the outline stands each way: the nearest side ahead
    normal = np.c_[side[:, 1], -side[:, 0]] * np.sign(np.sum(ring[:, 0] * np.roll(ring[:, 1], -1) - np.roll(ring[:, 0], -1) * ring[:, 1]))
    ahead = ways @ normal.T
    far = np.where(ahead > 1e-12, np.sum(normal * ring, axis=1) / np.where(ahead > 1e-12, ahead, 1.0), np.inf).min(axis=1)
    rise = round(STEEP * float(max(far.max() - outer, 0.0)), 6)
    low, high = np.round(ways * far[:, None], 9), np.round(ways * (outer / math.cos(math.pi / FLARE_N) + FLARE_M), 9)

    def make():
        import cadquery as cq
        up, mm = cq.Vector(0.0, float(way), 0.0), 1e3
        level = lambda flat, y: cq.Wire.makePolygon([cq.Vector(mm * x, mm * way * y, mm * z) for x, z in flat], close=True)
        body: Any = cq.Solid.makeCylinder(mm * outer, mm * tall, cq.Vector(0.0, 0.0, 0.0), up)
        body = primitives.worn(body, mm * EDGE_M, ('chamfer', _at(body, mm * way * tall)))
        if rise > 1e-4:
            body = body.fuse(cq.Solid.makeLoft([level(low, 0.0), level(high, rise)], True))
        far_ = PAST * mm * way * tall
        side = cq.Workplane('XY').polyline([(0.0, 0.0), (mm * inner, mm * way * well), (mm * inner, far_), (0.0, far_)])
        body = body.cut(side.close().revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)).val())
        rim = [e for e in _at(body, mm * way * tall) if _within(e, mm * inner + 1e-3)]
        return primitives.worn(body, mm * LEAD_M, ('chamfer', rim))
    tris = primitives.kept('standing socket', make, *(inspect.getsource(f) for f in (_at, _within)), low.tobytes(), high.tobytes(),
                           (outer, inner, tall, well, way, rise))
    return [(t, em.FRAME) for t in tris]


def _turned(middle, outline):
    """The CadQuery solid, mm, of an `outline` [(x, r)] m turned round the axis along x through `middle` (y, z)."""
    import cadquery as cq
    flat = cq.Workplane('XY').polyline([(1e3 * x, 1e3 * r) for x, r in outline]).close()
    ring: Any = flat.revolve(360.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)).val()
    return ring.translate(cq.Vector(0.0, 1e3 * middle[0], 1e3 * middle[1]))


def _at(body, y):
    """The edges of a CadQuery solid that lie in the plane y = `y`, mm."""
    return [e for e in body.Edges() if max(abs(e.BoundingBox().ymin - y), abs(e.BoundingBox().ymax - y)) < 1e-4]


def _within(edge, r):
    """Whether both ends of `edge` stand within `r` mm of the y axis."""
    return all(math.hypot(p.x, p.z) < r for p in (edge.startPoint(), edge.endPoint()))
