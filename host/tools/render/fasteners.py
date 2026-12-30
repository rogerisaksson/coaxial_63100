"""What the crafts' prints are joined by as CAD solids, mm: screws, brass inserts, a tube's clamp.

    capped(at, way, m, long)          # a cap screw: its head's underside at `at`, `long` in along `way`
    countersunk(at, way, m, long)     # one with a sunk head, its face at `at`
    nut(at, way, m)                   # a nut from `at` on along `way`
    insert(at, way, m)                # a brass insert pressed in at `at`, SUNK under the face
    sunk(at, way, m, long)            # what is cut for a sunk screw: its head's cone and its shank's hole
    seat(at, way, m)                  # what is bored for an insert, a screw's point's room past it
    Clamp(at, along, out, r, ends, drawn)     # a clamp: `ears` grow it out of a flat, `eared` out of a round; `parted` slits and bores it, `drawing` is its metal

One table of sizes for all that is built here (materials.toml's `fasteners`), so that they are bought in one bag. A socket is cut in every head. A clamp's two ears stand out of a socket round a tube, a
slit between them, and are drawn together by screws in inserts pressed in from outside against a shoulder: the more a screw draws the
firmer its insert sits. The ears' roots are round, where a clamp that is drawn parts first.
"""
import math
from typing import NamedTuple

from machine.body import mechatronics
from tools.render import cad_shapes as hs

#: By size: a cap's radius and height, a sunk head's radius; a nut's breadth across its flats and its height. ISO 4762, 10642 and 4032.
CAP, SUNK_R, NUT = {3: (2.75, 3.0), 4: (3.5, 4.0), 5: (4.25, 5.0)}, {3: 3.0, 4: 4.0}, {3: (5.5, 2.4), 4: (7.0, 3.2), 5: (8.0, 4.0)}
#: By size, as the library has them: a shank's hole's radius; an insert's hole's radius and its length.
_ROWS = {m: tuple(float(v) for v in mechatronics.materials()['fasteners']['M%d' % m]) for m in CAP}
PASSED, INSERT = {m: 0.5 * row[0] for m, row in _ROWS.items()}, {m: (0.5 * row[1], row[2]) for m, row in _ROWS.items()}
#: How far an insert is pressed in under the face, and how far past it its hole goes; a head's six flats' reach and depth, shares of the size and the head.
SUNK, PAST, FLATS, DEPTH = 0.4, 1.4, 0.48, 0.55
#: What is cut stands so far out of the face; how far a screw goes on past what it holds, into its insert, mm.
OUT, BITES = 0.2, 5.5
#: A clamp: how wide it is slit; an ear's thickness, how far out of its socket it goes, how far in from its end its screws, of the size CLAMPED, go through; how
#: round its roots and its corners are.
SLIT, EAR, DRAWN_IN, CLAMPED, ROOT, CORNER = 2.0, (10.0, 12.0), 5.8, 4, 4.0, 3.0
#: How far out of its tube's line an ear begins, a share of its socket's radius.
EAR_FROM = 0.7


class Clamp(NamedTuple):

    """A clamp: a place on its tube's line, the ways along that and out to its ears, its socket's outside radius, from and to where along it its ears go and
    where its screws are."""

    at: tuple
    along: tuple
    out: tuple
    r: float
    ends: tuple
    drawn: tuple


def _along(at, way, far):
    return tuple(float(a) + far * float(w) for a, w in zip(at, way))


def _socket(at, way, m, deep):
    """The six flats' hole in a head, from its face in."""
    import cadquery as cq
    return cq.Workplane(hs.plane(at, way)).polygon(6, 2.0 * FLATS * m).extrude(deep)


def capped(at, way, m, long):
    """A cap screw."""
    r, high = CAP[m]
    top = _along(at, way, -high)
    return hs.bar(top, at, r).union(hs.bar(at, _along(at, way, long), 0.5 * m)).cut(_socket(top, way, m, DEPTH * high))


def countersunk(at, way, m, long):
    """A countersunk screw."""
    r = SUNK_R[m]
    out = hs.bar(at, _along(at, way, r - 0.5 * m), r, 0.5 * m).union(hs.bar(at, _along(at, way, long), 0.5 * m))
    return out.cut(_socket(at, way, m, DEPTH * r))


def nut(at, way, m, wide=None, high=None, bore=None):
    """A nut, bored to its thread's outside: it stands in no screw; or, told its breadth, its height and no bore, the pocket it is let in."""
    import cadquery as cq
    wide, high, bore = wide or NUT[m][0], high or NUT[m][1], 0.5 * m if bore is None else bore
    plane = hs.plane(at, way)
    flats = cq.Workplane(plane).polygon(6, wide / math.cos(math.pi / 6.0))
    return (flats.circle(bore) if bore else flats).extrude(high)


def insert(at, way, m):
    """A brass insert."""
    r, long = INSERT[m]
    foot, head = _along(at, way, SUNK), _along(at, way, SUNK + long)
    return hs.bar(foot, head, r).cut(hs.bar(_along(at, way, 0.0), _along(at, way, SUNK + long + 1.0), 0.5 * m))


def sunk(at, way, m, long):
    """What a sunk screw's head and shank are cut."""
    r = SUNK_R[m] + OUT
    return hs.bar(_along(at, way, -OUT), _along(at, way, r - PASSED[m]), r + OUT, PASSED[m]).union(hs.bar(at, _along(at, way, long), PASSED[m]))


def seat(at, way, m, past=PAST):
    """What an insert is bored."""
    r, long = INSERT[m]
    return hs.bar(_along(at, way, -OUT), _along(at, way, SUNK + long + past), r)


def _across(clamp):
    """The way a clamp's screws go: square to its tube and to its ears."""
    (a, b, c), (p, q, r) = clamp.along, clamp.out
    return b * r - c * q, c * p - a * r, a * q - b * p


def _placed(clamp, across, out, along):
    """A place of a clamp's own, told across its slit, out from its tube's line and along that."""
    return tuple(float(o) + across * x + out * y + along * z for o, x, y, z in zip(clamp.at, _across(clamp), clamp.out, clamp.along))


def ears(clamp, foot):
    """The two ears as one, from `foot` from the tube's line out, their roots and corners round: what is let into the socket below `foot` + ROOT is hid in it."""
    import cadquery as cq
    half, far, (near, end) = 0.5 * SLIT + EAR[0], clamp.r + EAR[1], clamp.ends
    line = [(-half - 2.0 * ROOT, foot - ROOT), (half + 2.0 * ROOT, foot - ROOT), (half + 2.0 * ROOT, foot), (half, foot), (half, far), (-half, far), (-half, foot), (-half - 2.0 * ROOT, foot)]
    wire = cq.Wire.makePolygon([cq.Vector(*_placed(clamp, a, b, near)) for a, b in line], close=True)
    wire = wire.offset2D(ROOT)[0].offset2D(-ROOT)[0]
    way = cq.Vector(*(float(v) * (end - near) for v in clamp.along))
    solid = cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), way))
    keep = [(-half - 2.0 * ROOT, foot - ROOT), (half + 2.0 * ROOT, foot - ROOT), (half + 2.0 * ROOT, foot + ROOT), (half, foot + ROOT), (half, far - CORNER), (half - CORNER, far), (CORNER - half, far),
            (-half, far - CORNER), (-half, foot + ROOT), (-half - 2.0 * ROOT, foot + ROOT)]
    trim = cq.Wire.makePolygon([cq.Vector(*_placed(clamp, a, b, near)) for a, b in keep], close=True)
    return solid.intersect(cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(trim), way)))


def eared(clamp):
    """The two ears as one out of a round socket: a block, its outer corners aslant, a fillet ROOT round between that and the socket either side."""
    import cadquery as cq
    half, far, (near, end) = 0.5 * SLIT + EAR[0], clamp.r + EAR[1], clamp.ends
    over = math.sqrt((clamp.r + ROOT) ** 2 - (half + ROOT) ** 2)                       # a fillet's middle, out from the tube's line

    def stood(line):
        wire = cq.Wire.makePolygon([cq.Vector(*_placed(clamp, a, b, near)) for a, b in line], close=True)
        return cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(*(float(v) * (end - near) for v in clamp.along))))
    out = stood([(-half, EAR_FROM * clamp.r), (half, EAR_FROM * clamp.r), (half, far - CORNER), (half - CORNER, far), (CORNER - half, far), (-half, far - CORNER)])
    for side in (1.0, -1.0):
        share = clamp.r / (clamp.r + ROOT)
        web = stood([(side * (half - 1.0), EAR_FROM * clamp.r), (side * share * (half + ROOT), share * over), (side * (half + ROOT), over), (side * (half - 1.0), over)])
        foot, head = (_placed(clamp, side * (half + ROOT), over, z) for z in (near - hs.THROUGH, end + hs.THROUGH))
        out = out.union(web.cut(hs.bar(foot, head, ROOT)))
    return out


def parted(solid, clamp, tube):
    """`solid` slit from the `tube`'s radius out between its ears and bored for their screws and inserts."""
    import cadquery as cq
    half, (near, end), far = 0.5 * SLIT + EAR[0], clamp.ends, clamp.r + EAR[1]
    line = [(-0.5 * SLIT, 0.5 * tube), (0.5 * SLIT, 0.5 * tube), (0.5 * SLIT, far + hs.THROUGH), (-0.5 * SLIT, far + hs.THROUGH)]
    wire = cq.Wire.makePolygon([cq.Vector(*_placed(clamp, a, b, near - hs.THROUGH)) for a, b in line], close=True)
    way = cq.Vector(*(float(v) * (end - near + 2.0 * hs.THROUGH) for v in clamp.along))
    solid = solid.cut(cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), way)))
    across = _across(clamp)
    for along in clamp.drawn:
        head, foot = (_placed(clamp, side * half, far - DRAWN_IN, along) for side in (1.0, -1.0))
        solid = solid.cut(sunk(head, tuple(-v for v in across), CLAMPED, 2.0 * half + hs.THROUGH)).cut(seat(foot, across, CLAMPED, 0.0))
    return solid


def drawing(clamp):
    """[solids]: a clamp's screws, their heads sunk in the one ear, and their inserts in the other."""
    half, far, across, out = 0.5 * SLIT + EAR[0], clamp.r + EAR[1], _across(clamp), []
    for along in clamp.drawn:
        head, foot = (_placed(clamp, side * half, far - DRAWN_IN, along) for side in (1.0, -1.0))
        out += [countersunk(head, tuple(-v for v in across), CLAMPED, 2.0 * half - SUNK - 1.0), insert(foot, across, CLAMPED)]
    return out
