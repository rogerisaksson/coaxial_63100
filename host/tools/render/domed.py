"""A bought dome in a craft's nose, mm, and the bezel that holds it: facets into one round lip.

    solid = domed.dome()                         # the dome, its middle at the origin, out ahead, z
    solid = domed.bezel(outline, [30.0, 65.0])   # what holds its rim against a craft's end, whose outline is [(x, y)] about that middle, a screw into it at each of those deg
    solid = domed.screws(degs, through)          # those screws, in from behind an end `through` mm thick; `holes`: what is drilled through that for them

The bezel is the hull of two lines: the outline of the craft's end, its corners round, and a round lip up on the glass. A flat triangle stands on each side of the outline and touches the lip, and a cone out of each
corner leads from one of them to the next: there is no edge between those, and none at the glass, for the lip is rounded into it. A flat ring made the nose a plate with a ball on it.
"""
import functools
import math

from machine.errors import MachineError
from tools.render.sketched import facing

#: The dome, clear polycarbonate, a dome camera's spare: its radius, how high it stands with its rim, its rim's radius, its wall and its rim's thickness. All but the last are told; that is
#: its lesser like's, 80 mm outside and 76 inside, and what a picture of one shows. The four holes it has are 1.4 mm wide and a millimetre from its wall: it is held by its rim.
DOME = (50.3, 56.2, 54.5, 2.0)
#: The radius of the opening in a craft's end round it, no wider than bears its rim.
OPEN = 49.6
#: The bezel: how high its outer edge stands, how broad its lip is, how broad its ledge on the dome's rim is before that goes on up as a cone, for the print; how round the outline's corners are
#: and the lip's two edges.
EDGE, LIP, LEDGE, SOFT, ROUND = 1.6, 2.4, 1.9, 2.5, 1.0
#: How far ahead of the dome's middle that lip is beside it, over it and under it: a face that flows into the ball, and no further on than leaves both eyes their whole picture level and 40 deg
#: aside, and one of them wherever they look.
AHEAD = (3.0, 8.0, 14.0)
#: Where the lip's own face goes in to, within the ball: how far off its line, how far ahead; in how many steps round the lip is looked along for where a side's triangle touches it; how near a line an edge is that
#: lies on it, mm, and where along that is looked, a share.
WITHIN, ROUNDS, ON, LOOKED = (6.0, 5.0), 720, 0.12, (0.05, 0.5, 0.95)
#: The room round the dome and round its rim; the soft strip's under that; the bezel's screws', M3 x 5 into brass 3 long: how far from the middle, their inserts' radius and depth, their
#: shanks' and their heads' radius, how long they are and how high a head.
FIT, STRIP, SCREWS = 0.3, 0.1, (57.4, 2.0, 3.4, 1.5, 2.75, 5.0, 1.65)
#: Where the dome's rim's after side lies, on the craft's end; the glass's room's radius.
FOOT, ROOM = DOME[0] - DOME[1], DOME[0] + FIT


@functools.cache
def dome():
    """The dome as bought, its middle at the origin: half a ball, a short barrel on behind it, a rim out round that."""
    import cadquery as cq
    (r, _high, rim, wall), flat = DOME, cq.Workplane('XZ')
    lean, inner = math.sqrt(0.5), r - wall
    return flat.moveTo(inner, FOOT).lineTo(rim, FOOT).lineTo(rim, FOOT + wall).lineTo(r, FOOT + wall).lineTo(r, 0.0).threePointArc((r * lean, r * lean), (0.0, r)).lineTo(0.0, inner).threePointArc(
        (inner * lean, inner * lean), (inner, 0.0)).close().revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0))


def _sides(outline):
    """[(the way out of a side of the `outline`, x and y, how far from the middle)], by the left round."""
    out = []
    for (a, b), (c, d) in zip(outline, [*outline[1:], outline[0]]):
        long = math.hypot(c - a, d - b)
        x, y = (d - b) / long, (a - c) / long
        far = x * a + y * b
        out.append((math.copysign(1.0, far) * x, math.copysign(1.0, far) * y, abs(far)))
    return sorted(out, key=lambda side: math.atan2(side[1], side[0]))


def _met(one, other):
    """The corner two sides meet in."""
    (a, b, p), (c, d, q) = one, other
    return (p * d - b * q) / (a * d - b * c), (a * q - p * c) / (a * d - b * c)


def _lip(a):
    """The lip's outer line `a` rad up from the right round."""
    (beside, over, under), s = AHEAD, math.sin(a)
    ahead = beside + (max(0.0, math.copysign(1.0, s)) * (over - under) + under - beside) * s * s
    far = math.sqrt((ROOM + LIP) ** 2 - ahead ** 2)
    return far * math.cos(a), far * math.sin(a), ahead


def _touched(sides):
    """How far round each of `sides`' triangles touches the lip, rad: where the plane on that side stands steepest over it, all the lip under it."""
    spots = [(k * math.tau / ROUNDS, _lip(k * math.tau / ROUNDS)) for k in range(ROUNDS)]
    return [max(spots, key=lambda spot, side=side: (spot[1][2] - FOOT - EDGE) / (side[2] - side[0] * spot[1][0] - side[1] * spot[1][1]))[0] for side in sides]


def _cornered(one, other):
    """(the end of the side `one`, the middle, the beginning of the side `other`) of the round corner between two sides, at the bezel's edge."""
    import cadquery as cq
    (x, y, _far), (nx, ny, _other), low = one, other, FOOT + EDGE
    half = 0.5 * math.acos(max(-1.0, min(1.0, x * nx + y * ny)))
    back, corner = SOFT * math.tan(half), cq.Vector(*_met(one, other), low)
    ends = [corner + cq.Vector(way * -sy, way * sx, 0.0) * back for way, sx, sy in ((-1.0, x, y), (1.0, nx, ny))]
    return ends[0], corner + (ends[0] + ends[1] - corner * 2.0).normalized() * (SOFT / math.cos(half) - SOFT), ends[1]


def _walls(outline):
    """The faces of the hull of the `outline`, its edge stood on the craft's end, and the lip, that closed within the ball. known(shape: how many places a stretch of the lip is told by)"""
    import cadquery as cq
    face, edge, sides = cq.Face, cq.Edge, _sides(outline)
    many, touch = len(sides), _touched(sides)
    ends = [(touch[k], touch[k] + (touch[(k + 1) % many] - touch[k]) % math.tau) for k in range(many)]
    corners = [_cornered(sides[k], sides[(k + 1) % many]) for k in range(many)]

    def along(k, place):
        """The stretch of a line round from where the side `k` touches the lip to where the next does."""
        a, b = ends[k]
        return edge.makeSpline([cq.Vector(*place(a + (b - a) * i / 8.0)) for i in range(9)])
    inner = [along(k, lambda a: (WITHIN[0] * math.cos(a), WITHIN[0] * math.sin(a), WITHIN[1])) for k in range(many)]
    out, rim = [face.makeFromWires(cq.Wire.assembleEdges(inner))], []
    for k, (end, middle, _begins) in enumerate(corners):
        begins, tip, lip = corners[k - 1][2], cq.Vector(*_lip(touch[k])), along(k, _lip)
        base, bow = edge.makeLine(begins, end), edge.makeThreePointArc(end, middle, corners[k][2])
        out += [face.makeFromWires(cq.Wire.assembleEdges([base, edge.makeLine(end, tip), edge.makeLine(tip, begins)])), face.makeRuledSurface(bow, lip), face.makeRuledSurface(lip, inner[k])]
        rim += [base, bow]
    sunk = [line.translate(cq.Vector(0.0, 0.0, -EDGE)) for line in rim]
    return [*out, *(face.makeRuledSurface(low, high) for low, high in zip(sunk, rim)), face.makeFromWires(cq.Wire.assembleEdges(sunk))]


def _lipped(solid):
    """`solid` with the lip's two edges rounded: the one on its outer line, the one on the glass."""
    import cadquery as cq

    def on(line):
        """Whether all of an edge lies on the lip's outer line, or on the glass's room ahead of the dome's middle."""
        spots = [line.positionAt(share) for share in LOOKED]
        return all(math.dist(p.toTuple(), _lip(math.atan2(p.y, p.x))) < ON for p in spots) or all(abs(p.Length - ROOM) < ON and p.z > 0.5 * AHEAD[0] for p in spots)
    return cq.Workplane().add(solid.fillet(ROUND, [line for line in solid.Edges() if on(line)]))


def bezel(outline, degs):
    """What holds the dome's rim against a craft's end: the dome is laid into it from behind, the screws at `degs` come in through that end from inside and clamp the rim between the two;
    printed standing on that end. known(shape: how far past its foot a cut goes)"""
    import cadquery as cq
    (_out, insert, deep, *_shank), rim = SCREWS, DOME[2] + FIT
    whole = cq.Solid.makeSolid(cq.Shell.makeShell(_walls(outline)))
    if not whole.isValid() or whole.Volume() <= 0.0:
        raise MachineError('refused: no bezel closes round the outline %s' % (outline,))
    ball = facing(FOOT - 1.0).circle(ROOM).extrude(1.0 - FOOT).union(facing(0.0).sphere(ROOM))
    out = _lipped(cq.Workplane().add(whole).cut(ball).solids().vals()[0])
    seat, rise = FOOT + DOME[3] + STRIP, rim - LEDGE - ROOM
    out = out.cut(facing(FOOT - 1.0).circle(rim).extrude(seat - FOOT + 1.0)).cut(facing(seat).circle(ROOM + rise).workplane(offset=rise).circle(ROOM).loft(combine=True))
    return out.cut(facing(FOOT - 1.0).pushPoints(_screwed(degs)).circle(insert).extrude(1.0 + deep))


def _screwed(degs):
    """Where the bezel's screws stand, (x, y), at each of so many `degs` up from the right round its middle."""
    return [(SCREWS[0] * math.cos(math.radians(a)), SCREWS[0] * math.sin(math.radians(a))) for a in degs]


def screws(degs, through):
    """The bezel's screws, in from behind an end `through` mm thick; for a drill (`holes`) the ways they go."""
    _out, _insert, _deep, shank, head, long, thick = SCREWS
    return facing(FOOT - through).pushPoints(_screwed(degs)).circle(shank).extrude(long).union(facing(FOOT - through).pushPoints(_screwed(degs)).circle(head).extrude(-thick))


def holes(degs, through):
    """What is drilled through a craft's end for the bezel's screws and their heads. known(shape: a shank's fit and a head's, how far behind the end a driver has its way)"""
    _out, _insert, _deep, shank, head, *_long = SCREWS
    return facing(FOOT - through - 1.0).pushPoints(_screwed(degs)).circle(shank + 0.15).extrude(through + 2.0).union(facing(FOOT - through).pushPoints(_screwed(degs)).circle(head + 0.3).extrude(-8.0))
