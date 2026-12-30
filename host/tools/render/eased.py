"""The corners of a print's layers broken: no edge up it is as sharp as a right angle, inside or out.

    solid = eased.eased(solid, (0, 0, 1))         # every such edge cut off by EASE mm, or filled where it is an inner one, the print standing that way up
    left = eased.sharp(solid, (0, 0, 1))          # [(its length, the angle of the metal at it, deg, where it is)] of those that are left

A nozzle that turns on the spot leaves a blob outside and a hole inside, and there a crack begins. An edge counts where both its faces are broader than a few lines of
plastic: a thin wall's own end is a turn whatever is done to it. Each corner is a three-sided bar along its edge, and all of them are taken away, or grown on, at once.
"""
import math
from typing import Any, NamedTuple

#: How much is cut off a corner along either face, mm; the sharpest turn that is none, deg; how long an edge is at the least and how broad both its faces, mm; the least share of it that
#: goes up.
EASE, BLUNT, LONG, BROAD, UPRIGHT = 0.8, 91.0, 3.5, 2.5, 0.5
#: How many times the corners are looked for: a bar beside a knife's edge leaves another.
TIMES = 2
#: How much further than its own three corners a bar goes, shares of them, so that no face of it lies in one of the print's.
OVER = (0.1, 0.5)


class Corner(NamedTuple):

    """An edge up a print: its two ends, the ways into its two faces from it, units, whether metal is within the turn or all but that, and the angle of the lesser of the two, deg."""

    ends: tuple
    into: tuple
    outer: bool
    turn: float


def _into(face, edge, way):
    """The way into a plane `face` from its straight `edge`, whose own way is `way`: to the left of it as it goes round that face, seen from outside."""
    from tools.render import cad
    own = next(e for e in face.Edges() if e.wrapped.IsSame(edge.wrapped))
    line = cad.kernel('BRepAdaptor').BRepAdaptor_Curve(own.wrapped)
    a, b = line.Value(line.FirstParameter()), line.Value(line.LastParameter())
    runs = (b.X() - a.X()) * way.x + (b.Y() - a.Y()) * way.y + (b.Z() - a.Z()) * way.z          # along the line as the kernel has it, before it is turned about for this face
    turned = own.wrapped.Orientation() == cad.kernel('TopAbs').TopAbs_REVERSED
    return face.normalAt().cross(way * (1.0 if (runs > 0.0) != turned else -1.0))


def _corners(shape, up):
    """[Corner] of the straight edges of a CAD `shape` that go up it, between two plane faces, and turn as sharply as BLUNT.
    known(form: a unit way's length, none where a face is so narrow that the kernel has no way out of it)"""
    import cadquery as cq
    from tools.render import cad
    kinds, beside, out, up = cad.kernel('TopAbs'), cad.kernel('TopTools').TopTools_IndexedDataMapOfShapeListOfShape(), [], cq.Vector(*up).normalized()
    cad.kernel('TopExp').TopExp.MapShapesAndAncestors_s(shape.wrapped, kinds.TopAbs_EDGE, kinds.TopAbs_FACE, beside)
    for k in range(1, beside.Extent() + 1):
        edge: Any = cq.Edge(beside.FindKey(k))
        faces: list[Any] = [cq.Face(face) for face in beside.FindFromIndex(k)]
        if len(faces) != 2 or edge.geomType() != 'LINE' or any(face.geomType() != 'PLANE' for face in faces):
            continue
        first, last = edge.startPoint(), edge.endPoint()                              # as its line runs, whichever way either face takes it
        long = (last - first).Length
        way = (last - first).normalized() if long > LONG else up
        if long < LONG or abs(way.dot(up)) < UPRIGHT or min(face.Area() for face in faces) < BROAD * long:
            continue
        one, two = (_into(face, edge, way) for face in faces)
        if min(one.Length, two.Length) < 0.99:
            continue
        turn = math.degrees(one.getAngle(two))
        if 1.0 < turn <= BLUNT:
            out.append(Corner((first, last), (one.normalized(), two.normalized()), one.dot(faces[1].normalAt()) < 0.0, turn))
    return out


def sharp(solid, up):
    """[(how long, mm, the angle, deg, where its middle is)] of a CadQuery `solid`'s corners as it stands `up`, the longest first."""
    told = [(round((c.ends[1] - c.ends[0]).Length, 1), round(c.turn), tuple(round(v, 1) for v in ((c.ends[0] + c.ends[1]) * 0.5).toTuple())) for value in solid.vals() for c in _corners(value, up)]
    return sorted(told, reverse=True)


def _bar(corner, ease):
    """The three-sided bar along a `corner` that its two faces lose, or gain, `ease` mm by."""
    import cadquery as cq
    (first, last), (one, two), (past, behind) = corner.ends, corner.into, OVER
    a, b = one * ease, two * ease
    amid = (a + b) * 0.5
    base = cq.Wire.makePolygon([first + a + (a - b) * past, first + b + (b - a) * past, first - amid * behind], close=True)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(base), last - first)


def _under(body, up):
    """All that is under the bed a `body` stands on, as it stands `up`: a bar along an edge that leans goes down past that. known(shape: how broad and how deep it is)"""
    import cadquery as cq
    way = cq.Vector(*up).normalized()
    low = min(vertex.Center().dot(way) for vertex in body.Vertices())
    return cq.Workplane(cq.Plane(origin=(way * low).toTuple(), normal=way.toTuple())).rect(4000.0, 4000.0).extrude(-50.0).val()


def _broken(body, up, ease):
    """A `body` with the corners it has broken once."""
    corners = _corners(body, up)
    on_, off = ([_bar(c, ease) for c in corners if c.outer == outer] for outer in (False, True))
    made: Any = body.fuse(*on_).cut(_under(body, up)) if on_ else body
    made = made.cut(*off) if off else made
    return max(made.Solids(), key=lambda v: v.Volume())


def eased(solid, up, ease=EASE):
    """A CadQuery `solid`, a print that stands `up`, its corners broken by `ease` mm, and then those that this left."""
    out: list[Any] = [body for value in solid.vals() for body in value.Solids()]
    for _again in range(TIMES):
        out = [_broken(body, up, ease) for body in out]
    return solid.newObject(out)
