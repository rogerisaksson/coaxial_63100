"""The thigh's knuckle as one CAD solid: a standing tube's socket grown into the block the arm bears."""
import math
from typing import Any, NamedTuple

from tools.render import primitives

#: The print round a screw's sleeve, and between its floor and the insert's shoulder, mm.
WALL_MM, BITE_MM = 5.0, 7.4
#: How much the cones rise for their breadth: steeper than 45 degrees, as the printer asks.
STEEP = 1.1
#: How far under the tube's end the socket opens out, by what round, its mouth's being slimmer, mm.
LEAVES_MM, HOLLOW_MM, SLIM_MM = 1.0, 20.0, 3.0
#: How far over the tube's end the inner side leans in, mm, its rise for its breadth, its round.
LEANS_MM, LEAN, EASED_MM = 16.0, 1.0, 14.0
#: The round the outline's front leaves the socket by, and how far over the tube's end, mm.
FRONT_MM, OVER_MM = 12.0, 6.0
#: The spigot in the tube: its wall, its two crossed ribs, and what is off its rooms' mouths, mm.
SPIGOT_MM, RIB_MM, ROOM_MM = 4.8, 4.8, 0.8
#: How far the outlines stand off the socket's round, a cut goes on past, and past all of it, mm.
CLEAR_MM, PAST_MM, FAR_MM = 0.5, 1.0, 120.0
#: How far past the socket's wall the block stands out on its inner side, round the cable's way, mm.
BROAD_MM = 4.5
#: The cable's channel: how far over the tube's end, how deep its pipe stands, how oval it is, mm.
OUT_MM, ROOT_MM, TALL_MM = 6.5, 8.0, 4.0
#: The play round a sleeve and an iron, the lead in to the mouth, an insert let under its face, mm.
PLAY_MM, LEAD_MM, LET_MM = 0.15, 1.0, 0.4
#: A pane in the socket: half its size along the tube and round it, mm; where up it.
PANE_MM, PANE_AT = (10.0, 8.0), 0.45
#: Where round the socket its panes are, deg from the arm's way: none in its flat or across that one's edges.
PANES = (0.0, 60.0, 120.0, 246.0, 303.0)
#: How steep that flat runs out at its top, rise for breadth.
RUNS = 1.5
#: The upright edges' rounds, the others' chamfers and a pane's mouths', mm, the widest first.
SOFT_MM, EDGE_MM, MOUTHS_MM = (4.0, 2.5, 1.5), (1.2, 0.8, 0.5), (0.9, 0.6, 0.4)
#: What is off the mouths of a screw's holes, mm.
HOLED_MM = (0.6, 0.4)


class Sizes(NamedTuple):
    """mm, upright, y up the thigh: what the knuckle is drawn of."""
    tube: tuple[float, float]                            # its axis, x and z
    bore: float
    core: float                                          # the radius of the spigot that stands in it
    wall: float
    flat: tuple[float, float, float]                     # by the folded calf's rod: rad from the arm's way, off the axis, its top's y
    end: float                                           # y where the tube's end stands
    long: float                                          # how deep it stands in
    pad: float                                           # x of the face on the arm
    screws: tuple[tuple[float, float], ...]              # (y, z): the upper two, then the lower two, each pair's back one first
    sleeve: tuple[float, float]                          # its radius and how deep it stands in the knuckle
    insert: tuple[float, float, float]                   # the screw's hole's and the insert's bore's radius, its length
    cable: tuple[float, float, float]                    # its channel's z and radius, and its pipe's root's


def depth(at):
    """How far from the arm's face the block goes where its screws' inserts stand, mm."""
    return at.sleeve[1] + BITE_MM + at.insert[2] + LET_MM


def mouth(at):
    """y of the socket's mouth, the face it is printed on, mm."""
    return at.end - at.long


def way_out(at):
    """(x, y) mm: where the cable's channel comes out of the socket's inner side, level."""
    return at.tube[0] - at.bore - at.wall - BROAD_MM, at.end + OUT_MM


def _rounds(at, down):
    """[(y, z, r)] mm: what its outline from the side goes round (`belts`), the socket down to `down`."""
    half, r, z = at.bore + at.wall + CLEAR_MM, at.sleeve[0] + WALL_MM, at.tube[1]
    back, front, low_back, low_front = ((*spot, r) for spot in at.screws)
    return [(down, z + half, 0.0), (down, z - half, 0.0), low_back, back, front, low_front, (at.end + OVER_MM - FRONT_MM, z + half - FRONT_MM, FRONT_MM)]


def section(at):
    """[(how far down the thigh, z)] mm: the block's own outline from the side, over the tube's end."""
    from tools.render import belts
    return [(-float(y), float(z)) for bit in belts.bits(_rounds(at, at.end + OVER_MM - FRONT_MM - PAST_MM)) for y, z in (bit.start, bit.middle)]


def _beside(at) -> Any:
    """The CadQuery solid of its outline from the side."""
    from tools.render import belts
    return belts.stood(_rounds(at, mouth(at) - PAST_MM), -FAR_MM, at.pad)


def _ahead(at) -> Any:
    """The CadQuery solid of its outline from ahead: the arm's face, a slope in to its inserts."""
    import cadquery as cq
    inner, outer = at.tube[0] - at.bore - at.wall - BROAD_MM, at.pad - depth(at)
    low, high, down = at.end + LEANS_MM, max(y for y, _z in at.screws) + FAR_MM, mouth(at) - PAST_MM
    corners = [(at.pad, down), (at.pad, high), (outer, high), (outer, low + LEAN * (outer - inner)), (inner, low), (inner, down)]
    face: Any = cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(x, y, -FAR_MM) for x, y in corners], close=True))
    face = face.fillet2D(EASED_MM, [v for v in face.Vertices() if math.dist(v.toTuple()[:2], corners[3]) < CLEAR_MM])
    return cq.Solid.extrudeLinear(face, cq.Vector(0.0, 0.0, 2.0 * FAR_MM))


def _passed(at) -> Any:
    """The CadQuery solid past the flat the folded calf's rod goes by, and past its run out over that."""
    import cadquery as cq
    (way, off, top), low = at.flat, mouth(at) - PAST_MM
    out, aside = cq.Vector(math.cos(way), 0.0, math.sin(way)), cq.Vector(-math.sin(way), 0.0, math.cos(way))
    spot = lambda far, y: cq.Vector(at.tube[0], y, at.tube[1]) + out * far - aside * FAR_MM
    corners = [spot(off, low), spot(off, top), spot(off + FAR_MM, top + RUNS * FAR_MM), spot(off + FAR_MM, low)]
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(corners, close=True)), aside * (2.0 * FAR_MM))


def _turned(at) -> Any:
    """The CadQuery solid about its tube: the socket, a hollow round, the cone on up into the block."""
    import cadquery as cq
    (x, z), r, leaves = at.tube, at.bore + at.wall, at.end - LEAVES_MM
    lean = math.atan(1.0 / STEEP)
    far = HOLLOW_MM * math.tan(0.5 * lean)               # known(how far from where two lines cross a round touches them)
    on = lambda way: (r + HOLLOW_MM * (1.0 - math.cos(way)), leaves - far + HOLLOW_MM * math.sin(way))
    high = leaves + STEEP * (FAR_MM - r)
    side: Any = cq.Workplane('XY').moveTo(0.0, mouth(at)).lineTo(r - SLIM_MM, mouth(at)).lineTo(*on(0.0)).threePointArc(on(0.5 * lean), on(lean)).lineTo(FAR_MM, high).lineTo(0.0, high).close()
    return side.revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)).val().translate(cq.Vector(x, 0.0, z))


def _rooms(at) -> list[Any]:
    """[CadQuery solids]: the spigot's four rooms between its ribs, a cone over each."""
    import cadquery as cq
    from tools.render import trussed
    (x, z), low, r, up = at.tube, mouth(at), at.core - SPIGOT_MM, cq.Vector(0.0, 1.0, 0.0)
    roof: Any = cq.Workplane('XY').polyline([(0.0, low - PAST_MM), (r, low - PAST_MM), (r, at.end), (0.0, at.end + STEEP * r)]).close()
    roof, out = roof.revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)).val().translate(cq.Vector(x, 0.0, z)), []
    ribs = [cq.Solid.makeBox(a, FAR_MM, b, cq.Vector(x - 0.5 * a, low - 0.5 * FAR_MM, z - 0.5 * b)) for a, b in ((FAR_MM, RIB_MM), (RIB_MM, FAR_MM))]
    for piece in cq.Solid.makeCylinder(r, PAST_MM, cq.Vector(x, low, z), up).cut(*ribs).Solids():
        flat = min(piece.Faces(), key=lambda face: face.Center().y).outerWire()
        for wire in trussed.eased(flat, least=0.0):
            at_ = lambda y, off, wire=wire: (wire.offset2D(off, 'arc')[0] if off else wire).translate(cq.Vector(0.0, y, 0.0))
            out.append(cq.Solid.extrudeLinear(cq.Face.makeFromWires(at_(-PAST_MM, 0.0)), up * (at.long + STEEP * r + 2.0 * PAST_MM)).intersect(roof).Solids()[0])
            out.append(cq.Solid.makeLoft([at_(ROOM_MM, 0.0), at_(-PAST_MM, ROOM_MM + PAST_MM)], True))
    return out


def _channel(at) -> Any:
    """The CadQuery solid of the cable's way out, oval: a round one's sides bore most."""
    import cadquery as cq
    middle, out = cq.Vector(at.tube[0], at.end + OUT_MM + 0.5 * TALL_MM, at.cable[0]), cq.Vector(-1.0, 0.0, 0.0)
    edge = cq.Edge.makeEllipse(at.cable[1] + 0.5 * TALL_MM, at.cable[1], middle, out, cq.Vector(0.0, 1.0, 0.0))
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.assembleEdges([edge])), out * FAR_MM)


def _bored(at) -> list[Any]:
    """[CadQuery solids]: the tube's pocket, the rooms in the spigot, the cable's way out."""
    import cadquery as cq
    from tools.render import socketed as so
    (x, z), low, lead = at.tube, mouth(at), LEAD_MM + PAST_MM
    soft = 0.5 * (at.bore - at.core)
    pocket: Any = cq.Workplane('XY').moveTo(at.core - lead, low - PAST_MM).lineTo(at.core, low + LEAD_MM).lineTo(at.core, at.end - soft).threePointArc((at.core + soft, at.end), (at.bore, at.end - soft))
    pocket = pocket.lineTo(at.bore, low + LEAD_MM).lineTo(at.bore + lead, low - PAST_MM).close()
    mm = (1e-3 * x, 1e-3 * (at.end + OUT_MM), 1e-3 * at.cable[0])
    level = lambda r, x0, x1: cq.Solid.extrudeLinear(so.holed(1e-3 * r, (1e-3 * x0, *mm[1:]), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), cq.Vector(x1 - x0, 0.0, 0.0))
    face = way_out(at)[0]
    return [pocket.revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)).val().translate(cq.Vector(x, 0.0, z)), *_rooms(at), _channel(at), level(at.cable[2], face + ROOT_MM, -FAR_MM)]


def _holes(at) -> list[Any]:
    """[CadQuery solids]: each screw's sleeve's hole, its own, its insert's and the iron's way to that."""
    import cadquery as cq
    from tools.render import socketed as so
    (wide, deep), (hole, bore, long) = at.sleeve, at.insert
    floor = at.pad - deep - PLAY_MM
    seat = floor - BITE_MM
    rows = ((at.pad + PAST_MM, floor, wide + PLAY_MM), (floor + PAST_MM, seat - PAST_MM, hole), (seat, seat - long - LET_MM, bore), (seat - long - LET_MM, -FAR_MM, bore + 2.0 * PLAY_MM))
    mm = lambda *row: tuple(1e-3 * v for v in row)
    flared = lambda y, z: cq.Solid.makeCone(wide + PLAY_MM + HOLED_MM[0] + PAST_MM, wide + PLAY_MM, HOLED_MM[0] + PAST_MM, cq.Vector(at.pad + PAST_MM, y, z), cq.Vector(-1.0, 0.0, 0.0))
    return [flared(y, z) for y, z in at.screws] + [
        cq.Solid.extrudeLinear(so.holed(1e-3 * r, mm(a, y, z), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), cq.Vector(b - a, 0.0, 0.0)) for y, z in at.screws for a, b, r in rows]


def _panes(at) -> list[Any]:
    """[CadQuery solids]: what the socket's panes are cut by, each on a corner, the spigot left whole."""
    import cadquery as cq
    from tools.render import trussed
    (a, b), middle, out = PANE_MM, cq.Vector(at.tube[0], mouth(at) + PANE_AT * at.long, at.tube[1]), []
    for turn in map(math.radians, PANES):
        aside = cq.Vector(-math.sin(turn), 0.0, math.cos(turn))
        face: Any = cq.Face.makeFromWires(cq.Wire.makePolygon([middle + cq.Vector(0.0, u, 0.0) + aside * v for u, v in ((-a, 0.0), (0.0, -b), (a, 0.0), (0.0, b))], close=True))
        way = cq.Vector(math.cos(turn), 0.0, math.sin(turn))
        out.append(cq.Solid.extrudeLinear(face.fillet2D(trussed.CORNER_MM, face.Vertices()).translate(way * (0.5 * (at.core + at.bore))), way * FAR_MM))
    return out


def _solid(at) -> Any:
    """The knuckle's one CadQuery solid, mm: its edges taken off while it is whole, then bored."""
    import numpy as np
    from tools.render import blunted
    up = np.array((0.0, 1.0, 0.0))
    body = _turned(at).intersect(_ahead(at)).intersect(_beside(at)).cut(_passed(at)).Solids()[0]
    body = blunted.worked(body, 'upright', up, lambda edge: edge.Center().x < at.pad - PAST_MM, SOFT_MM)
    body = blunted.worked(body, 'out', up, None, EDGE_MM)
    whole = body.cut(*_bored(at)).Solids()[0]
    cut = whole.cut(*_panes(at)).Solids()[0]
    seen = {edge.hashCode() for edge in whole.Edges()}
    outside = lambda edge: edge.hashCode() not in seen and math.hypot(edge.Center().x - at.tube[0], edge.Center().z - at.tube[1]) > at.bore + 0.5 * at.wall
    cut = blunted.worked(cut, 'out', up, outside, MOUTHS_MM)
    seen = {edge.hashCode() for edge in cut.Edges()}
    behind = lambda edge: edge.hashCode() not in seen and edge.Center().x < at.pad - depth(at) + PAST_MM
    return blunted.worked(cut.cut(*_holes(at)).Solids()[0], 'out', up, behind, HOLED_MM)


def drawn(sizes):
    """(n, 3, 3) m: the knuckle of its `Sizes`, upright."""
    import inspect
    from tools.render import belts, blunted, socketed as so, trussed
    even = lambda v: tuple(map(even, v)) if isinstance(v, tuple) else round(float(v), 6)
    at = Sizes._make(map(even, sizes))
    source = ''.join(inspect.getsource(part) for part in (depth, mouth, way_out, _rounds, _beside, _ahead, _passed, _turned, _rooms, _channel, _bored, _holes, _panes, _solid, belts, blunted))
    told = repr((WALL_MM, BITE_MM, STEEP, LEAVES_MM, HOLLOW_MM, SLIM_MM, LEANS_MM, LEAN, EASED_MM, FRONT_MM, OVER_MM, SPIGOT_MM, RIB_MM, ROOM_MM, CLEAR_MM, PAST_MM, FAR_MM, BROAD_MM, OUT_MM, ROOT_MM, TALL_MM, PLAY_MM, LEAD_MM, LET_MM, PANE_MM, PANES, PANE_AT, RUNS,
                 SOFT_MM, EDGE_MM, MOUTHS_MM, HOLED_MM, so.drawn_by(), trussed.CORNER_MM))
    return primitives.kept('knuckle', lambda: _solid(at), repr(at), source, told)
