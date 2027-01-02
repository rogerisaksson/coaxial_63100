"""A print's walls as a truss: windows between ribs that cross, in a web and in a socket's wall.

    shape = trussed.opened(shape, web, levels)   # the CadQuery solid `shape`, mm, the windows of its `Web` cut through it between its two faces at `levels` along x
    shape = trussed.paned(shape, panes, up)      # ... and those of its `Pane`s from a tube's axis out, printed along `up`

A plate between two rings is bent in its own plane by what the one hands the other: its two sides pull and push, and what is between them only keeps the two apart. A rib that leaves the wall of the one ring as its tangent and
runs in on the other's from the far side takes that as a rod does, pulled or pushed along itself; two such cross, whichever way the load goes. What is between them and the sides is triangles, their corners round, their
mouths chamfered: nothing hangs, for they go straight up the layers.

A tube's socket bears a tenth of what it may but at its two ends. Through its wall go panes that stand on a corner, so their roofs are as steep as the printer lays them: through them one sees that the tube stands on its floor
and the glue all round it.
"""
import math
from typing import Any, NamedTuple

#: A pane's tool's reach, its mouth's edges past its outline, mm; what is upright; edges off, mm.
FAR_MM, LEAST_OFF_MM, UPRIGHT, EASES_MM = 200.0, 0.05, 0.95, (1.0, 0.7, 0.4)
#: A pane's half size along and aside, between two, off the ridge, those by the bed, their rib, mm.
PANE_MM, APART_MM, RIDGE_MM, BED_MM, RIB_MM = (8.0, 9.0), 3.0, 3.0, 18.0, 6.0
#: How far a clamp's socket's panes keep off its mouth and off its tube's end, mm.
PANED_MM = (6.0, 4.8)
#: A window's corners' round, its mouths' edges, how far a cut goes past, mm; the least one, mm2.
CORNER_MM, MOUTH_MM, PAST_MM, LEAST_MM2 = 3.0, 1.2, 1.0, 150.0


class Pane(NamedTuple):
    """A window from a tube's axis out through its socket's wall, mm."""
    at: tuple[float, float, float]
    out: tuple[float, float, float]
    along: tuple[float, float, float]
    corners: tuple[tuple[float, float], ...]
    deep: float = FAR_MM


class Web(NamedTuple):
    """A web's, mm, in the plane across x."""
    sides: tuple[tuple[float, float, float], tuple[float, float, float]]
    kept: tuple[tuple[float, float, float], tuple[float, float, float]]
    flank: float
    rib: float
    within: tuple[float, float, float] | None = None


def ribs(web):
    """[((y, z) from, (y, z) to)] mm: the middles of the two ribs."""
    (y0, z0, a), (y1, z1, b) = web.kept
    far, bearing, half = math.hypot(y1 - y0, z1 - z0), math.atan2(z1 - z0, y1 - y0), 0.5 * web.rib
    lean = math.acos((a + b - web.rib) / far)            # known(a belt crossed over two wheels leaves each square to its own radius)
    spot = lambda y, z, r, way: (y + r * math.cos(way), z + r * math.sin(way))
    return [(spot(y0, z0, a - half, bearing + side * lean), spot(y1, z1, b - half, bearing + side * lean + math.pi)) for side in (1.0, -1.0)]


def strip(at, x0, x1, wide) -> Any:
    """The CadQuery solid of a rib `wide` mm whose middle runs `at` (from, to) (y, z), on past both."""
    import cadquery as cq
    (y0, z0), (y1, z1) = at
    long_ = math.hypot(y1 - y0, z1 - z0)
    cy, cz = (y1 - y0) / long_, (z1 - z0) / long_
    spot = lambda u, v: cq.Vector(x0, y0 + u * cy - v * cz, z0 + u * cz + v * cy)
    corners = [spot(-long_, -0.5 * wide), spot(2.0 * long_, -0.5 * wide), spot(2.0 * long_, 0.5 * wide), spot(-long_, 0.5 * wide)]
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(corners, close=True)), cq.Vector(x1 - x0, 0.0, 0.0))


def windows(web, x=0.0) -> list[Any]:
    """[CadQuery wires] at `x`: the web's windows' outlines, their corners round."""
    import cadquery as cq
    from tools.render import belts
    drum = lambda y, z, r: cq.Solid.makeCylinder(r, 3.0, cq.Vector(x - 1.0, y, z), cq.Vector(1.0, 0.0, 0.0))
    room = belts.stood([(y, z, r - web.flank) for y, z, r in web.sides], x, x + 1.0)
    room = room if web.within is None else room.intersect(drum(*web.within))
    left, out = room.cut(*(drum(*kept) for kept in web.kept), *(strip(at, x - 1.0, x + 2.0, web.rib) for at in ribs(web))), []
    for piece in left.Solids():
        out += eased(min(piece.Faces(), key=lambda one: abs(one.Center().x - x)).outerWire())
    return out


def eased(wire, inset=0.0, least=LEAST_MM2, round_=CORNER_MM) -> list[Any]:
    """[CadQuery wires]: what is left `inset` mm in from a flat `wire`."""
    import cadquery as cq
    return [one for within in _set(wire, -round_ - inset) for one in _set(within, round_) if cq.Face.makeFromWires(one).Area() >= least]


def _set(wire, off) -> list[Any]:
    """[CadQuery wires] a flat `wire` set `off` mm out, or in where that is below nought."""
    try:
        return wire.offset2D(off, 'arc')
    except Exception:                                    # the kernel's faults share no class of their own; there is nothing there to set in
        return []


def tools(web, levels) -> list[Any]:
    """[CadQuery solids]: what cuts the web's windows between its two faces at `levels` (from, to) along x."""
    import cadquery as cq
    (x0, x1), out = sorted(levels), []
    for wire in windows(web):
        at = lambda x, off, wire=wire: (_set(wire, off)[0] if off else wire).translate(cq.Vector(x, 0.0, 0.0))
        out.append(cq.Solid.extrudeLinear(cq.Face.makeFromWires(at(x0 - PAST_MM, 0.0)), cq.Vector(x1 - x0 + 2.0 * PAST_MM, 0.0, 0.0)))
        out += [cq.Solid.makeLoft([at(x + way * MOUTH_MM, 0.0), at(x - way * PAST_MM, MOUTH_MM + PAST_MM)], True) for x, way in ((x0, 1.0), (x1, -1.0))]
    return out


def crossed(at, along, out, half, rib):
    """[`Pane`]: the four between two ribs `rib` wide that cross about `at`, twice `half` across."""
    a, b = half
    lean = 0.5 * rib * math.hypot(a, b)                  # known(how far a line set off by half a rib crosses the two axes, times the other side)
    told = [((side * a, side * (b - lean / a)), (side * a, side * (lean / a - b)), (side * lean / b, 0.0)) for side in (1.0, -1.0)]
    told += [((side * (lean / b - a), side * b), (side * (a - lean / b), side * b), (0.0, side * lean / a)) for side in (1.0, -1.0)]
    return [Pane(at, out, along, corners) for corners in told]


def glazed(x, z, low, high):
    """[`Pane`]: those of a socket that lies on its bed, its tube's axis up y at (`x`, `z`), mm."""
    middle, half, (a, b), lean = 0.5 * (low + high), 0.5 * (high - low), PANE_MM, math.sqrt(0.5)
    out = crossed((x, middle, z), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (half, BED_MM), RIB_MM)
    for side in (1.0, -1.0):
        for way, on in (((0.0, 0.0, side), 0.0), ((-lean, 0.0, side * lean), RIDGE_MM)):
            for y in (middle - a - 0.5 * APART_MM, middle + a + 0.5 * APART_MM):
                at = x - on * lean, y, z - side * on * lean
                out.append(Pane(at, way, (0.0, 1.0, 0.0), ((-a, 0.0), (0.0, -b), (a, 0.0), (0.0, b))))
    return out


def paned(shape, panes, up, clear, round_=CORNER_MM) -> Any:
    """The one CadQuery solid `shape`, mm, printed along `up`, with its `panes` cut, their corners round."""
    import cadquery as cq
    import numpy as np
    from tools.render import blunted
    tools_, mouths = [], []
    for pane in panes:
        at, out, along = (np.array(row, float) for row in (pane.at, pane.out, pane.along))
        aside = np.cross(out, along)
        wire = cq.Wire.makePolygon([cq.Vector(*(at + u * along + v * aside)) for u, v in pane.corners], close=True)
        tools_ += [cq.Solid.extrudeLinear(cq.Face.makeFromWires(one), cq.Vector(*(pane.deep * out))) for one in eased(wire, least=0.0, round_=round_)]
        mouths.append((at, out, max(math.hypot(*corner) for corner in pane.corners)))
    if not tools_:                                       # no pane there is wider than its own round corners
        return shape
    cut = shape.cut(*tools_).Solids()[0]

    def outer(edge):
        """Whether an `edge` is of a pane's mouth: by its middle's line, further off the tube than its bore."""
        spots = [np.array(edge.positionAt(t).toTuple()) for t in (0.0, 0.5, 1.0)]
        for at, out, wide in mouths:
            offs = [spot - at for spot in spots]
            beside = max(float(np.linalg.norm(off - (off @ out) * out)) for off in offs)
            if beside < wide + LEAST_OFF_MM and min(float(off @ out) for off in offs) > clear and abs(float((offs[0] - offs[-1]) @ out)) < UPRIGHT * edge.Length():
                return True
        return False
    return blunted.worked(cut, 'out', np.array(up, float), outer, EASES_MM)


def drawn_by():
    """What a solid with a truss in it is told by besides its `Web`: this module's own sizes and its text."""
    import inspect
    return repr((CORNER_MM, MOUTH_MM, PAST_MM, LEAST_MM2, FAR_MM, UPRIGHT, EASES_MM, PANE_MM, APART_MM, RIDGE_MM, BED_MM, RIB_MM)) + ''.join(inspect.getsource(part) for part in (ribs, strip, windows, eased, tools, crossed, glazed, paned))


def opened(shape, web, levels) -> Any:
    """The one CadQuery solid `shape`, mm, with the windows of its `web` cut."""
    from machine.errors import MachineError
    cuts = tools(web, levels)
    if not cuts:                                         # no window there is worth its walls
        return shape
    cut = shape.cut(*cuts).Solids()
    if len(cut) != 1:
        raise MachineError('refused: a truss parts its print in %d' % len(cut))
    return cut[0]
