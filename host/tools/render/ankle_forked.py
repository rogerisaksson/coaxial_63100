"""The ankle's fork as one CAD solid: a round socket that parts into two slim arms.

    tris = ankle_forked.drawn(sizes)             # (n, 3, 3) m, the knee's frame, of its `Sizes`, its tube's socket and all

What the foot stands on is not the leg's push alone: the calf's two rods hold the ankle's pitch by pushing the foot off, 1.3 kN each at the most measured, and the fork holds that as well: 5.6 kN down the leg, 1.0 fore and aft and
0.4 aside. Two plates 10 mm thick, square under a yoke and with no bore for the pin they turn on, bore x0.21 of it; a block 80 by 60 mm over arms 18 mm thick bore it x1.47 and weighed 278 g, most of it blue.

Printed on its mouth and grown down to the foot. The socket is a tube's wall round its tube and goes over by a hollow round into a cone at STEEP, and what is in that and in two outlines is the fork: seen from ahead two arms, as
thick as their bushing is long at the pin and slim above, under a level arch whose corners are rounds: nothing of it hangs, for the print stands on its head. Seen from the side the lines that touch the pin's boss and the socket:
there the arms are bent, pushed 12 mm behind the tube's middle, and there they are broad. They are whole: what presses them goes up their layers, and with a cross of two ribs in each, or one window as steep as that runs past it,
they bore x0.71 and x0.78 of what they bear so, and walls thick enough for a window weigh more than it saves. Round the socket's wall, that bears next to nothing, go panes that stand on a corner, in to the tube: what is left
between them crosses. The foot's cable comes out of the well under the tube through the yoke, ahead of its middle, where the arch is level.
"""
import math
from typing import Any, NamedTuple

from tools.render import primitives

#: The pin's boss's wall round its bush; the lead in to the socket's mouth; how far what is cut goes on past, and how far is past any fork, mm.
BOSS_MM, LEAD_MM, PAST_MM, FAR_MM = 7.2, 1.0, 1.0, 90.0
#: The round in the arch's two upper corners, where the arms run into the yoke and bear most, nearly half what they stand apart, mm.
ARCH_MM = 21.5
#: An arm: how thick it is above its boss, and over how much of its height it goes from the one to the other, mm.
SLIM_MM, EASE_MM = 13.8, 8.0
#: The cone from the socket out to the arms: how much it rises for its breadth, steeper than 45 degrees; how far over the arch's top its line meets the socket's, and the hollow round between those two, mm.
STEEP, LEAVES_MM, HOLLOW_MM = 1.1, 24.0, 36.0
#: How far the outline from the side stands off the socket, mm: a plane that touched its round would leave the kernel two faces in one.
CLEAR_MM = 0.5
#: A pane in the socket's wall: half its size along the tube and round it, mm, how many of them go round, and how far up from the tube's end its middle is, a share of how deep it stands.
PANE_MM, PANES, PANE_AT = (12.0, 9.4), 6, 0.55
#: The rounds of the edges that stand up and the chamfers of the others; those of a window's mouths, mm.
SOFT_MM, EDGE_MM, MOUTHS_MM = (5.0, 3.0, 1.5), (1.2, 0.8, 0.5), (0.9, 0.6, 0.4)


class Sizes(NamedTuple):
    """The fork's, mm: the pin's axis's height (y), its bush's bore's radius in the arms, the arms' (from, to) off the leg's middle, the arch's top (y), the point (y) of the cone that closes the tube's bore, under the tube's end; the
    tube's axis (x, z), its bore's radius, the wall round it and how deep the tube stands in; the cable's way out of the well, down through the yoke at (x, z): its pipe's root's radius and how deep that goes, and the radius on up."""
    axis: float
    bush: float
    arms: tuple[float, float]
    under: float
    point: float
    tube: tuple[float, float]
    bore: float
    wall: float
    long: float
    cable: tuple[float, float, float, float, float]


def _end(at):
    """(the level y the tube's end stands at, the socket's mouth's), mm."""
    from tools.render import socketed as so
    end = at.point + so.STEEP * at.bore
    return end, end + at.long


def _low(at):
    """The level y under all of the fork, mm."""
    return at.axis - at.bush - BOSS_MM - PAST_MM


def _ahead(at) -> Any:
    """The CadQuery solid of the fork's outline from ahead, mm: its two arms and the arch between them, its corners round."""
    import cadquery as cq
    (inner, outer), low = at.arms, _low(at)
    slim, knee, high = inner + SLIM_MM, at.axis + at.bush + BOSS_MM, _end(at)[1] + PAST_MM
    half = [(slim, high), (slim, knee + EASE_MM), (outer, knee), (outer, low), (inner, low), (inner, at.under)]
    face: Any = cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(x, y, -FAR_MM) for x, y in half + [(-x, y) for x, y in half[::-1]]], close=True))
    for spots, r in ((half[5:], ARCH_MM), (half[1:3], EASE_MM)):
        face = face.fillet2D(r, [v for v in face.Vertices() if any(math.dist((abs(v.toTuple()[0]), v.toTuple()[1]), spot) < 1e-6 for spot in spots)])
    return cq.Solid.extrudeLinear(face, cq.Vector(0.0, 0.0, 2.0 * FAR_MM))


def _rounds(at):
    """[(y, z, r)] mm: the two circles the arms' outline from the side goes round (`belts`): the pin's boss and, where the cone leaves it, the socket."""
    return [(at.axis, 0.0, at.bush + BOSS_MM), (at.under + LEAVES_MM, at.tube[1], at.bore + at.wall + CLEAR_MM)]


def _turned(at) -> Any:
    """The CadQuery solid of what the fork is of about its tube's axis, mm: the socket's outside, the hollow round under it and the cone on down."""
    import cadquery as cq
    (x, z), r, leaves, low, high = at.tube, at.bore + at.wall, at.under + LEAVES_MM, _low(at), _end(at)[1]
    lean = math.atan(1.0 / STEEP)
    far = HOLLOW_MM * math.tan(0.5 * lean)               # known(how far from where two lines cross a round touches them)
    on = lambda way: (r + HOLLOW_MM * (1.0 - math.cos(way)), leaves + far - HOLLOW_MM * math.sin(way))
    side: Any = cq.Workplane('XY').moveTo(0.0, low).lineTo(r + (leaves - low) / STEEP, low).lineTo(*on(lean)).threePointArc(on(0.5 * lean), on(0.0)).lineTo(r, high).lineTo(0.0, high).close()
    return side.revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)).val().translate(cq.Vector(x, 0.0, z))


def _bored(at) -> Any:
    """The CadQuery solid of the tube's bore, mm, a cone under its end: laid down on its mouth a flat floor would hang."""
    import cadquery as cq
    (x, z), (end, mouth), r = at.tube, _end(at), at.bore
    side = [(0.0, at.point), (r, end), (r, mouth - LEAD_MM), (r + LEAD_MM + PAST_MM, mouth + PAST_MM), (0.0, mouth + PAST_MM)]
    turned: Any = cq.Workplane('XY').polyline(side).close().revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)).val()
    return turned.translate(cq.Vector(x, 0.0, z))


def _panes(at) -> list[Any]:
    """[CadQuery solids]: what the socket's panes are cut by, mm."""
    import cadquery as cq
    from tools.render import trussed
    (a, b), middle, out = PANE_MM, cq.Vector(at.tube[0], _end(at)[0] + PANE_AT * at.long, at.tube[1]), []
    for k in range(PANES):
        turn = (k + 0.5) * 2.0 * math.pi / PANES
        aside = cq.Vector(-math.sin(turn), 0.0, math.cos(turn))
        face: Any = cq.Face.makeFromWires(cq.Wire.makePolygon([middle + cq.Vector(0.0, u, 0.0) + aside * v for u, v in ((-a, 0.0), (0.0, -b), (a, 0.0), (0.0, b))], close=True))
        out.append(cq.Solid.extrudeLinear(face.fillet2D(trussed.CORNER_MM, face.Vertices()), cq.Vector(math.cos(turn), 0.0, math.sin(turn)) * FAR_MM))
    return out


def _way(at) -> list[Any]:
    """[CadQuery solids]: the cable's way, mm: its pipe's root in the yoke, and on up into the well. Begun under all of the arch's round corner: from the arch's level on it left a half moon of that across the hole."""
    import cadquery as cq
    (x, z, root, deep, r), up = at.cable, cq.Vector(0.0, 1.0, 0.0)
    return [cq.Solid.makeCylinder(root, deep + ARCH_MM, cq.Vector(x, at.under - ARCH_MM, z), up), cq.Solid.makeCylinder(r, _end(at)[0] - at.under, cq.Vector(x, at.under, z), up)]


def _solid(at) -> Any:
    """The fork's one CadQuery solid, mm, of its `Sizes`: what is in both its outlines and about its tube, its upright edges round and its others off, bored, its panes and its cable's way cut, and the pin's two bores last, their roofs as the printer
    lays them."""
    import cadquery as cq
    import numpy as np
    from tools.render import belts, blunted, socketed as so
    up, outer, (low, high) = np.array((0.0, -1.0, 0.0)), at.arms[1] + PAST_MM, _rounds(at)
    beside = belts.stood([low, (_end(at)[1] + 2.0 * high[2], *high[1:]), high], -outer, outer)
    body = _turned(at).intersect(_ahead(at)).intersect(beside).Solids()[0]
    body = blunted.worked(body, 'upright', up, None, SOFT_MM)
    body = blunted.worked(body, 'out', up, None, EDGE_MM)
    whole = body.cut(_bored(at)).Solids()[0]
    cut = whole.cut(*_panes(at)).Solids()[0].cut(*_way(at)).Solids()[0]
    seen = {edge.hashCode() for edge in whole.Edges()}
    off = lambda edge, x, z: math.hypot(edge.Center().x - x, edge.Center().z - z)
    within = lambda edge: edge.hashCode() not in seen and (off(edge, *at.tube) > at.bore + 0.5 * at.wall or off(edge, *at.cable[:2]) < at.cable[2] and edge.Center().y < at.under + PAST_MM)
    cut = blunted.worked(cut, 'out', up, within, MOUTHS_MM)
    bore = so.holed(1e-3 * at.bush, 1e-3 * np.array((-outer, at.axis, 0.0)), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0))
    return cut.cut(cq.Solid.extrudeLinear(bore, cq.Vector(2.0 * outer, 0.0, 0.0))).Solids()[0]


def drawn(sizes):
    """(n, 3, 3) m: the fork of its `Sizes`."""
    import inspect
    from tools.render import belts, blunted, socketed as so, trussed
    even = lambda v: tuple(map(even, v)) if isinstance(v, tuple) else round(float(v), 6)
    at = Sizes._make(map(even, sizes))
    source = ''.join(inspect.getsource(part) for part in (_end, _low, _ahead, _rounds, _turned, _bored, _panes, _way, _solid, belts, blunted))
    told = repr((BOSS_MM, LEAD_MM, PAST_MM, FAR_MM, ARCH_MM, SLIM_MM, EASE_MM, STEEP, LEAVES_MM, HOLLOW_MM, CLEAR_MM, PANE_MM, PANES, PANE_AT, SOFT_MM, EDGE_MM, MOUTHS_MM, so.drawn_by(), trussed.CORNER_MM))
    return primitives.kept('fork', lambda: _solid(at), repr(at), source, told)
