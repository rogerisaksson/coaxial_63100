"""A drive's lever as one CAD solid: one outline round its output ring and the pin of its rod.

    tris = levered.drawn(at)                     # (n, 3, 3) m, the drawing's frame, of its `Lever`: the ankles' (`leg_clamped`), the trunk's (`trunk_rods`)

The outline is the ring's round, its ears' and the boss's and the lines that touch them, all on one bed. Where the boss has to stand out past the ring's end the arm goes up to it by a slope of 45 degrees, its
corners round; where the ring does past the boss's face, for a rod's fork goes round the pin there, it stands on a foot of 45 degrees, and a cone round the pin keeps off what turns. A block laid across the ring's end
instead stood on it by walls square to it and ended in two corners of 70 degrees. The edges between a slope and what it meets are drawn off with it.
"""
import math
from typing import Any, NamedTuple

from tools.render import ringed

#: The foot the ring stands on the boss's face by where that is the lower, mm; what is off the pin's bore's mouths, mm; the round in the corner between the side and the end of what of an arm is as deep as its boss, mm.
FOOT_MM, LEAD_MM, CORNER_MM = 2.0, 1.0, 8.0
#: What is off the edge of a flange's seat in the lever's bed, mm; and off the edge a plane that passes cuts it by (`Lever.passed`).
SEAT_MM, CUT_MM = 0.3, 1.2


class Lever(NamedTuple):
    """A lever's, mm: its ring's ears (`pinched.Ears`), that ring's `stations` (`ringed`), its pin (y, z), the boss's and the bore's radii round that, the two faces the boss stands between; how far round the pin the
    arm is as deep as the boss, where that stands out past the ring, the boss's own round at the least; how far round it what turns beside the boss reaches, where the ring stands out past that; and where a rod comes
    in over the ring, the circle its outside is then, off its bore's middle, and what the outline goes round between it and the boss there, [(y, z, r)] (`belts`); and the
    seat `sunk` round the pin in the face it is printed on, its radius and depth; the plane a rod `passed` over it comes down to, a place on it and the way out of it: what would stand past that is cut away; and the truss
    its arm is (`trussed.Web`)."""
    ears: Any
    stations: tuple[tuple[float, float, float], ...]
    pin: tuple[float, float]
    boss: float
    bore: float
    faces: tuple[float, float]
    deep: float = 0.0
    room: float = 0.0
    round_: tuple[float, float, float] | None = None
    flank: tuple[tuple[float, float, float], ...] = ()
    sunk: tuple[float, float] = (0.0, 0.0)
    passed: tuple[tuple[float, float, float], tuple[float, float, float]] | None = None
    web: Any = None


def _levels(at):
    """(which way along x it is printed, +1 or -1; its bed, its ring's end and its boss's face, mm, that way)."""
    up = -float(at.ears.frame[0][0])
    return up, min(up * face for face in at.faces), -at.stations[0][0], max(up * face for face in at.faces)


def _raised(at) -> Any:
    """The CadQuery solid of what of the arm is as deep as its boss, from the ring's end up, mm: its two sides the arm's own, its end toward the ring a round about the pin, `deep` off that at the top and down
    from there by a slope of 45 degrees, on into the arm by more than that one's rim, the corners between them rounds, and its own rim off: three outlines of the same true lines and arcs, joined by ruled
    faces."""
    import cadquery as cq
    import numpy as np
    from tools.render import pinched
    up, _bed, end, top = _levels(at)
    hub, pin, rim = np.array(pinched.at(at.ears, 0.0, 0.0, 0.0)[1:], float), np.array(at.pin, float), ringed.RIM_MM
    far = float(np.linalg.norm(pin - hub))
    out = (pin - hub) / far
    beside, lean = np.array((-out[1], out[0])), math.asin((max(row[2] for row in at.stations) - at.boss) / far)     # known(a line that touches two rounds on one side)
    # the ways off each side and along it toward the ring
    ways = [(math.sin(lean) * out + side * math.cos(lean) * beside, -math.cos(lean) * out + side * math.sin(lean) * beside) for side in (1.0, -1.0)]

    def section(level, inset, deep):
        half, soft = at.boss - inset, CORNER_MM - inset
        along = math.sqrt((deep - soft) ** 2 - (half - soft) ** 2)              # known(a round that touches a line and a circle from inside)
        spot = lambda n, t, v, u: cq.Vector(up * level, *(pin + v * n + u * t))
        ends = []
        for n, t in ways:
            middle, reach = np.array((half - soft, along)), deep / (deep - soft)
            turn = middle / np.linalg.norm(middle) + (1.0, 0.0)
            half_way = middle + soft * turn / np.linalg.norm(turn)
            ends.append([spot(n, t, half, 0.0), spot(n, t, half, along), spot(n, t, *half_way), spot(n, t, *(reach * middle))])
        (a, b, c, d), (e, f, g, h) = ends
        line, arc = cq.Edge.makeLine, cq.Edge.makeThreePointArc
        return cq.Wire.assembleEdges([line(a, b), arc(b, c, d), arc(d, cq.Vector(up * level, *(pin - deep * out)), h), arc(h, g, f), line(f, e), arc(e, cq.Vector(up * level, *(pin + half * out)), a)])
    deep = max(at.deep, at.boss + CORNER_MM)
    low = end - rim - ringed.PAST_MM
    return cq.Solid.makeLoft([section(low, 0.0, deep + top - low), section(top - rim, 0.0, deep + rim), section(top, rim, deep)], True)


def _body(at) -> Any:
    """The CadQuery solid of the ring, its ears and the arm, mm, their rims off, their bores not cut: from their bed up one belt round them all (`belts`), and on past the boss's face, where that is lower than the
    ring's end, one round the ring and its ears on a foot of FOOT_MM, cut back round the pin for what turns there; what of the arm stands out past the ring's end is `_raised`; its windows cut, where it is a truss."""
    import cadquery as cq
    from tools.render import belts, pinched, softened, trussed
    up, bed, end, top = _levels(at)
    ring = at.round_ or (*(float(v) for v in pinched.at(at.ears, 0.0, 0.0, 0.0)[1:]), max(row[2] for row in at.stations))
    round_ = lambda *grown: belts.ringed(ring, pinched.rounds(at.ears), *grown)
    slabs = [(round_([*at.flank, (*at.pin, at.boss)]), up * bed, up * min(end, top))] + ([(round_(), up * top, up * end)] if top < end else [])
    whole = belts.stacked(slabs, ringed.RIM_MM, FOOT_MM)
    if at.passed is not None:
        place, way = at.passed
        whole = whole.intersect(belts.slanted(slabs[0][0], up * bed - ringed.PAST_MM * up, place, way, CUT_MM)).Solids()[0]
    if top > end:
        whole = softened.fused([whole, _raised(at)])
        return whole if at.web is None else trussed.opened(whole, at.web, (up * bed, up * top))
    if math.dist(at.pin, ring[:2]) - at.room >= ring[2] + FOOT_MM:                           # what turns beside the boss never comes to the foot
        return whole
    rise = end - top + ringed.PAST_MM
    return whole.cut(cq.Solid.makeCone(at.room, at.room + rise, rise, cq.Vector(up * top, *at.pin), cq.Vector(up, 0.0, 0.0))).Solids()[0]


def _pinned(at) -> Any:
    """The CadQuery solid the pin's bore is cut by, wider at both its mouths, mm."""
    import cadquery as cq
    from tools.render import outlines
    (low, high), r, past = at.faces, at.bore, ringed.PAST_MM
    wide = r + LEAD_MM + past
    first = [(low - past, 0.0), (low - past, wide), (low + LEAD_MM, r)]
    if at.sunk[1]:                                       # no roof over it but a slope of 45 degrees: it is printed upon
        seat, deep = at.sunk
        first = [(low - past, 0.0), (low - past, seat + past + SEAT_MM), (low + SEAT_MM, seat), (low + deep, seat), (low + deep + seat - r, r)]
    side = [*first, (high - LEAD_MM, r), (high + past, wide), (high + past, 0.0)]
    side = side if at.faces[0] > 0.0 or not at.sunk[1] else [(low + high - x, v) for x, v in side[::-1]]          # its bed is the face nearer the leg's middle
    turned: Any = cq.Solid.revolve(outlines.face([(1e-3 * x, 1e-3 * v) for x, v in side], 0.0, 2).outerWire(), [], 360.0, cq.Vector(0.0, 0.0, 0.0), cq.Vector(1.0, 0.0, 0.0))
    return turned.translate(cq.Vector(0.0, *at.pin))


def _solid(at) -> Any:
    """The lever's one CadQuery solid, mm."""
    _up, bed, _end, top = _levels(at)
    return ringed.solid(at.ears, at.stations, (-bed, -top), [_pinned(at)], _body(at))


def drawn(at):
    """(n, 3, 3) m: the lever of its `Lever`."""
    import inspect
    from tools.render import belts, pinched, primitives, rims, socketed as so, softened, trussed
    source = ''.join(inspect.getsource(part) for part in (_levels, _raised, _body, _pinned, _solid, ringed, rims, softened.fused, pinched, belts))
    return primitives.kept('lever', lambda: _solid(at), repr(at), source, repr((FOOT_MM, LEAD_MM, CORNER_MM, SEAT_MM, CUT_MM, belts.SOFT_MM, so.drawn_by())), trussed.drawn_by())
