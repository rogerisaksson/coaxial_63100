"""The thigh's clamp as one CAD solid: a ring round the knee's motor, and the thigh's tube's socket.

    tris = thigh_linked.drawn(sizes)              # (n, 3, 3) m, the knee's frame, of its `Sizes`
    where = thigh_linked.flanks(sizes)            # rad: the ring's bearings between which the outline stands on it

The socket stood in a saddle over the board's cover, a shell of its own that ended square on the ring's back: all it bore came in at that one corner, x0.48, where its lofts met they left
lips of no thickness, and the calf met it at 125 degrees of the knee's bend. Here the outline goes from the socket's mouth down its back by one arc - round the calf's own axis as it
stands folded, so it lies along the calf - to MORE_MM off the ring, on round that by a round a little off its middle till it runs into the ring, for a blow to the knee's side bends the ring just
under the arc's end, x0.57 where it ended there; and down its front by a line. As deep as the socket is it reaches back over the cover, its back edges off at 45 degrees round the
bore, and runs out to the ring's back by slopes of 45 degrees. Nothing is laid on it.
"""
import math
from typing import Any, NamedTuple

from tools.render import outlines, primitives, slabbed, softened
from tools.render.belts import np_

#: How far what is cut with reaches past what it cuts, mm; how far short of the back's arc the round beside it ends, mm: a line joins the two; how near the ring's back an edge lies in it, mm.
PAST_MM, WITHIN_MM, NEAR_MM = 1.0, 0.4, 0.01
#: The round in the corner between the ring's back and what stands over the cover; the chamfers of the clamp's rims, and of the socket's mouth inside; the foot the ring stands on its ears' back by, mm.
STEP_MM, RIM_MM, LEAD_MM, FOOT_MM = 4.0, 1.5, 0.8, 3.0
#: Between which bearings, upright, from its middle, what stands over the cover comes down on it, rad: ahead of where the back's arc clears that by a wall, and on past the cables' way out.
BACK, FRONT = math.radians(1.0), math.radians(62.0)
#: How far off the ring the back's arc comes nearest it, and how far off the ring's middle the round is it runs out by, mm.
MORE_MM, ASIDE_MM = 3.0, 10.0
#: How far under the tube's end the front leaves the socket's side, mm - that one's wall is whole to there, and round the well under it -, and by how wide a round.
UNDER_MM, AHEAD_MM = 7.0, 40.0
#: Which of `_rounds` is the ring; how far its outside stands off its bore's middle, away from its slit, mm, where the screws bend it most - with as much wall all round it bore x0.96 there -, and how much of that it is wider by.
RING, OFF_MM, OFF_SHARE = 3, 1.1, 0.4


class Sizes(NamedTuple):
    """The clamp's, mm: its `ring` (bore, outside) from `near` to `bed` along x; its tube's axis, x and z, its radius and its socket's wall (`socketed.section`'s), how far that reaches under the
    axis to the bed and over it to its back, `mouth` (from, to) where the tube's end stands and where the socket ends, up; how far off the knee's axis it keeps behind the ring, `clear`;
    the round of the arc down its back, `fold`; how far the tube leans, rad; and its ring's ears (`pinched.Ears`)."""
    ring: tuple[float, float]
    near: float
    bed: float
    axis: tuple[float, float]
    tube: float
    wall: float
    under: float
    over: float
    mouth: tuple[float, float]
    clear: float
    fold: float
    lean: float
    ears: Any


def _half(at):
    """Half the socket's width, mm."""
    from tools.render import socketed as so
    return 1e3 * so.bore_r(1e-3 * at.tube) + at.wall


def _rounds(at):
    """[(y, z, r)] mm, upright: the circles the clamp's outline goes round (`belts`): the socket's mouth's two corners; the round its front leaves the socket's side by; the ring; one a little off the ring's middle, MORE_MM
    out past it where the back's arc is nearest it; and that arc, hollow, `fold` round beside the socket's side."""
    from tools.render import pinched
    half, (floor, mouth), z, ring = _half(at), at.mouth, at.axis[1], at.ring[1]
    (_x, out, up), (c, s) = pinched.ways(at.ears)[1], (math.cos(at.lean), math.sin(at.lean))                # out through the slit, as the clamp stands
    slit = out * c + up * s, up * c - out * s
    beside = z - half - at.fold
    y = math.sqrt((ring + MORE_MM + at.fold) ** 2 - beside ** 2)               # known(two rounds touch as far apart as both are wide)
    way = math.atan2(beside, y)
    return [(mouth, z - half, 0.0), (mouth, z + half, 0.0), (floor - UNDER_MM, z + half - AHEAD_MM, AHEAD_MM), (-OFF_MM * slit[0], -OFF_MM * slit[1], ring + OFF_SHARE * OFF_MM),
            (ASIDE_MM * math.cos(way), ASIDE_MM * math.sin(way), ring - WITHIN_MM + MORE_MM - ASIDE_MM), (y, beside, -at.fold)]


def _leant(at, circles):
    """The `circles` leant as the clamp stands."""
    c, s = math.cos(at.lean), math.sin(at.lean)
    return [(y * c - z * s, y * s + z * c, r) for y, z, r in circles]


def mouthed(sizes):
    """The `Sizes` with the socket's mouth as far past where the back's arc leaves its side as the rims there ask: a stump of 1.2 mm between them left faces of no area."""
    floor, mouth = sizes.mouth
    return sizes._replace(mouth=(floor, max(mouth, _rounds(sizes)[-1][0] + 2.0 * RIM_MM)))


def reach(outside):
    """How far off the knee's axis the clamp of a ring `outside` round reaches where the calf passes it, mm."""
    return outside + MORE_MM


def flanks(sizes):
    """(from, to) rad about the knee's axis, y toward z, the clamp leant as it stands: where its outline runs out on the ring."""
    from tools.render import belts
    front, back = belts.reached(_rounds(sizes), RING)
    return back + sizes.lean, front + sizes.lean


def _slab(at) -> Any:
    """The outline as deep behind as the socket and into the ring, its back edges off at 45 degrees to `wall` round the bore, but for the mouth's."""
    from tools.render import belts
    deep, back = at.over - _half(at) * (math.sqrt(2.0) - 1.0), at.axis[0] - at.over            # known(a flat at 45 degrees round a circle, from where it leaves its side)
    body = belts.stood(_rounds(at), back, at.near + RIM_MM + belts.INTO_MM)
    mouth = {edge.hashCode() for edge in slabbed.in_plane(body, 1, at.mouth[1])}
    return slabbed.bevelled(body, [edge for edge in slabbed.in_plane(body, 0, back) if edge.hashCode() not in mouth], deep)


def _behind(at) -> list[Any]:
    """What is cut away behind the ring: a turned solid that keeps off the cover, its corner by the ring a round of STEP_MM; and past BACK and FRONT all, to a slope of 45 degrees, and in the ring what would fill that
    one's rim."""
    import cadquery as cq
    from tools.render import belts
    start, low = at.axis[0] - at.over - PAST_MM, at.near + RIM_MM + belts.INTO_MM + PAST_MM
    corner = [(at.near - STEP_MM * (1.0 - math.sin(t)), at.clear - STEP_MM * (1.0 - math.cos(t))) for t in (0.5 * math.pi * k / 8 for k in range(9))]
    side = [(1e-3 * x, 1e-3 * r) for x, r in [(start, 0.0), (start, at.clear), *corner, (at.near, 0.0)]]
    turned: Any = cq.Solid.revolve(outlines.face(side, 0.0, 2).outerWire(), [], 360.0, cq.Vector(0.0, 0.0, 0.0), cq.Vector(1.0, 0.0, 0.0))
    out, far, deep = [turned], 2.0 * at.mouth[1], at.near - start
    for bearing, way in ((BACK, 1.0), (FRONT, -1.0)):
        along, across = cq.Vector(0.0, math.cos(bearing), math.sin(bearing)), cq.Vector(0.0, -math.sin(bearing) * way, math.cos(bearing) * way)
        corners = [cq.Vector(x, 0.0, 0.0) + across * t for x, t in ((low, 0.0), (at.near, 0.0), (start, deep), (start, -far), (low, -far))]
        out.append(cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(corners, close=True)), along * far))
    return out


def _over(at) -> Any:
    """What of the socket reaches back over the cover, its edges by that one off while it stands alone: they lie aslant, no wedge of `rims` fits them."""
    from tools.render import blunted
    piece = _slab(at).cut(*_behind(at)).Solids()[0]
    return slabbed.bevelled(piece, [edge for edge in blunted.sharp(piece, np_((1.0, 0.0, 0.0)))['out'] if edge.geomType() != 'LINE' and edge.Center().x < at.near - NEAR_MM], RIM_MM)


def _solid(at) -> Any:
    """The clamp's one CadQuery solid, mm, of its `Sizes`: from its bed on a belt round all of it and its ears, stood on that the same without them, their rims off (`belts.stacked`), and what of the socket reaches back
    over the cover on those (`_over`); its bores cut, its slit, its screws' holes last (`ringed.solid`)."""
    import cadquery as cq
    from tools.render import belts, pinched, rims, ringed, socketed as so, trussed
    middle, ahead, up, (x, z), (floor, mouth) = cq.Vector(0.0, 0.0, 0.0), cq.Vector(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), at.axis, at.mouth
    lean, (inside, outside), rounds = math.degrees(at.lean), at.ring, _leant(at, _rounds(at))
    eared = [*rounds[:RING + 1], *pinched.rounds(at.ears), *rounds[RING:]]
    ring = belts.stacked([(eared, at.bed, at.ears.along[0]), (rounds, at.ears.along[0], at.near)], RIM_MM, FOOT_MM)
    whole = softened.fused([ring, _over(at).rotate(middle, ahead, lean)]).rotate(middle, ahead, -lean)
    bore = cq.Solid.extrudeLinear(so.holed(1e-3 * (_half(at) - at.wall), 1e-3 * np_((x, floor, z)), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)), cq.Vector(0.0, mouth - floor + PAST_MM, 0.0))
    whole = rims.off(rims.off(whole, up, (mouth,), RIM_MM).cut(bore).Solids()[0], up, (mouth,), LEAD_MM)
    whole = trussed.paned(whole, trussed.glazed(x, z, floor + trussed.PANED_MM[1], mouth - trussed.PANED_MM[0]), (-1.0, 0.0, 0.0), _half(at) - at.wall + PAST_MM).rotate(middle, ahead, lean)
    whole = whole.cut(ringed.bore(at.ears, ((at.near, inside, outside), (at.bed, inside, outside)))).Solids()[0]
    return pinched.drilled(at.ears, pinched.slitted(at.ears, whole))


def drawn(sizes):
    """(n, 3, 3) m: the clamp of its `Sizes`, its tube's end's well and its cables' way not cut (`bored`)."""
    import inspect
    from tools.render import belts, pinched, rims, ringed, socketed as so, trussed
    source = ''.join(inspect.getsource(part) for part in (_half, _rounds, _leant, _slab, _behind, _over, _solid, belts, ringed, slabbed, rims, so.bore_r, softened.fused, pinched))
    return primitives.kept('thigh link', lambda: _solid(sizes), repr(sizes), source,
                           repr((PAST_MM, WITHIN_MM, STEP_MM, RIM_MM, LEAD_MM, FOOT_MM, BACK, FRONT, UNDER_MM, AHEAD_MM, MORE_MM, ASIDE_MM, OFF_MM, OFF_SHARE, trussed.PANED_MM, so.drawn_by())), trussed.drawn_by())
