"""The chest's clamp as one CAD solid, its cage, cone and slit ring, and the collar on its other drive.

    tris = trunk_caged.drawn()                   # (n, 3, 3) m, the joint's frame, the trunk upright
    ears = trunk_caged.ears(), trunk_caged.collar_ears()       # `pinched.Ears`: the clamp's, and the right drive's collar's

The slit goes on through the cone into the cage's wall, to a round hole there. Printed on the ring's end, the cage up.
"""
import math
from typing import Any

from tools.render import knee_loads as kl, pinched, primitives

#: The cone's wall square to it, how far the ring's free end stands off the boards, past a cut, past all of it, mm.
CONE_MM, FREE_MM, PAST_MM, FAR_MM = 3.0, 0.6, 1.0, 120.0
#: The walls of the clamp's ring, of the collar's, of its flange and of the cage, mm.
RING_MM, COLLAR_MM, FLANGE_MM, CAGE_MM = 6.0, 5.0, 5.0, 4.0
#: What is off each of the ring's four edges, mm: it stands on the bed on what is left.
RIM_MM = 0.8
#: Where round the drives the slits stand, rad from up toward ahead: behind, where nothing else stands.
SLIT = math.radians(297.0)
#: How far into the cage's wall the slit goes, the round hole's radius it ends in, what is off their edges, mm.
IN_MM, END_MM, LEAD_MM = 8.0, 5.0, 1.0
#: The cage's windows, each on a corner: half their size along the axis and round it, mm; how many round it.
PANE_MM, PANES = (12.0, 10.0), 15
#: How near the slit none stands, and half as near as they come to its flat floor's middle, rad.
CLEAR = math.radians(17.0)
#: The chamfers of the windows' mouths, the widest first, mm.
MOUTHS_MM = (0.9, 0.6, 0.4)


def _frame():
    """A ring's frame (`pinched.facing`), its bed toward the robot's left, its screw driven from behind and below."""
    from tools.render import trunk_laid as tl
    return pinched.facing((1.0, 0.0, 0.0), (0.0, math.cos(SLIT), math.sin(SLIT)), tuple(1e3 * v for v in (0.0, *tl.HUB[1:])), -1.0)


def _sizes():
    """((from, to) along x, bore, outside) of the cage, then of the left drive's ring, mm."""
    from tools.render import knee_clamped as kc
    lay = kc.laid()
    c0, c1, _bore, outside = (1e3 * float(v) for v in lay['cage'])
    (x0, inner, _outer), (x1, _b, _o) = (tuple(1e3 * float(v) for v in row) for row in lay['collar'][:2])
    return ((c0, c1), outside - CAGE_MM, outside), ((-x1, -x0), inner, inner + RING_MM)


def ears():
    """The clamp's ears (`pinched.Ears`)."""
    ((_c0, c1), _bore, wide), (along, inner, outer) = _sizes()
    return pinched.Ears((0.0, 0.0), 0.0, inner, outer, along, 1, 'M4', beside=((c1 - IN_MM, along[0], wide),), over=kl.THIN, frame=_frame())


def _collared():
    """[(x, bore, outside)] mm: the right drive's ring, then its flange on the cage's rim."""
    ((c0, _c1), _bore, wide), ((_e0, x1), inner, _outer) = _sizes()
    outer = inner + COLLAR_MM
    return [(-x1, inner, outer), (c0 - FLANGE_MM, inner, outer), (c0 - FLANGE_MM, inner, wide), (c0, inner, wide)]


def collar_ears():
    """The right drive's collar's ears (`pinched.Ears`), its slit behind."""
    (x0, inner, outer), (x1, _b, _o), _step, (bed, _bore, wide) = _collared()
    return pinched.Ears((0.0, 0.0), 0.0, inner, outer, (x0, x1), 1, 'M4', beside=((x1, bed, wide),), over=kl.THIN, frame=_frame())


def collar():
    """(n, 3, 3) m: the right drive's collar, the joint's frame."""
    from tools.render import ringed
    return ringed.drawn(collar_ears(), _collared())


def _turned(side) -> Any:
    """The CadQuery solid of a profile [(x, r)] mm turned about the drives' axis."""
    from tools.render import ringed
    return ringed.turned(ears(), side)


def _body() -> Any:
    """The CadQuery solid of the cage, the cone and the ring with its ears, mm, bored, flat underneath."""
    import cadquery as cq
    from tools.render import ringed, softened, trunk_clamped as tc, trunk_laid as tl, knee_clamped as kc
    ((c0, c1), bore, wide), ((_e0, x1), inner, outer) = _sizes()
    rim, cone, lap, free = ringed.RIM_MM, wide - outer, CONE_MM * math.sqrt(2.0), c1 + FREE_MM
    within = outer - PAST_MM                               # the cone goes on into the ring
    mouth = lambda end, way: [(end - way * RIM_MM, inner), (end + way * PAST_MM, inner + RIM_MM + PAST_MM)]
    outside = [(c0, 0.0), (c0, wide - rim), (c0 + rim, wide), (c1, wide), (c1 + wide - within, within), (c1 + wide - within, 0.0)]
    hollow = [(c0 - PAST_MM, 0.0), (c0 - PAST_MM, bore + LEAD_MM + PAST_MM), (c0 + LEAD_MM, bore), (c1 + wide - bore - lap, bore), (c1 + wide - within - lap, within), (c1 + wide - within - lap, 0.0)]
    hole = [(free - PAST_MM, 0.0), *mouth(free, -1.0)[::-1], *mouth(x1, 1.0), (x1 + PAST_MM, 0.0)]
    own = ears()._replace(along=(free, x1))                # as long as the ring: solid out to the cone
    over = wide - pinched.reach(own)
    roof = pinched.ridge(own._replace(along=(free, c1 + over + PAST_MM), over=own.over + over)).intersect(_turned(outside))
    ring = ringed.body(own, [(free, inner, outer), (x1, inner, outer)], RIM_MM)
    whole = softened.fused([_turned(outside).cut(_turned(hollow)).Solids()[0], ring, roof]).cut(_turned(hole)).Solids()[0]
    _x, y, z = (1e3 * v for v in (0.0, *tl.HUB[1:]))
    low = y - 1e3 * (kc.laid()['pitch'][0]['board'][2] + sum(tc.FLOOR_M))
    half, thick = math.sqrt(wide ** 2 - (y - low) ** 2), 1e3 * tc.FLOOR_M[0]
    floor = cq.Solid.makeBox(c1 - c0 + cone, thick, 2.0 * half, cq.Vector(c0, low, z - half)).intersect(_turned(outside))
    under = cq.Solid.makeBox(2.0 * FAR_MM, FAR_MM, 2.0 * FAR_MM, cq.Vector(-FAR_MM, low - FAR_MM, z - FAR_MM))
    return softened.fused([whole, floor]).cut(under).Solids()[0]


def _panes() -> list[Any]:
    """[CadQuery solids]: what the cage's windows are cut by."""
    import cadquery as cq
    from tools.render import trunk_laid as tl, trussed
    ((c0, c1), bore, _wide), _ring = _sizes()
    (a, b), at, out = PANE_MM, cq.Vector(0.5 * (c0 + c1), *(1e3 * v for v in tl.HUB[1:])), []
    for turn in (SLIT + (k + 0.5) * 2.0 * math.pi / PANES for k in range(PANES)):
        if abs(math.remainder(turn - SLIT, 2.0 * math.pi)) < CLEAR or abs(math.remainder(turn - math.pi, 2.0 * math.pi)) < 2.0 * CLEAR:
            continue
        way, aside = cq.Vector(0.0, math.cos(turn), math.sin(turn)), cq.Vector(0.0, -math.sin(turn), math.cos(turn))
        face: Any = cq.Face.makeFromWires(cq.Wire.makePolygon([at + cq.Vector(u, 0.0, 0.0) + aside * v for u, v in ((-a, 0.0), (0.0, -b), (a, 0.0), (0.0, b))], close=True))
        out.append(cq.Solid.extrudeLinear(face.fillet2D(trussed.CORNER_MM, face.Vertices()).translate(way * (bore - PAST_MM)), way * FAR_MM))
    return out


def _ended() -> list[Any]:
    """[CadQuery solids]: the round hole the slit ends in, and what takes its two mouths' edges off."""
    import cadquery as cq
    own, ((_c0, c1), bore, wide) = ears(), _sizes()[0]
    way, more = cq.Vector(*map(float, pinched.ways(own)[1])), LEAD_MM + PAST_MM
    spot = lambda far: cq.Vector(*map(float, pinched.at(own, c1 - IN_MM - PAST_MM, far, 0.0)))
    return [cq.Solid.makeCylinder(END_MM, wide - bore + 4.0 * PAST_MM, spot(bore - 2.0 * PAST_MM), way),
            cq.Solid.makeCone(END_MM, END_MM + more, more, spot(wide - LEAD_MM), way), cq.Solid.makeCone(END_MM + more, END_MM, more, spot(bore - PAST_MM), way)]


def _solid() -> Any:
    """The clamp's one CadQuery solid, mm: turned, slit to its round end, then its windows, its screw last."""
    import numpy as np
    from tools.render import blunted
    up, own = np.array((-1.0, 0.0, 0.0)), ears()
    whole = pinched.slitted(own, _body(), mouth=LEAD_MM).cut(*_ended()).Solids()[0]
    seen = {edge.hashCode() for edge in whole.Edges()}
    whole = blunted.worked(whole.cut(*_panes()).Solids()[0], 'out', up, lambda edge: edge.hashCode() not in seen, MOUTHS_MM)
    return pinched.drilled(own, whole)


def drawn():
    """(n, 3, 3) m: the clamp, the joint's frame."""
    import inspect
    from tools.render import belts, blunted, knee_clamped as kc, ringed, rims, socketed as so, softened, trunk_clamped as tc, trunk_laid as tl, trussed
    source = ''.join(inspect.getsource(part) for part in (_frame, _sizes, ears, _turned, _body, _panes, _ended, _solid, ringed, softened.fused, pinched, rims, belts, blunted))
    told = (_sizes(), kc.laid()['pitch'][0]['board'][2], tl.HUB, tc.FLOOR_M, CONE_MM, FREE_MM, PAST_MM, RIM_MM, SLIT, IN_MM, END_MM, LEAD_MM, PANE_MM, PANES, CLEAR, MOUTHS_MM, so.drawn_by(), trussed.CORNER_MM)
    return primitives.kept('trunk cage', _solid, repr(told), source)
