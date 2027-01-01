"""The hip's yoke's crown as one CAD solid: planes, a cone and a cylinder, no stack of outlines.

    tris = hip_crown.drawn(floor, low, top, back, slot)      # [(tri, colour)]: upright, the hip's frame, m

The crown stands on its under face at `floor`, on its bed: the two cheeks back to `back` with the slot between them; ahead a collar round the yaw's
ring that grows out at COLLAR_RISE and stops ahead at a leant plane (LEANS), and either side of it the cheek's front brought in to the collar. Over the
hub's face at `low` it is bored for the ring. Drawn before as six outlines of 26 corners lofted into each other it closed at some thicknesses and at
others not: where an outline's corners fell in one line the loft had faces of no area. Here the same form is what it is.
"""
import math
from typing import Any, NamedTuple

#: Where the cheeks' front stands, z m, how far into them what is ahead reaches, and where round the collar their fronts meet it, rad from across.
FRONT_Z, INTO_M, MEETS = -0.001, 0.008, 0.15 * math.pi
#: How far ahead the collar's front leans for a length up: a thigh folded to its end passes 1.4 mm off it, and at 45 degrees was in it.
LEANS = 0.5
#: The collar's wall round the bore, the round of the cheeks' corners, the bore's mouth's chamfer, m, and how far a cut goes on past what it cuts, mm.
WALL_M, ROUND_M, MOUTH_M, PAST_MM = 0.004, 0.0018, 0.001, 1.0
#: How far in along its floor and up its wall the bore's hollow corner is drawn soft, beside the ring that stands in it, m, and in how many flats:
#: square, the crown bore x1.06 there.
FLOOR_M, FLOOR_N = (0.002, 0.005), 4
#: How many corners a round is told by; how far past the hub's flange the collar's foot stands, m.
ROUND_N, FOOT_PAST_M = 7, 0.0005


class Sizes(NamedTuple):
    """The crown's, mm: its bed, the hub's face and its top (y); its cheeks' back and the slot's end (z); its half width, its bore, the collar's foot and
    its full round (radii); how far ahead the collar stands on the bed (z); its rise for a length out."""
    floor: float
    low: float
    top: float
    back: float
    slot: float
    wide: float
    bore: float
    foot: float
    full: float
    ahead: float
    rise: float

    def grown(self):
        """The height the collar is full at."""
        return self.floor + (self.full - self.foot) / self.rise


def drawn(floor, low, top, back, slot):
    """[(tri, colour)] of the crown from its bed at `floor` past the hub's face at `low` to its cheeks' `top` (y m), its cheeks back to `back`, the slot
    between them ahead to `slot` (z m); with no bore, for ribs to stand on, where `top` is `low`."""
    from tools.render import elbow_mount as em, hip_frame as hf, hip_laid as hl, primitives
    mm = [round(1e3 * v, 6) for v in (floor, low, top, back, slot, hl.CHEEK[1], hl.bore(), hl.HUB_R + FOOT_PAST_M, hl.bore() + WALL_M, hl.CROWN_Z)]
    sizes = Sizes._make([*mm, hf.COLLAR_RISE])
    return [(tri, em.FRAME) for tri in primitives.kept('crown', lambda: _solid(sizes), repr(sizes), _source())]


def _source():
    """What the solid is made by, for its key."""
    import inspect
    return ''.join(inspect.getsource(part) for part in (Sizes, _solid, _collar, _fronts)) + repr((FRONT_Z, INTO_M, MEETS, LEANS, ROUND_M, MOUTH_M, FLOOR_M, FLOOR_N))


def _solid(at) -> Any:
    """The crown's one CadQuery solid, mm, of its `Sizes`: its cheeks, their fronts and the collar fused, the bore cut."""
    import cadquery as cq
    from tools.render import hip_frame as hf, outlines, softened
    ends = 1e3 * (FRONT_Z - 0.5 * INTO_M)
    cheeks = [(-at.wide, ends), (-at.wide, at.back), (-at.bore, at.back), (-at.bore, at.slot), (at.bore, at.slot), (at.bore, at.back), (at.wide, at.back),
              (at.wide, ends)]
    round_off = hf.fillet_at([(1e-3 * x, 1e-3 * z) for x, z in cheeks], range(1, len(cheeks) - 1), r=ROUND_M, n=ROUND_N)     # not those the fronts cover
    seat = cq.Solid.extrudeLinear(outlines.face(round_off, 1e-3 * at.floor, 1), cq.Vector(0.0, at.top - at.floor, 0.0))
    whole = softened.fused([seat, _fronts(at), _collar(at)])
    if at.top <= at.low:
        return whole
    mouth, over, (out, up) = 1e3 * MOUTH_M, at.top + PAST_MM, (1e3 * v for v in FLOOR_M)
    root = [(at.bore - out * (1.0 - math.sin(t)), at.low + up * (1.0 - math.cos(t))) for t in (0.5 * math.pi * k / FLOOR_N for k in range(FLOOR_N + 1))]
    hole = [(0.0, at.low), *root, (at.bore, at.top - mouth), (at.bore + mouth, at.top), (at.bore + mouth, over), (0.0, over)]
    bored: Any = cq.Workplane('XY').polyline(hole).close().revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)).val()
    return whole.cut(bored)


def _fronts(at):
    """The CadQuery solid, mm, that brings the cheeks' fronts in to the collar where that stands full, its under side leant out to there from behind the
    collar's foot: a plane either side, for a face drawn from one line to another turned against it is none."""
    import cadquery as cq
    front, far = 1e3 * FRONT_Z, 2.0 * at.wide
    x, z, back, grown = at.full * math.cos(MEETS), at.full * math.sin(MEETS), front - 1e3 * INTO_M, at.grown()
    ring = ((-at.wide, back), (at.wide, back), (at.wide, front), (x, z), (-x, z), (-at.wide, front))
    foot = cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(u, at.floor, v) for u, v in ring], close=True))
    one = cq.Solid.extrudeLinear(foot, cq.Vector(0.0, at.top - at.floor, 0.0))
    for side in (1.0, -1.0):
        along = cq.Vector(side * (x - at.wide), 0.0, z - front).normalized()
        out = cq.Vector(side * (z - front), 0.0, at.wide - x).normalized()
        start = cq.Vector(side * at.wide, 0.0, front) - along * at.wide
        under = [(0.0, grown), (at.foot - at.full, at.floor), (at.foot - at.full, at.floor - PAST_MM), (far, at.floor - PAST_MM), (far, grown)]
        wire = cq.Wire.makePolygon([start + out * off + cq.Vector(0.0, y, 0.0) for off, y in under], close=True)
        one = one.cut(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), along * (at.wide + far)))
    return one


def _collar(at):
    """The CadQuery solid, mm, of the collar: a cone out from its foot to its full round about the yaw's axis and straight up from there, from in the cheeks
    ahead as far as a plane that stands `ahead` of the axis on the bed and leans out LEANS of its rise."""
    import cadquery as cq
    behind, wide = 1e3 * (FRONT_Z - INTO_M), at.full + PAST_MM
    side = [(0.0, at.floor), (at.foot, at.floor), (at.full, at.grown()), (at.full, at.top), (0.0, at.top)]
    ring: Any = cq.Workplane('XY').polyline(side).close().revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)).val()
    ends = [(at.floor, behind), (at.floor, at.ahead), (at.top, at.ahead + LEANS * (at.top - at.floor)), (at.top, behind)]
    room = cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(-wide, y, z) for y, z in ends], close=True))
    return ring.intersect(cq.Solid.extrudeLinear(room, cq.Vector(2.0 * wide, 0.0, 0.0)))
