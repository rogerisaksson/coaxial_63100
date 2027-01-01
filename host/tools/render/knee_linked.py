"""The shank's clamp as one CAD solid: a chain's link round two drives, a cage, the tube's socket.

    tris = knee_linked.drawn(sizes)              # (n, 3, 3) m, the knee's frame, of its `Sizes`

The nozzle lays its lines round each pocket, and what stands between two pockets bears best where the lines run on from the one to the other. A straight
web between the two rings, its four corners square on them, bore x0.34 of the knee's loads there. Here two outlines are drawn (`belts`), each from the socket's mouth up its sides, off by a hollow round and on by
lines that touch: the one round the pitch drive's band, its ears and on round the knee's ring and that one's, from the bed up; the other round the cage, that stands out over it by a slope of 45 degrees. The
socket is as deep as its tube asks, its back edges off at 45 degrees, up to the collar. Nothing is laid on them, and each has its own edges off before they are one.

The ring's slit stands at its top, away from the link; the band's stands between the link and the foot, its screws outside both. By the cage's floor the band is held open by the cage, a whole
ring: its slit goes on through that floor and into the cage's wall, to a round hole, or a quarter of its screws' pull reached the drive (`gripped`).
"""
import math
from typing import Any, NamedTuple

from tools.render import outlines, primitives, slabbed
from tools.render.belts import np_

#: How far what is cut with reaches past what it cuts, mm; the flat in the cage's floor's corner, up and in, mm; the round hole a slit ends in, its radius, mm.
PAST_MM, FLOOR_MM, ENDS_MM = 1.0, 2.7, 6.0
#: How near a slot reaches the cage's end to be open there; how far within the cage's slope that of its foot beside the ears lies, mm: on it, or a tenth out, it was a lip of no thickness.
WITHIN_MM = 0.4
#: How far the link is set in beside the socket, and at its mouth, mm: where both had one side the link's rim was a groove between them.
SET_MM, SLIM_MM = 2.0, 6.2
#: The round a side of the socket goes off by to its flank, how far past the tube's end that begins behind and ahead, mm - nearer the drive behind, where the pitch's rod comes in with the toes down -; the edges off the clamp's rims,
#: and off its mouth inside, mm.
SOFT_MM, RISE_MM, RIM_MM, LEAD_MM = 16.0, (6.0, 14.0), 1.5, 0.8
#: The round in the corner between the cage's end and the socket behind it, how wide the flat is a corner of that ends in where it clears the collar, the foot its sides stand on that end by, and the cage's
#: on the link, mm: as high as the air between the knee's two clamps.
STEP_MM, TIP_MM, FOOT_MM, LOW_MM = 4.0, 5.0, 3.0, 2.0
#: The last of the foot by the ears, mm: how far off the cage's wall it leaves its flat of 45 degrees, and how much higher it runs out on that.
EASED_MM = (1.5, 4.0)
#: Where round the ring and round the band their slits stand, rad from the thigh's way toward ahead, and what screws draw each and how many. The band's stands where a driver comes straight up to its screws by the socket and
#: an iron straight down to their inserts by the link, 7 mm round either and 14 further out: at 95 degrees the driver had 5.8 and 10, and behind the pitch's rod stands in its way.
SLITS, SCREWS = (0.0, math.radians(92.0)), (('M4', 2), ('M4', 2))
#: How far past its floor the band's slit goes on into the cage's wall, mm.
IN_MM = 21.0
#: Where the pitch's rod comes in by the band behind with the toes down and the foot rolled: the middle of the round it is cleared by, (y, z) off the band's, that round, mm - a corner there was where the wall is thinnest -, how far
#: up from the bed, mm, and the way the cut goes off from there round the band, rad: 1.1 mm off the rod and 5.9 of wall left.
ROD_AT, ROD_SOFT, ROD_UP, ROD_OFF = (-44.3, -34.0), 14.0, 10.0, math.radians(314.0)
#: How far one face turns off the other at an edge that is broken where that cut comes out, rad, and by how much, mm - more, and the kernel takes none -; how near a level an edge lies in it, mm.
EASY, BROKEN_MM, NEAR_MM = math.radians(20.0), 0.6, 0.1
#: Where the thigh's tube comes nearest the cage, the knee folded to its travel's end, rad from the thigh's way toward ahead, and how deep a flat the cage has there, mm: it passed 0.7 off its round.
FOLDED_AT, FLAT_MM = math.radians(-71.5), 0.6


class Sizes(NamedTuple):
    """The clamp's, mm: `ring` (bore, outside) and `band` (bore, outside) from `near` to `bed` along x, what the ring grips from `still` on; the band's middle (y, z); the `cage`'s (from, to, bore,
    outside); the tube's axis (x, z), its radius, its socket's wall, how far that reaches over the axis to its back, the levels up y its tube ends at and its mouth stands at, how far down
    from the tube's end it stands on the bed; and the `clear` radius it keeps off the collar behind the cage; the phases' slots through the cage's wall, each its bearing, rad, its
    (from, to) along x and its width."""
    ring: tuple[float, float]
    still: float
    band: tuple[float, float]
    near: float
    bed: float
    middle: tuple[float, float]
    cage: tuple[float, float, float, float]
    axis: tuple[float, float]
    tube: float
    wall: float
    over: float
    sole: float
    mouth: float
    foot: float
    clear: float
    slots: tuple[tuple[float, float, float, float], ...]


def _sides(at):
    """((behind, ahead) the socket's two sides, z, mm; half its width)."""
    from tools.render import socketed as so
    half = 1e3 * so.bore_r(1e-3 * at.tube) + at.wall
    return (at.axis[1] - half, at.axis[1] + half), half


def _outlines(at):
    """([(y, z, r)] mm the link's outline goes round (`belts`), the cage's): from the socket's mouth's corners up its sides, off those by hollow rounds and round the band; the link's round that one's ears and on round the
    knee's ring and its."""
    from tools.render import pinched
    (behind, ahead), _half = _sides(at)
    (aft, fore), (ring, band), slim, knee = (at.sole - rise for rise in RISE_MM), ears(at), (*at.middle, at.band[1]), (0.0, 0.0, at.ring[1])

    def up(rounds, set_=0.0, tip=0.0):
        return [(at.mouth, ahead - tip, 0.0), (at.mouth, behind + tip, 0.0), (aft, behind - SOFT_MM, -SOFT_MM - set_), *rounds, (fore, ahead + SOFT_MM, -SOFT_MM - set_)]
    behind_, ahead_ = ([slim, *pinched.rounds(band)] if SLITS[1] * side > 0.0 else [] for side in (-1.0, 1.0))
    return up([*behind_, slim, knee, *pinched.rounds(ring), knee, *ahead_, slim], SET_MM, SLIM_MM), up([(*at.middle, at.cage[3])])


def _under(at):
    """(the CadQuery solid cut away under the socket, mm: from the bed `foot` under the tube's end up to its mouth, so steep that nothing hangs; the way (3,) off that flat, and how far that way it lies)."""
    import cadquery as cq
    import numpy as np
    from tools.render import socketed as so
    foot, far, wide = at.sole - at.foot, 4.0 * _sides(at)[1], 2.0 * _sides(at)[1]
    corners = [cq.Vector(x, y, at.axis[1] - wide) for x, y in ((at.bed + so.STEEP * far, foot + far), (at.bed - so.STEEP * far, foot - far), (at.bed + so.STEEP * far, foot - far))]
    way = np.array((1.0, -so.STEEP, 0.0)) / math.hypot(1.0, so.STEEP)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(corners, close=True)), cq.Vector(0.0, 0.0, 2.0 * wide)), way, float(way @ (at.bed, foot, 0.0))


def _passed(at) -> list[Any]:
    """[CadQuery solids] cut away where the pitch's rod comes in by the band, mm: down the shank behind a flat, off that by a round of ROD_SOFT and on round the band by another flat; so from the bed ROD_UP up, on from there out
    by 45 degrees, the round less by as much, till they are out through its side."""
    import cadquery as cq
    (y, z), (c, s), far = (o + v for o, v in zip(at.middle, ROD_AT)), (math.cos(ROD_OFF), math.sin(ROD_OFF)), at.ring[1] + at.band[1]
    line, arc = cq.Edge.makeLine, cq.Edge.makeThreePointArc
    down, aside = 0.5 * math.pi, ROD_OFF - 1.5 * math.pi                         # the ways the two flats face, off the round's middle
    half = 0.5 * (down + aside)
    lean = 1.0 / math.cos(half - aside)                                          # known(how far the corner of two lines goes as both are set off by one)

    def section(x, less):
        """What is cut at `x`, both flats `less` mm further in: the round as much less, or as small as it gets, its middle further off."""
        r = max(ROD_SOFT - less, LEAD_MM)
        on = (ROD_SOFT - less - r) * lean
        oy, oz = y + on * math.cos(half), z + on * math.sin(half)
        spot = lambda turn, past=0.0, way=(0.0, 0.0): cq.Vector(x, oy + r * math.cos(turn) + past * way[0], oz + r * math.sin(turn) + past * way[1])
        a, b, o, d, e = spot(down, far, (-1.0, 0.0)), spot(down), spot(half), spot(aside), spot(aside, far, (c, s))
        corner = cq.Vector(x, y - 2.0 * far, z - 2.0 * far)
        return cq.Wire.assembleEdges([line(a, b), arc(b, o, d), line(d, e), line(e, corner), line(corner, a)])
    up, small, out = at.bed - ROD_UP, ROD_SOFT - LEAD_MM, at.cage[3] - at.cage[2] + at.bed - ROD_UP - at.cage[1]
    steps = [(at.bed + PAST_MM, 0.0), (up, 0.0), (up - small, small), (up - out, out)]
    return [cq.Solid.makeLoft([section(*one), section(*other)], True) for one, other in zip(steps, steps[1:])]


def _link(at) -> Any:
    """The link's solid, mm, from the bed to its back, cut away where a rod passes it, its rims off, cut up from its foot to the mouth. The web between its two rings stays whole: it is
    bent across its own plane by what the calf hands the knee sideways, and as a truss bore x0.91 there and gave a quarter more, for 25 g."""
    from tools.render import belts, rims
    tool, way, level = _under(at)
    body = belts.stood(_outlines(at)[0], at.near, at.bed).cut(*_passed(at)).Solids()[0]
    body = rims.off(body, (1.0, 0.0, 0.0), (at.near, at.bed), RIM_MM)
    return rims.off(body.cut(tool).Solids()[0], way, (level,), RIM_MM)


def _eased(at, whole) -> Any:
    """`whole` with the edges off that what is cut for the rod comes out by on its side, between the bed's rim and the cage's slope."""
    from tools.render import blunted
    middle, near, bed = [o + v for o, v in zip(at.middle, ROD_AT)], at.near + RIM_MM + PAST_MM, at.bed - RIM_MM - NEAR_MM
    by = lambda edge: near < edge.Center().x < bed and math.dist((edge.Center().y, edge.Center().z), middle) < 3.0 * ROD_SOFT
    return blunted.worked(whole, 'out', np_((0.0, 1.0, 0.0)), by, (BROKEN_MM,), past=EASY)            # told across the print's way: chamfered, all of them


def _flat(at) -> Any:
    """The CadQuery solid the cage's flat is cut by where the thigh's tube comes nearest it, mm."""
    import cadquery as cq
    (c0, c1, _bore, wide), far = at.cage, at.band[1]
    box = cq.Solid.makeBox(c1 - c0 + 2.0 * far, wide, 2.0 * far, cq.Vector(c0 - far, wide - FLAT_MM, -far))
    return box.rotate(cq.Vector(0.0, 0.0, 0.0), cq.Vector(1.0, 0.0, 0.0), math.degrees(FOLDED_AT)).translate(cq.Vector(0.0, *at.middle))


def _cage(at) -> Any:
    """The cage's solid, mm, from its end down into the link, by 45 degrees from where it stands out past that but at the mouth, its rim off."""
    from tools.render import belts, rims
    (c0, c1, _bore, _wide), slope = at.cage, at.bed - ROD_UP - at.cage[1] + belts.INTO_MM                  # in under where the link is cut away
    body = belts.stood(_outlines(at)[1], c0, c1 + slope)
    mouth = {edge.hashCode() for edge in slabbed.in_plane(body, 1, at.mouth)}
    body = slabbed.bevelled(body, [edge for edge in slabbed.in_plane(body, 0, c1 + slope) if edge.hashCode() not in mouth], slope)
    return rims.off(body.cut(_under(at)[0], _flat(at)).Solids()[0], (1.0, 0.0, 0.0), (c0,), RIM_MM)


def _feet(at) -> list[Any]:
    """The feet the cage stands on the link's back by, mm: a low one of 45 degrees all round; and by the band's ears one as wide as they stand out past it, that eases into its wall by a second flat (EASED_MM), and beside
    them runs out on it by lines that touch it: with their own sides, that touch the band, it ended on the wall at a step."""
    from tools.render import belts, pinched, softened
    (link, cage), band = _outlines(at), ears(at)[1]
    tops, slim = pinched.rounds(band), (*at.middle, at.band[1])
    bare = [circle for circle in link if circle not in tops]
    bare = [circle for before, circle in zip([bare[-1], *bare], bare) if circle != before]
    out, (thin, tall) = pinched.reach(band) - at.cage[3] + belts.LAND_MM, EASED_MM
    soft = ((out, 0.0), (thin, out - thin), (0.0, out - thin + tall))
    # what fills the ears' own rim, and what is wider beside them, that comes up from as deep as its slope wants to stand on the link: one before they are laid on the rest, for the kernel loses some of it else
    deep = pinched.TOP_MM - 2.0 * WITHIN_MM
    by = belts.footed(cage, [slim, *tops], at.near, -1.0, RIM_MM, soft) + belts.footed(cage, [cage[3], *tops], at.near, -1.0, deep - belts.INTO_MM, soft, eased=deep + WITHIN_MM)
    return [*belts.footed(cage, bare, at.near, -1.0, RIM_MM, ((LOW_MM, 0.0), (0.0, LOW_MM))), softened.fused(by)]


def _seat(at) -> Any:
    """The socket's solid behind the cage, mm, and through that one's rim: its back edges off to its wall round the bore, up to where it clears the collar, there on a round to the cage's end; its foremost corner cut flat,
    its edges there off."""
    import cadquery as cq
    import numpy as np
    from tools.render import belts, blunted, softened
    (behind, ahead), half = _sides(at)
    back, c0, clear, top = at.axis[0] - at.over, at.cage[0], at.clear + STEP_MM, at.middle[0]
    deep = at.over - half * (math.sqrt(2.0) - 1.0)       # known(a flat at 45 degrees round a circle, from where it leaves its side)
    body = slabbed.stood([(at.mouth, ahead), (top, ahead), (top, behind), (at.mouth, behind)], back, c0 + RIM_MM + belts.INTO_MM, deep, 0.0, (at.mouth, top))
    # its sides' foot, that ends flush with it at the mouth
    frame = [(y, z, 0.0) for y, z in ((at.mouth - half, ahead), (at.mouth - half, behind), (top, behind), (top, ahead))]
    body = softened.fused([body, *belts.footed(frame, _outlines(at)[1], c0, -1.0, RIM_MM, ((FOOT_MM, 0.0), (0.0, FOOT_MM)))])
    turns = [0.5 * math.pi * k / 8 for k in range(9)]
    side = [(back - PAST_MM, 0.0), (back - PAST_MM, clear), *((c0 - STEP_MM * (1.0 - math.sin(t)), clear - STEP_MM * (1.0 - math.cos(t))) for t in turns), (c0, 0.0)]
    collar = cq.Solid.revolve(outlines.face([(1e-3 * x, 1e-3 * r) for x, r in side], 0.0, 2).outerWire(), [], 360.0, cq.Vector(0.0, 0.0, 0.0), cq.Vector(1.0, 0.0, 0.0))
    level = at.middle[0] - math.sqrt(clear ** 2 - (max(abs(ahead), abs(behind)) - TIP_MM) ** 2)
    over = cq.Solid.makeBox(c0 - back + PAST_MM, top - level + PAST_MM, 4.0 * half, cq.Vector(back - PAST_MM, level, behind - half))
    body = body.cut(collar.translate(cq.Vector(0.0, *at.middle)), over).Solids()[0]
    # what of it stands free, by the collar: its mouth and what lies in the cage's end are the whole clamp's
    return blunted.blunt(body, np.array((-1.0, 0.0, 0.0)), lambda edge: edge.Center().x < c0 - PAST_MM and edge.Center().y > at.mouth + PAST_MM)


def ears(at):
    """(the ring's ears, the band's): `pinched.Ears`, the band's screws' heads toward the foot, and off the slope their ears grow out of the cage's wall by."""
    from tools.render import pinched
    (big, two), (small, more), (along, up, fore, nought) = *SCREWS, pinched.DRAWN
    span = (at.near, at.bed)
    frame: Any = (along, up, tuple(math.copysign(1.0, SLITS[1]) * v for v in fore), nought)
    (inner, outer), (within, about) = at.ring, at.band
    return (pinched.Ears((0.0, 0.0), SLITS[0], inner, outer, span, two, big),
            pinched.Ears(at.middle, abs(SLITS[1]), within, about, (at.near + RIM_MM, at.bed), more, small, beside=((at.cage[1] - IN_MM, at.near, at.cage[3]),), frame=frame))


def _cuts(at) -> list[Any]:
    """What is cut out: the ring's bore, wider by the still housing; the band's and the cage's as one turned; each mouth's edge off with it, for a drive to be led in by; the phases' slots."""
    import cadquery as cq
    (c0, c1, wide, _out), (y, z), far, r, slim, more = at.cage, at.middle, at.bed + PAST_MM, at.ring[0], at.band[0], RIM_MM + PAST_MM
    start = at.near - PAST_MM

    def turned(side):
        return cq.Solid.revolve(outlines.face([(1e-3 * x, 1e-3 * r) for x, r in side], 0.0, 2).outerWire(), [], 360.0, cq.Vector(0.0, 0.0, 0.0), cq.Vector(1.0, 0.0, 0.0))
    knee = turned([(start, 0.0), (start, r + at.still - start), (at.still, r), (at.bed - RIM_MM, r), (far, r + more), (far, 0.0)])
    calf = turned([(c0 - PAST_MM, 0.0), (c0 - PAST_MM, wide + more), (c0 + RIM_MM, wide), (c1 - FLOOR_MM, wide), (c1, wide - FLOOR_MM), (c1, slim + RIM_MM), (c1 + RIM_MM, slim), (at.bed - RIM_MM, slim),
                   (far, slim + more), (far, 0.0)])
    return [knee, calf.translate(cq.Vector(0.0, y, z))] + [_slot(at, *row) for row in at.slots]


def _ended(at) -> list[Any]:
    """What the round hole is cut by the band's slit ends in, in the cage's wall, mm, and what takes its two mouths' edges off: last, the slit's walls' edges run out in it."""
    import cadquery as cq
    (_c0, c1, inside, outside), way = at.cage, cq.Vector(0.0, math.cos(SLITS[1]), math.sin(SLITS[1]))
    spot = lambda far: cq.Vector(c1 - IN_MM - PAST_MM, *at.middle) + way * far
    wide = LEAD_MM + PAST_MM
    return [cq.Solid.makeCylinder(ENDS_MM, outside - inside + 4.0 * PAST_MM, spot(inside - 2.0 * PAST_MM), way),
            cq.Solid.makeCone(ENDS_MM, ENDS_MM + wide, wide, spot(outside - LEAD_MM), way), cq.Solid.makeCone(ENDS_MM + wide, ENDS_MM, wide, spot(inside - PAST_MM), way)]


def _slot(at, turn, x0, x1, wide) -> Any:
    """What a phase's slot is cut by, mm: open where it reaches the cage's end, its edges off there, closed by half a round where it does not."""
    import cadquery as cq
    (c0, c1, inside, outside), half = at.cage, 0.5 * wide
    out, aside = cq.Vector(0.0, math.cos(turn), math.sin(turn)), cq.Vector(0.0, -math.sin(turn), math.cos(turn))
    start = cq.Vector(0.0, *at.middle) + out * (inside - 2.0 * PAST_MM)
    spot = lambda x, s: start + cq.Vector(x, 0.0, 0.0) + aside * s
    side = lambda a, b: cq.Edge.makeLine(spot(*a), spot(*b))
    a, b, open_ = x0, x1, half + RIM_MM + PAST_MM
    low = [cq.Edge.makeThreePointArc(spot(a, -half), spot(a - half, 0.0), spot(a, half))]
    if x0 <= c0 + WITHIN_MM:
        a, mouth = c0 + RIM_MM, c0 - PAST_MM
        low = [side((a, -half), (mouth, -open_)), side((mouth, -open_), (mouth, open_)), side((mouth, open_), (a, half))]
    high = cq.Edge.makeThreePointArc(spot(b, half), spot(b + half, 0.0), spot(b, -half)) if b < c1 - WITHIN_MM else side((b, half), (b, -half))
    face = cq.Face.makeFromWires(cq.Wire.assembleEdges([*low, side((a, half), (b, half)), high, side((b, -half), (a, -half))]))
    return cq.Solid.extrudeLinear(face, out * (outside - inside + 4.0 * PAST_MM))


def _socketed(at, body) -> Any:
    """`body` with the tube's bore in it, open at its mouth, that one's edges off outside and in, and the panes through its walls."""
    import cadquery as cq
    from tools.render import rims, socketed as so, trussed
    (x, z), down = at.axis, (0.0, -1.0, 0.0)
    hollow = so.holed(so.bore_r(1e-3 * at.tube), 1e-3 * np_((x, at.mouth - PAST_MM, z)), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    body = rims.off(body, down, (-at.mouth,), RIM_MM).cut(cq.Solid.extrudeLinear(hollow, cq.Vector(0.0, at.sole - at.mouth + PAST_MM, 0.0))).Solids()[0]
    panes = trussed.glazed(x, z, at.mouth + trussed.PANED_MM[0], at.sole - trussed.PANED_MM[1])
    return trussed.paned(rims.off(body, down, (-at.mouth,), LEAD_MM), panes, (-1.0, 0.0, 0.0), 1e3 * so.bore_r(1e-3 * at.tube) + PAST_MM)


def _solid(at) -> Any:
    """The clamp's one CadQuery solid, mm, of its `Sizes`: its pieces, their rims off, made one, the tube's bore in it and the drives', its slits, and its screws' holes last (`ringed.solid`)."""
    from tools.render import pinched, softened
    whole = _socketed(at, _eased(at, softened.fused([_link(at), _cage(at), _seat(at), *_feet(at)]))).cut(*_cuts(at)).Solids()[0]
    for pair in ears(at):
        whole = pinched.slitted(pair, whole)
    whole = whole.cut(*_ended(at)).Solids()[0]
    for pair in ears(at):
        whole = pinched.drilled(pair, whole)
    return whole


def drawn(sizes):
    """(n, 3, 3) m: the clamp of its `Sizes`, its tube's end's well, its cables' way and its collar's screws' holes not cut (`bored`)."""
    import inspect
    from tools.render import belts, blunted, pinched, rims, socketed as so, softened, trussed
    even = lambda v: tuple(map(even, v)) if isinstance(v, tuple) else round(float(v), 6)
    at = Sizes._make(map(even, sizes))
    source = ''.join(inspect.getsource(part) for part in (_sides, _outlines, _under, _passed, _link, _eased, _flat, _cage, _feet, _seat, _cuts, _ended, _slot, _socketed, ears, _solid, belts, slabbed, blunted, rims, softened.fused, pinched))
    return primitives.kept('knee link', lambda: _solid(at), repr(at), source, repr((PAST_MM, FLOOR_MM, ENDS_MM, WITHIN_MM, SET_MM, SLIM_MM, SOFT_MM, RISE_MM, RIM_MM, LEAD_MM, STEP_MM,
                                                                                    TIP_MM, FOOT_MM, LOW_MM, EASED_MM, SLITS, SCREWS, IN_MM, ROD_AT, ROD_SOFT, ROD_UP, ROD_OFF, EASY, BROKEN_MM, trussed.PANED_MM, FOLDED_AT, FLAT_MM, so.drawn_by())), trussed.drawn_by())
