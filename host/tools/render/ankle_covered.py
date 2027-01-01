"""The ankle's drives' covers: a lid over each lever, that one leg's do not strike the other's.

    tris = ankle_covered.covers()                # [(tri, colour)] of both, m, the knee's frame: one CAD solid each
    spots = ankle_covered.stands('ankle')        # where its three screws go in the clamp it stands on: [(y, z)], x, which way out

The lid goes round the drive's gearbox and out over all its lever's fork sweeps: one outline round circles (`belts`), the gearbox's, the fork's own round where its pin stands through the travel, and its columns'. Hull of points
as it was, the kernel rounded an edge of two hundred corners and left 74 of its sides open. A plate is lighter by every hole in it: triangles between ribs, no wider than a rod's fork.

A cover's side is turned in toward the clamp, and goes on down to it where nothing swings. Three columns stand there in whole print, a screw down each from outside into an insert in the clamp, its head on a
ledge at the column's foot. Printed on its outer face, the columns up: its side leaves the bed at 45 degrees, a pane stands on a corner, and a ledge is a cone.
"""
import functools
import math
from typing import Any, NamedTuple

from tools.render import ankle_levered as al, elbow_mount as em, knee_loads as kl, leaves

#: The lid's thickness, its air over the pin's head, mm; past the lever's sweep, rad; its places.
LID_MM, HEAD_MM, SWEEP_PAST, PLACES = kl.THIN, 1.5, 0.05, 25
#: The columns: bearing about the drive, deg, off its axis, mm: clear of what swings and the slit.
COLUMNS = {'ankle': ((30.0, 69.0), (142.0, 53.0), (187.0, 53.0)), 'ankle_roll': ((134.0, 53.0), (160.0, 53.0), (187.0, 53.0))}
#: The first of them from which the lid's side goes down to the clamp, on to the last.
SKIRT = {'ankle': 1, 'ankle_roll': 0}
#: A column's radius, and how much wider round it the lid is, mm.
COLUMN_MM, LAP_MM = 5.5, 2.3
#: The side: its flat of 45 degrees off the bed, its round, and its flange's wall, mm.
FLAT_MM, TURN_MM, THICK_MM = 1.2, 7.0, 3.4
#: How deep the flange goes, and over the rod, and how far short of the clamp its skirt ends, mm.
DEEP_MM, OVER_MM, SHORT_MM = 9.4, 4.9, 1.0
#: The outline's air past the lever's fork, how far the skirt runs out along it, past all of it, mm.
AIR_MM, GUSSET_MM, FAR_MM = 1.2, 12.0, 200.0
#: What stands round a pane in the side, and half the least one worth it, mm.
ROUND_MM, LEAST_MM = 4.0, 6.0
#: The screw (`materials.toml`: `pinch`), what its head stands on at a column's foot, its play, mm.
SCREW, LEDGE_MM, PLAY_MM = 'M3', 4.5, 0.6
#: The lid's triangles: a side, a rib, a corner's round, the edge, mm; the least, mm2; rows of ribs.
SIDE_MM, RIB_MM, CORNER_MM, EDGE_MM, LEAST_MM2, ROWS = 26.0, 3.6, 2.4, 6.0, 40.0, 7
#: What is off the side's end, and the rounds where columns and side stand on the lid, mm.
RIM_MM, SOFT_MM = 0.8, (2.0, 1.2, 0.6)


class Sizes(NamedTuple):
    """mm: the outline's circles, the lid's two faces, the drive's axis, the columns, the clamp's face."""
    circles: tuple[tuple[float, float, float], ...]
    lid: tuple[float, float]
    hub: tuple[float, float]
    columns: tuple[tuple[float, float], ...]
    skirt: int
    foot: float


def _laid(kind) -> Sizes:
    """The `Sizes` of an ankle drive's `kind`."""
    import numpy as np
    from machine.body import drives, linkage, skeleton
    from tools.render import knee_clamped as kc
    _seg, hub, pin, _bend, _ball = skeleton.rod('left_', kind)
    faces, way, rim = al.lever(kind)[1], math.copysign(1.0, pin[0]), al.levered(kind).ears.outside
    spring = max(v[1] for v in leaves.stops().values()) / linkage.RODS[kind][0][2]
    turns = [leaves.ends(kind, pitch, roll)[3] + s * spring for pitch in drives.TRAVEL['ankle'] for roll in drives.TRAVEL['ankle_roll'] for s in (1.0, -1.0)]
    (y, z), at, far = (1e3 * hub[1], 1e3 * hub[2]), math.atan2(pin[2] - hub[2], pin[1] - hub[1]), 1e3 * math.dist(pin[1:], hub[1:])
    about = lambda off, t: (y + off * math.cos(t), z + off * math.sin(t))
    fork = [(*about(far, at - t), 1e3 * leaves.FORK_R + AIR_MM + LID_MM) for t in np.linspace(min(turns) - SWEEP_PAST, max(turns) + SWEEP_PAST, PLACES)]
    columns = [about(off, math.radians(t)) for t, off in COLUMNS[kind]]
    face = 1e3 * (abs(faces[1]) + leaves.PLAY_M + leaves.CHEEK_M) + HEAD_MM + LID_MM              # over the pin's head
    lay = kc.laid()
    foot = 1e3 * (lay['bed'][1] if way > 0.0 else lay['bed'][2] - kc.COLLAR_M)                   # the multi-clamp's face beside its own drive, or the calf's collar's flange's
    even: Any = lambda v: tuple(map(even, v)) if isinstance(v, (tuple, list)) else v if isinstance(v, int) else round(float(v), 6)
    return Sizes._make(even(([(y, z, rim + 2.0 * LID_MM), *fork, *((*spot, COLUMN_MM + LAP_MM) for spot in columns)], (way * face, way * (face + LID_MM)), (y, z), columns, SKIRT[kind], foot)))


def _triangles(at) -> list[Any]:
    """[CadQuery solids]: the lid's windows: what three rows of ribs leave within its edge."""
    import cadquery as cq
    from tools.render import belts, trussed
    (y, z), x0, high = at.hub, min(at.lid) - 1.0, SIDE_MM * math.sqrt(0.75)
    room, far = belts.stood([(*spot, r - EDGE_MM) for *spot, r in belts.outermost(at.circles)], x0, x0 + 1.0), ROWS * high
    strips = []
    for lean in (0.0, math.pi / 3.0, 2.0 * math.pi / 3.0):
        spot = lambda along, aside, c=math.cos(lean), s=math.sin(lean): cq.Vector(x0 - 1.0, y + along * c - aside * s, z + along * s + aside * c)
        for row in range(-ROWS, ROWS + 1):
            wire = cq.Wire.makePolygon([spot(u, row * high + side * 0.5 * RIB_MM) for u, side in ((-far, -1.0), (far, -1.0), (far, 1.0), (-far, 1.0))], close=True)
            strips.append(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(3.0, 0.0, 0.0)))
    pads = [cq.Solid.makeCylinder(COLUMN_MM + EDGE_MM, 3.0, cq.Vector(x0 - 1.0, *spot), cq.Vector(1.0, 0.0, 0.0)) for spot in at.columns]
    faces = [min(piece.Faces(), key=lambda one: abs(one.Center().x - x0)) for piece in room.cut(*strips, *pads).Solids()]
    return [cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(LID_MM + 2.0, 0.0, 0.0)) for face in faces for wire in trussed.eased(face.outerWire(), 0.0, LEAST_MM2)]


def _level(at, deep):
    """x mm of what lies `deep` mm under a cover's outer face."""
    return at.lid[1] + math.copysign(deep, at.foot - at.lid[1])


def _dish(at, within, deep, end, flat, turn) -> Any:
    """The CadQuery solid `within` mm inside the outline, `deep` to `end` mm down, its rim turned in."""
    from tools.render import belts, rims
    size = flat + turn * (1.0 - math.sqrt(0.5))          # known(how far in a round goes that touches a wall and a flat of 45 degrees)
    body = belts.stood([(*spot, r - within) for *spot, r in belts.outermost(at.circles)], _level(at, deep), _level(at, end))
    body, level = rims.off(body, (1.0, 0.0, 0.0), (_level(at, deep),), size), _level(at, deep + size)
    return body.fillet(turn, [edge for edge in body.Edges() if all(abs(edge.positionAt(t).x - level) < rims.SAME_MM for t in (0.0, 0.5, 1.0))])


def _beside(at, spot, aside):
    """((y, z), (y, z)) mm: a line out from the drive, `aside` mm on round it from `spot`."""
    (y, z), far = at.hub, math.dist(spot, at.hub)
    out = (spot[0] - y) / far, (spot[1] - z) / far
    return tuple((spot[0] - aside * out[1] + on * out[0], spot[1] + aside * out[0] + on * out[1]) for on in (-0.5 * far, FAR_MM))


def _sector(at, levels) -> Any:
    """The CadQuery solid between two lines out from the drive, at two `levels` (mm deep, one, other)."""
    import cadquery as cq

    def ring(deep, one, other):
        middle = [0.5 * (a + b) for a, b in zip(one[1], other[1])]
        far = FAR_MM / max(math.dist(middle, at.hub), 1.0)
        way = math.copysign(far, (one[1][0] - at.hub[0]) * (other[1][1] - at.hub[1]) - (one[1][1] - at.hub[1]) * (other[1][0] - at.hub[0]))
        past = [h + way * (m - h) for m, h in zip(middle, at.hub)]
        return cq.Wire.makePolygon([cq.Vector(_level(at, deep), *spot) for spot in (*one, past, *other[::-1])], close=True)
    return cq.Solid.makeLoft([ring(*row) for row in levels], True)


def _sided(at, deep, thick) -> tuple[Any, Any]:
    """(the CadQuery solid of the lid and a side `deep` and `thick` mm, that of all within its outer face)."""
    from tools.render import rims
    thin = FLAT_MM + math.sqrt(0.5) * thick - LID_MM     # known(the inner flat of a bent wall as thick as its side)
    whole = _dish(at, 0.0, 0.0, deep, FLAT_MM, TURN_MM)
    shell = whole.cut(_dish(at, thick, LID_MM, deep + LID_MM, thin, TURN_MM - thick)).Solids()[0]
    return rims.off(shell, (1.0, 0.0, 0.0), (_level(at, deep),), RIM_MM), whole


def _shell(at) -> list[Any]:
    """[CadQuery solids]: the lid and its flange, its skirt down to the clamp, the columns' necks."""
    end, first, last, swung = abs(at.foot - at.lid[1]), at.columns[at.skirt], at.columns[-1], at.circles[1]
    (lid, _), (deep, whole), close = _sided(at, DEEP_MM, THICK_MM), _sided(at, end - SHORT_MM, LID_MM), _beside(at, last, COLUMN_MM)
    under = _sector(at, [(low, close, _beside(at, swung[:2], swung[2] + low - OVER_MM)) for low in (OVER_MM, DEEP_MM + LID_MM)])
    skirt = _sector(at, [(low, _beside(at, first, -COLUMN_MM - more), close) for low, more in ((DEEP_MM - 1.5 * RIM_MM, GUSSET_MM), (end, 2.0 * RIM_MM))])
    return [lid.cut(under), deep.intersect(skirt), *(_necked(at, k, whole) for k in range(len(at.columns)))]


def _necked(at, k, whole) -> Any:
    """The CadQuery solid from a column's middle out into the side beside it, within the `whole` cover."""
    import cadquery as cq
    spot, end, x0 = at.columns[k], abs(at.foot - at.lid[1]), _level(at, 0.5 * LID_MM)
    far, reach, wide = math.dist(spot, at.hub), COLUMN_MM + LAP_MM - 0.5 * LID_MM, COLUMN_MM - RIM_MM    # its sides cut the column's round
    out = (spot[0] - at.hub[0]) / far, (spot[1] - at.hub[1]) / far
    ring = [cq.Vector(x0, spot[0] + u * out[0] - v * out[1], spot[1] + u * out[1] + v * out[0]) for u, v in ((0.0, -wide), (reach, -wide), (reach, wide), (0.0, wide))]
    long = (end - SHORT_MM if k >= at.skirt else DEEP_MM) - 1.5 * RIM_MM - 0.5 * LID_MM              # clear of the edge off that side's end
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(ring, close=True)), cq.Vector(math.copysign(long, at.foot - at.lid[1]), 0.0, 0.0)).intersect(whole).Solids()[0]


def _panes(at) -> list[Any]:
    """[CadQuery solids]: what the skirt's panes are cut by, each on a corner, one a bay with room for it."""
    import cadquery as cq
    (y, z), out = at.hub, []
    low, high = sorted((_level(at, DEEP_MM), at.foot))
    tall = 0.5 * (high - low) - ROUND_MM
    for one, other in zip(at.columns[at.skirt:], at.columns[at.skirt + 1:]):
        first, last = (math.atan2(spot[1] - z, spot[0] - y) % (2.0 * math.pi) for spot in (one, other))
        t, wide = 0.5 * (first + last), min(0.5 * math.dist(one, other) - COLUMN_MM - ROUND_MM, tall)
        if wide < LEAST_MM:
            continue
        way, aside = cq.Vector(0.0, math.cos(t), math.sin(t)), cq.Vector(0.0, -math.sin(t), math.cos(t))
        middle = cq.Vector(0.5 * (low + high), y, z) + way * (0.5 * math.dist(one, at.hub))
        face: Any = cq.Face.makeFromWires(cq.Wire.makePolygon([middle + cq.Vector(u, 0.0, 0.0) + aside * v for u, v in ((-tall, 0.0), (0.0, -wide), (tall, 0.0), (0.0, wide))], close=True))
        out.append(cq.Solid.extrudeLinear(face.fillet2D(CORNER_MM, face.Vertices()), way * FAR_MM))
    return out


def _solid(at) -> Any:
    """One cover's CadQuery solid, mm: all made one, its corners rounded, then windows and screws' ways."""
    import cadquery as cq
    import numpy as np
    from machine.body import mechatronics
    from tools.render import blunted, softened
    way, up = math.copysign(1.0, at.foot - at.lid[0]), np.array((math.copysign(1.0, at.foot - at.lid[0]), 0.0, 0.0))
    posts = [cq.Solid.makeCylinder(COLUMN_MM, abs(at.foot - at.lid[1]) - 0.5 * LID_MM, cq.Vector(_level(at, 0.5 * LID_MM), *spot), cq.Vector(way, 0.0, 0.0)) for spot in at.columns]
    body = blunted.worked(softened.fused([*_shell(at), *posts]), 'hollow', up, None, SOFT_MM)
    rod = lambda spot, r, x0, x1: cq.Solid.makeCylinder(r, abs(x1 - x0), cq.Vector(x0, *spot), cq.Vector(math.copysign(1.0, x1 - x0), 0.0, 0.0))
    head = 0.5 * (mechatronics.materials()['pinch'][SCREW][0] + PLAY_MM)
    hole, ledge = 0.5 * (mechatronics.materials()['fasteners'][SCREW][0] + kl.SAG), at.foot - way * LEDGE_MM
    cuts = [tool for spot in at.columns for tool in (
        rod(spot, head, at.lid[1] - way, ledge), rod(spot, hole, ledge - way, at.foot + way),
        cq.Solid.makeCone(head, hole, head - hole, cq.Vector(ledge, *spot), cq.Vector(way, 0.0, 0.0)))]
    return body.cut(*_triangles(at), *_panes(at), *cuts).Solids()[0]


def stands(kind):
    """([(y, z)] m, x m, +1 or -1): a cover's screws in its clamp, that one's face, the cover's way off."""
    at = _laid(kind)
    return [(1e-3 * y, 1e-3 * z) for y, z in at.columns], 1e-3 * at.foot, math.copysign(1.0, at.lid[0] - at.foot)


@functools.lru_cache(maxsize=8)
def _drawn(robot):
    """`covers` of the build `robot`, kept."""
    import inspect
    from tools.render import belts, blunted, primitives, rims, trussed
    del robot
    source, out = ''.join(inspect.getsource(part) for part in (_level, _dish, _beside, _sector, _sided, _shell, _necked, _panes, _triangles, _solid, belts, rims, blunted)) + trussed.drawn_by(), []
    told = repr((COLUMN_MM, LAP_MM, FLAT_MM, TURN_MM, THICK_MM, DEEP_MM, OVER_MM, SHORT_MM, GUSSET_MM, FAR_MM, ROUND_MM, LEAST_MM, SCREW, LEDGE_MM, PLAY_MM, SIDE_MM, RIB_MM, CORNER_MM, EDGE_MM, LEAST_MM2, ROWS, RIM_MM, SOFT_MM, kl.SAG))
    for kind in leaves.KINDS:
        at = _laid(kind)
        out += [(tri, em.FRAME) for tri in primitives.kept('ankle cover', lambda at=at: _solid(at), repr(at), source, told)]
    return tuple(out)


def covers():
    """[(tri, colour)]: each ankle drive's printed cover, over all its lever sweeps (`leaves.ends`)."""
    from machine.body import mechatronics
    return list(_drawn(mechatronics.ROBOT))
