"""An ankle rod's head as one CAD solid: a fork on its lever, a neck round that one's ring, a joint.

    tris = necked.drawn()                        # (n, 3, 3) m, along the rod's own ways at rest: back from its line, up it, out
    tris = necked.block()                        # the cartridge's upper block, that the head's two lower cheeks stand astride
    times = necked.held()                        # what the head may bear over what it bears, a check each

With the toes down a lever's pin comes up beside its drive and its rod in over the ring that clamps the lever there: the rod's line passes 36 mm off the drive's axis, and the ring is 34 in its bore. Straight down that
line the head's neck stood in the ring from 30 degrees on. Here its front is a round about the drive's axis as the rod comes nearest it, AIR_M off the ring; its back is level, for it is printed lying on that, and runs in at 45
degrees at its low end: all else stands straight up from there, and nothing hangs. What is pulled at its two ends is bent by all of that pull times how far it stands off the line between them.

The drive's band passes a millimetre beside its inner face as the toes come up, as far back as STEP_MM and no further: behind that the neck is as broad as the joint under it, one wall straight up from that one's inward cheek to
the fork's.

The head sat on the cartridge end to end, glued by a face of 4 cm2 that a rod's pull parted from: nothing told what held it. Now two cheeks go down either side of the block and two steel pins through all three, in the
rod's line; the glue between them, a loose fit (`materials.toml`: `bond`), keeps the pins quiet and what is pushed goes in by the block's top. Ahead of the step the cheek toward the leg's middle runs up into the neck aslant.
"""
import functools
import math
from typing import Any

from tools.render.knee_loads import SAG

#: The air the neck keeps off the lever's ring - a millimetre, as much again as its rod's lean toward the leg's middle takes over its width, and as much as the fork's cheeks, a millimetre off the lever's face, ask to pass
#: over the foot that ring stands on - and off its eye, m; how thick it is at the least back from there, mm.
AIR_M, EYE_AIR_M, THICK_MM = 0.0038, 0.0022, 32.0
#: The joint, mm up the rod from its ball and across it. The block: from where to where up it, and from how far ahead of the rod's line to how far behind - as far ahead as the leaves and no further, for that is how near the
#: shank's tube stands -, and how round its top's corners are. The cheeks: how far ahead they go and how far down beside the leaves, how thick the inward one is, and where, up the rod, it runs in aslant to the neck. Where the
#: front of both is off at 45 degrees up to the rod's line, for what of the knee's link comes by with the toes down.
BLOCK, DEEP, ROUND_MM = (168.0, 189.4), (-8.0, 12.0), 5.7
FRONT, CHEEKS_FROM, INWARD_MM, IN_AT = -9.0, 163.8, 6.0, 210.2
OFF_AT = 189.0
#: How much narrower the block is than its leaves on the side toward the leg's middle, and over how much of its height it goes in, mm: room for a cheek of ten lines there, 4.2 mm thick where it had none.
NARROW_MM, WEDGE_MM = 1.4, 8.0
#: How far back from the rod's line the head is as broad all the way up as the joint, mm: the drive's band comes 13.3 back at the most.
STEP_MM = 15.0
#: The two pins through them: (back from the line, up the rod), mm, and how thick they are, bought (ISO 8734): as thin and as far apart as leaves 4.5 mm of plastic round each hole, for with 2.4 a cheek breaks in the hand.
PINS, PIN_MM = ((-0.4, 173.2), (4.6, 181.9)), 5.0
#: Between where, up the rod, the head's back lies on its bed, mm: past either it runs in at 45 degrees, down to the cheeks' own ends, for a level end there hung; how far past the pin the head ends, and how the fork's end leans,
#: clear of the lever where that is broader than its eye, with the toes down, rad: the cheeks hold the pin 18 mm out from the web between them, and as high as the pin's own round they bore x0.53.
FLAT, OVER_MM, LEAN = (198.0, 256.0), 14.2, math.radians(30.0)
#: The rounds in the hollow corners and along the edges that stand up from the bed, and the chamfer of the others, mm.
SOFT_MM, EDGE_MM = (2.4, 1.6, 0.8), (1.2, 0.8, 0.5)
#: The round in the corner the neck stands in on its step, mm.
STEP_ROUND_MM = 5.0
#: The round where the inner face slopes in to the neck, where that bears most; the one in the slot's corners, as wide as the chamfer of the lever's eye lets by; and the chamfer of the fork's own edges: of 3 mm a
#: wider one leaves none, mm.
ASLANT_MM, FLOOR_MM, FORK_EDGE_MM = 14.0, 3.3, (0.6, 0.4)
#: The chamfer where the slot's floor comes out on the neck's front: the lever's arm passes that by a fifth of a millimetre else, mm.
LIP_MM = (2.4, 1.8, 1.2)
#: How far under the pin that edge lies at the least, a share of the eye.
LIP_UNDER = 0.9
#: How the web behind the lever's eye leans back over it, and how its top slopes ahead under that, rad: upright and level the arm came into either with the toes up and down.
WEB_LEAN, FLOOR_LEAN = math.radians(12.0), math.radians(52.0)
#: The rounds by which the fork's outward cheek, past the lever's ring, and its inward one, where nothing of the lever is, go down ahead of the neck, mm: a slope onto it instead left a corner there that bore x0.6.
FINS_MM = (43.0, 36.0)
#: What is off the mouths of its holes, mm.
LEADS_MM = (0.6, 0.4)
#: How far what is cut goes on past, mm.
PAST_MM = 60.0


@functools.lru_cache(maxsize=None)
def passed():
    """(how far up the rod from its ball, how far back from its line) m: a drive's axis as the rod comes nearest it through the ankle's travel, ahead of it below nought: with the toes up it passes over its pin's end."""
    import numpy as np
    from machine.body import drives, skeleton
    from tools.render import leaves
    near = []
    for kind in leaves.KINDS:
        for pitch in drives.TRAVEL['ankle']:
            for roll in drives.TRAVEL['ankle_roll']:
                at, (back, along, side), span = leaves.frame(kind, pitch, roll)
                off = np.array(skeleton.rod('left_', kind)[1]) - at
                off[0] -= float(off @ side) / side[0]                              # the place on that axis the rod passes
                near += [(float(off @ along), float(off @ back))] if float(off @ along) < span else []
    return max(near, key=lambda row: row[1])


def round_():
    """How far off that axis the neck's front runs, m."""
    from tools.render import ankle_levered as al
    return al.lap() + AIR_M


def _eye():
    """How far off the pin the web behind the lever's eye stands, mm."""
    from tools.render import ankle_levered as al, leaves
    return 1e3 * (leaves.BALL_M + al.BOSS_PAST_M + EYE_AIR_M)


@functools.lru_cache(maxsize=None)
def planes():
    """[how far out of the rod's line at its ball, how much further a millimetre up it]: the head's four planes square to the pin, the fork's outer and inner faces and the two its slot is between, mm at rest."""
    from tools.render import ankle_levered as al, leaves
    kind = leaves.KINDS[0]
    at, axes, _span = leaves.frame(kind)
    inner, outer = al.lever(kind)[1]
    along, out = float(axes[1][0]), float(axes[2][0])
    told = (outer + leaves.PLAY_M + leaves.CHEEK_M, outer + leaves.PLAY_M + leaves.CHEEK_M - leaves.NECK_W, outer + leaves.PLAY_M, inner - leaves.PLAY_M)
    return [(1e3 * (x - float(at[0])) / out, -along / out) for x in told]


def _pin():
    """How far up the rod its lever's pin stands, mm."""
    from tools.render import leaves
    return 1e3 * leaves.frame(leaves.KINDS[0])[2]


def _back():
    """How far back from the rod's line the head's flat back is, mm: the neck THICK_MM at its thinnest."""
    return 1e3 * (passed()[1] + round_()) + THICK_MM


def _spot(u, x, h=0.0) -> Any:
    """A place as the solids are drawn: back from the rod's line, up it, out across it, mm."""
    import cadquery as cq
    return cq.Vector(h, u, x)


def _stood(corners, h0, h1, soft=()) -> Any:
    """The CadQuery solid of an outline `corners` [(up the rod, out across it)] mm from `h0` to `h1` back from its line, those of them told in `soft` [(its number, r)] round."""
    import cadquery as cq
    face: Any = cq.Face.makeFromWires(cq.Wire.makePolygon([_spot(u, x, h0) for u, x in corners], close=True))
    for k, r in soft:
        u, x = corners[k]
        face = face.fillet2D(r, [v for v in face.Vertices() if (cq.Vector(*v.toTuple()) - _spot(u, x, h0)).Length < 1e-6])
    return cq.Solid.extrudeLinear(face, cq.Vector(h1 - h0, 0.0, 0.0))


def _aside(corners, lean=0.0) -> Any:
    """The CadQuery solid of an outline `corners` [(back from the line, up the rod)] mm all across the rod, a corner after three numbers' place the end of a true arc by way of the two before: along what is square to a plane that
    leans `lean` mm out of the rod's line for each up it."""
    import cadquery as cq
    at, edges = lambda row: _spot(row[1] + PAST_MM * lean, -PAST_MM, row[0]), []
    for one, other in zip(corners, [*corners[1:], corners[0]]):
        start, end = at(one[-2:]), at(other[-2:])
        edges.append(cq.Edge.makeThreePointArc(start, at(other[:2]), end) if len(other) > 2 else cq.Edge.makeLine(start, end))
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.assembleEdges(edges)), cq.Vector(0.0, -2.0 * PAST_MM * lean, 2.0 * PAST_MM))


def _drum(h, u, r, lean=0.0) -> Any:
    """The CadQuery solid of a round `r` across the rod about (`h` back, `u` up), its axis square to what leans `lean` mm out of the rod's line for each up it."""
    import cadquery as cq
    return cq.Solid.makeCylinder(r, 2.0 * PAST_MM * math.hypot(1.0, lean), _spot(u + PAST_MM * lean, -PAST_MM, h), cq.Vector(0.0, -lean, 1.0))


def _seat(loose):
    """[(up the rod, out across it)] mm: the block's outline from its foot round, `loose` mm larger all round but there: its two sides, the one toward the leg's middle in by NARROW_MM over its leaves."""
    from tools.render import leaves
    half, (low, high), in_ = 1e3 * leaves.wide() + loose, BLOCK, NARROW_MM
    return [(low, -half), (low + WEDGE_MM, in_ - half), (high + loose, in_ - half), (high + loose, half), (low, half)]


def _block() -> Any:
    """The CadQuery solid of the cartridge's upper block, mm: its two pins' holes across it, its front off where the knee's link comes by, its top's corners round as the seat's are, and its edges off but at its foot, where the
    leaves run into it."""
    from tools.render import blunted
    import numpy as np
    ahead, behind = DEEP
    front = _aside([(ahead - 1.0, OFF_AT + ahead - 1.0), (ahead - 1.0, OFF_AT + PAST_MM), (PAST_MM, OFF_AT + PAST_MM)])
    body = _stood(_seat(0.0), ahead, behind, [(k, ROUND_MM) for k in (2, 3)]).cut(front).Solids()[0]
    body = blunted.worked(body, 'out', np.array((1.0, 0.0, 0.0)), lambda edge: edge.Center().y > BLOCK[0] + 1.0, EDGE_MM[1:])
    return body.cut(*(_drum(*at, 0.5 * PIN_MM + 0.5 * SAG) for at in PINS)).Solids()[0]


def _inner():
    """How far out of the rod's line, toward the leg's middle and so below nought, the joint's inward cheek's face is, mm."""
    return _seat(glue())[1][1] - INWARD_MM


def _front(up):
    """[(up the rod, out across it)] mm: the head's outline as the print lies, to `up` the rod: its inner face straight up from the joint's inward cheek, its outer one along the fork's."""
    (out, more), low = planes()[0], CHEEKS_FROM
    return [(low, _inner()), (up, _inner()), (up, out + more * up), (low, out + more * low)]


def _ahead(up):
    """[(up the rod, out across it)] mm: what of that is not there ahead of the step: beside the neck's own inner face, and the slope the cheek runs into that by."""
    (within, less), inner = planes()[1], _inner()
    meet = (IN_AT + within) / (1.0 - less)               # where a slope of 45 degrees comes to the neck's inner face
    return [(IN_AT + inner - PAST_MM, inner - PAST_MM), (meet, within + less * meet), (up, within + less * up), (up, inner - PAST_MM)]


def _fin(pin, one, other, wide) -> Any:
    """The CadQuery solid of what a cheek of the fork has ahead of the neck, mm, between the planes `one` and `other` (`planes`): as far ahead as the round about its `pin`, and by a round `wide` that leaves the neck where the
    ring's own comes nearest; a cheek bends most at its root, and a hole by its edge breaks out in the hand."""
    from tools.render import leaves
    (within, less), (inner, slope), r, (at, ahead) = one, other, 1e3 * leaves.FORK_R, (1e3 * v for v in passed())
    middle = ahead + 1e3 * round_() - wide
    way = math.acos((-r - middle) / wide)              # how far round that the cheek's front leaves it
    sheet = _stood([(at, within + less * at), (pin, within + less * pin), (pin, inner + slope * pin), (at, inner + slope * at)], -PAST_MM, PAST_MM)
    on = lambda a: (middle + wide * math.cos(a), at + wide * math.sin(a))
    return sheet.intersect(_aside([(-r, pin), on(way), (*on(0.5 * way), *on(0.0)), (STEP_MM, at), (STEP_MM, pin)], less)).Solids()[0]


def _beside(up) -> Any:
    """The CadQuery solid of that, mm, its edge where the step is round by STEP_ROUND_MM: cut by a sharp one the kernel closed no round in the corner that was left."""
    tool = _stood(_ahead(up), -PAST_MM, STEP_MM, [(1, ASLANT_MM)])
    far = _inner() - PAST_MM + 1.0
    return tool.fillet(STEP_ROUND_MM, [edge for edge in tool.Edges() if abs(edge.BoundingBox().xmin - STEP_MM) < 1e-3 and edge.BoundingBox().zmax > far and edge.BoundingBox().ymin < up - 1.0])


def glue():
    """The gap the glue fills, mm (`materials.toml`: `bond`)."""
    from tools.render import knee_loads as kl
    return kl.BOND


def _side(pin):
    """[(back from the line, up the rod)] mm, as `_aside` takes them: the head from the side: its cheeks' front at the block, a slope of 45 degrees, from that by one round onto the top of the ring's and on by that one's own to the
    fork's about the `pin`, that one's end, the flat back and a slope at either end of it. Between the block and the ring the slope alone came in where the ring's round asked it out again: a step across the side that bears most."""
    from tools.render import leaves
    r, back, (at, ahead), ring, half = 1e3 * leaves.FORK_R, _back(), (1e3 * v for v in passed()), 1e3 * round_(), math.sqrt(0.5)
    top = ahead + ring
    wide = (at - OFF_AT - top) / (math.sqrt(2.0) - 1.0)                     # known(a round that touches a line at 45 degrees and a level one)
    start, tip = (top - wide + wide * half, at - wide * half), at + math.sqrt(ring ** 2 - (r + ahead) ** 2)
    on = lambda middle, radius, a, b: (middle + radius * math.sin(0.5 * (a + b)), at + radius * math.cos(0.5 * (a + b)))
    lower = on(top - wide, wide, 0.5 * math.pi, 0.75 * math.pi)
    upper = on(ahead, ring, 0.5 * math.pi, math.acos((tip - at) / ring))
    about, end = (lambda way: (-r * math.cos(way), pin + r * math.sin(way))), pin + OVER_MM
    lean = 0.5 * math.pi - LEAN                                              # how far round the pin's round the line at LEAN leaves it
    meet = (back + FLAT[1] - pin - r / math.cos(LEAN)) / (1.0 + math.tan(LEAN))                      # where that line comes to the back's upper slope
    ends = [((OVER_MM * math.cos(LEAN) - r) / math.sin(LEAN), end), (back - (end - FLAT[1]), end)]
    ends = ends if ends[0][0] < ends[1][0] else [(meet, back + FLAT[1] - meet)]
    return [(FRONT, CHEEKS_FROM), (FRONT, OFF_AT + FRONT), start, (*lower, top, at), (*upper, -r, tip), (-r, pin), (*about(0.5 * lean), *about(lean)), *ends,
            (back, FLAT[1]), (back, FLAT[0]), (back - (FLAT[0] - CHEEKS_FROM), CHEEKS_FROM)]


def _slot(pin) -> Any:
    """The CadQuery solid the lever's eye turns in, mm: between the fork's cheeks, the web behind it a round about the `pin`, its edges round where the head's corners are to be."""
    import numpy as np
    (outer, more), (inner, less) = planes()[2:]
    eye, low, high = _eye(), pin - PAST_MM, pin + PAST_MM
    on = lambda way: (eye * math.sin(way), pin - eye * math.cos(way))
    lean, (end, from_), (start, under) = 0.5 * math.pi - WEB_LEAN, on(0.5 * math.pi - WEB_LEAN), on(FLOOR_LEAN)
    between = _stood([(low, inner + less * low), (high, inner + less * high), (high, outer + more * high), (low, outer + more * low)], -2.0 * PAST_MM, 2.0 * PAST_MM)
    tool = between.intersect(_aside([(-PAST_MM, under - (start + PAST_MM) * math.tan(FLOOR_LEAN)), (start, under), (*on(0.5 * (FLOOR_LEAN + lean)), end, from_), (end + (high - from_) * math.tan(WEB_LEAN), high), (-PAST_MM, high)], more)).Solids()[0]
    along = np.array((0.0, -more, 1.0)) / math.hypot(more, 1.0)              # the pin's own way
    flat = lambda edge: abs(float(np.array(edge.tangentAt(0.5).toTuple()) @ along)) < 0.5 and edge.Center().x > 1.0 - PAST_MM and edge.Center().y < high - 1.0 - abs(more) * PAST_MM
    return tool.fillet(FLOOR_MM, [edge for edge in tool.Edges() if flat(edge)])


def _softened(body, steps) -> Any:
    """`body` with the corners and edges the last cut left taken off, `steps` [(which kind, what edges of it, sizes mm)] one after another (`blunted.worked`): the kernel takes them while little else ends on them, and no edge of a
    chamfer is sharp again."""
    import numpy as np
    from tools.render import blunted
    for kind, only, sizes in steps:
        body = blunted.worked(body, kind, np.array((-1.0, 0.0, 0.0)), only, sizes)
    return body


def _solid() -> Any:
    """The head's one CadQuery solid, mm: what is in both its outlines, less what is beside the neck ahead of its step, the lever's slot, the block's seat and its pins' holes. Each cut's own edges are off before the next: all at the
    end the kernel left half a metre of them."""
    from tools.render import leaves
    pin, top, eye, soft = _pin(), _pin() + PAST_MM, _eye(), SOFT_MM
    outward, inward = (_fin(pin, planes()[k], planes()[k + 2], wide) for k, wide in enumerate(FINS_MM))
    body = _stood(_front(top), -PAST_MM, PAST_MM).intersect(_aside(_side(pin), planes()[0][1])).fuse(outward).clean().Solids()[0]
    body = _softened(body, [('upright', None, soft), ('out', None, EDGE_MM)])
    fork = lambda edge: edge.BoundingBox().ymax > pin - eye and edge.Center().x < eye
    body = body.cut(_beside(top)).fuse(inward).clean().Solids()[0]
    body = _softened(body, [('hollow', None, soft), ('upright', None, soft), ('out', fork, FORK_EDGE_MM), ('out', None, EDGE_MM)])
    # half a round from cheek to cheek over the block left the thin one 15 mm of free leg, and that bore x0.6
    row = _seat(glue())
    seat = [(CHEEKS_FROM - 1.0, row[0][1]), *row, (CHEEKS_FROM - 1.0, row[-1][1])]
    body = body.cut(_stood(seat, -PAST_MM, PAST_MM, [(k, ROUND_MM + glue()) for k in (3, 4)])).Solids()[0]
    body = _softened(body, [('upright', None, soft), ('out', None, EDGE_MM)])
    body = body.cut(_slot(pin)).Solids()[0]
    lip = lambda edge: abs(math.hypot(edge.Center().x, edge.Center().y - pin) - eye) < 2.5 and edge.Center().y < pin - LIP_UNDER * eye and edge.Length() > FLOOR_MM
    body = _softened(body, [('hollow', None, soft), ('out', lip, LIP_MM), ('out', None, FORK_EDGE_MM)])
    holes = [(*spot, 0.5 * (PIN_MM + SAG), 0.0) for spot in PINS] + [(0.0, pin, 1e3 * leaves.BUSH_R + glue(), planes()[0][1])]
    body = body.cut(*(_drum(*hole) for hole in holes)).Solids()[0]
    mouths = lambda edge: any(math.hypot(edge.Center().x - h, edge.Center().y - u) < r and edge.Length() < 7.0 * r for h, u, r, _lean in holes)
    return _softened(body, [('out', mouths, LEADS_MM), ('upright', mouths, LEADS_MM)])


def _told_by():
    """What the solids are drawn by besides their sources."""
    return repr([passed(), round_(), _eye(), planes(), _pin(), glue(), AIR_M, THICK_MM, BLOCK, DEEP, FRONT, OFF_AT, ROUND_MM, NARROW_MM, WEDGE_MM, CHEEKS_FROM, INWARD_MM, IN_AT, STEP_MM, FINS_MM, WEB_LEAN, FLOOR_LEAN, PINS, PIN_MM, FLAT, OVER_MM, LEAN, LEADS_MM, SOFT_MM, STEP_ROUND_MM, ASLANT_MM, FLOOR_MM, LIP_MM,
                 FORK_EDGE_MM, EDGE_MM])


def drawn():
    """(n, 3, 3) m: the head, its places told back from the rod's line, up it from its ball and out across it."""
    import inspect
    from tools.render import blunted, primitives
    source = ''.join(inspect.getsource(part) for part in (_stood, _aside, _drum, _seat, _inner, _front, _ahead, _beside, _fin, _side, _slot, _softened, _solid, blunted))
    return primitives.kept('rod head', _solid, _told_by(), source)


def block():
    """(n, 3, 3) m: the cartridge's upper block, told as the head is."""
    import inspect
    from tools.render import blunted, primitives
    return primitives.kept('rod block', _block, _told_by(), ''.join(inspect.getsource(part) for part in (_stood, _aside, _drum, _seat, _block, blunted)))


def pins():
    """[((3,) from, (3,) to)] m, told as the head is: the joint's two steel pins, flush with its cheeks."""
    out, more = planes()[0]
    return [(tuple(1e-3 * v for v in (h, u, _inner())), tuple(1e-3 * v for v in (h, u, out + more * u))) for h, u in PINS]


def _section():
    """(its area mm2, its middle back from the rod's line and out of it mm, its second moments about the two mm4) of the neck where it is thinnest, across the ring's middle: its front part as wide as the fork, and the broad one
    behind the step."""
    (out, more), (within, less) = planes()[:2]
    at, ahead = (1e3 * v for v in passed())
    face, parts = out + more * at, []
    for (h0, h1), x0 in (((ahead + 1e3 * round_(), STEP_MM), within + less * at), ((STEP_MM, _back()), _inner())):
        parts.append(((h1 - h0) * (face - x0), 0.5 * (h0 + h1), 0.5 * (x0 + face), h1 - h0, face - x0))
    area = sum(row[0] for row in parts)
    h, x = (sum(row[0] * row[k] for row in parts) / area for k in (1, 2))
    about = [sum(row[0] * (row[k + 2] ** 2 / 12.0 + (row[k] - middle) ** 2) for row in parts) for k, middle in ((1, h), (2, x))]
    return area, h, x, about


def held():
    """{check: what a part of the head may bear over what it bears}, the most a rod is asked on each (`leaves.worst`): the neck across the ring's middle, pulled and bent by how far its middle stands off the rod's line; the
    inward cheek beside the upper pin, by half that pull; that cheek and the block on the joint's two pins."""
    from tools.render import leaves
    load, allow, (at, ahead) = leaves.worst(), 1e-6 * leaves.sizes()['allow'], (1e3 * v for v in passed())
    front, (area, h, x, (back, aside)), (out, more) = ahead + 1e3 * round_(), _section(), planes()[0]
    # known(a curved bar's bending at its inner side, thick over three times its middle's round more than a straight one's: Roark's curved beams)
    bow = 1.0 + THICK_MM / (3.0 * (1e3 * round_() + 0.5 * THICK_MM))
    neck = load / area + bow * load * h * (h - front) / back + load * abs(x) * (out + more * at - x) / aside
    upper = max(PINS, key=lambda spot: spot[1])[1]
    deep = _back() - (FLAT[0] - upper) - FRONT - PIN_MM                      # the cheek from its front to the back's slope, less the pin's hole
    each = load / len(PINS)
    return {'neck': allow / neck, 'inward cheek': allow * deep * INWARD_MM / (0.5 * load), 'cheek on its pins': allow * PIN_MM * INWARD_MM / (0.5 * each), 'block on its pins': allow * PIN_MM * 2.0 * 1e3 * leaves.wide() / each}
