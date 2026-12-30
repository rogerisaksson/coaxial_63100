"""The 700 class helicopter's tail's housing: a cowl clamped on the boom's end, a lid screwed on it.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}: cowl, lid, the metal in them
    laid(solid)              # what is made on the boom's own line, the shaft at nought, put where it stands
    screwed(solid)           # the lid's screws' holes through what it holds outside it, the fin

The clamp is the crafts' own: a socket round the tube, split under, two ears drawn together by two screws in brass inserts, a pin through its side into
the tube. The cowl is printed stood on that socket, the boom's way up, and asks for no support: it narrows from the tube to the belt's drop, its far end
is a point, the tower to the rotor and the crank's lugs grow out at 45 degrees, a bearing's seat has a drop's roof. The lid lies on its inside.
"""
import math

from machine.aircraft.heli_form import form, linkage
from tools.render import cad_shapes as hs, fasteners

#: Half the housing's breadth round the belt, its shells' thickness, how far off the shaft its drop's round is and the root's in the socket, where that is.
HALF, SKIN, WHEEL, ROOT, ROOT_AT = 8.4, 2.6, 17.0, 9.0, 48.0
#: The socket on the tube: its length, its wall; the step the tube's end stands on; where the fairing from it ends, how high it is there.
SOCKET, WALL, STEP, FAIRED, FAIRED_UP = 32.0, 3.4, 1.5, 12.0, 16.0
#: The clamp's screws off the socket's open end, mm.
DRAWN = (7.5, 23.0)
#: The tower to the rotor: from and to across, clear of the pitch's collar at its nearest; its foot's radius and its top's; the lid's foot over the housing's
#: side and its two radii.
TOWER, TOWER_R, FOOT, FOOT_R = (-7.4, -21.4), (12.5, 9.6), 5.4, (8.8, 8.6)
#: The shaft's room; its two bearings: their radius, their bore's and their breadth.
SHAFT_ROOM, BEARING = 0.3, (6.5, 3.0, 5.0)
#: The crank's lugs: how far either way of the shaft's height from and to, round its pin, how far in they are rooted.
LUGS, LUG_ROUND, LUG_ROOT = (6.0, 10.5), 5.5, 14.0
#: The lid's screws (up, ahead of the shaft), those that hold the fin outside it as well and the one that does not, and the posts' radius they go in.
FINNED, BARE, POST = ((0.0, -13.0), (12.4, 3.0), (-12.4, 3.0)), (0.0, 13.2), 3.5
SCREWS = (*FINNED, BARE)
#: How far off upright, as it prints, the drop's two sides lean in to its point, rad.
POINT = math.radians(43.0)
#: The pin through the socket into the tube: its radius; the crank's pin's.
PIN_R, CRANK_PIN = 1.5, 2.0
#: How far out of a bearing's seat its roof's point goes; how far within the housing's side its fairing is; the room of what is clamped or pressed; the fin's round the lid's foot, mm.
BLUNT, FAIRED_IN, TIGHT, FIN_ROOM = 1.6, 0.4, 0.05, 0.3


def _tube():
    """How far ahead of the shaft the boom's tube ends, mm."""
    return hs.mm(form.BOOM.end - form.TAIL.z)


def laid(solid):
    """What is made on the boom's line about the shaft, turned as the boom rises and put at the tail."""
    return solid.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), math.degrees(math.atan(form.BOOM.slope))).translate((0.0, *hs.mm(form.TAIL[1:])))


def _drop(half, within=0.0):
    """The drop the belt runs in, `half` either way across, `within` mm inside it: round the pulley, a point behind it at 45 degrees, its sides on
    into the socket."""
    r, root = WHEEL - within, ROOT - within
    lean = math.asin((r - root) / ROOT_AT)
    side = [(r * math.cos(lean), r * math.sin(lean)), (root * math.cos(lean), ROOT_AT + root * math.sin(lean))]
    behind = -r * math.sin(POINT), r * math.cos(POINT)
    line = [(ROOT_AT + root, 0.0)] + [(z, -y) for y, z in side[::-1]] + [(behind[0], -behind[1]), (-r / math.sin(POINT), 0.0), behind] + [(z, y) for y, z in side]
    return hs.slab([line], -half, half).union(hs.bar((-half, 0.0, 0.0), (half, 0.0, 0.0), r))


def _fairing(r, up, half):
    """What leads from the round tube into the drop: a circle `r` round lofted into an oval."""
    import cadquery as cq
    at, way = _tube() + 1.0, cq.Vector(0.0, 0.0, 1.0)
    rings = [cq.Wire.makeCircle(r, cq.Vector(0.0, 0.0, at), way),
             cq.Wire.assembleEdges([cq.Edge.makeEllipse(up, half, pnt=cq.Vector(0.0, 0.0, FAIRED), dir=way, xdir=cq.Vector(0.0, 1.0, 0.0))])]
    return cq.Workplane('XY').add(cq.Solid.makeLoft(rings, True))


def _stood(low, high, radii, back):
    """A cone across from `low` to `high`, and its ramp: the same from `back` nearer the boom, that nothing of it hangs out past 45 degrees."""
    import cadquery as cq
    way = cq.Vector(1.0, 0.0, 0.0)
    rings = [[cq.Wire.makeCircle(r, cq.Vector(x, 0.0, z), way) for x, z, r in ((low, at, radii[0]), (high, 0.0, radii[1]))] for at in (0.0, back)]
    out = [cq.Workplane('XY').add(cq.Solid.makeLoft(pair, True)) for pair in rings]
    return out[0].union(out[1])


def _seat(x0, x1, r):
    """A bearing's seat across from `x0` to `x1`: round, with a drop's blunted point away from the socket, its roof two sides at 45 degrees."""
    side, far = r * math.sqrt(0.5), r + BLUNT
    roof = [(0.0, 0.0), (-side, side), (-far, 2.0 * side - far), (-far, far - 2.0 * side), (-side, -side)]
    return hs.bar((x0, 0.0, 0.0), (x1, 0.0, 0.0), r).union(hs.slab([roof], x0, x1))


def _post(x0, x1, up, ahead):
    """A post for a screw, on its side toward the bed a drop's point: its own ramp."""
    side = POST * math.sqrt(0.5)
    ramp = [(ahead, up), (ahead + side, up + side), (ahead + 2.0 * side, up), (ahead + side, up - side)]
    return hs.bar((x0, up, ahead), (x1, up, ahead), POST).union(hs.slab([ramp], x0, x1))


def _socket_r():
    return hs.mm(form.BOOM.r) + WALL


def _clamp():
    """The crafts' clamp (`fasteners`) on the socket, its ears down."""
    near = _tube()
    return fasteners.Clamp((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0), _socket_r(), (near + 2.0, near + SOCKET), tuple(near + SOCKET - at for at in DRAWN))


def _lug_block():
    """The lugs the crank's pin stands in, out of the socket at 45 degrees."""
    x, z = hs.mm(form.TAIL.x + linkage.PIN[0]) - LUG_ROUND, hs.mm(linkage.PIN[1])
    line = [(-LUG_ROOT, z + LUG_ROUND - 2.0 + (-LUG_ROOT - x)), (x, z + LUG_ROUND - 2.0), (x, z - LUG_ROUND), (-LUG_ROOT, z - LUG_ROUND)]
    return line


def _lugs():
    """The two lugs, in the craft's axes: the crank and its rod stand by those, the housing by the boom's."""
    import cadquery as cq
    line, (near, far), (_x, y, z) = _lug_block(), LUGS, hs.mm(form.TAIL)
    return [cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(a, y + foot, z + b) for a, b in line], close=True)),
                                                          cq.Vector(0.0, far - near, 0.0))) for foot in (near, -far)]


def _whole():
    """The cowl and the lid as one, and the room in it."""
    r, near, (low, tower) = _socket_r(), _tube(), TOWER
    out = _drop(HALF).union(_fairing(r, FAIRED_UP, HALF - FAIRED_IN)).union(hs.bar((0.0, 0.0, near), (0.0, 0.0, near + SOCKET), r)).union(fasteners.eared(_clamp()))
    out = out.union(_stood(low, tower, TOWER_R, low - tower - 1.0)).union(_stood(HALF - 1.0, HALF + FOOT, FOOT_R, 0.0))
    inner = hs.mm(form.BOOM.r) - STEP
    return out, _drop(HALF - SKIN, SKIN).union(_fairing(inner, FAIRED_UP - SKIN, HALF - SKIN))


def _parting():
    """All that is the lid's: outside the room on the side away from the rotor, from short of the socket to the point."""
    return hs.block((HALF - SKIN, hs.ALL), (-hs.ALL, hs.ALL), (-hs.ALL, _tube() - 1.5))


def _bored():
    """The way the boom's tube goes in, and where its end stands: a step that a cone leads up to, for the print."""
    near, tube = _tube(), hs.mm(form.BOOM.r)
    return hs.bar((0.0, 0.0, near), (0.0, 0.0, hs.ALL), tube + TIGHT).union(hs.bar((0.0, 0.0, near), (0.0, 0.0, near - STEP), tube, tube - STEP))


def _cowl():
    """The shell round the belt but its lid: walls, posts, the socket and its clamp, the tower to the rotor, the crank's lugs."""
    (whole, room), tower = _whole(), TOWER[1]
    near, tube, (seat, _bore, broad) = _tube(), hs.mm(form.BOOM.r), BEARING
    out = whole.cut(room)
    for up, ahead in SCREWS:
        out = out.union(_post(SKIN - HALF - 0.5, HALF - SKIN, up, ahead).intersect(whole))
    out = out.cut(_parting()).cut(_bored())
    out = out.cut(hs.bar((-hs.ALL, 0.0, 0.0), (hs.ALL, 0.0, 0.0), BEARING[1] + SHAFT_ROOM)).cut(_seat(tower - 1.0, tower + broad, seat))
    out = fasteners.parted(out, _clamp(), tube)
    out = out.cut(hs.bar((0.0, 0.0, near + 0.5 * SOCKET), (-hs.ALL, 0.0, near + 0.5 * SOCKET), PIN_R + TIGHT))
    for up, ahead in SCREWS:
        out = out.cut(fasteners.seat((HALF - SKIN, up, ahead), (-1.0, 0.0, 0.0), 3))
    out = laid(out)
    for lug in _lugs():
        out = out.union(lug.cut(laid(room)))
    x, z = hs.mm(form.TAIL.x + linkage.PIN[0]), hs.mm(form.TAIL.z + linkage.PIN[1])
    return out.cut(hs.bar((x, 0.0, z), (x, hs.ALL, z), CRANK_PIN)).cut(laid(_bored()))


def _lid():
    """The lid: the housing's side away from the rotor, the shaft's other bearing in its foot."""
    whole, (seat, bore, broad) = _whole()[0], BEARING
    out = whole.intersect(_parting()).cut(hs.bar((0.0, 0.0, 0.0), (hs.ALL, 0.0, 0.0), bore + SHAFT_ROOM))
    out = out.cut(hs.bar((HALF + FOOT - broad, 0.0, 0.0), (hs.ALL, 0.0, 0.0), seat))
    for up, ahead in SCREWS:
        out = out.cut(hs.bar((0.0, up, ahead), (hs.ALL, up, ahead), fasteners.PASSED[3]))
    return laid(out.cut(hs.bar((HALF, *BARE), (hs.ALL, *BARE), fasteners.CAP[3][0] + 0.5 * hs.AIR)))


def screwed(solid):
    """`solid`, held on the lid's outside, bored for its screws and round its foot."""
    tools = [hs.bar((0.0, up, ahead), (hs.ALL, up, ahead), fasteners.PASSED[3]) for up, ahead in FINNED] + [hs.bar((0.0, 0.0, 0.0), (hs.ALL, 0.0, 0.0), FOOT_R[0] + FIN_ROOM)]
    for tool in tools:
        solid = solid.cut(laid(tool))
    return solid


def _metal():
    """The clamp's screws in their inserts, the pin through the socket; the lid's and the fin's screws."""
    out = fasteners.drawing(_clamp())
    for up, ahead in SCREWS:
        face = HALF + hs.mm(form.FIN_THICK) * float((up, ahead) in FINNED)
        out += [fasteners.capped((face, up, ahead), (-1.0, 0.0, 0.0), 3, face - HALF + SKIN + 6.0), fasteners.insert((HALF - SKIN, up, ahead), (-1.0, 0.0, 0.0), 3)]
    return laid(hs.joined([*out, pin()]))


def pin():
    """The pin through the socket's side into the tube, on the boom's line."""
    middle = _tube() + 0.5 * SOCKET
    return hs.bar((-_socket_r(), 0.0, middle), (hs.mm(form.BOOM.wall - form.BOOM.r) - hs.THROUGH, 0.0, middle), PIN_R)


def _bearings():
    """The shaft's two bearings."""
    seat, bore, broad = BEARING
    return laid(hs.joined(hs.bar((x, 0.0, 0.0), (x + broad, 0.0, 0.0), seat).cut(hs.bar((x - 1.0, 0.0, 0.0), (x + broad + 1.0, 0.0, 0.0), bore))
                          for x in (TOWER[1], HALF + FOOT - broad)))


PARTS = {'tail cowl': (_cowl, hs.PRINT, 'paht_cf'), 'tail lid': (_lid, hs.PRINT, 'paht_cf'), 'tail bearings': (_bearings, hs.STEEL, 'steel'),
         'tail screws': (_metal, hs.STEEL, 'steel')}
