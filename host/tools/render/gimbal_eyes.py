"""A craft's two eyes in CAD, mm: a stereo camera as bought on a gimbal of two micro servos.

    pieces = gimbal_eyes.laid(y, z)       # {name: (its group, its ink's name, CadQuery solid)}, its axes crossing there, looking ahead, z
    ribs = gimbal_eyes.ribs(-26.0)        # the two ribs the pan's servo hangs its ears on, that far behind the axes: the craft's own bulkhead grows them

The pan's servo stands between those ribs, its shaft up; on its horn a tray, that the tilt's servo lies in, its long side aft; on that one's horn a cradle, a screw its axle on the
other side, that the camera's board is screwed on. The two axes cross, and what is round them lies within the radius the board's back turns at, so it needs no more room than the board
itself: SWEPT from the crossing. That is the middle of the dome it looks out of (`domed`), a dome camera's as bought: its glass lies alike before the lenses wherever they look, so what it does to
their pictures is measured once, where flat panes would each shift them their own way, the two lenses behind different ones. No motor rolls it: the picture is turned as it is read, its
horizon told by the board's own IMU. Over the board a mask, that only the two lenses look out of, a lit ring round each. Every print stands on a flat side and asks for no support; what the
makers of the servo and of the dome do not tell is read off pictures and off their like: measure those bought.
"""
import functools
import math

from tools.render import domed
from tools.render.sketched import across, facing, on, rod

#: The servo, an ES9051: its case along, across and up to its shoulder; its shaft from its case's end; its gears' tower, a round about the shaft as broad as the case and a lesser one
#: beside it: where and what radius, and how high; its spline's radius and height; its ears' tips from the shaft, their thickness, their lower side over its bottom; their holes' places.
CASE, SHAFT, TOWER, SPLINE, TIPS, EAR, HOLES = (19.74, 8.34, 20.2), 4.17, (4.3, 2.9, 3.05), (1.95, 3.3), (-20.2, 8.8), (1.2, 14.25), (-18.0, 6.6)
#: The horn on that: its hub's radius, its arm's length off the shaft and that's width at its end, how thick that is; its outer face over the tower's top.
HORN = (3.1, 13.3, 3.8, 1.4, 3.8)
#: The camera, an IMX219-83 stereo board: across, up, thick; its lenses either side of its middle and over it; a lens's holder, across and deep, and its head, its radius and where it ends,
#: both off the board's face; the two of its holes it is held by: aside, up; their radius; where it has the others.
BOARD, BASE, LENS_UP, HOLDER, HEAD, HELD, HOLE, OTHERS = (85.0, 24.0, 1.6), 60.0, 2.0, (13.2, 9.5), (7.0, 17.5), (10.6, 10.0), 1.1, ((10.6, -3.7), (40.65, 10.0), (40.65, -3.7))
#: What stands on it: (its ink, aside, up, across, high, deep): the ribbons' plugs, the IMU's, two chips.
STANDS = (('plug', 30.2, -8.8, 13.2, 6.2, 2.6), ('plug', -30.2, -8.8, 13.2, 6.2, 2.6), ('plug', 0.0, -8.6, 12.4, 8.0, 5.0), ('chip', -10.9, 4.9, 4.8, 4.9, 1.2), ('chip', 0.0, 4.9, 3.4, 3.4, 1.0))
#: The board's back ahead of the tilt's axis, so that the servo's fore ear goes by it; how high over that the lenses are, so that its lower edge goes by the pan's servo as it looks down.
BACK, LIFT = 10.3, 4.0
#: The tops of the servos' towers: the tilt's to the right of the axes, so that it and its horn are in the middle; the pan's, under them.
TILT_X, PAN_Y = 10.7, -14.0
#: The tray: its walls, what a case has of room in it, its bottom's thickness, that the cradle's axle is screwed into; its nose's radius; the block under it for the horn: half its breadth.
WALL, ROOM, BOTTOM, NOSE, BLOCK = 1.6, 0.1, 3.2, 9.7, 4.6
#: The cradle: its arms' thickness, what it has of air to the tray, its back's thickness, its legs' outer sides, its lower edge, its bar's lower edge, its hubs' radius.
ARM, AIR, BED, LEG, LOW, BAR, HUB = 3.0, 0.5, 3.0, 24.3, -8.0, 7.6, 5.4
#: The mask: how far off the board's face its own is, its thickness, its lower and its upper edge from the lenses, half its breadth at its face and at the board, what is cut off its corners;
#: what a lens has round it; its lit rings: inside and outside, how proud.
MASK, SHEET, EDGES, HALF, CORNER, ROUND, RING = 11.4, 1.2, (-9.5, 11.5), (37.5, 42.5), 6.0, 0.5, (7.9, 9.6, 0.5)
#: The ribs under the pan's servo's ears: how thick each is and how deep.
RIB = (4.4, 10.0)
#: A pilot hole's radius for a servo's own screw; an M2's shank, its head, its brass insert's radius and length; how far a servo's lead's hole is.
PILOT, M2, HEADED, INSERT = 0.65, 1.0, (1.9, 1.3), (1.6, 3.0)
#: What is bought of it, kg: a servo with its lead, the camera, by a piece each is told by.
KG = {'eye pan': 0.0046, 'eye tilt': 0.0046, 'eye barrels': 0.023, 'eye dome': 0.046}
#: How far from the axes' crossing anything that turns comes; how far the servos may go and nothing of it meets, deg either way of the pan and of the sight's tilt: what a craft's seat may ask
#: (`machine.aircraft.gimbal`).
SWEPT, ENDS = 47.2, ((-60.0, 60.0), (-25.0, 60.0))
#: The wall a craft hangs all this on, behind it: where its fore side is, and its upper edge, from the crossing, so that nothing that turns meets it.
WALLED = (-26.0, -16.0)


def _put(solid, at, along, up):
    """`solid` out of a servo's own frame: its shaft's foot, on its tower's top, `at`, its case's long side the way `along`, its shaft the way `up`."""
    import cadquery as cq
    return solid.newObject([solid.val().moved(cq.Location(cq.Plane(origin=at, xDir=along, normal=up)))])


def servo():
    """The servo in a frame of its own: its shaft up z, its tower's top at the origin, its case out along x. known(shape: how round its corners are)"""
    import cadquery as cq
    (long, broad, high), (beside, lesser, rise), (low, thick) = CASE, TOWER, (TIPS, EAR[0])
    top, foot, flat = -rise, -rise - high, cq.Workplane('XY')
    body = flat.workplane(offset=foot).center(0.5 * long - SHAFT, 0.0).rect(long, broad).extrude(high).edges('|Z').chamfer(0.4)
    ears = flat.workplane(offset=foot + EAR[1]).center(-0.5 * sum(low), 0.0).rect(low[1] - low[0], broad).extrude(thick).cut(
        flat.workplane(offset=foot).pushPoints([(-x, 0.0) for x in HOLES]).circle(HOLE).extrude(high))
    return body.union(ears).union(flat.workplane(offset=top - 0.5).circle(0.5 * broad).extrude(rise + 0.5)).union(flat.workplane(offset=top - 0.5).center(beside, 0.0).circle(lesser).extrude(rise + 0.5)).union(
        flat.workplane(offset=-0.5).circle(SPLINE[0]).extrude(SPLINE[1] + 0.5))


def horn(more=0.0):
    """The horn on it, its arm along x, `more` mm larger all round: a hub and an arm that narrows to its end. known(shape: what it stands off the tower)"""
    import cadquery as cq
    (hub, long, wide, thick, top), flat = HORN, cq.Workplane('XY')
    arm = flat.workplane(offset=top - thick).polyline([(0.0, -hub - more), (long - 0.5 * wide, -0.5 * wide - more), (long + more, 0.0), (long - 0.5 * wide, 0.5 * wide + more), (0.0, hub + more)]).close().extrude(thick)
    return arm.union(flat.workplane(offset=0.4).circle(hub + more).extrude(top - 0.4)).cut(flat.circle(SPLINE[0]).extrude(SPLINE[1]))


def _tilted(solid):
    """`solid` as the tilt's servo lies: its shaft to the right, its case aft."""
    return _put(solid, (TILT_X, 0.0, 0.0), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0))


def _panned(solid):
    """`solid` as the pan's servo stands: its shaft up, its case to the right."""
    return _put(solid, (0.0, PAN_Y, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))


def _bottom():
    """Where the tilt's servo's case ends, to the left of the axes."""
    return TILT_X - TOWER[2] - CASE[2]


def tray():
    """What the tilt's servo lies in, on the pan's horn: a box open to the right, its nose a round about the tilt's axis, the horn let in under it; printed stood on its left side,
    all walls that way. known(shape: how far back it goes past the servo, how round its corners are, a screw's way down to the horn)"""
    left, seat, half, aft = _bottom() - BOTTOM, _bottom() + EAR[1], 0.5 * CASE[1] + ROOM + WALL, TIPS[0] - 0.4
    box = across(left).center(0.0, 0.5 * (aft + NOSE)).rect(2.0 * half, NOSE - aft).extrude(seat - left).edges('|X').edges('<Z').fillet(2.0).intersect(
        across(left).circle(NOSE).extrude(seat - left).union(across(left).center(0.0, aft - 1.0).rect(4.0 * half, -2.0 * aft + 2.0).extrude(seat - left)))
    block, top = PAN_Y + HORN[4] - HORN[3], PAN_Y + HORN[4]
    under = across(left).center(0.5 * (block - half + 1.0), 0.5 * (BLOCK - HORN[1] - 2.0)).rect(1.0 - half - block, BLOCK + HORN[1] + 2.0).extrude(BLOCK - left).edges('|X').edges('<Y').chamfer(1.0)
    case = across(_bottom() - ROOM).center(0.0, 0.5 * CASE[0] - SHAFT - CASE[0] + 2.0 * SHAFT).rect(CASE[1] + 2.0 * ROOM, CASE[0] + 2.0 * ROOM).extrude(40.0)
    let = on(block - 1.0).center(0.0, 0.0).circle(HORN[0] + 0.1).extrude(top - block + 1.0).union(_put(horn(0.1), (0.0, PAN_Y, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0)))
    return box.union(under).cut(case).cut(let).cut(on(block).circle(2.2).extrude(20.0)).cut(across(left - 1.0).circle(INSERT[0]).extrude(BOTTOM + 1.0)).cut(
        across(seat - 8.0).pushPoints([(0.0, z) for z in HOLES]).circle(PILOT).extrude(9.0))


def cradle():
    """What the camera's board is screwed on: a bar behind its upper edge and a leg either side of the tray, an arm aft from each, the horn let into the right one; printed lying on
    its fore side. known(shape: its arms' outlines, how round their corners are)"""
    y, top = LIFT - LENS_UP, LIFT - LENS_UP + 0.5 * BOARD[1]
    right, left = TILT_X + HORN[4] - HORN[3], _bottom() - BOTTOM - AIR
    back = facing(BACK - BED).polyline([(-LEG, LOW), (left, LOW), (left, BAR), (right, BAR), (right, LOW), (LEG, LOW), (LEG, top - 3.0), (LEG - 3.0, top), (3.0 - LEG, top), (-LEG, top - 3.0)]).close().extrude(BED)
    out = back
    for x, way in ((right, 1.0), (left, -1.0)):
        side = across(x).polyline([(-HUB, 0.0), (LOW, BACK - BED), (LOW, BACK), (top - 3.0, BACK), (top - 3.0, BACK - BED), (HUB, 0.0)]).close().extrude(way * ARM)
        out = out.union(side).union(across(x).circle(HUB).extrude(way * ARM))
    down = _put(horn(0.1), (TILT_X, 0.0, 0.0), (0.0, math.sqrt(0.5), math.sqrt(0.5)), (1.0, 0.0, 0.0))
    return out.cut(down).cut(across(right).circle(2.2).extrude(3.0 * ARM)).cut(across(left).circle(M2 + 0.1).extrude(-3.0 * ARM)).cut(
        facing(BACK - BED - 1.0).pushPoints([(s * HELD[0], y + HELD[1]) for s in (1.0, -1.0)]).circle(INSERT[0]).extrude(BED + 2.0))


def _camera():
    """{name: (ink, solid)} of the camera: its board drilled, its plugs, its chips, its lenses' holders and their heads, their glass. known(shape: a head's mouth and its glass)"""
    y, face = LIFT - LENS_UP, BACK + BOARD[2]
    lenses, holes = [(s * 0.5 * BASE, LIFT) for s in (1.0, -1.0)], [(s * x, y + v) for s in (1.0, -1.0) for x, v in (HELD, *OTHERS)]
    board = facing(BACK).center(0.0, y).rect(*BOARD[:2]).extrude(BOARD[2]).cut(facing(BACK - 1.0).pushPoints(holes).circle(HOLE).extrude(2.0 * BOARD[2]))
    out = {'eye board': ('mask', board)}
    for ink, name in (('plug', 'eye plugs'), ('chip', 'eye chips')):
        boxes = [facing(face).center(x, y + v).rect(wide, high).extrude(deep) for its, x, v, wide, high, deep in STANDS if its == ink]
        out[name] = ink, boxes[0].newObject([v for one in boxes for v in one.vals()])
    holder = facing(face).pushPoints(lenses).rect(HOLDER[0], HOLDER[0]).extrude(HOLDER[1]).edges('|Z').chamfer(1.0)
    head = facing(face + HOLDER[1]).pushPoints(lenses).circle(HEAD[0]).extrude(HEAD[1] - HOLDER[1]).edges('>Z').chamfer(0.8).cut(facing(face + HEAD[1] - 2.5).pushPoints(lenses).circle(4.6).extrude(5.0))
    glass = facing(face + HEAD[1] - 2.5).pushPoints(lenses).circle(4.6).extrude(1.6).edges('>Z').fillet(1.2)
    return {**out, 'eye barrels': ('black', holder.union(head)), 'eye lenses': ('lens', glass)}


def mask():
    """What hides the board: a face the two lenses look out of, its edges leant back to the board's ends, open under it for the ribbons; a post down to either screw; printed lying on
    its face. known(shape: how far up its sides go square, a post's radius, how far past it a cut goes, mm)"""
    face, (low, high), (fore, aft) = BACK + BOARD[2] + MASK, EDGES, HALF
    foot, top, bottom, spots = BACK + BOARD[2] + 0.2, LIFT + high, LIFT + low, [(s * 0.5 * BASE, LIFT) for s in (1.0, -1.0)]
    plan = [(-aft, foot), (aft, foot), (aft, foot + 0.3 * MASK), (fore, face), (-fore, face), (-aft, foot + 0.3 * MASK)]
    whole = on(bottom).polyline([(x, -z) for x, z in plan]).close().extrude(top - bottom).intersect(
        facing(foot - 1.0).polyline([(-aft, bottom), (aft, bottom), (aft, top - CORNER), (aft - CORNER, top), (CORNER - aft, top), (-aft, top - CORNER)]).close().extrude(40.0))
    room = on(bottom - 1.0).polyline([(x - math.copysign(SHEET, x), -(z - SHEET if z == face else z - 1.0 if z == foot else z)) for x, z in plan]).close().extrude(top - bottom + 1.0 - SHEET)
    at = [(s * HELD[0], LIFT - LENS_UP + HELD[1]) for s in (1.0, -1.0)]
    posts = facing(foot).pushPoints(at).circle(2.6).extrude(face - foot - 0.5 * SHEET)
    return whole.cut(room).union(posts.intersect(whole)).cut(facing(foot - 1.0).pushPoints(spots).circle(HEAD[0] + ROUND).extrude(40.0)).cut(
        facing(foot - 1.0).pushPoints(spots).rect(HOLDER[0] + 1.0, HOLDER[0] + 1.0).extrude(face - SHEET - foot + 1.0)).cut(facing(foot - 1.0).pushPoints(at).circle(M2 + 0.1).extrude(40.0))


def _screws():
    """The screws of what tilts: two through the mask and the board into the cradle, the axle on the left."""
    face, at = BACK + BOARD[2] + MASK, [(s * HELD[0], LIFT - LENS_UP + HELD[1]) for s in (1.0, -1.0)]
    out = facing(BACK - BED).pushPoints(at).circle(M2).extrude(face - BACK + BED).union(facing(face).pushPoints(at).circle(HEADED[0]).extrude(HEADED[1]))
    left = _bottom() - BOTTOM - AIR - ARM
    return out.newObject([*out.vals(), rod((left, 0.0, 0.0), (left + ARM + AIR + INSERT[1], 0.0, 0.0), M2).union(across(left).circle(HEADED[0]).extrude(-HEADED[1])).val()])


def ribs(start):
    """The two ribs the pan's servo hangs its ears on, from `start` on ahead, to grow out of a wall there and be printed as that lies. known(shape: how far on past the servo)"""
    (thick, deep), y, on_ = RIB, PAN_Y - TOWER[2] - CASE[2] + EAR[1], 0.5 * CASE[1]
    out = None
    for tip, hole, way in ((-TIPS[1], -HOLES[1], 1.0), (-TIPS[0], -HOLES[0], -1.0)):
        one = facing(start).center(tip + way * 0.5 * thick, y - 0.5 * deep).rect(thick, deep).extrude(on_ - start).cut(on(y - 8.0).center(hole, 0.0).circle(PILOT).extrude(9.0))
        out = one if out is None else out.union(one)
    return out


@functools.cache
def _pieces():
    """{name: (group, ink, solid)} of the eyes, their axes crossing at the origin. known(shape: how far through a cut goes)"""
    spots, face, (near, far, proud) = [(s * 0.5 * BASE, LIFT) for s in (1.0, -1.0)], BACK + BOARD[2] + MASK, RING
    lit = facing(face).pushPoints(spots).circle(far).extrude(proud).cut(facing(face - 1.0).pushPoints(spots).circle(near).extrude(5.0))
    held = {'eye pan': ('inside', 'black', _panned(servo())), 'eye pan horn': ('inside', 'plug', _put(horn(), (0.0, PAN_Y, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))),
            'eye tray': ('inside', 'printed', tray()), 'eye tilt': ('inside', 'black', _tilted(servo())),
            'eye tilt horn': ('inside', 'plug', _put(horn(), (TILT_X, 0.0, 0.0), (0.0, math.sqrt(0.5), math.sqrt(0.5)), (1.0, 0.0, 0.0))),
            'eye cradle': ('inside', 'printed', cradle()), 'eye mask': ('outside', 'printed', mask()), 'eye lit': ('outside', 'lit', lit), 'eye screws': ('inside', 'steel', _screws()), 'eye dome': ('glass', 'pane', domed.dome())}
    return {**held, **{name: ('outside', ink, solid) for name, (ink, solid) in _camera().items()}}


@functools.cache
def laid(y, z):
    """{name: (its group, its ink's name, its solid)} of the eyes, their axes crossing at the height `y`, `z` ahead, looking straight ahead."""
    return {name: (group, ink, solid.translate((0.0, y, z))) for name, (group, ink, solid) in _pieces().items()}
