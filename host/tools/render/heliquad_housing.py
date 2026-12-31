"""The housing on a heliquad's boom's end, two prints round the belt: a cowl and a flat lid.

    solid = heliquad_housing.cowl()                # the shell over the belt, its walls, its socket, its tower, all it holds
    solid = heliquad_housing.lid()                 # the shell under it, the shaft's lower bearing in its foot
    solid = heliquad_housing.pins()                # the steel in it: the rollers' pins and spacers, the spring's peg, the screws
    laid = heliquad_housing.bedded(solid, 'cowl')  # ... as it stands on its bed, y up

The frame is the head's (`heliquad_head`): x out along the boom from the rotor's shaft, y up it, the slack strand on +z.
Printed in a carbon-filled nylon or polyester with no support: the cowl stands on its socket, the boom's way up, so its far end is
a point and not a round, what stands out of its face grows out at 45 degrees, posts and seats are drops; the lid lies on its
inside, its foot up. What they hold: the shaft's two bearings, a boss for the fixed roller's pin, a hole at both ends of the peg
the spring's leg rests on, the lever's pivot, and the tube: the socket is a clamp, split under, two ears drawn together by two
screws, a pin through its side into the tube for the rotor's lean. Every screw is countersunk, every insert in a blind hole or sunk.
GUARD over the belt's back all the way, less than a tooth is high, so the belt has nowhere to climb.
"""
import functools
import math
from typing import Any

from machine.aircraft import heliquad_form as form
from tools.render import heliquad_belt
from tools.render.heliquad_parts import ROD_R
from tools.render.sketched import across, facing, on

#: A rotor's shaft's radius and its bore's: as its blades bend, their disc turns its hub by up to 45 N m, twice that and none twice a turn, and stands 6 cm over the tower's bearing. A 12 mm
#: one gave 5 mm at a tip under it, 15 (11) mm gives 2.5. The two bearings, 15 x 28 x 7 (61902): their seat's radius and height; the foot's end and the tower's top along the shaft, as far apart
#: as the pitch's slider lets them.
SHAFT, BEARING, TOWER = (7.5, 5.5), (14.0, 7.0), (-28.0, 36.0)
#: The housing: half its height round the pulley, its shells' thickness, what it leaves over the belt's back; its socket on the tube
#: from where to where, its wall there; where the tube ends; where the housing is flat again past it.
HIGH, SHELL, GUARD, SOCKET, WALL, TUBE_END, FLAT = 10.1, 2.8, 0.9, (-83.0, -40.4), 3.4, form.ARM[1] - form.HUB_X, -28.0
#: Where the sprung arm's post stands (x, z), beside the tube's end, and the peg its spring's other leg rests on.
PIVOT, PEG = (-55.5, 32.0), (-65.0, 29.5)
#: The circles the outline is drawn round, (x, z, radius), both sides alike: the pulley, the arm's post, the root in the
#: socket; and its point's place, two walls at 45 degrees off the pulley's circle.
WHEEL = form.pulley(form.TEETH[1]) + heliquad_belt.BACK + GUARD + SHELL
ROUND, POINT = ((0.0, 0.0, WHEEL), (*PIVOT, 12.0), (-90.0, 6.0, 7.0)), math.sqrt(2.0) * WHEEL
#: The lever's pivot along the boom and over it, the lever's thickness, how high the pitch's rod lies over the boom's middle; the
#: webs' thickness beside it and the air between.
LEVER, THICK, ROD_Y, WEB, AIR = (-28.0, 50.0), 5.0, 15.0, 2.75, 0.35
#: How far the lever swings either way as the blades are pitched whole and half a degree more, and half its leg's breadth with what it passes the tower by, mm: `heliquad_held` looks at its ends.
SWINGS, PASSES = 16.3, 4.8
#: The clamp under the socket: how wide it is slit, how thick an ear is and how far down it goes, where along the boom its two screws
#: draw it, M5s; at 3.5 kN each they hold twice what a disc's gyro moment turns the housing on the tube with. A screw is countersunk,
#: its head's radius told and what its seat has round it, and goes into a brass insert set in hot: the insert's hole's radius, how long it is; how deep one that is
#: set from outside is sunk.
SLIT, EAR, DRAWN, INSERT, SUNK = 2.0, (12.0, 13.0), (-75.0, -57.5), {5: (3.4, 9.5), 4: (2.8, 8.0), 3: (2.0, 5.7), 2.5: (1.7, 4.0)}, 1.0
HEAD, EASE = {5: 5.0, 4: 4.0, 3: 3.0, 2.5: 2.35}, 0.1
#: ... the thread of those two, and how far over an ear's lower end their line is.
TIGHT, HELD = 5, 6.6
#: What stands round the tower's bearing's seat and round the foot's, and how much broader both begin on the housing, mm; how much slimmer and lower than the tower its point is, and how far that's sides
#: lean off upright, deg: 45 is the most a print may.
ROUNDED, WITHIN, LEANS = (4.4, 2.8, 2.1), 0.4, 40.0
#: The arm's lock's boss on the cowl's face: its radius and how high it stands.
BOSS = (6.2, 6.8)
#: The screws that hold the lid, (x, z): at the point, between the strands, in the two corners by the wheel; the posts' radius.
SCREWS, POST = ((39.3, 0.0), (-36.5, 0.0), (-19.0, 32.2), (-19.0, -32.2)), 3.8


def _lines(circles):
    """[(start, end, bearing)]: the straight sides from each of `circles` (x, z, r), gone round by the left, to the next."""
    out = []
    for (ax, az, ar), (bx, bz, br) in zip(circles, circles[1:] + circles[:1]):
        n = math.atan2(bz - az, bx - ax) - 0.5 * math.pi + math.asin((ar - br) / math.hypot(bx - ax, bz - az))
        out.append(((ax + ar * math.cos(n), az + ar * math.sin(n)), (bx + br * math.cos(n), bz + br * math.sin(n)), n))
    return out


def _outline(within=0.0):
    """The outline `within` mm inside itself: a wire of its sides, its arcs and its point."""
    import cadquery as cq
    circles = [(x, z, r - within) for x, z, r in ROUND] + [(x, -z, r - within) for x, z, r in reversed(ROUND[1:])]
    lines, edges = _lines(circles), []

    def at(p):
        return cq.Vector(p[0], 0.0, p[1])
    for k, (cx, cz, r) in enumerate(circles):
        (_a, start, n0), (stop, there, n1) = lines[k - 1], lines[k]
        if k == 0:                                                       # the pulley's: up to 45 degrees either side, then its point
            low, high = -0.25 * math.pi, 0.25 * math.pi
            tip = (cx + math.sqrt(2.0) * r, cz)
            arcs = [(n0 % (2.0 * math.pi) - 2.0 * math.pi, low), (high, n1 % (2.0 * math.pi))]
            ends = [[(cx + r * math.cos(a), cz + r * math.sin(a)) for a in (p, 0.5 * (p + q), q)] for p, q in arcs]
            edges += [cq.Edge.makeThreePointArc(*map(at, ends[0])), cq.Edge.makeLine(at(ends[0][2]), at(tip)), cq.Edge.makeLine(at(tip), at(ends[1][0])),
                      cq.Edge.makeThreePointArc(*map(at, ends[1]))]
        else:
            middle = n0 + 0.5 * ((n1 - n0) % (2.0 * math.pi))
            edges.append(cq.Edge.makeThreePointArc(at(start), at((cx + r * math.cos(middle), cz + r * math.sin(middle))), at(stop)))
        edges.append(cq.Edge.makeLine(at(stop), at(there)))
    return cq.Wire.assembleEdges(edges)


def _drop(low, high, within=0.0):
    """The outline stood from `low` to `high` up the shaft."""
    import cadquery as cq
    face = cq.Face.makeFromWires(_outline(within).translate(cq.Vector(0.0, low, 0.0)))
    return cq.Workplane(obj=cq.Solid.extrudeLinear(face, cq.Vector(0.0, high - low, 0.0)))


def _fairing(r, half, high):
    """What leads from the round tube into the flat drop: a circle `r` round lofted into an oval `half` wide and `high` tall either
    side of the boom's line. known(shape: how far into the socket it begins, mm)."""
    import cadquery as cq
    rings = [cq.Wire.makeCircle(r, cq.Vector(TUBE_END - 1.0, 0.0, 0.0), cq.Vector(1.0, 0.0, 0.0)),
             cq.Wire.assembleEdges([cq.Edge.makeEllipse(half, high, pnt=cq.Vector(FLAT, 0.0, 0.0), dir=cq.Vector(1.0, 0.0, 0.0), xdir=cq.Vector(0.0, 0.0, 1.0))])]
    return cq.Workplane(obj=cq.Solid.makeLoft(rings, True))


def _stood(low, high, r0, r1, pointed=False):
    """A cone up the shaft from `low`, `r0` round, to `high`, `r1` round; `pointed` as a drop is, to the boom, its two sides LEANS off upright as it is printed: stood on the socket nothing of it
    hangs out further. WITHIN the cone where they meet: a ramp that ended on the cone's own round was joined to it as a body with no tower in it."""
    import cadquery as cq
    cone = cq.Workplane(obj=cq.Solid.makeLoft([cq.Wire.makeCircle(r, cq.Vector(0.0, y, 0.0), cq.Vector(0.0, 1.0, 0.0)) for y, r in ((low, r0), (high, r1))], True))
    if not pointed:
        return cone
    s, c = math.sin(math.radians(LEANS)), math.cos(math.radians(LEANS))
    rings = [cq.Wire.makePolygon([cq.Vector((r - WITHIN) * x, y, (r - WITHIN) * z) for x, z in ((0.0, 0.0), (-s, c), (-1.0 / s, 0.0), (-s, -c))], close=True)
             for y, r in ((low, r0), (high - WITHIN, r1))]
    return cone.union(cq.Workplane(obj=cq.Solid.makeLoft(rings, True)))


def _seat(low, high, r):
    """A bearing's seat from `low` to `high`: a round one with a drop's blunted point away from the socket, so its roof is two sides at
    45 degrees and a bridge between them, a third of the round's own radius broad: at 6.7 mm, of 7, the verdict on it turned with the machine that drew it.
    known(shape: how far past the round the point is let)."""
    side, far = r * math.sqrt(0.5), 1.24 * r
    return on(low).circle(r).extrude(high - low).union(on(low).polyline(
        [(0.0, 0.0), (side, side), (far, 2.0 * side - far), (far, far - 2.0 * side), (side, -side)]).close().extrude(high - low))


def _sunk(at, way, m, more=0.0):
    """A countersunk screw's head of size `m` as a cone, its face at `at`, its point in along `way`; `more` round it, what is cut for it."""
    import cadquery as cq
    r, w = HEAD[m] + 2.0 * more, cq.Vector(*way)
    return cq.Workplane(obj=cq.Solid.makeCone(r, 0.0, r, cq.Vector(*at) - w * more, w))


def _ears(r):
    """The clamp's two ears under the socket, `r` round outside, from the bed up as long as it: a screw's head countersunk in one, its
    insert pressed into the other from outside against a shoulder, so the screw draws it further in. known(shape: their rounds)."""
    (near, far), (thick, down), (hole, long) = SOCKET, EAR, INSERT[TIGHT]
    half, low = 0.5 * SLIT + thick, -r - down
    ears = across(near).center(0.5 * (low - 0.7 * r), 0.0).rect(down + 0.3 * r, 2.0 * half).extrude(far - near - 2.0).edges('|X and <Y').fillet(3.0)
    for x in DRAWN:
        ears = ears.cut(facing(-half - 1.0).center(x, low + HELD).circle(0.5 * TIGHT + 0.15).extrude(2.0 * half + 2.0)).cut(_sunk((x, low + HELD, half), (0.0, 0.0, -1.0), TIGHT, EASE))
        ears = ears.cut(facing(-half - 1.0).center(x, low + HELD).circle(hole).extrude(long + SUNK + 1.0))
    return ears


def drilled(at, way, m, long):
    """What is cut for a countersunk screw (`screw`): its head's cone and its shank's room. known(shape: what the shank has round it, mm)"""
    import cadquery as cq
    p, w = cq.Vector(*at), cq.Vector(*way)
    return _sunk(at, way, m, EASE).union(cq.Workplane(obj=cq.Solid.makeCylinder(0.5 * m + 0.15, long, p, w)))


def screw(at, way, m, long):
    """A countersunk screw of size `m`, `long` with its head, its face at `at`, in along `way`: its socket cut. known(shape: the socket's
    share of the head)."""
    import cadquery as cq
    p, w = cq.Vector(*at), cq.Vector(*way)
    body = _sunk(at, way, m).union(cq.Workplane(obj=cq.Solid.makeCylinder(0.5 * m, long, p, w)))
    return body.cut(cq.Workplane(cq.Plane(origin=at, normal=way)).polygon(6, 0.95 * HEAD[m]).extrude(0.55 * m))


def pinned(r=1.5):
    """The pin through the socket's side into the tube, that sets the rotor's lean; `r` its radius, or its hole's."""
    return facing(form.BOOM_R + WALL - 0.1).center(0.5 * (SOCKET[0] + SOCKET[1]), 0.0).circle(r).extrude(-WALL - form.BOOM_WALL)


def clamped():
    """The clamp's screws and their inserts, and the pin through the socket's side into the tube. known(shape: an insert's thread, mm)"""
    r, (hole, long) = form.BOOM_R + WALL, INSERT[TIGHT]
    half, low = 0.5 * SLIT + EAR[0], -r - EAR[1] + HELD
    out = pinned()
    for x in DRAWN:
        out = out.add(screw((x, low, half), (0.0, 0.0, -1.0), TIGHT, 2.0 * half - SUNK - 1.0))
        out = out.add(facing(SUNK - half).center(x, low).circle(hole).circle(0.5 * TIGHT + 0.05).extrude(long))
    return out


def _post(low, high, x, z, r):
    """A post `r` round at (`x`, `z`) from `low` to `high`, on its lower side in the print a drop's point: its own ramp."""
    side = r * math.sqrt(0.5)
    return on(low).center(x, -z).circle(r).extrude(high - low).union(
        on(low).center(x, -z).polyline([(0.0, 0.0), (-side, side), (-2.0 * side, 0.0), (-side, -side)]).close().extrude(high - low))


def _boss(x, z):
    """The lock's boss on the cowl's face at (`x`, `z`): a round one and its ramp down to the face at 45 degrees. known(shape: its round)."""
    import cadquery as cq
    r, high = BOSS
    low, top = HIGH - 1.0, HIGH + high
    rings = [cq.Wire.makeCircle(q, cq.Vector(x - back, y, z), cq.Vector(0.0, 1.0, 0.0)) for back, y, q in ((high + 2.0, low, r), (0.0, top, r - 1.4))]
    return on(low).center(x, -z).circle(r).extrude(high + 1.0).edges('>Y').fillet(1.4).union(cq.Workplane(obj=cq.Solid.makeLoft(rings, True)))


@functools.cache
def _whole():
    """Both shells as one, hollow, before the lid is parted from the cowl. known(shape: its rounds, its cones and its fin)."""
    (foot, top), (near, far), (x, y) = TOWER, SOCKET, LEVER
    r = form.BOOM_R + WALL
    whole = _drop(-HIGH, HIGH).edges('>Y').fillet(5.0).edges('<Y').fillet(1.6)
    whole = whole.union(across(near).circle(r).extrude(far - near)).union(_fairing(r, 36.0, HIGH - 0.4)).union(_ears(r))
    tower, under, broad = (BEARING[0] + ROUNDED[0], BEARING[0] + ROUNDED[1], BEARING[0] + ROUNDED[0] + ROUNDED[2])
    whole = whole.union(_stood(HIGH - 1.0, top, broad, tower, True)).union(_stood(1.0 - HIGH, foot, broad, under))
    whole = whole.union(across(far).center(ROD_Y - 1.0, 0.0).circle(6.0).extrude(FLAT - far + 6.0)).union(_boss(*PIVOT))
    root = x - 3.0 - (y + 3.0 - HIGH + 3.0)                                 # as steep as a print may hang out
    for z in (-0.5 * THICK - AIR - WEB, 0.5 * THICK + AIR):                # a fin of two webs, the lever's pivot in its top
        whole = whole.union(facing(z).polyline([(root, HIGH - 3.0), (-10.0, HIGH - 3.0), (-10.0, top - 1.0), (x + 3.6, top + 2.5), (x + 4.2, y), (x - 3.0, y + 3.0)]).close().extrude(WEB))
        whole = whole.union(facing(z).center(x, y).circle(4.2).extrude(WEB))
    room = _drop(SHELL - HIGH, HIGH - SHELL, SHELL).edges('>Y').chamfer(0.8).union(_fairing(form.BOOM_R - 1.0, 36.0 - SHELL, HIGH - SHELL - 0.4))
    return whole, room


def _held():
    """What stands in the room to hold what is in it: a post a screw, a boss for each roller's pin, a collar for the arm's post, from the
    cowl's shell down. known(shape: a boss's height)."""
    back, high = form.ROLLER_AT
    ceiling = HIGH - SHELL + 0.4
    return [_post(SHELL - HIGH, ceiling, x, z, POST) for x, z in SCREWS] + [_post(ceiling - 2.4, ceiling, -back, -high, 3.6)]


def _lidded(within):
    """All that is the lid's, `within` mm inside its edges: under the belt's room, but for the clamp round the tube. known(shape: how far back it goes, beside that)"""
    low, back = -2.0 * HIGH - 40.0, -70.0 + within
    flat = on(low).center(back + 90.0, 0.0).rect(180.0, 200.0).extrude(SHELL - HIGH - low)
    return flat.cut(across(SOCKET[0] - 5.0).circle(form.BOOM_R + WALL + within).extrude(SOCKET[1] - SOCKET[0] + 5.0 + within)).cut(
        across(SOCKET[0] - 5.0).center(-form.BOOM_R - 20.0, 0.0).rect(40.0, 2.0 * (0.5 * SLIT + EAR[0] + within)).extrude(SOCKET[1] - SOCKET[0] + 5.0 + within))


@functools.cache
def cowl():
    """The housing but its lid: the shell over the belt, its walls down to the lid, its socket and fairing, the tower and the fin.
    known(shape: what is cut out of it - the lid's room, the tube's lead-in, the rod's, the lever's window, the pins', the screws' - and how far each goes past it, mm)"""
    import cadquery as cq
    (_foot, top), (near, far), (x, y), (px, pz), (back, high) = TOWER, SOCKET, LEVER, PIVOT, form.ROLLER_AT
    whole, room = _whole()
    hollow = whole.cut(room)
    for piece in _held():
        hollow = hollow.union(piece)
    gap, (s, c) = 0.5 * THICK + AIR, (math.sin(math.radians(SWINGS)), math.cos(math.radians(SWINGS)))
    foot = x + (y - ROD_Y) * s + PASSES                                      # past the lever's foot, that has the rod's eye on it, and up its side to over the tower's top
    side = [(foot, HIGH + 0.6), (foot, y - ((foot - x) * c - PASSES) / s), (x + ((y - top - 1.0) * s + PASSES) / c, top + 1.0)]
    under = _lidded(0.0).intersect(_drop(-60.0, HIGH, -20.0))      # what is the lid's
    cuts = [under, across(near - 40.0).rect(200.0, 200.0).extrude(40.0), across(near - 5.0).circle(form.BOOM_R).extrude(TUBE_END - near + 5.0),
            cq.Workplane(obj=cq.Solid.makeCone(form.BOOM_R, form.BOOM_R - 1.5, 1.6, cq.Vector(TUBE_END, 0.0, 0.0), cq.Vector(1.0, 0.0, 0.0))),
            _seat(-2.0, top + 1.0, SHAFT[0] + 0.3), _seat(top - BEARING[1], top + 1.0, BEARING[0]),
            across(near - 5.0).center(ROD_Y + 0.5, 0.0).circle(ROD_R + 1.9).extrude(x - near + 14.0), facing(-20.0).center(x, y).circle(1.5).extrude(40.0),
            facing(-gap).polyline([(x - 14.7, HIGH + 0.6), *side, (x - 6.0, top + 1.0), (x - 14.7, 21.5)]).close().extrude(2.0 * gap),
            on(0.0).center(px, -pz).circle(INSERT[4][0]).extrude(HIGH + BOSS[1] - 1.4), on(0.0).center(PEG[0], -PEG[1]).circle(1.55).extrude(HIGH - 0.8),
            *(on(0.0).center(-back, s * high).circle(1.55).extrude(HIGH - 0.8) for s in (-1.0, 1.0)),
            *(on(-2.0 * HIGH).center(a, -b).circle(INSERT[3][0]).extrude(HIGH + SHELL + INSERT[3][1] + 0.4) for a, b in SCREWS),
            *(on(-2.0 * HIGH).center(a, -b).circle(1.6).extrude(3.0 * HIGH - SHELL - 1.0) for a, b in SCREWS),
            on(-form.BOOM_R - WALL - EAR[1] - 1.0).center(0.5 * (near + far) - 3.0, 0.0).rect(far - near + 2.0, SLIT).extrude(EAR[1] + WALL + 8.0),
            facing(0.0).center(0.5 * (near + far), 0.0).circle(1.55).extrude(60.0)]
    whole: Any = hollow.val()
    tools: list[Any] = [v for tool in cuts for v in tool.vals()]
    pieces: list[Any] = cq.Workplane(obj=whole.cut(*tools)).solids().vals()
    return cq.Workplane(obj=max(pieces, key=lambda piece: piece.Volume()))


def _belly(x):
    """How far under the boom's line the lid's outside lies on it at `x`: the flat's, or where the fairing rounds down, its own.
    known(shape: where the fairing ends, `_fairing`)."""
    return HIGH if x >= FLAT else HIGH - 0.4 + (form.BOOM_R + WALL - HIGH + 0.4) * (FLAT - x) / (FLAT - TUBE_END + 1.0)


@functools.cache
def lid():
    """The lid: all of the housing under the belt's room from past the rollers to the point, solid where the fairing rounds down onto
    it, the shaft's lower bearing in its foot, the holes of all that goes through it. known(shape: its edge by the tube)."""
    import cadquery as cq
    foot, (px, pz), (back, high) = TOWER[0], PIVOT, form.ROLLER_AT
    plate = _whole()[0].intersect(_lidded(0.15))
    cuts = [on(foot - 1.0).circle(SHAFT[0] + 0.3).extrude(30.0), on(foot - 1.0).circle(BEARING[0]).extrude(BEARING[1] + 1.0), on(-60.0).center(px, -pz).circle(2.15).extrude(60.0),
            _sunk((px, -HIGH, pz), (0.0, 1.0, 0.0), 4, EASE),
            on(0.8 - HIGH).center(PEG[0], -PEG[1]).circle(1.55).extrude(HIGH), *(on(0.8 - HIGH).center(-back, s * high).circle(1.55).extrude(HIGH) for s in (-1.0, 1.0)),
            *(on(-60.0).center(a, -b).circle(1.6).extrude(60.0) for a, b in SCREWS),
            *(_sunk((a, -_belly(a), b), (0.0, 1.0, 0.0), 3, EASE) for a, b in SCREWS)]
    whole: Any = plate.val()
    tools: list[Any] = [v for tool in cuts for v in tool.vals()]
    pieces: list[Any] = cq.Workplane(obj=whole.cut(*tools)).solids().vals()
    return cq.Workplane(obj=max(pieces, key=lambda piece: piece.Volume()))


@functools.cache
def pins():
    """The metal in it: the peg, the spacer under the fixed roller, the lid's countersunk screws in their inserts, the arm's lock in its
    own. known(shape: a thread's room, a head's under its face)."""
    (back, high), room, (px, pz) = form.ROLLER_AT, HIGH - 0.9, PIVOT
    out = on(-room).center(PEG[0], -PEG[1]).circle(1.5).extrude(2.0 * room)
    for a, b in SCREWS:
        deep = _belly(a)
        out = out.add(screw((a, -deep, b), (0.0, 1.0, 0.0), 3, deep - HIGH + SHELL + INSERT[3][1]))
        out = out.add(on(SHELL - HIGH + 0.3).center(a, -b).circle(INSERT[3][0]).circle(1.55).extrude(INSERT[3][1]))
    top = HIGH + BOSS[1] - 1.5
    out = out.add(screw((px, -HIGH, pz), (0.0, 1.0, 0.0), 4, HIGH + top - 0.6))
    out = out.add(on(HIGH - SHELL).center(px, -pz).circle(INSERT[4][0]).circle(2.05).extrude(INSERT[4][1]))      # the arm's post bears on it: it cannot be drawn out
    return out.add(on(SHELL - HIGH + 0.05).center(-back, high).circle(3.4).circle(1.6).extrude(HIGH - SHELL - 0.5 * form.WIDE - 0.9))


def bedded(solid, which):
    """`solid` as it is printed, y up off its bed at 0: the 'cowl' stood on its socket, the 'lid' on its inside."""
    turned = solid.rotate((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 90.0) if which == 'cowl' else solid.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 180.0)
    return turned.translate((0.0, -min(v.BoundingBox().ymin for v in turned.vals()), 0.0))
