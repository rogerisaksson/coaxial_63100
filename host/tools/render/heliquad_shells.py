"""The heliquad's hull as it opens and is printed: a tub, and two halves that slide apart.

    pieces = heliquad_shells.shell()          # {name: (its group, its ink's name, CadQuery solid)}, mm, in the craft's axes, shut
    prints = heliquad_shells.prints()         # {name: solid} parted for a printer BED mm tall, each as it lies in the craft

Amid the hull the tub is the frame itself (`heliquad_barrel`); its nose and its tail are screwed to that. The upper half ahead slides on ahead and the one behind slides aft, TRAVEL each, on dovetails in the tub's edge,
till the pack lies open between them, and neither comes off: a screw in each groove's end stops them, put in from outside. Pushed together they meet at PART,
the one's collar in the other over a soft strip, and a quarter turn lock a side, a racing bodywork's, holds them: a stud in the skin of the one
ahead, its ring turned by a finger, goes round a wire behind the other's collar and draws the two together. What would pull the halves apart is
a flip, 25 rad/s at a quarter of a metre: 150 m/s^2, 20 N on a half and the air as much again. The studs stand across that pull, and nothing
in it turns them. At nose and tail a hook on each half goes over a pin in the tub as it shuts, so an end neither lifts nor goes on past
its place: the halves are shut between two pins and by each other. All that opens them is reached from outside.

Between them lies the dome, one piece of clear plastic over the pack and the electronics, held by nothing but the halves shut (`dome`).

Each is printed stood on its end, nothing hanging out past 45 degrees: rails, collars and lips run along the hull, a hook's and a
rail's lower end are cut aslant.
"""
import functools
import math
from typing import Any

from machine.aircraft import heliquad_form as form
from tools.render import domed, heliquad_glass as glass, heliquad_hull as hull, heliquad_placed as plates, heliquad_scoops as scoops
from tools.render.heliquad_housing import drilled, screw
from tools.render.sketched import across, facing, on, rod

#: Where the upper halves meet and how far each slides; half the gap between them and the tub.
PART, TRAVEL, GAP = 8.0, 120.0, 0.3
#: A groove's rail on the tub: how far in from the middle its inner face is, its foot and its top's height, where the skin is; how far along it runs, aft and ahead; the
#: tongue's block over it is so high; a tongue's near and far end off PART.
RAIL, RUNS, BLOCK, TONGUE = (59.5, 26.5, 31.7, 68.5), (-206.0, 206.0), 35.9, (14.0, 76.0)
#: ... and what of it the barrels' hump grows out of (`heliquad_barrel`): broader in and deeper, to bear.
RAILED = (57.0, 24.5, 31.7, 68.5)
#: A dovetail's half width at its neck and at its foot, its depth, its middle from the hull's; what a tongue has of play.
TAILED, PLAY = (1.5, 2.5, 3.2, 63.0), 0.25
#: The collar on the half behind, that goes into the one ahead: how far, its wall; the gap round it.
COLLAR, COLLAR_WALL, ROUND = 14.0, 1.5, 0.15
#: A quarter turn lock: how far ahead of PART it stands and its height; its stud's head's radius and how proud that is, its shank's radius and how far in it
#: goes; its ring's radius and wire; the wire behind the collar that its hook goes round: its radius, how far in it lies, half its length, of that what is straight.
LOCK, STUD, LOOP, CATCH = (7.4, 47.0), (6.6, 1.5, 3.0, 8.6), (4.8, 0.8), (0.9, 6.8, 10.0, 0.55)
#: The hooks: where along the hull, how thick, how far in from the wall; the pins they go over: their radius, how far under the belt line.
HOOKS, HOOK, HUNG, PIN = (414.0, -418.0), 3.0, 10.5, (1.5, 8.0)
#: The tabs inside the tub's edge past the booms, that the halves' ends lie round: where along, clear of the hooks, how long, how high they
#: stand, their wall. Where along the hull a stop goes into each end of a groove.
LIPS, LIP_LONG, LIP, LIP_WALL = (366.0, 400.0, -345.0, -374.0, -403.0, -444.0), 8.0, 4.0, 1.6
STOPS = (-202.5, 202.5)
#: The dome's opening's right side, from its point aft: (out from the middle, ahead of PART);
#: the dome's pane, a clear print's, its rim down to its flange and that; how broad the flange is under the skin, what it has of air to the skin and at its edge.
DOME, PANE, RIMMED, FLANGE, EASE = ((0.0, 52.0), (44.0, 0.0), (44.0, -58.0), (20.0, -112.0)), 2.0, 1.4, 3.5, 0.2
#: The frame round it: how wide and how high it stands.
BEZEL, BEZEL_UP = 4.5, 1.6
#: How tall a print may stand, mm, a common printer's 256 less a skirt; where the tub's nose and the halves are parted for it; a sleeve glued in over a cut.
BED, TUB_AT, UPPER_AT, SLEEVE, SLEEVE_WALL = 250.0, (292.0,), (-227.0, 208.0), 12.0, 1.4
#: The rim inside the end of the tub's nose and of its tail that is screwed to a barrel's plate: how broad and how thick, under the clamps; its screws, (x, y) on the right.
RIM, FIXED = (9.0, 3.0, -26.0), ((50.0, -30.4), (36.0, -42.1), (12.0, -55.0))


def _joined(solid, more, shapes=()):
    """`solid` and all of `more`, and the bare `shapes`, grown together at once: one after the other they took many times as long."""
    return solid.newObject([solid.val().fuse(*(v for one in more for v in one.vals()), *shapes)])


def _belt(z):
    """The belt line's height at `z`."""
    return form.rib(z)[1]


def _shell(outer, inner):
    """What lies between the form `outer` mm in from the skin and `inner` mm in."""
    return hull.form(outer).cut(hull.form(inner))


def _planned(points, low, high):
    """A prism up from `low` to `high` on a plan's corners (x, z), and its mirror on the left."""
    return on(low).polyline([(x, -z) for x, z in points]).close().extrude(high - low).union(
        on(low).polyline([(-x, -z) for x, z in points]).close().extrude(high - low))


def _tailed(low, high, more, slant):
    """The two dovetails from `low` to `high` along the hull, `more` wider all round, their ends cut `slant` mm aslant."""
    neck, foot, deep, x = TAILED
    top = RAIL[2] + GAP + 0.5
    shape = [(neck + more, top), (neck + more, RAIL[2]), (foot + more, RAIL[2] - deep + (0.0 if more else PLAY)), (-foot - more, RAIL[2] - deep + (0.0 if more else PLAY)),
             (-neck - more, RAIL[2]), (-neck - more, top)]
    solid = facing(low).polyline([(x + u, y) for u, y in shape]).close().extrude(high - low).union(
        facing(low).polyline([(-x + u, y) for u, y in shape]).close().extrude(high - low))
    if not slant:
        return solid
    return solid.intersect(across(-hull.OUT).polyline([(top, low), (top, high), (RAIL[2] - deep - 0.1, high - slant), (RAIL[2] - deep - 0.1, low + slant)]).close().extrude(2.0 * hull.OUT))


def _rails():
    """The tub's edge's two rails, a groove in each, their inner corners cut aslant. known(shape: that cut)."""
    inside, foot, top, wall = RAILED
    low, high = RUNS
    plan = [(90.0, low), (wall, low), (inside, low + wall - inside), (inside, high - wall + inside), (wall, high), (90.0, high)]
    return _planned(plan, foot, top).intersect(hull.form(0.5 * hull.WALL)).cut(railed())


def railed():
    """The two grooves the halves' tongues slide in, as what is cut for them. known(shape: how far past their ends)"""
    return _tailed(RUNS[0] - 1.0, RUNS[1] + 1.0, PLAY, 0.0)


def walled():
    """The skin as it is with no pylon on it and no cut in it."""
    return _shell(0.0, hull.WALL)


def _tongues(way):
    """The two tongues under the half ahead (`way` 1) or behind (-1), each hung in its groove from a block in the skin's corner. known(shape: a sheet
    wider and longer than the hull, that cuts them off at the block's top)"""
    near, far = sorted(PART + way * q for q in TONGUE)
    inside, *_high, wall = RAIL
    plan = [(90.0, near), (wall, near), (inside, near + wall - inside), (inside, far - wall + inside), (wall, far), (90.0, far)]
    block = _planned(plan, RAIL[2] + 2.0 * GAP, BLOCK).intersect(hull.form(0.5 * hull.WALL))
    return block.union(_tailed(near + 7.0, far - 7.0, 0.0, 4.6).intersect(on(0.0).rect(300.0, 1200.0).extrude(BLOCK - 1.0)))


#: Half the gap where the two halves meet, mm.
MEET = 0.2


def _collar():
    """The half behind's collar, that goes COLLAR into the half ahead under its skin: off the tongues and off the dome's flange."""
    whole, steps = ROUND + COLLAR_WALL, 4
    ring = _shell(hull.WALL + ROUND, hull.WALL + whole).intersect(hull.slab(PART - 8.0 + whole, PART + COLLAR))
    root = _shell(0.5 * hull.WALL, hull.WALL + whole).intersect(hull.slab(PART - 8.0 + whole, PART - MEET))
    for k in range(1, steps):                                                       # grown out of the skin a step at a time, that a print can stand
        more = whole * k / steps
        root = root.union(_shell(0.5 * hull.WALL, hull.WALL + more).intersect(hull.slab(PART - 8.0 + more - whole / steps, PART - 8.0 + whole)))
    return ring.union(root).cut(hull.under(-BLOCK + _belt(PART) - 1.0)).cut(_glazed(FLANGE + 1.0))


def _skinned(y, z, inside=0.0):
    """How far out the skin is at the height `y` at `z`, `inside` mm in from it."""
    return form.half_at(z, y) - inside


def _locked(side):
    """The plane a lock lies in on the skin's right or left: its first way ahead along the hull, its third straight out of the skin."""
    import cadquery as cq
    off, y = LOCK
    z, step = PART + off, 1.0
    lean = (_skinned(y + step, z) - _skinned(y - step, z)) / (2.0 * step)
    return cq.Plane(origin=(side * _skinned(y, z), y, z), xDir=(0.0, 0.0, 1.0), normal=(side, -lean, 0.0))


def _both(solid):
    """`solid`, a part of a lock in its own plane, on the right and on the left."""
    import cadquery as cq
    return cq.Workplane().newObject([v for side in (1.0, -1.0) for v in plates.placed(solid, cq.Location(_locked(side))).vals()])


def _studs():
    """The two locks' studs in the skin of the half ahead, shut: a domed head with its slot, its ring laid in a groove round it, a shank to over the wire and on
    past it a hook, a quarter of the shank: turned a quarter it lets the wire by. known(shape: the head's round and its slot)."""
    import cadquery as cq
    (r, proud, shank, deep), (loop, wire), (catch, low, _half, _share) = STUD, LOOP, CATCH
    neck, up = low - catch - 0.2, proud + 0.25

    def round_(more):
        """The ring as a torus, `more` round it."""
        return cq.Workplane(obj=cq.Solid.makeTorus(loop, wire + more, cq.Vector(0.0, 0.0, up), cq.Vector(0.0, 0.0, 1.0)))
    head = facing(0.05).circle(r).extrude(proud).edges('>Z').fillet(1.0).cut(facing(proud - 0.75).rect(1.6, 2.0 * (loop - 1.2)).extrude(2.0)).cut(round_(0.05))
    hook = facing(-deep).circle(shank).extrude(deep - neck).intersect(facing(-deep).center(-catch - 0.1 - 0.5 * shank, 0.5 * shank).rect(shank, shank).extrude(deep))
    return _both(head.union(facing(-neck).circle(shank).extrude(neck + 0.1)).union(hook).add(round_(0.0)))


def _studded(on_=0.0):
    """What is cut for the studs' shanks, 0.4 round them: a hole, or `on_` that far a slot open ahead, for the collar slides off past them.
    known(shape: that room, mm)"""
    r, deep = STUD[2] + 0.4, STUD[3] + 1.0
    room = facing(-deep).circle(r).extrude(2.0 * deep)
    if on_:
        room = room.union(facing(-deep).center(0.5 * on_, 0.0).rect(on_, 2.0 * r).extrude(2.0 * deep))
    return _both(room)


def _catches():
    """What the studs hook: a sprung wire behind the collar a side, across its slot, bent back to a rivet at each end. known(shape: a rivet's head)."""
    import cadquery as cq
    (r, low, half, share), (off, y), plane, edge = CATCH, LOCK, _locked(1.0), 2.2
    z, up, out = PART + off, plane.zDir, plane.yDir.y
    falls = [(_skinned(y + q * out, z) - _skinned(y, z)) * up.x + q * out * up.y for q in (half + edge, -half - edge)]      # a facet on, the skin falls away behind the plane
    foot = min(falls) - hull.WALL - ROUND - COLLAR_WALL - 0.1
    wire = rod((0.0, share * half, -low), (0.0, -share * half, -low), r)
    for q in (1.0, -1.0):
        bend, end = (0.0, q * share * half, -low), (0.0, q * half, foot - 0.6)
        wire = wire.union(rod(bend, end, r)).union(cq.Workplane('XY').sphere(r).translate(bend)).union(facing(foot - 1.2).center(0.0, q * half).circle(edge).extrude(1.2))
    return _both(wire)


def hooks():
    """The halves' four hooks, by the nose and by the tail, prints of their own, glued on the halves' walls: a plate down inside the tub, slit from the side that shuts, over the pin
    there, and an arm from it out to the wall; it lies on the plate as it is printed. known(shape: a plate's outline round its slit, the glue's room)."""
    import cadquery as cq
    out = []
    for z in HOOKS:
        way, y = math.copysign(1.0, z), _belt(z) - PIN[1]
        x, top = _skinned(y, z) - hull.WALL - HUNG, PIN[1] + 12.0
        for side in (1.0, -1.0):
            plate = across(side * (x - 0.5 * HOOK)).polyline([(y + v, z + u) for u, v in ((-9.0, -4.0), (9.0, -4.0), (9.0, top), (-9.0, top))]).close().extrude(side * HOOK)
            slit = across(side * (x - HOOK)).center(y, z - way * 12.0).rect(2.0 * PIN[0] + 0.3, 24.0).extrude(side * 2.0 * HOOK).union(
                across(side * (x - HOOK)).center(y, z).circle(PIN[0] + 0.15).extrude(side * 2.0 * HOOK))
            arm = across(side * (x - 0.5 * HOOK)).center(y + 0.5 * (PIN[1] + 2.0 + top), z).rect(top - PIN[1] - 2.0, 18.0).extrude(side * 40.0).cut(hull.under(-1.0))
            out += plate.cut(slit).union(arm).intersect(hull.form(hull.WALL + 0.1)).vals()
    return cq.Workplane().newObject(out)


def _stops(solid=True):
    """The four screws that stop the halves on their grooves' ends, in through the tub's wall from outside, countersunk: a half is taken right off when
    its two are drawn, and nothing has to be reached that it covers. Not `solid`, what is cut for them."""
    import cadquery as cq
    out, y = [], RAIL[2] - TAILED[2]
    for z in STOPS:
        for side in (1.0, -1.0):
            x = _skinned(y, z)
            out += (screw if solid else drilled)((side * x, y, z), (-side, 0.0, 0.0), 3, x - TAILED[3] + TAILED[0]).vals()
    return cq.Workplane().newObject(out)


def stopped():
    """What is cut for the stops, for a barrel that has more behind its skin there."""
    return _stops(False)


def _pins(solid=True):
    """The four pins the hooks go over, or, not `solid`, the bosses in the tub they are glued into, each a drop for the print.
    known(shape: what a hook's plate has beside a boss, how far out that is laid, a pin's fit in it, mm)"""
    out = None
    for z in HOOKS:
        y = _belt(z) - PIN[1]
        x = _skinned(y, z) - hull.WALL - HUNG
        for side in (1.0, -1.0):
            if solid:
                one = rod((side * (x - 3.0), y, z), (side * (x + HUNG - 2.0), y, z), PIN[0])
            else:
                near, r = side * (x + 0.5 * HOOK + 0.6), 4.0
                point = [(r * k * math.cos(b), r * k * math.sin(b)) for k, b in ((0.0, 0.0), (1.0, -0.25 * math.pi), (math.sqrt(2.0), 0.0), (1.0, 0.25 * math.pi))]
                one = across(near).center(y, z).circle(r).extrude(side * 30.0).union(across(near).center(y, z).polyline([(-v, u) for u, v in point]).close().extrude(side * 30.0))
                one = one.intersect(hull.form(0.5 * hull.WALL)).cut(rod((near - side, y, z), (side * (x + HUNG - 1.9), y, z), PIN[0] + 0.05))
            out = one if out is None else out.add(one) if solid else out.union(one)
    return out


def _lips():
    """The tabs inside the tub's edge at nose and tail, that keep the halves' ends from going aside: rooted in its wall under the belt line, a hair
    within the halves' over it. Their ends that are down in the print, ahead, are cut aslant. known(shape: how far down its root goes, how far under the edge, the hair, mm)"""
    out, half = [], 0.5 * LIP_LONG
    for z in LIPS:
        ends = (z - half, z + half)
        edge = min(_belt(q) for q in ends) - GAP - 0.4
        for low, high, skin in ((edge - 5.0, edge, 0.5 * hull.WALL), (edge - 1.0, _belt(z) + LIP, hull.WALL + 0.2)):
            at = [min(_skinned(y, q) for y in (low, high)) for q in ends]
            inside = [min(_skinned(y, q) for y in (edge - 5.0, _belt(z) + LIP)) - hull.WALL - 0.2 - LIP_WALL for q in ends]
            tab: Any = _planned([(at[0] - skin, ends[0]), (at[1] - skin, ends[1]), (inside[1], ends[1]), (inside[0], ends[0])], low, high)
            aslant = across(-hull.OUT).polyline([(edge - 0.6, ends[1]), (edge + 9.4, ends[1] - 10.0), (edge + 9.4, ends[1] + 1.0), (edge - 0.6, ends[1] + 1.0)]).close().extrude(2.0 * hull.OUT)
            out += [v.cut(*aslant.vals()) for v in tab.vals()]
    return out


@functools.cache
def _glazed(past=0.0):
    """The dome's opening stood up over the belt line, `past` mm outside it: an arrow's head, its point ahead, that a print stood on its end closes with no support, and no
    narrower than on from where the halves meet, so each slides off the dome its own way."""
    right = [(x, PART + z) for x, z in DOME]
    flat = hull.over(_belt(PART) + 6.0).polyline([(x, -z) for x, z in right] + [(-x, -z) for x, z in reversed(right[1:])]).close()
    return (flat.offset2D(past, 'intersection') if past else flat).extrude(hull.OUT)


def dome():
    """The dome of clear plastic, one piece, off in a hand: a pane a facet of the hull's, flush with the skin in its opening, a rim down past the skin, a flange out under its
    edge all round. The half behind holds its flange aft, the one ahead over its point as it shuts; that one open, the dome is drawn
    ahead and lifted off."""
    under = hull.WALL + EASE
    edge = _shell(0.0, under + RIMMED).intersect(_glazed(-EASE).cut(_glazed(-EASE - RIMMED)))
    return _shell(0.0, PANE).intersect(_glazed(-EASE)).union(edge).union(_shell(under, under + RIMMED).intersect(_glazed(FLANGE).cut(_glazed(-EASE - RIMMED))))


def _to(way):
    """All of the hull ahead of where the halves meet (`way` 1), or aft of it."""
    far = 4.0 * hull.OUT + form.RIBS[0][0]
    return hull.slab(PART + MEET, PART + far) if way > 0.0 else hull.slab(PART - far, PART - MEET)


@functools.cache
def tub():
    """The tub: all of the skin under the belt line, pockets in it for its ducts and the pack's scoop, its rails, its tabs, the bosses for its hooks' pins."""
    under, cuts = scoops.pockets(False)
    return hull.cut(_joined(hull.skin().intersect(hull.under(GAP)), [_rails(), _pins(False), *under], _lips()), [_stops(False), *cuts])


def fixed():
    """Where the tub's ends are screwed to the barrels' plates, (x, y) in the craft."""
    return [(side * x, y) for x, y in FIXED for side in (1.0, -1.0)]


@functools.cache
def end(way):
    """The tub's nose (`way` 1) or its tail, on from the barrel's plate, with the rim it is screwed on by. known(shape: an M3's hole)"""
    from tools.render import heliquad_barrel as barrel
    near, far, (broad, thick, high) = way * barrel.END, way * (hull.OUT + form.RIBS[0][0]), RIM
    rim = _shell(0.5 * hull.WALL, hull.WALL + broad).intersect(hull.slab(*sorted((near, near + way * thick)))).intersect(on(-hull.OUT).rect(4.0 * hull.OUT, 12.0 * hull.OUT).extrude(hull.OUT + high))
    whole = _joined(tub().intersect(hull.slab(*sorted((near, far)))), [rim])
    start, on_ = near - way, way * (thick + 2.0)
    return hull.cut(whole, [facing(start).pushPoints(fixed()).circle(1.7).extrude(on_), facing(start).center(*plates.TRUNK).circle(plates.TRUNK_R + barrel.EASY).extrude(on_)])


def fixings():
    """The screws of the tub's ends, M3 with a round head. known(shape: a head's radius and height, how far it goes into the plate)"""
    import cadquery as cq
    from tools.render import heliquad_barrel as barrel
    out = []
    for way in (1.0, -1.0):
        face = way * (barrel.END + RIM[1])
        out += facing(face).pushPoints(fixed()).circle(2.8).extrude(way * 2.0).vals() + facing(face).pushPoints(fixed()).circle(1.5).extrude(-way * (RIM[1] + 4.5)).vals()
    return cq.Workplane().newObject(out)


@functools.cache
def half(way):
    """The upper half ahead (`way` 1) or aft: the pockets for its scoops, its tongues, its hooks, the opening round the dome and its frame's bed, the studs' holes, the openings
    for the nose's panes, the holes for its ring's screws, the slots the fins are glued in."""
    under, cuts = scoops.pockets(True)
    skin = hull.cut(hull.skin().intersect(_to(way)).cut(hull.under(-GAP)), [_glazed()])
    more = [_tongues(way), *(one for one in under if way * one.val().Center().z > 0.0)] + ([_collar()] if way < 0.0 else [])
    own = [hull.fins()[0]] if way < 0.0 else [*glass.openings('nose'), domed.holes(glass.SCREWED, hull.LIP).translate((0.0, *form.EYES))]
    return hull.cut(_joined(skin, more), [_studded(COLLAR if way < 0.0 else 0.0), _bezel().intersect(_to(way)), *cuts, *own])


@functools.cache
def _bezel():
    """The frame round the dome, a print of its own in its own colour, glued into a bed half the skin deep."""
    return _shell(-BEZEL_UP, 0.5 * hull.WALL).intersect(_glazed(BEZEL).cut(_glazed()))


def trimmed():
    """{name: (its group, its ink's name, its solid)} of what is on the tub and the halves: the dome and its frame, the nose's panes and its ring, the fins, the pins, the locks, the stops."""
    fins, marks = hull.fins()
    return {'dome': ('glass', 'clear', dome()), 'bezel nose': ('skin', 'accent', _bezel().intersect(_to(1.0))), 'bezel tail': ('skin', 'accent', _bezel().intersect(_to(-1.0))),
            'panes nose': ('glass', 'pane', glass.panes('nose')),
            'mouth': ('skin', 'accent', glass.mouth()), 'mouth screws': ('inside', 'steel', domed.screws(glass.SCREWED, hull.LIP).translate((0.0, *form.EYES))), 'fins': ('skin', 'skin', fins), 'fin marks': ('skin', 'accent', marks),
            'hooks': ('inside', 'printed', hooks()), 'tub screws': ('inside', 'brass', fixings()), 'locks': ('outside', 'steel', _studs()), 'catches': ('inside', 'steel', _catches()), 'hook pins': ('inside', 'steel', _pins()), 'stops': ('outside', 'brass', _stops())}


def shell():
    """{name: (its group, its ink's name, its solid)} of the whole hull, shut."""
    return {'tub nose': ('skin', 'carbon', end(1.0)), 'tub tail': ('skin', 'carbon', end(-1.0)), 'canopy nose': ('skin', 'skin', half(1.0)), 'canopy tail': ('skin', 'skin', half(-1.0)), **trimmed()}


def _parted(solid, planes):
    """`solid` parted across the hull at `planes`, tail to nose."""
    far = 2.0 * (form.RIBS[0][0] - form.RIBS[-1][0])
    at = [-far, *planes, far]
    return [solid.intersect(hull.slab(a, b)) for a, b in zip(at, at[1:])]


@functools.cache
def sleeves():
    """The rings glued in over the cuts, {name: solid}: inside the skin and clear of the glass, the rails and the lips."""
    out = {}
    for which, planes, room in (('tub', TUB_AT, hull.under(LIP + 2.0)), ('canopy', UPPER_AT, None)):
        for z in planes:
            ring = _shell(hull.WALL + 0.1, hull.WALL + SLEEVE_WALL).intersect(hull.slab(z - SLEEVE, z + SLEEVE))
            out['%s sleeve %+.0f' % (which, z)] = ring.intersect(room) if room else ring.cut(hull.under(-LIP - 1.0))
    return out


def prints(nose, tail, ahead, aft):
    """{name: solid} of the hull's prints, none over BED mm tall: the tub's `nose` parted, its `tail`, the half `ahead` and the one `aft`, the sleeves over the cuts."""
    out = {**{'tub nose %d' % k: p for k, p in enumerate(_parted(nose, TUB_AT))}, 'tub tail': tail}
    out.update({'canopy %d' % k: p for k, p in enumerate(_parted(aft, UPPER_AT[:1]) + _parted(ahead, UPPER_AT[1:]))})
    return {**out, **sleeves()}
