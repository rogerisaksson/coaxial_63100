"""The heliquad's air: scoops on its back, grilles there and in its belly, shrouds over the fins.

    pieces = heliquad_scoops.laid()                       # {name: (group, ink's name, solid)}: scoops, grilles, the pack's scoop, shrouds
    under, cuts = heliquad_scoops.pockets(back=True)      # what the back's skin has under its scoops and what is cut in it for them, or the belly's

Each is a print of its own in carbon-filled nylon, stood on its open end with no support, and glued into a pocket in the skin (`scooped`). A scoop stands on the
back ahead of each board, the one behind the dome as a racing car's airbox: its lip stands off the skin and leaves the slow air that creeps along it
outside. The board behind it is a wall across the hull; on its sink's fins lies a shroud, a tray a millimetre thick printed on its lid, and over an inner one, between the frame's hump and the scoop, a collar of four
walls, so what comes in goes down between the fins from end to end, not round them; what the collar does not take goes round the motors. In the belly
a grille a motor lets it out (`louvred`), its slats leaning aft, so that what flies by draws on them. The pack has a scoop of its own between the skids: in ahead, up through the box's floor, along the
pack's underside and its sides, and out through a nozzle aft.
"""
import functools
import math
from typing import Any

from machine.aircraft import heliquad_form as form
from tools.render import heliquad_hull as hull, heliquad_placed as plates, louvred, scooped
from tools.render.sketched import across, facing, on

#: A scoop's length; how far ahead of the middle of its board's fins its lip stands, for a drive ahead of its boom, whose fins the air
#: meets before its motor, and for one behind, whose motor it meets first: the way in lies over both; its sections from the lip back: how far back, of its length; its height
#: over the skin, half its width at the skin, how much of its head's edges is cut off, mm (`scooped`).
LONG, LEAD = 92.0, {1.0: 26.0, -1.0: 62.0}
SCOOPED = ((0.0, 23.0, 28.0, 7.0), (0.58, 21.0, 26.5, 7.0), (1.0, -2.0, 14.0, 4.0))
#: The grilles in the belly, a leaf a motor (`louvred`): from where to where along the hull, half its breadth aft and ahead. As broad as the belly is flat, for they are printed lying on their
#: outside; clear of the skids' bows and of the frame's end plates; as long as from a board's fins to past its motor's turning bell, that has six windows, open ahead and at its rim, and throws out there what it draws through its windings. On the back, over
#: either knot, amid two scoops and clear of the sleeve its prints are glued on, one that lets the warm air up and out as the craft hovers or stands.
LEAVES = {name: louvred.Leaf(low, low + 86.0, 12.5, 17.4) for name, low in (('FL', 312.0), ('FR', 129.0), ('RR', -378.0), ('RL', -215.0))}
BACKED = {'ahead': louvred.Leaf(231.0, 282.6, 24.0, 28.0), 'aft': louvred.Leaf(-306.0, -253.0, 24.0, 28.0)}
#: The pack's: (where along the hull, its depth, half its width at the skin, what is cut off its edges), from its mouth to its nozzle.
PACKED = ((97.0, 18.0, 29.0, 6.5), (48.0, 25.0, 32.0, 8.0), (-20.0, 25.0, 32.0, 8.0), (-93.0, 13.0, 25.0, 5.5))
#: The gap under a scoop's lip and how far back that goes, for a drive ahead of its pair's middle, whose way in to the fins begins right behind it, and for one behind; the
#: pack's, whose back is as much flatter as its mouth is raked; half the breadth of the way cut through the skin.
GAP, PACK_GAP, WAY = {1.0: (3.2, 5.5), -1.0: (3.2, 12.0)}, (3.2, 24.0, 2.2), 20.0
#: How far an inlet's mouth is raked, its lower lip ahead, deg: it leans 3 deg ahead at 40 km/h, 15 as it hurries, 30 at its fastest.
BITE = 20.0
#: How long a scoop's way through the skin is: the skin of the frame's barrels bears, so no longer than the air asks; from where to where off the hull's middle the pack's scoop opens up into it, ahead and aft.
OPENED, RISES = 46.0, (58.0, 6.0)
#: A vane's edge's height over the skin, and how far ahead of its foot that is for each mm up, for a drive ahead of its boom and for one behind: there it reaches out to where
#: the air has not yet bent down to the motor.
VANED, SWEPT = 11.5, {1.0: 1.0, -1.0: 2.0}
#: How deep the sill over a shroud's lid is, mm: no more than hangs of itself as the scoop is printed.
SILL = 3.4
#: How far that wall leans along the hull for each mm it goes down: as printed, stood on the raked mouth, 45 degrees.
LEANT = 1.0 / math.tan(math.radians(44.0 - BITE))
#: The shroud's wall, what it has over the fins, how near the skin its funnel ends and half that's breadth, how far under the drive's axis it goes, what it keeps off a supply terminal's middle and a phase's for
#: the boots there, off a part it would touch, round a rod's nut and
#: round the trunk's middle.
THIN, OVER, NEAR, FUNNEL, FOOTED, BOOTED, CLEAR, NUTTED, HOSED = 1.2, 0.4, 3.2, 21.0, 61.0, 8.4, 0.6, 5.2, 8.6
#: How high a shroud goes, right over its board's rim and under a hump: on from there its collar leads up to the scoop; a slot in a hump between the two: its breadth and the rib's
#: beside it.
SPLIT, SLOT = 59.0, (5.6, 3.4)
#: How much further off the fins the shroud's lid stands for each mm up from its foot: 6 mm at the skin, where all the air comes in, and none where the last of it has gone down between
#: them. With 2.6 mm a third as much air came down the foremost's.
TAPER = 6.0 / 125.0


#: How far the middle of a sink's fins is over its board's bare side, mm.
FINNED = 9.5


def fins_z(row):
    """Where along the hull the middle of the fins of a rotor's (`form.ROTORS`) board's sink is."""
    _name, _side, end, ahead = row
    return form.drive_z(end, ahead, form.BOARD_Z + FINNED)


#: The scoops' lips by their rotors.
INTAKES = {row[0]: fins_z(row) + LEAD[row[3]] for row in form.ROTORS}


#: The heliquad's hull as what its scoops stand on.
SKIN = scooped.Skin(hull.form, lambda z: form.rib(z)[2], lambda z: form.rib(z)[3], hull.WALL)


def _rows(name):
    """The rows of a rotor's board's scoop."""
    return [(INTAKES[name] - part * LONG, *row) for part, *row in SCOOPED]


def _hole(row):
    """The hole through the skin under a rotor's (`form.ROTORS`) board's scoop, from its lip's floor on."""
    far = INTAKES[row[0]] - sum(GAP[row[3]]) - 1.0
    return WAY, far - OPENED if row[3] > 0.0 else walls(row)[1] - 1.5 * THIN, far


@functools.cache
def _sunk():
    """How far off its board's bare face the sink begins, and ends."""
    from tools.render import board_solid
    solids: list[Any] = board_solid.sink().vals()
    boxes = [solid.BoundingBox() for solid in solids]
    return min(box.ymin for box in boxes), max(box.ymax for box in boxes)


def walls(row, y=None):
    """Where along the hull the shroud over a rotor's (`form.ROTORS`) board's fins has its two walls at the height `y`, right under the skin where none is told: the one over the
    board's rim, and its lid, that leans (TAPER), each from there on THIN away from the board."""
    foot, top = _sunk()
    lid = form.BOARD_Z + top + OVER
    y = form.rib(form.drive_z(row[2], row[3], lid))[2] - hull.WALL - NEAR if y is None else y
    return form.drive_z(row[2], row[3], form.BOARD_Z + foot), form.drive_z(row[2], row[3], lid + TAPER * (y + FOOTED - form.BOOM_Y))


def _lidded(row, more):
    """All that lies on the board's side of the shroud's lid, `more` mm outside its inside."""
    ends = [(y, walls(row, y)[1] + row[3] * more) for y in (form.BOOM_Y - 2.0 * FOOTED, form.BOOM_Y + 2.0 * FOOTED)]
    wall = walls(row)[0] - row[3] * 2.0 * THIN
    return across(-hull.OUT).polyline([*ends, (ends[1][0], wall), (ends[0][0], wall)]).close().extrude(2.0 * hull.OUT)


def _vanes(row):
    """The two vanes in a rotor's (`form.ROTORS`) scoop, (where the foot is, how deep, how high, how far swept) each, over the shroud's two walls: over the one on the board's rim that
    which parts the air - on the fins' side of it, under it where the air meets them before the motor and over it where it meets the motor first, it goes down between them, and the
    rest to the motor -, and over its lid a sill. known(shape: the sill's inside the hole's end)."""
    (wall, lid), ahead, deep = walls(row), row[3], hull.WALL + NEAR - 0.4
    if ahead > 0.0:
        return (wall + THIN, deep, VANED, SWEPT[ahead]), (lid + THIN, deep, GAP[ahead][0], 1.0)
    swept, inside = SWEPT[ahead], 0.5 * (scooped.GLUE + scooped.RAIL[0])
    return (wall - THIN + scooped.WALL * math.hypot(1.0, swept), deep, VANED, swept), (_hole(row)[1] + inside + scooped.WALL, SILL, 0.0, 0.0)


#: The pack's scoop's two holes, ahead and aft.
RISEN = tuple((WAY, *sorted((way * RISES[0], way * RISES[1]))) for way in (1.0, -1.0))


def let():
    """[(half its breadth, from where, to where along the hull)] of the openings through the belly, the grilles' and the pack's."""
    return [louvred.way(leaf) for leaf in LEAVES.values()] + list(RISEN)


def pockets(back):
    """([what the skin of the back has under its scoops and its grilles, or the belly's under its own and the pack's scoop], [what is cut in it for them])."""
    laid_ = [louvred.pocket(SKIN, leaf, below=not back) for leaf in (BACKED if back else LEAVES).values()]
    if back:
        laid_ += [scooped.pocket(SKIN, _rows(row[0]), [_hole(row)], gap=GAP[row[3]]) for row in form.ROTORS]
    else:
        laid_ += [scooped.pocket(SKIN, PACKED, RISEN, below=True, gap=PACK_GAP)]
    return [under for under, _cuts in laid_], [cut for _under, cuts in laid_ for cut in cuts]


def _packed():
    """The pack's scoop: a mouth ahead, a nozzle aft, and a wall aslant between the way in and the way out that leads the air up into the hull and down out of it again.
    known(shape: how far past the scoop its halves are laid, up into the hull and along it, mm)"""
    skin, wide, wall = form.rib(0.0)[3], 2.0 * hull.OUT, scooped.WALL

    def aslant(way):
        """All that lies on the wall's side ahead (`way` 1) or aft of it, the wall leaning so that air going aft is led up ahead of it and down behind."""
        return across(-hull.OUT).polyline([(skin + 8.0, wall * way - LEANT * 8.0), (skin - 50.0, wall * way + LEANT * 50.0), (skin - 50.0, way * 400.0), (skin + 8.0, way * 400.0)]).close().extrude(wide)
    longer = [(z + (0.0 if k < len(PACKED) - 1 else -5.0), *row) for k, (z, *row) in enumerate(PACKED)]
    inside = scooped.room(SKIN, longer, True, PACK_GAP)
    return scooped.scoop(SKIN, PACKED, RISEN, below=True, gap=PACK_GAP, bite=BITE, rooms=[inside.intersect(aslant(1.0)), inside.intersect(aslant(-1.0))])


def _plan(inner, outer, out, more):
    """The outline of the way through a shroud, `more` mm outside it: (across, up) from its inner side at the belly round to its outer, `out` the side of the hull its fins
    are on. known(shape: its corners over the fins and up to the scoop)."""
    y, half, inside, outside = form.BOOM_Y, FUNNEL, inner - 0.6 - more, outer + 0.8 + more
    return [(out * x, y + v) for x, v in ((inside, -FOOTED), (inside, 43.0), (-half - more, 56.0 + 0.3 * more), (-half - more, 132.0), (half + 6.0 + more, 132.0), (half + 8.0 + more, 47.0), (
        outside, 30.0), (outside, -FOOTED))]


def _cased(name, more):
    """(the outside of the shroud over the sink of the drive of rotor `name`, `more` mm outside it; its hollow; from where to where across the hull its fins lie, `out` the side they
    are on: (inner, outer, out))."""
    import cadquery as cq
    from tools.render import board_solid
    row = next(row for row in form.ROTORS if row[0] == name)
    _name, _side, end, ahead = row
    solid = plates.placed(board_solid.sink().translate((0.0, form.BOARD_Z, 0.0)), plates.driven(end, ahead))
    bodies: list[Any] = solid.vals()
    box = cq.Compound.makeCompound(bodies).BoundingBox()
    out = 1.0 if box.xmax + box.xmin > 0.0 else -1.0                         # the side of the hull its fins are on
    inner, outer = sorted((out * box.xmin, out * box.xmax))
    back, lid = walls(row)
    long = lid - back + ahead * 3.0 * THIN
    slab = facing(back).polyline(_plan(inner, outer, out, THIN + more)).close().extrude(long).intersect(_lidded(row, THIN + more))
    way = facing(back - ahead).polyline(_plan(inner, outer, out, 0.0)).close().extrude(long).intersect(_lidded(row, 0.0))
    return slab, way, (inner, outer, out)


def _wayed(name):
    """(the row of rotor `name`; how high its collar stands, on the hump over an inner drive: over an outer one the skin lies right on its shroud)."""
    return next(row for row in form.ROTORS if row[0] == name), hull_top() + 0.1


def hull_top():
    """How high the frame's humps are over the inner drives."""
    from tools.render import heliquad_barrel as barrel
    return barrel.HUMP[3]


def grilled(name):
    """What is cut in a hump over the fins of the inner drive of rotor `name`: slots along the hull no broader than a printer bridges, their ends round, as long as the way to the fins is.
    known(shape: how far through the lid they go, of its thickness)"""
    row, _foot = _wayed(name)
    _slab, _way, (_inner, _outer, out) = _cased(name, 0.0)
    ends, (wide, rib) = walls(row, hull_top()), SLOT
    low, high = -FUNNEL, FUNNEL + 6.0
    many = int((high - low + rib) / (wide + rib))
    first = 0.5 * (low + high) - 0.5 * (many - 1) * (wide + rib)
    return [on(hull_top() - 5.0 * THIN).pushPoints([(out * (first + k * (wide + rib)), -0.5 * sum(ends)) for k in range(many)]).slot2D(abs(ends[1] - ends[0]) - THIN, wide, 90.0).extrude(10.0 * THIN)]


def lid_up(name):
    """Which way is up for the shroud of rotor `name` as it is printed, on its lid."""
    row, _foot = _wayed(name)
    long = math.hypot(1.0, TAPER)
    return 0.0, TAPER / long, -row[3] / long


def _shroud(name):
    """The shroud over the sink of the drive of rotor `name`: a lid over the fins, a side along either edge of the sink's, from the grille in the belly to right over the board's rim,
    open at both ends; cut out round the boots, the parts, the rods' nuts and the trunk that go through it. known(shape: a cut's height)."""
    from tools.render import board_parts, heliquad_barrel as barrel, heliquad_wired as wired
    row = next(row for row in form.ROTORS if row[0] == name)
    _name, _side, end, ahead = row
    at, face, back = plates.driven(end, ahead), form.BOARD_Z, walls(row)[0]
    slab, way, _fins = _cased(name, 0.0)

    def clear(x, z, wide, long):
        """A box right through at (`x`, `z`) of the board."""
        return plates.placed(on(face).center(x, -z).rect(wide, long).extrude(40.0), at)
    cuts = [clear(x + 0.5 * (reach + 5.0), z, reach + 5.0 + 2.0 * BOOTED, 2.0 * BOOTED) for (x, z), reach in zip(board_parts.SUPPLY, wired.OUTS)]
    cuts += [clear(x, z - 0.5 * (reach + 5.0), 2.0 * BOOTED, reach + 5.0 + 2.0 * BOOTED) for (x, z), (_ink, reach) in zip(board_parts.PHASES, wired.PHASED)]
    cuts += [clear(x, z, a + 2.0 * CLEAR, b + 2.0 * CLEAR) for x, z, a, b, _high in board_parts.standing()]
    cuts += [facing(back - ahead * 20.0).pushPoints(barrel.rods()).circle(NUTTED).extrude(ahead * 40.0)]
    cuts += [facing(back - ahead * 20.0).center(*plates.TRUNK).circle(HOSED).extrude(ahead * 40.0)]
    if end * ahead < 0.0:                                                    # the skids' bolts' bosses in the frame, right before it
        (half, high), gap = barrel.BOLSTER, 2.0 * CLEAR
        cuts += [on(-hull.OUT).center(side * hull.BOLTS[0], -end * (abs(form.BOW_Z[0]) + 12.0)).rect(2.0 * (half + gap), 24.0 + 2.0 * (half + 1.0)).extrude(hull.OUT + high + gap) for side in (1.0, -1.0)]
    low = on(-hull.OUT).rect(4.0 * hull.OUT, 12.0 * hull.OUT).extrude(hull.OUT + SPLIT)
    whole: Any = plates.less(slab.cut(way).intersect(low).intersect(hull.form(hull.WALL + NEAR)), cuts)
    return whole.newObject([max(whole.val().Solids(), key=lambda v: v.Volume())])


def _collar(name):
    """The collar that leads the air from the scoop of rotor `name`, an inner drive's, to its shroud: four walls straight up, from the hump to under the skin."""
    row, foot = _wayed(name)
    slab, way, _fins = _cased(name, 0.0)
    back = walls(row)[0]
    room = way.intersect(hull.slab(*sorted((back + row[3] * THIN, back + row[3] * 100.0))))
    return slab.cut(room).intersect(on(foot).rect(4.0 * hull.OUT, 12.0 * hull.OUT).extrude(hull.OUT)).intersect(hull.form(hull.WALL + NEAR))


def grilles_up():
    """{a grille's name: which way is up as it is printed, on its outside}."""
    return {'grille %s' % name: louvred.lies(SKIN, leaf, below) for leaves, below in ((LEAVES, True), (BACKED, False)) for name, leaf in leaves.items()}


@functools.cache
def laid():
    """{name: (its group, its ink's name, its solid)}: the scoops and the grilles, on the skin, and the shrouds in it."""
    out = {'shroud %s' % row[0]: ('inside', 'printed', _shroud(row[0])) for row in form.ROTORS}
    out.update({'collar %s' % row[0]: ('inside', 'printed', _collar(row[0])) for row in form.ROTORS if row[2] * row[3] < 0.0})
    for row in form.ROTORS:
        out['scoop %s' % row[0]] = ('skin', 'printed', scooped.scoop(SKIN, _rows(row[0]), [_hole(row)], gap=GAP[row[3]], bite=BITE, vanes=_vanes(row)))
    for leaves, below in ((LEAVES, True), (BACKED, False)):
        out.update({'grille %s' % name: ('skin', 'printed', louvred.grille(SKIN, leaf, below)) for name, leaf in leaves.items()})
    return {**out, 'pack scoop': ('skin', 'printed', _packed())}
