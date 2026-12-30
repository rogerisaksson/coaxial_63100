"""The 700 class helicopter's stub wings as CAD solids: a flat print a side, screwed in a shoe.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material)}
    slotted(solid)           # the hood cut for them and for their shoes' screws

They go off with the hood. A wing is a sheet, printed lying, its edges bevelled, drooping a little; its root goes in through the hood's side into a shoe's slot, two
screws down through both. The shoe is held to the hood by two more, from outside.
"""
import math

from tools.render import cad_shapes as hs, fasteners

#: A wing: its outline on its own plane [(z, out from the hood's middle)], mm; its thickness, its edges' bevel; the height its root's middle is at there, how far it droops, deg.
OUTLINE, THICK, BEVEL, UP, DROOP = ((8.0, 48.0), (8.0, 66.0), (-70.0, 112.0), (-112.0, 122.0), (-118.0, 114.0), (-46.0, 70.0), (-46.0, 48.0)), 4.0, 1.4, 131.0, 9.0
#: A wing's shoe: from and to along, out to the hood's side and in from there, how high over and under the wing; its screws: into the wing, along and out; into the hood, along and up
#: off the wing.
ALONG, DEEP, OVER, UNDER, PINNED, HELD = (-44.0, 6.0), (46.5, 59.4), 9.0, 3.2, ((-34.0, -4.0), 53.0), ((-40.0, 2.0), 5.6)
PLAY = 0.15
#: How far out of the shoe's face its screws' heads lie, on the hood's skin, mm.
HEADED = 5.4
#: Where its root lies along; the hood's slot for it, out from and to; the shoe's skin toward the hood's middle; its screws' heads' room; how long those are that hold it, mm.
ROOT, SLOT, SHOE_SKIN, HEAD_ROOM, HELD_LONG = (-46.0, 8.0), (50.0, 90.0), 0.6, 0.4, 10.5
#: The mark on a wing, its first layer: its outline as the wing's, how thick a layer is, mm.
MARK, LAYER = ((-52.0, 80.0), (-64.0, 87.5), (-88.0, 100.5), (-100.0, 106.5), (-103.0, 108.0), (-76.0, 91.5)), 0.2


def _leant(solid, side):
    """What is made on a wing's plane, that lies level through the middle at the height UP, drooped about where it goes through the hood."""
    at = side * DEEP[1]
    return solid.rotate((at, UP, 0.0), (at, UP, 1.0), -side * DROOP)


def _sheet(side, more=0.0):
    line = [(side * out, z) for z, out in OUTLINE]
    return hs.prism(line, 'y', UP - 0.5 * THICK - more, UP + 0.5 * THICK + more, 0.0, 0.0, 0.0 if more else BEVEL)


def _wing(side):
    solid = _sheet(side)
    for z in PINNED[0]:
        solid = solid.cut(hs.bar((side * PINNED[1], 0.0, z), (side * PINNED[1], hs.ALL, z), fasteners.PASSED[3]))
    solid = solid.cut(hs.prism([(side * out, z) for z, out in MARK], 'y', UP - 0.5 * THICK - hs.THROUGH, UP - 0.5 * THICK + LAYER))
    return _leant(solid, side)


def _shoe(side):
    """A shoe: a block behind the hood's side, the wing's slot in it, open under so that its screws draw it on the wing."""
    near, far = DEEP
    solid = hs.block((side * near, side * far), (UP - UNDER - 0.5 * THICK, UP + 0.5 * THICK + OVER), ALONG).edges('|Z').chamfer(1.5)
    solid = solid.cut(_leant(hs.block((side * (near - hs.ALL), side * hs.ALL), (UP - 0.5 * THICK - PLAY, UP + 0.5 * THICK + PLAY), (ROOT[0] - PLAY, ROOT[1] + PLAY)), side).intersect(
        hs.block((side * (near + SHOE_SKIN), side * hs.ALL), (0.0, hs.ALL), (-hs.ALL, hs.ALL))))
    for z in PINNED[0]:
        solid = solid.cut(_leant(hs.bar((side * PINNED[1], 0.0, z), (side * PINNED[1], UP - 0.5 * THICK - UNDER, z), fasteners.CAP[3][0] + HEAD_ROOM), side))
        solid = solid.cut(_leant(hs.bar((side * PINNED[1], 0.0, z), (side * PINNED[1], UP, z), fasteners.PASSED[3]).union(fasteners.seat((side * PINNED[1], UP + 0.5 * THICK, z), (0.0, 1.0, 0.0), 3, 1.0)), side))
    for at, way in _held(side):
        solid = solid.cut(fasteners.seat(at, way, 3, 1.0))
    return solid


def _held(side):
    along, up = HELD
    return [((side * DEEP[1], UP + up, z), (-side, 0.0, 0.0)) for z in along]


def slotted(solid):
    for side in hs.SIDES:
        solid = solid.cut(_leant(hs.block((side * SLOT[0], side * SLOT[1]), (UP - 0.5 * THICK - PLAY, UP + 0.5 * THICK + PLAY), (ROOT[0] - PLAY, ROOT[1] + PLAY)), side))
        for (x, y, z), _way in _held(side):
            solid = solid.cut(hs.bar((x, y, z), (side * hs.ALL, y, z), fasteners.PASSED[3])).cut(hs.bar((x + side * HEADED, y, z), (side * hs.ALL, y, z), fasteners.CAP[3][0] + hs.AIR))
    return solid


def _screws():
    out = []
    for side in hs.SIDES:
        for z in PINNED[0]:
            out += [_leant(fasteners.capped((side * PINNED[1], UP - 0.5 * THICK - UNDER, z), (0.0, 1.0, 0.0), 3, UNDER + THICK + fasteners.BITES), side), _leant(fasteners.insert((side * PINNED[1], UP + 0.5 * THICK, z), (0.0, 1.0, 0.0), 3), side)]
        for (x, y, z), way in _held(side):
            out += [fasteners.capped((x + side * HEADED, y, z), way, 3, HELD_LONG), fasteners.insert((x, y, z), way, 3)]
    return hs.joined(out)


def flat(side):
    """The way up out of a wing's sheet."""
    a = math.radians(DROOP)
    return side * math.sin(a), math.cos(a), 0.0


def _marked(side):
    """The orange mark on a wing's underside: its print's first layer alone, so that no filament is changed in the middle of one."""
    line = [(side * out, z) for z, out in MARK]
    return _leant(hs.prism(line, 'y', UP - 0.5 * THICK, UP - 0.5 * THICK + LAYER), side)


PARTS = {**{'wing mark ' + word: (lambda side=side: _marked(side), (255, 145, 26), 0.0003) for word, side in (('R', 1.0), ('L', -1.0))}, **{'wing ' + word: (lambda side=side: _wing(side), hs.HULL, 'asa') for word, side in (('R', 1.0), ('L', -1.0))},
         **{'wing shoe ' + word: (lambda side=side: _shoe(side), hs.PRINT, 'paht_cf') for word, side in (('R', 1.0), ('L', -1.0))}, 'wing screws': (_screws, hs.STEEL, 'steel')}
