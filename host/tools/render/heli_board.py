"""What the 700 class helicopter's board hangs in: a ring round the motor's foot, four claws, pads.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material)}
    seated(solid)            # the right side bored from below for the ring's screws' inserts

The board is held by its rim: no hole through it is stated anywhere, so none is counted on. The bare face lies on soft pads under the ring, that keep the airframe's
shake from it; a claw at each of four places round it, where no part stands by the rim, reaches in under that and is drawn up by a screw of its own into a nut
let in the ring. The ring is screwed up into the arch of the sides, in brass inserts.
"""
import math

from machine.aircraft.heli_form import form
from tools.render import board_parts, cad_shapes as hs, fasteners

#: The ring: its bore round the motor and its breadth; its thickness under the sides' arch; its arms' half breadth; an eye's radius about a claw's screw and about a side's.
BORE, BROAD, THICK, ARM, EYE, FOOT = 30.6, 6.0, 4.6, 5.0, 6.0, 5.6
#: The claws: each one's bearing on the board, deg from the right toward ahead, its half breadth and how far in under the rim it reaches; the sides' screws: out and along, mm.
CLAWS, SIDED = ((62.0, 5.0, 2.4), (118.0, 5.0, 2.4), (205.0, 4.0, 2.4), (326.0, 3.0, 1.8)), (38.0, 34.0)
#: A claw's toe's thickness, its room round the rim, how far off that its screw stands and how far it goes on past; a nut's room in its pocket, mm.
TOE, ROOM, SCREWED, PAST, NUT_ROOM = 2.6, 0.4, 3.9, 3.4, 0.2
#: A claw's half breadth at its screw at the least; how far in under the board's rim a pad goes; how far short of the ring's top a claw's screw ends; how deep past its insert a side's hole goes, mm.
FOOT_HALF, PAD_IN, SHORT, DEEPER = 4.5, 5.5, 0.3, 0.6


def _arch():
    """The height the sides' arch is over the board, mm: the ring's top."""
    return hs.MM * max(y for (_z, y), (_w, x) in zip(form.SIDE.outline, form.SIDE.outline[1:]) if y == x and y < form.SCREWS['rail'][0][1])


def _out():
    """How far out a claw's screw stands."""
    return board_parts.RADIUS + ROOM + SCREWED


def _screws_at():
    """[(across, along)] of the claws' screws, as the board hangs: its right on the left."""
    return [(-_out() * math.cos(math.radians(at)), _out() * math.sin(math.radians(at))) for at, _half, _reach in CLAWS]


def _feet():
    out, along = SIDED
    return [(side * out, way * along) for side in hs.SIDES for way in hs.SIDES]


def _strip(x, z, low, high):
    """An arm from the ring out under the place (`x`, `z`)."""
    far = math.hypot(x, z)
    near, across, along = BORE + 0.5 * BROAD, x / far, z / far
    line = [(across * d - along * w, along * d + across * w) for d, w in ((near, -ARM), (far, -ARM), (far, ARM), (near, ARM))]
    return hs.prism(line, 'y', low, high)


def _ring():
    """The ring, printed as it lies: its nuts' pockets open up, its screws' heads sunk below."""
    top = _arch()
    low = top - THICK
    out = hs.disc(BORE + BROAD, low, top)
    for spots, r in ((_screws_at(), EYE), (_feet(), FOOT)):
        for x, z in spots:
            out = out.union(_strip(x, z, low, top)).union(hs.bar((x, low, z), (x, top, z), r))
    out = out.cut(hs.disc(BORE, low - hs.THROUGH, top + hs.THROUGH))
    wide, high = fasteners.NUT[3]
    for x, z in _screws_at():
        pocket = fasteners.nut((x, top - high - NUT_ROOM, z), (0.0, 1.0, 0.0), 3, wide + NUT_ROOM, high + hs.THROUGH, 0.0)
        out = out.cut(hs.bar((x, 0.0, z), (x, hs.ALL, z), fasteners.PASSED[3])).cut(pocket)
    for x, z in _feet():
        out = out.cut(fasteners.sunk((x, low, z), (0.0, 1.0, 0.0), 3, THICK + hs.THROUGH))
    return out


def _turned(solid, at):
    """What is made at the board's right put at its bearing `at`, as it hangs."""
    return solid.rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), at - 180.0)


def _under():
    """A claw's foot's height, mm."""
    return hs.mm(form.LAMINATE.foot) - TOE


def _claw(k):
    at, half, reach = CLAWS[k]
    rim, low, high = board_parts.RADIUS, _under(), _arch() - THICK
    out = hs.block((rim - reach, _out() + PAST), (low, high), (-max(half, FOOT_HALF), max(half, FOOT_HALF)))
    room = hs.disc(rim + ROOM, low + TOE, high + hs.THROUGH)
    slim = hs.block((0.0, rim + ROOM), (0.0, hs.ALL), (half, hs.ALL)).union(hs.block((0.0, rim + ROOM), (0.0, hs.ALL), (-hs.ALL, -half)))
    out = out.cut(room).cut(slim).cut(fasteners.sunk((_out(), low, 0.0), (0.0, 1.0, 0.0), 3, hs.ALL))
    return _turned(out, at)


def _pads():
    """The soft pads between the ring's arms and the board's bare face, over the claws' toes."""
    bare, high = hs.mm(form.LAMINATE.top), _arch() - THICK
    pads = [_turned(hs.block((board_parts.RADIUS - PAD_IN, board_parts.RADIUS), (bare, high), (-half, half)).intersect(hs.disc(board_parts.RADIUS, bare, high)), at) for at, half, _reach in CLAWS]
    return hs.joined(pads)


def _screws():
    """The claws' four screws and nuts, the ring's four and their inserts."""
    top, low, out = _arch(), _under(), []
    high = fasteners.NUT[3][1]
    for x, z in _screws_at():
        out += [fasteners.countersunk((x, low, z), (0.0, 1.0, 0.0), 3, top - low - SHORT), fasteners.nut((x, top - high - 0.5 * NUT_ROOM, z), (0.0, 1.0, 0.0), 3)]
    for x, z in _feet():
        out += [fasteners.countersunk((x, top - THICK, z), (0.0, 1.0, 0.0), 3, THICK + 6.0), fasteners.insert((x, top, z), (0.0, 1.0, 0.0), 3)]
    return hs.joined(out)


def seated(solid):
    out, along = SIDED
    for way in hs.SIDES:
        solid = solid.cut(fasteners.seat((out, _arch(), way * along), (0.0, 1.0, 0.0), 3, DEEPER))
    return solid


PARTS = {'board ring': (_ring, hs.PRINT, 'paht_cf'), **{'board claw %d' % k: (lambda k=k: _claw(k), hs.PRINT, 'paht_cf') for k in range(len(CLAWS))},
         'board pads': (_pads, hs.SOFT, 'tpu_68d'), 'board screws': (_screws, hs.STEEL, 'steel')}
