"""A racing bodywork's quarter turn fastener as CAD solids, mm: a stud that goes round a sprung wire.

    stud(at, out, along)          # the stud, `at` the skin's outside, its head `out`, turned home on a wire that lies `along`
    catch(at, out, along, behind) # that wire, bent back to a rivet at either end on the face `behind` in from the skin's outside
    hole(at, out, more)           # what is cut for its shank
    dish(at, out)                 # what is cut of all that stands over the skin there: a flat under its head, room for a finger round it

A finger lifts the ring laid on its head and turns it: the slot in the shank's end takes the wire in and leads it a quarter of a turn round to a notch, where
the wire has sprung a little and holds it. One of a size for every craft.
"""
from typing import Any, cast

from tools.render import cad_shapes as hs

#: The stud's head's radius and how proud that is, its rim's round; its shank's radius and how far in it goes; the slot in its head.
HEAD, PROUD, SOFT, SHANK, DEEP, SLOT = 6.6, 1.5, 1.0, 3.0, 11.5, (1.6, 9.9, 0.8)
#: The ring: its radius and its wire's. The wire it goes round: its radius, how far in from the skin's outside it lies, half its length, how much of that is straight;
#: a rivet's radius and its head's, how far it goes through what holds it.
RING, RING_WIRE, WIRE, WIRE_IN, HALF, STRAIGHT, RIVET, RIVET_HEAD, THROUGH = 4.8, 0.8, 0.9, 8.6, 10.0, 0.55, 1.5, 2.4, 1.2
#: How far a rivet's head goes on past the wire, mm.
RIVETED = 0.4
#: What the wire has of room in its notch and a shank in its hole; how much broader than its head the flat under it is, and how far out all is cut away there.
PLAY, FINGER, REACHED = 0.1, 2.0, 12.0
#: What a maker says one weighs with its wire, kg, and draws, N.
KG, DRAWS_N = 0.0025, 40.0


def _off(at, *steps):
    """The place `at` moved along each of `steps` [(way, how far)]."""
    return tuple(float(a) + sum(far * float(way[k]) for way, far in steps) for k, a in enumerate(at))


def _square(out, along):
    (a, b, c), (p, q, r) = out, along
    return b * r - c * q, c * p - a * r, a * q - b * p


def _bar(at, out, along, half, r):
    return hs.bar(_off(at, (out, 0.0), (along, -half)), _off(at, (along, half)), r)


def hole(at, out, more=0.15):
    """What is cut for a shank through all it goes through."""
    return hs.bar(_off(at, (out, hs.THROUGH)), _off(at, (out, -DEEP - hs.THROUGH)), SHANK + more)


def dish(at, out):
    """What is cut of a skin and of all over it for a stud's head: a flat for that to lie on, as broad as a finger at its ring needs."""
    return hs.bar(at, _off(at, (out, REACHED)), HEAD + FINGER)


def stud(at, out, along):
    """A stud turned home."""
    import cadquery as cq
    across = _square(out, along)
    head = hs.bar(at, _off(at, (out, PROUD)), HEAD)
    round_, top = cast(Any, head.val()), cq.Vector(*_off(at, (out, PROUD)))
    head = head.newObject([round_.fillet(SOFT, [e for e in round_.Edges() if e.Center().sub(top).Length < 0.1])])
    head = head.cut(cq.Workplane(hs.plane(_off(at, (out, PROUD - SLOT[2])), out, across)).rect(SLOT[1], SLOT[0]).extrude(2.0 * SLOT[2]))
    shank = hs.bar(at, _off(at, (out, -DEEP)), SHANK)
    shank = shank.cut(_bar(_off(at, (out, -WIRE_IN)), out, along, 2.0 * SHANK, WIRE + PLAY))
    shank = shank.cut(cq.Workplane(hs.plane(_off(at, (out, -DEEP - hs.THROUGH)), out, across)).rect(4.0 * SHANK, 2.0 * (WIRE + PLAY)).extrude(DEEP - WIRE_IN - WIRE - PLAY + hs.THROUGH))
    ring = cq.Workplane('XY').add(cq.Solid.makeTorus(RING, RING_WIRE, cq.Vector(*_off(at, (out, PROUD + 0.5 * RING_WIRE))), cq.Vector(*(float(v) for v in out))))
    return head.union(shank).union(ring)


def catch(at, out, along, behind):
    """The wire a stud goes round, its two rivets through what it is held by."""
    middle, solid = [_off(at, (out, -WIRE_IN), (along, way * STRAIGHT * HALF)) for way in (1.0, -1.0)], None
    ends = [_off(at, (out, -behind - WIRE), (along, way * HALF)) for way in (1.0, -1.0)]
    for a, b in ((middle[0], middle[1]), (middle[0], ends[0]), (middle[1], ends[1])):
        solid = hs.bar(a, b, WIRE).union(hs.ball(b, WIRE)) if solid is None else solid.union(hs.bar(a, b, WIRE)).union(hs.ball(b, WIRE))
    for foot in rivets(at, along):
        solid = solid.union(hs.bar(_off(foot, (out, -behind)), _off(foot, (out, -behind - 2.0 * WIRE - RIVETED)), RIVET_HEAD))
        solid = solid.union(hs.bar(_off(foot, (out, -behind - WIRE)), _off(foot, (out, -behind + THROUGH)), RIVET))
    return solid


def seats(at, out, along, behind):
    """What is cut for the rivets in what holds them, its back `behind` in from the skin's outside: a hole each and a flat for its head."""
    return hs.joined(hs.bar(foot, _off(foot, (out, -hs.ALL)), RIVET) if flat is None else hs.bar(_off(foot, (out, -behind)), _off(foot, (out, -behind - DEEP)), flat)
                     for foot in rivets(at, along) for flat in (None, RIVET_HEAD + PLAY))


def rivets(at, along):
    """Where a wire's two rivets stand, the skin's outside at `at`."""
    return [_off(at, (along, way * HALF)) for way in (1.0, -1.0)]
