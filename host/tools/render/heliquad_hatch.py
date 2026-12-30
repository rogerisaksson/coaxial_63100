"""The heliquad's hatch as CAD solids: a flat truss that shuts the barrels over the pack.

    pieces = heliquad_hatch.laid()        # {name: (its ink's name, CadQuery solid)}: the hatch, its two pins, the boxes on it
    more, cuts = heliquad_hatch.seats(1.0), heliquad_hatch.seated(1.0)      # what the barrel ahead has for it, and what is cut in it

The frame's tube is open over its pack, and open it twists six times as much: so the hatch bears. Tongues along its left edge go into windows in the barrels'
lip, teeth along its right one down into notches, tabs at its ends into the beams there, and through the outermost tooth at either end of the right edge
goes a pin with a ring. What shears the tube goes from tooth to tooth, not through a screw's friction. The hull's halves slid apart and the two pins drawn,
the hatch is lifted at its right edge, unhooked at its left one and laid aside, the electronics on it, and the pack is lifted straight out.

One print, lying on its underside: a rim, a boss where a box stands or a pin goes through, and between them the truss that its loads ask for
(`machine.aircraft.heliquad_shape_rows`).
"""
import functools
import math

from tools.render import craft_boxes, heliquad_barrel as barrel
from tools.render.heliquad_placed import joined, less
from tools.render.sketched import facing, on

#: The hatch's underside and its top; what it has of air to the lips and to the beams.
LOW, TOP, AIR = 36.6, 41.6, 0.4
#: The lips: their inner face; how far along the hull a tongue, a tooth and a pinned one stand, how long each is, what it has of air in its place; a tongue's thickness.
LIP, HOOKED, TOOTHED, PINNED, LONG, FIT, TONGUE = 55.0, (-80.0, -48.0, -16.0, 16.0, 48.0, 80.0), (-48.0, -16.0, 16.0, 48.0), (-80.0, 80.0), 10.0, 0.15, 2.6
#: How high a tooth is: no more than a notch's roof may hang out as the barrels are printed; and how high the lip is on that side, right over them.
TOOTH, LOWER = 3.2, 39.9
#: Where leads go down through it, (x, z) and how far round: the servos' and the bus's.
LED = ((-39.5, 41.0, 7.0), (-39.5, -41.0, 7.0), (1.0, -78.0, 8.0))
#: The tabs at either end: how far aside each is, how broad and how long.
TABS, TAB = (-36.0, -12.0, 12.0, 36.0), (8.0, 3.4)
#: A pin's line, (x, y), its radius, the radius of what it goes through; how long the boss it ends in is, past its tooth; its ring's radius and wire.
PIN, PIN_R, EYE, HELD, RING = (61.0, 39.7), 1.5, 3.0, 7.0, (5.0, 0.8)


def _edge():
    """How far out the hatch goes, and how far along."""
    return LIP - AIR, barrel.BAY - AIR


def seats(way):
    """What the barrel ahead (`way` 1) or aft has for the hatch: a boss past the pinned tooth, that its pin ends in, grown out of the lip aslant for the print.
    known(shape: how far that root goes, how thin it begins, mm)"""
    x, y = PIN
    high = barrel.FALLS[0]
    out = []
    for z in (z for z in PINNED if z * way > 0.0):
        out.append(facing(z + way * 0.5 * LONG).polyline([(LIP + 1.0, y - EYE), (x + EYE, y - EYE), (x + EYE, high), (LIP + 1.0, high)]).close().extrude(way * HELD))
        root = facing(z + way * (0.5 * LONG + HELD)).polyline([(barrel.HUMP[0] - 1.0, y - EYE), (x + EYE, y - EYE), (x + EYE, high), (barrel.HUMP[0] - 1.0, high)]).close().workplane(offset=way * 5.0).polyline(
            [(barrel.HUMP[0] - 1.2, y - EYE), (barrel.HUMP[0] - 0.4, y - EYE), (barrel.HUMP[0] - 0.4, high), (barrel.HUMP[0] - 1.2, high)]).close().loft(ruled=True)
        out.append(root)
    return out


def seated(way):
    """What is cut in that barrel for it: the tongues' windows, the teeth's notches, the pin's bore, the tabs' slots in the beam.
    known(shape: a tongue's and a pin's play, how far past the lip a cut goes, mm)"""
    (x, y), fit, top = PIN, FIT, barrel.FALLS[0] + 5.0
    long, (broad, deep) = LONG + 2.0 * fit, TAB
    far = barrel.HUMP[0] + 0.5
    cuts = [on(LOW - 0.3).center(-0.5 * (LIP - 0.5 + far), -z).rect(far - LIP + 0.5, long).extrude(TONGUE + 0.7) for z in HOOKED if z * way > 0.0]
    cuts += [on(LOW - 0.1).center(0.5 * (LIP - 0.5 + far), -z).rect(far - LIP + 0.5, long).extrude(top - LOW) for z in TOOTHED if z * way > 0.0]
    for z in (z for z in PINNED if z * way > 0.0):
        cuts.append(on(LOW - 0.1).center(0.5 * (LIP - 0.5 + x + EYE + 1.0), -z).rect(x + EYE + 1.5 - LIP, long).extrude(top - LOW + 2.0))
        cuts.append(facing(z - way * 0.5 * LONG).center(x, y).circle(PIN_R + 0.08).extrude(way * 40.0))
    cuts += [on(LOW - 0.1).center(u, -way * (barrel.BAY + 0.5 * deep)).rect(broad + 2.0 * fit, deep + 1.0).extrude(top - LOW) for u in TABS]
    return cuts


def plate():
    """The hatch: its truss, its tongues, its teeth, its tabs, bored for its pins. known(shape: what a tooth has of play to the hump, a pinned one's root, a pin's fit, mm)"""
    from machine.aircraft import heliquad_shape_rows as rows
    from tools.render import heliquad_shaped as shaped
    (x, y), (half, end), (broad, deep), thick, out = PIN, _edge(), TAB, TOP - LOW, barrel.HUMP[0]
    sheet = shaped.stood([[(u, -v) for u, v in ring] for ring in rows.HATCH], on(LOW), thick)
    more = [on(LOW).center(-0.5 * (half - 1.0 + out - 0.1), -z).rect(out - 0.1 - half + 1.0, LONG).extrude(TONGUE) for z in HOOKED]
    more += [on(LOW).center(0.5 * (half - 1.0 + out - 0.4), -z).rect(out - 0.4 - half + 1.0, LONG).extrude(TOOTH) for z in TOOTHED]
    more += [on(LOW).center(0.5 * (half - 1.0 + x + EYE), -z).rect(x + EYE - half + 1.0, LONG).extrude(thick + 0.8) for z in PINNED]
    more += [on(LOW).center(u, -way * (end - 0.5 + 0.5 * (deep + AIR))).rect(broad, deep + AIR + 1.0).extrude(thick) for u in TABS for way in (1.0, -1.0)]
    return less(joined(sheet, more), [facing(-end).center(x, y).circle(PIN_R + 0.08).extrude(2.0 * end), *(on(LOW - 1.0).center(u, -v).circle(r).extrude(thick + 2.0) for u, v, r in LED)])


def pins():
    """The two pins, each drawn by its ring toward the middle, where the hull's halves leave it open. known(shape: its ends' chamfer, its ring's place)."""
    import cadquery as cq
    (x, y), (r, wire), out = PIN, RING, cq.Workplane()
    for z in PINNED:
        way = math.copysign(1.0, z)
        near = 0.5 * LONG
        pin = facing(z + way * (near + HELD - 0.5)).center(x, y).circle(PIN_R).extrude(-way * (2.0 * near + HELD + 3.2)).edges().chamfer(0.4)
        ring = cq.Workplane(obj=cq.Solid.makeTorus(r, wire, cq.Vector(x, y + 0.7 * r, z - way * (near + r + wire + 0.4)), cq.Vector(1.0, 0.0, 0.0)))
        out = out.add(pin).add(ring)
    return out


@functools.cache
def laid():
    """{name: (its ink's name, its solid)} of the hatch and all on it. known(shape: a foam's thickness under the boxes, mm)"""
    return {'hatch': ('printed', plate()), 'hatch pins': ('bright', pins()), **craft_boxes.laid((0.0, TOP + 0.6, 0.0))}


def shut():
    """How broad the hatch is that shuts the opening, for whoever sums the frame up: its half breadth, its half length, its middle's height and its thickness."""
    half, end = _edge()
    return half, end, 0.5 * (LOW + TOP), TOP - LOW

