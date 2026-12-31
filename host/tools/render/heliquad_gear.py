"""The heliquad's landing gear as CAD solids: two skids on two arches across under the belly.

    pieces = heliquad_gear.laid()         # {name: (its group, its ink's name, CadQuery solid)}: bows, skids, bolts
    mpa, mm = heliquad_gear.landed(9.7)   # what a hard landing of so many kg asks of a bow's print, and how far its feet give

A helicopter's own: a leg's foot sinks into grass, a skid lies on it. A bow is one arch from skid to skid, thickest amid and thinner to its feet, that springs as a leaf does; two
shoulders bear the belly on it, and between them it is open, for the pack's scoop breathes there. One outline stood out as broad as it is, a bow is printed flat on its side without a
support, its layers along it. Two bolts a bow, countersunk deep in the shoulders, go up through the skin into bosses in the frame's own barrels (`heliquad_barrel`). The skids are carbon
tubes, straight and uncut, held in the bows' feet, open under them that the tube touches the floor and no print does; a printed toe turns up ahead of each.
"""
import functools
import math
from typing import Any

from machine.aircraft import heliquad_form as form
from tools.render import heliquad_hull as hull, heliquad_placed as plates
from tools.render.heliquad_housing import HEAD, INSERT, SUNK, screw
from tools.render.sketched import across, facing, on

#: A bow: half its middle line, straight from corner to corner, from amid the hull out and down to its skid; how thick it is at each; its breadth along the hull; what its
#: foot has round the tube. Legs 9 mm thick and 18 broad, bent out from under the belly, broke as 9.5 kg fell 11 cm on a hard floor; these stand 30.
LINE, THICK = ((0.0, -89.5), (30.0, -91.0), (56.0, -96.5), (80.0, -105.5), (95.0, -113.5), (form.FOOT_X, form.FOOT_Y)), (18.0, 18.0, 18.0, 12.0, 9.5, 8.5)
BROAD, FOOT = 26.0, 3.6
#: A shoulder's outline on the right, up from the arch round a bolt into the belly, that cuts it; how high its bolt's head sits; from how far out on a bow bends on its own.
SHOULDER, SEAT, HOLDS = ((24.0, -45.0), (24.0, -61.0), (33.0, -82.0), (46.0, -92.0), (60.0, -96.0), (74.0, -98.0), (60.0, -68.0), (54.0, -37.0), (45.0, -35.0)), -71.0, 50.0
#: The landing they are made for, their print asked no more than any part of the frame: how fast the craft comes down on a hard floor with its rotors still, m/s - let fall from 11 cm.
LANDS = 1.5
#: Where the bows' feet are.
FEET = ((form.FOOT_X, form.FOOT_Y), (-form.FOOT_X, form.FOOT_Y))
#: How far under a tube's middle a bow's foot goes, of its radius; a toe's bend: its radius and how far round, deg, in how many facets; a plug: how deep it goes into the tube, how broad it is.
HELD, BEND_R, BEND_DEG, BENT, PLUG = 0.75, 45.0, 40.0, 4, (14.0, 8.6)


def _band():
    """The outline of a bow's line made as THICK as it tells, its corners mitred, (x, y) all round. known(form: a mitre between two straight runs)."""
    line = [(-x, y, t) for (x, y), t in reversed([*zip(LINE, THICK)][1:])] + [(x, y, t) for (x, y), t in zip(LINE, THICK)]
    over, under = [], []
    for k, (x, y, thick) in enumerate(line):
        (ax, ay, _s), (bx, by, _t) = line[max(0, k - 1)], line[min(len(line) - 1, k + 1)]
        ways = [math.atan2(q[1] - p[1], q[0] - p[0]) for p, q in (((ax, ay), (x, y)), ((x, y), (bx, by))) if p != q]
        way, half = 0.5 * (ways[0] + ways[-1]), 0.5 * thick / math.cos(0.5 * (ways[-1] - ways[0]))
        over.append((x - half * math.sin(way), y + half * math.cos(way)))
        under.append((x + half * math.sin(way), y - half * math.cos(way)))
    return over + under[::-1]


@functools.cache
def _bent():
    """A bow's own shape amid the hull: its line made THICK, its shoulders, its feet round the tubes, the edges of each chamfered before they are one.
    known(shape: its chamfer)"""
    low = -0.5 * BROAD
    outlines = [facing(low).polyline(_band()).close(), *(facing(low).polyline([(side * x, y) for x, y in SHOULDER]).close() for side in (1.0, -1.0)),
                *(facing(low).center(*at).polygon(8, 2.0 * (form.FOOT_R + FOOT), circumscribed=True) for at in FEET)]
    band, *more = (outline.extrude(BROAD).edges('<Z or >Z').chamfer(0.8) for outline in outlines)
    first: Any = band.val()
    others: list[Any] = [solid.val() for solid in more]
    return band.newObject([first.fuse(*others)])


def bow(z):
    """The bow at `z`, its shoulders cut to the belly, its feet bored for the tubes and cut off under them, its bolts' holes and the bores their heads go up. known(shape: how deep the
    belly is let in, what is cut past it, its bolts' holes and what their heads have round them, mm)"""
    solid = _bent().translate((0.0, 0.0, z)).cut(hull.form(-0.2))
    cuts = [facing(z - BROAD).pushPoints(FEET).circle(form.FOOT_R + 0.1).extrude(2.0 * BROAD),
            facing(z - BROAD).center(0.0, form.FOOT_Y - HELD * form.FOOT_R - 20.0).rect(400.0, 40.0).extrude(2.0 * BROAD)]
    for x in hull.BOLTS:
        cuts += [on(SEAT - 5.0).center(x, -z).circle(2.15).extrude(60.0), on(SEAT - 60.0).center(x, -z).circle(HEAD[4] + 0.2).extrude(60.0 + SUNK),
                 on(SEAT + SUNK).center(x, -z).circle(HEAD[4] + 0.2).workplane(offset=2.2).circle(2.1).loft(ruled=True)]
    return plates.less(solid, cuts)


def bolts():
    """The bows' bolts from below, M4 countersunk with a hexagon's socket, and the inserts they go in. known(shape: an insert's thread, mm)"""
    out, (hole, long) = on(0.0), INSERT[4]
    for z in form.BOW_Z:
        for x in hull.BOLTS:
            foot = form.under_at(z, x) + hull.WALL + 4.0
            out = out.add(screw((x, SEAT, z), (0.0, 1.0, 0.0), 4, foot + long - 0.5 - SEAT)).add(on(foot).center(x, -z).circle(hole).circle(2.05).extrude(long))
    return out


def landed(kg, falls=LANDS):
    """(MPa at the most in a bow's print, mm its feet give) as the craft of `kg` comes down flat on a hard floor at `falls` m/s, its rotors still: all of its way and its weight taken up by
    the two bows. Each is a bar bent by its feet over its shoulders, a skin round a lattice as it is printed. known(form: Euler and Bernoulli's bar, what it holds by its bending)"""
    from machine.body import mechatronics
    from tools.render.heliquad_weighed import FILL, WALLS
    *_across, young, _z, _bent, _zbent, wet = mechatronics.materials()['filament']['paht_cf']
    soft, most, steps = 0.0, 0.0, 40
    for (ax, ay), (bx, by), s, t in zip(LINE, LINE[1:], THICK, THICK[1:]):
        for k in range(steps):
            u = (k + 0.5) / steps
            x, thick, ds = ax + (bx - ax) * u, s + (t - s) * u, math.hypot(bx - ax, by - ay) / steps
            holds = (BROAD * thick ** 3 - (1.0 - FILL) * (BROAD - 2.0 * WALLS) * (thick - 2.0 * WALLS) ** 3) / 12.0
            arm = form.FOOT_X - max(x, HOLDS)
            soft, most = soft + arm * arm * ds / (young * (1.0 - wet) * holds), max(most, 0.5 * arm * thick / holds)
    pull, feet = kg * 9.80665, 2 * len(form.BOW_Z)                                         # N a foot: its work, half of that by how far it gives, is the craft's way and its weight's
    each = (pull + math.sqrt(pull * pull + 1e3 * feet * kg * falls * falls / soft)) / feet
    return most * each, soft * each


def skid(side):
    """(a skid's tube, straight and uncut; its two ends' plugs): a round-backed heel aft and a toe ahead that turns up, so it slides over grass; flat on both sides, for the print.
    known(shape: a spigot's fit, half an octagon's corner's turn, how far the toe's nose goes round and up, its bevel)"""
    (aft, fore), r, x, y = form.FOOT_Z, form.FOOT_R, side * form.FOOT_X, form.FOOT_Y
    tube = facing(aft).center(x, y).circle(r).circle(r - form.FOOT_WALL).extrude(fore - aft)
    spigot, (deep, wide), bend, a = r - form.FOOT_WALL - 0.1, PLUG, BEND_R, math.radians(BEND_DEG)

    def on_arc(radius, turn):
        """A place on the toe's bend, `turn` rad round it, `radius` from its middle, over the tube."""
        return y + bend - radius * math.cos(turn), fore + radius * math.sin(turn)
    low, high, turns = bend + r, bend - r, [a * k / BENT for k in range(BENT + 1)]                                          # in flat facets: their bevels lean as far as they are told, no more
    toe = across(x - 0.5 * wide).polyline([(y - spigot, fore - deep), (y - spigot, fore), *(on_arc(low, turn) for turn in turns), on_arc(high + 0.4 * r, a + 0.12),
                                           *(on_arc(high, turn) for turn in reversed(turns)), (y + spigot, fore), (y + spigot, fore - deep)]).close().extrude(wide)
    heel = across(x - 0.5 * wide).moveTo(y - spigot, aft + deep).lineTo(y - spigot, aft).lineTo(y - r, aft).threePointArc((y, aft - r), (y + r, aft)).lineTo(y + spigot, aft).lineTo(y + spigot, aft + deep).close().extrude(wide)
    flats = facing(aft).center(x, y).transformed(rotate=(0.0, 0.0, 22.5)).polygon(8, 2.0 * spigot).extrude(fore - aft)      # what goes into the round tube, eight sided: no side of it hangs
    wall = facing(aft).center(x, y).circle(2.0 * r).extrude(fore - aft).cut(flats)
    ends = [plug.edges('<X or >X').chamfer(1.2).cut(wall) for plug in (heel, toe)]
    return tube, ends[0].add(ends[1])


def laid():
    """{name: (its group, its ink's name, its solid)} of the landing gear."""
    out = {'bow%d' % k: ('outside', 'printed', bow(z)) for k, z in enumerate(form.BOW_Z)}
    for k, side in enumerate((1.0, -1.0)):
        tube, plugs = skid(side)
        out['skid%d' % k], out['plug%d' % k] = ('outside', 'carbon', tube), ('outside', 'printed', plugs)
    return {**out, 'bolts': ('outside', 'brass', bolts())}
