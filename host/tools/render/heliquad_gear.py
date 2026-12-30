"""The heliquad's landing gear as CAD solids: two skids on two bows across under the belly.

    pieces = heliquad_gear.laid()         # {name: (its group, its ink's name, CadQuery solid)}: bows, skids, bolts

A helicopter's own: a leg's foot sinks into grass, a skid lies on it. A bow is one outline stood out as broad as it is, printed flat on its
side without a support, its layers along it. The saddle lies on the belly; two bolts a bow, countersunk, go up through saddle and skin into
bosses in the frame's own barrels (`heliquad_barrel`). The skids are carbon tubes, straight and uncut, held in the
bows' feet, open under them that the tube touches the floor and no print does; a printed toe turns up ahead of each.
"""
import functools
import math
from typing import Any

from machine.aircraft import heliquad_form as form
from tools.render import heliquad_hull as hull, heliquad_placed as plates
from tools.render.heliquad_housing import HEAD, INSERT, SUNK, screw
from tools.render.sketched import across, facing, on

#: A bow: half its middle line, straight from corner to corner, from under the belly out and down to its skid; how thick it is at each; its breadth along the hull; what its
#: foot has round the tube; its saddle's half width, its head's height and its foot's.
LINE, THICK, BROAD, FOOT = ((0.0, -66.5), (40.0, -66.5), (72.0, -77.0), (form.FOOT_X, form.FOOT_Y)), (9.0, 9.0, 9.0, 6.5), 18.0, 3.6
SADDLE = (50.0, -44.0, -68.0)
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
    """A bow's own shape amid the hull: its line made THICK, its saddle, its feet round the tubes, the edges of each chamfered before they are one.
    known(shape: its chamfer)"""
    half, head, foot = SADDLE
    low = -0.5 * BROAD
    outlines = [facing(low).polyline(_band()).close(), facing(low).polyline([(-half, head), (half, head), (half + 6.0, foot), (-half - 6.0, foot)]).close(),
                *(facing(low).center(*at).polygon(8, 2.0 * (form.FOOT_R + FOOT), circumscribed=True) for at in FEET)]
    band, *more = (outline.extrude(BROAD).edges('<Z or >Z').chamfer(0.8) for outline in outlines)
    first: Any = band.val()
    others: list[Any] = [solid.val() for solid in more]
    return band.newObject([first.fuse(*others)])


def bow(z):
    """The bow at `z`, its saddle cut to the belly, its feet bored for the tubes and cut off under them, its bolts' holes. known(shape: how deep the belly is
    let in, what is cut past it, its bolts' holes and what their heads have round them, mm)"""
    solid = _bent().translate((0.0, 0.0, z)).cut(hull.form(-0.2))
    cuts = [facing(z - BROAD).pushPoints(FEET).circle(form.FOOT_R + 0.1).extrude(2.0 * BROAD),
            facing(z - BROAD).center(0.0, form.FOOT_Y - HELD * form.FOOT_R - 20.0).rect(400.0, 40.0).extrude(2.0 * BROAD)]
    low = LINE[1][1] - 0.5 * THICK[1]
    for x in hull.BOLTS:
        cuts += [on(low - 5.0).center(x, -z).circle(2.15).extrude(60.0), on(low - 5.0).center(x, -z).circle(HEAD[4] + 0.2).extrude(5.0 + SUNK),
                 on(low + SUNK).center(x, -z).circle(HEAD[4] + 0.2).workplane(offset=2.2).circle(2.1).loft(ruled=True)]
    return plates.less(solid, cuts)


def bolts():
    """The bows' bolts from below, M4 countersunk with a hexagon's socket, and the inserts they go in. known(shape: an insert's thread, mm)"""
    low, out, (hole, long) = LINE[1][1] - 0.5 * THICK[1], on(0.0), INSERT[4]
    for z in form.BOW_Z:
        for x in hull.BOLTS:
            foot = form.under_at(z, x) + hull.WALL + 4.0
            out = out.add(screw((x, low, z), (0.0, 1.0, 0.0), 4, foot + long - 0.5 - low)).add(on(foot).center(x, -z).circle(hole).circle(2.05).extrude(long))
    return out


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
