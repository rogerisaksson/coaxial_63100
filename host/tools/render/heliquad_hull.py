"""The heliquad's hull as CAD solids: plane facets nose to tail, hollowed, vented and drilled.

    solid = heliquad_hull.form(1.4)                # the form itself, 1.4 mm within its skin
    solid = heliquad_hull.skin()                   # ... its skin, a wall thick, with every cut through it but the glass's
    solid = heliquad_hull.under(0.3)               # all of it under the belt line, 0.3 mm below that
"""
import functools
import math

from machine.aircraft import heliquad_form as form_mm
from tools.render import domed
from tools.render.faceted import faced, ring

#: The skin's wall, mm; the gap the canopy is parted from the tub by.
WALL, GAP = 2.0, 0.6
#: What of that wall is plastic. So printed it is 7 times as stiff to bend as a wall of 1 mm for a fifth more weight, and stands in the printer; whole it would be 8 times as stiff and twice the weight.
LINE, FILL = 0.5, 0.20
#: The hull's end ahead: how thick it is there, behind its dome's rim; how round the facets' edges are, all but the chine's, that corner of a section's.
LIP, SOFT, CHINE = 2.0, 5.0, 2
#: An arm's pylon. What a bore has over its tube.
PYLON, PLAY = ((38.0, 112.0), (116.0, 26.5), (39.0, 26.0), (27.0, 15.1)), 0.4
#: A tail fin, a flat sheet that prints lying; where its root's line is, (x, y), and how far out it leans, deg from upright.
FIN, FIN_THICK, FIN_ROOT, FIN_LEAN = ((-346.0, -6.0), (-452.0, -6.0), (-497.0, 74.0), (-490.0, 96.0), (-454.0, 96.0)), (5.0, 1.8), (29.0, 48.0), 33.0
#: From how far out a fin is marked, and how deep: a print's first two layers, and its last two; the lines between the armour's plates: where round the hull, how broad and how deep in its skin.
MARKED, PLATED, LINED = (70.0, 0.4), (312.0, 200.0, 118.0, -128.0, -204.0, -300.0, -340.0, -384.0), (0.9, 0.7)
#: What a cut is begun outside the hull by, mm: past its widest and its longest.
OUT = 120.0
#: How far from the middle the skids' bolts go up through the belly (`heliquad_gear.BOLT_X`).
BOLTS = (40.0, -40.0)


@functools.cache
def uncut(within=0.0):
    """The hull's form, `within` mm inside its skin, on ahead of its end."""
    right = [0.0 if k == CHINE or within > 0.0 else SOFT - within for k in range(len(form_mm.FACETS) - 1)]
    return faced([ring(form_mm.corners(row[0], within), row[0]) for row in form_mm.RIBS], right + right[::-1])


@functools.cache
def form(within=0.0):
    """The hull's form, `within` mm inside its skin: its facets, as far ahead as its end."""
    return uncut(within).intersect(slab(form_mm.RIBS[-1][0] - OUT, form_mm.FACE))


@functools.cache
def hollow():
    """What is taken out of the form: itself a wall less, out through the tail."""
    import cadquery as cq
    y, _z = form_mm.EYES
    return form(WALL).intersect(slab(form_mm.RIBS[-1][0] - OUT, form_mm.FACE - LIP)).union(cq.Workplane('XY', origin=(0.0, y, form_mm.FACE - LIP - 1.0)).circle(domed.OPEN).extrude(OUT))


def over(y):
    """A sketch facing up at the height `y`: x to the right, then z back."""
    import cadquery as cq
    return cq.Workplane(cq.Plane(origin=(0.0, y, 0.0), xDir=(1.0, 0.0, 0.0), normal=(0.0, 1.0, 0.0)))


def _aside(x=OUT):
    """A sketch on the hull's side at `x`, seen from the right: z, then y."""
    import cadquery as cq
    return cq.Workplane('ZY', origin=(x, 0.0, 0.0))


def cored():
    """What of the skin's own volume is plastic, printed as LINE and FILL tell."""
    return (2.0 * LINE + FILL * (WALL - 2.0 * LINE)) / WALL


@functools.cache
def under(gap):
    """All of the hull under its belt line, `gap` mm under it, as a solid."""
    line = [(row[0], row[2] - gap) for row in form_mm.RIBS]
    nose, tail = line[0][0] + OUT, line[-1][0] - OUT
    return (_aside(OUT).moveTo(nose, -2.0 * OUT).lineTo(nose, line[0][1]).polyline(line, includeCurrent=True)
            .lineTo(tail, line[-1][1]).lineTo(tail, -2.0 * OUT).close().extrude(2.0 * OUT))


def _pylons(solid, within=0.0):
    """The form `solid` with a pylon grown out of it round each arm, `within` mm inside its skin.
    known(form: an octagon's cut corner as far in as its sides, 2 - sqrt 2 of that)"""
    import cadquery as cq
    for _name, side, end, ahead in form_mm.ROTORS:
        rings, middle = [], form_mm.hub_z(end, ahead)
        for x, long, high, cut_ in zip(*PYLON):
            long, high, cut_ = long - within, high - within, cut_ - 0.586 * within                           # the cut corners' own facet as far in
            rings.append([cq.Vector(side * x, form_mm.BOOM_Y + v, middle + u) for u, v in (
                (long, high - cut_), (long - cut_, high), (cut_ - long, high), (-long, high - cut_), (-long, cut_ - high), (cut_ - long, -high), (long - cut_, -high), (long, cut_ - high))])
        solid = solid.union(faced(rings, None if within else (SOFT,) * len(rings[0])))
    return solid


def finned():
    """[(a fin's sheet, bevelled, the way through it, its middle)], the right one and the left."""
    import cadquery as cq
    (thick, bevel), (x, y), a, out = FIN_THICK, FIN_ROOT, math.radians(FIN_LEAN), []
    for side in (1.0, -1.0):
        way = cq.Vector(side * math.sin(a), math.cos(a), 0.0)                                      # up the fin, out from its root
        flat = cq.Plane(origin=(side * x, y, 0.0), xDir=(0.0, 0.0, 1.0), normal=way.cross(cq.Vector(0.0, 0.0, 1.0)).multiply(-1.0))
        hand = 1.0 if flat.yDir.dot(way) > 0.0 else -1.0
        sheet = cq.Workplane(flat).workplane(offset=-0.5 * thick).polyline([(u, hand * v) for u, v in FIN]).close().extrude(thick)
        for face in (True, False):
            sheet = sheet.faces(cq.DirectionMinMaxSelector(flat.zDir, face)).edges().chamfer(bevel)
        out.append((sheet, flat, hand))
    return out


@functools.cache
def fins():
    """(the tail's two fins, their marks): a bevelled sheet each that prints lying.
    known(shape: how far a cut goes past the sheet)"""
    import cadquery as cq
    (band, deep), thick, sheets, marks = MARKED, FIN_THICK[0], [], []
    for sheet, flat, hand in finned():
        layers = [cq.Workplane(flat).workplane(offset=low).center(0.5 * (FIN[0][0] + FIN[2][0]), hand * (band + 100.0)).rect(400.0, 200.0).extrude(deep) for low in (-0.5 * thick, 0.5 * thick - deep)]
        marks += [v for layer in layers for v in sheet.intersect(layer).vals()]
        sheets += cut(sheet, layers).vals()
    made = cq.Workplane().newObject
    return cut(cq.Workplane(obj=cq.Compound.makeCompound(sheets)), [form(WALL)]), made(marks)           # none of their roots inside the skin


def _pointed(sketch, long, wide):
    """A slot `long` along the sketch's first way and `wide` across it.
    known(shape: how broad they are)"""
    a, b, tip = 0.5 * long, 0.5 * wide, 1.1
    c = a - (b - tip)
    return sketch.polyline([(-a, -tip), (-a, tip), (-c, b), (c, b), (a, tip), (a, -tip), (c, -b), (-c, -b)]).close()


def _slots():
    """The arms' bores, each a drop with its point to its half's end.
    known(shape: how far a drop's point is cut off, how far in a bore goes)"""
    out, r = [], form_mm.BOOM_R + PLAY
    for _name, side, end, ahead in form_mm.ROTORS:
        z, tip, deep = form_mm.hub_z(end, ahead), r * math.sqrt(0.5), -side * (OUT - 45.0)
        drop = _aside(side * OUT).polyline([(z + end * tip, form_mm.BOOM_Y - tip), (z + end * (r + 1.6), form_mm.BOOM_Y - 2.0 * tip + r + 1.6),
                                  (z + end * (r + 1.6), form_mm.BOOM_Y + 2.0 * tip - r - 1.6), (z + end * tip, form_mm.BOOM_Y + tip), (z, form_mm.BOOM_Y)]).close().extrude(-deep)
        out += [_aside(side * OUT).center(z, form_mm.BOOM_Y).circle(r).extrude(-deep), drop]
    return out


def gills():
    """What is cut for the air.
    known(shape: their places, lengths, widths and rake, mm and deg)"""
    out = [_pointed(_aside(side * OUT).center(ahead - 15.0 * k, 0.0).transformed(rotate=(0.0, 0.0, -side * way * 40.0)), 50.0 - 5.0 * k, 5.5)
           .extrude(side * (OUT - 20.0)) for side in (1.0, -1.0) for ahead, many, way in ((146.0, 5, 1.0), (-94.0, 4, 1.0)) for k in range(many)]
    bolts = [over(-OUT).pushPoints([(x, -z) for x in BOLTS for z in form_mm.BOW_Z]).circle(2.2).extrude(OUT - 40.0)]
    return [*out, *bolts]


def cut(solid, tools):
    """`solid` less all of `tools` in one cut."""
    return solid.newObject([solid.val().cut(*(shape for tool in tools for shape in tool.vals()))])


def slab(low, high):
    """All between the sections at `low` and `high`, mm along the hull."""
    import cadquery as cq
    return cq.Workplane('XY', origin=(0.0, 0.0, low)).rect(6.0 * OUT, 6.0 * OUT).extrude(high - low)


@functools.cache
def skin():
    """The hull's skin, a wall thick, its pylons round the booms."""
    wide, deep = LINED
    solid = _pylons(form())
    lines = [form().cut(form(deep)).intersect(slab(z - 0.5 * wide, z + 0.5 * wide)) for z in PLATED]
    return cut(solid, [_pylons(hollow(), WALL), *_slots(), *gills(), *lines])
