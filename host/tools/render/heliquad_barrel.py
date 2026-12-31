"""The heliquad's frame as CAD solids: two barrels closed all round, a print each, that bear it all.

    pieces = heliquad_barrel.laid()       # {name: (its group, its ink's name, CadQuery solid)}: the barrel ahead, the one aft, their joint's screws
    solid = heliquad_barrel.barrel(1.0)   # the one ahead

What the rotors do against one another twists the craft, and a thin wall hardly gives where it is shut all round: the hull's own skin under its belt line
and a hump over the inner drive are one tube, open over the pack alone, where the hatch (`heliquad_hatch`) shuts it. A barrel's end toward its arms is a
plate: the inner motor is screwed on it, the knot's clamps are drawn against it (`heliquad_knot`), and the print stands on it, every wall straight up and
nothing hanging out past 45 degrees. On the plate stand four pillars up to the inner board's rim, webbed to the walls. Two rails under the pack bear it
and the skids' bolts. The two barrels meet amid the hull, six screws along it through bosses in its corners, a key round each.
"""
import functools
import math
from typing import Any

from machine.aircraft import heliquad_form as form
from tools.render import heliquad_hull as hull, heliquad_shells as shells, scooped
from tools.render.heliquad_housing import INSERT, drilled
from tools.render.heliquad_parts import MOUNTED
from tools.render.heliquad_placed import TRUNK, TRUNK_R, driven, joined, less, placed
from tools.render.sketched import across, facing, on

#: Where a barrel ends, on its plate's face toward its arms; the plate's thickness; half the length of the opening over the pack.
END, PLATE, BAY = form.HUB_Z - form.BULK[0], form.BULK[1] - form.BULK[0], 97.0
#: How thick its wall is all round, its skin's and what lies inside that, mm: on the skin's 2 a whole turn's 108 N a rotor, one pair across against the other, twisted it 2.4 deg from arms to arms, on 2.8 114 N 2.08;
#: it may 2 (`heliquad_held.TWIST`).
WALLED = 3.2
#: The hump's outside: half its width, how high that goes, half its back's width, its back's height, that's thickness, for it is all vents; its foot, in the rail; how it falls off to the opening: how high it is
#: there, and how much it rises a mm on; how deep the beam across the opening's end is.
HUMP, BACK, FOOT, FALLS, BEAM = (59.0, 34.0, 37.0, 63.0), 3.0, 27.7, (41.5, 0.85), 3.9
#: A pillar's radius and its rod's hole's; a web's thickness.
PILLAR, WEB = (4.6, 2.15), 2.4
#: The rails under the pack: how far out, their thickness, their top's height and its breadth; how far along the hull they go.
CRADLE = (37.0, 2.0, -17.2, 11.0, 86.0)
#: The skids' bolts' bosses: half their breadth, how high they go.
BOLSTER = (6.2, -31.0)
#: A lattice's squares' side, their corners' round and its bars' breadth; the floor over an opening in the belly: how high its underside is and how thick; where a hump has one over its motor: from where to
#: where off the hull's middle, half its width.
LATTICE, FLOOR, AIRED = (11.0, 2.5, 5.2), (-56.5, 3.0), (158.0, 206.0, 26.0)
#: The barrels' joint: where its screws are, (x, y) on the right; a boss's radius, how long one is; a key's radius and its height.
JOINTS, BOSS, KEY = ((61.0, 19.5), (56.0, -22.0), (38.5, -41.0)), (5.2, 11.0), (4.0, 1.5)
#: ... how far off the joint a screw's head sits; that's radius and its height.
SEAT, HEADED = 8.0, (3.6, 2.6)
#: The two more bolts that shut a clamp under its arm: (x, y); the holes a servo's lead goes through a plate by: how far aside, how far over the arms, their radius.
CLOSED, LIGHT = (26.0, -19.5), (13.5, 27.5, 4.0)
#: How far past the plate the insert of such a bolt stands, in a boss; that's radius; what a hole has over the hose that goes through it.
NUTTED, CLASP, EASY = 4.0, 5.0, 0.6


def rods():
    """Where a pair's four tie rods go, (x, y) in the craft: right outside a board's rim, alike on both sides."""
    from tools.render.heliquad_knot import spots
    return [(side * abs(z), form.BOOM_Y - x) for x, z in spots()[::2] for side in (1.0, -1.0)]


def humped(within):
    """The hump's outline `within` mm inside itself, more so its back (BACK), as corners (x, y) all round."""
    wide, side, back, top = HUMP
    a = math.atan2(top - side, wide - back)                                                  # its shoulder's lean
    x, y = wide - within, top - within * BACK / WALLED
    off = math.sin(a) * wide + math.cos(a) * side - within                                   # the shoulder's plane, off the hull's middle
    right = [(x, FOOT), (x, (off - math.sin(a) * x) / math.cos(a)), ((off - math.cos(a) * y) / math.sin(a), y)]
    return right + [(-p, q) for p, q in reversed(right)]


def _fallen(way, drop):
    """All that is under the hump's fall to the opening, `drop` mm down from its outside: its outline (up, along the hull). known(shape: how far past the plate and the
    hump's foot a cut goes, mm)"""
    high, rise = FALLS
    far = END + 5.0
    return across(-hull.OUT).polyline([(FOOT - 5.0, way * (BAY - 0.0)), (high - drop, way * BAY), (high - drop + rise * (far - BAY), way * far), (FOOT - 5.0, way * far)]).close().extrude(2.0 * hull.OUT)


def _hump(way):
    """The hump over the inner drive, ahead (`way` 1) or aft: a wall round it, its fall to the opening with a beam along its edge, and the lips on beside the pack."""
    from tools.render import heliquad_hatch as hatch
    wall = WALLED
    high, rise = FALLS

    def stood(within, drop):
        """The hump's form, `within` mm inside itself, under its fall."""
        whole = facing(way * (BAY - 0.0)).polyline(humped(within)).close().extrude(way * (END - BAY))
        return whole.intersect(_fallen(way, drop))
    shell = less(stood(0.0, 0.0), [stood(wall, wall * math.hypot(1.0, rise))])
    slant = wall * math.hypot(1.0, rise)
    far = BEAM / (1.0 - rise)                                                                # how far on the beam's underside meets the fall's, as steep as a print may hang
    beam = stood(0.0, 0.0).intersect(across(-HUMP[0]).polyline([(high - 0.01, way * BAY), (high - slant - BEAM, way * BAY), (high - slant + rise * far, way * (BAY + far)), (high + rise * far - 0.01, way * (BAY + far))]).close().extrude(2.0 * HUMP[0]))
    inner = hatch.LIP                                                                        # as thick as a lip that bears
    lips = [facing(0.0).center(side * 0.5 * (HUMP[0] + inner), 0.5 * (FOOT + top)).rect(HUMP[0] - inner, top - FOOT).extrude(way * (BAY + high - HUMP[1])).intersect(
        across(-hull.OUT).polyline([(FOOT, 0.0), (high, 0.0), (high, way * BAY), (HUMP[1], way * (BAY + high - HUMP[1])), (FOOT, way * (BAY + high - HUMP[1]))]).close().extrude(2.0 * hull.OUT))
            for side, top in ((1.0, hatch.LOWER), (-1.0, high))]
    return joined(shell, [beam, *lips])


def _side(way):
    """The tub's own part of the barrel: its skin and what is in that, and across a pylon's root the wall that goes on straight behind it; past the rails their shelf.
    known(shape: from where on)"""
    from tools.render import heliquad_scoops as scoops
    low, high = sorted((0.0, way * END))
    skin, inside_ = shells.tub().intersect(hull.slab(low, high)), hull.form(hull.WALL - scooped.FUSED).cut(hull.form(WALLED))
    lined = hull.cut(inside_.intersect(hull.under(shells.GAP)).intersect(hull.slab(low, high)), [*hull.gills(), *scoops.pockets(False)[1]])
    root = shells.walled().intersect(hull.under(shells.GAP)).intersect(hull.slab(*sorted((way * 170.0, way * END)))).intersect(on(-35.0).rect(4.0 * hull.OUT, 12.0 * hull.OUT).extrude(hull.OUT))
    inside, _foot, top, wall = shells.RAILED
    shelf = [on(FOOT).center(side * 0.5 * (inside + wall), -way * 0.5 * (190.0 + END)).rect(wall - inside, END - 190.0).extrude(top - FOOT).intersect(hull.form(0.5 * hull.WALL)) for side in (1.0, -1.0)]
    return joined(skin, [root, lined, *(one.cut(shells.railed()) for one in shelf)])


def _plate(way):
    """The plate at the barrel's end: all across it."""
    low, high = sorted((way * (END - PLATE), way * END))
    under = hull.form(0.5 * hull.WALL).intersect(hull.under(0.0)).intersect(hull.slab(low, high))
    return under.union(facing(low).polyline(humped(0.5)).close().extrude(high - low))


def _pillars(way):
    """The four pillars from the plate up to the inner board's rim, a web from each to the wall beside it; a boss for each of the clamps' bolts' inserts."""
    from tools.render import heliquad_knot as knot
    foot, top, (r, _bore) = END - 0.5 * PLATE, form.HUB_Z - knot.pillar(), PILLAR
    out = [facing(way * foot).center(side * CLOSED[0], CLOSED[1]).circle(CLASP).extrude(-way * (0.5 * PLATE + NUTTED)) for side in (1.0, -1.0)]
    for x, y in rods():
        far = HUMP[0] - 0.5 * hull.WALL if y > form.BOOM_Y else form.half_at(way * top, y) - 0.5 * hull.WALL
        out.append(facing(way * top).center(x, y).circle(r).extrude(way * (foot - top)))
        out.append(facing(way * top).center(math.copysign(0.5 * (abs(x) + far), x), y).rect(far - abs(x), WEB).extrude(way * (foot - top)))
    return out


def _cradle(way):
    """The two rails under the pack, up from the belly's facets, their far ends cut aslant for the print; and a boss a side for the skids' bolt, grown on them.
    known(shape: how much of the skin a rail is rooted in, a share)"""
    x, thick, top, broad, far = CRADLE
    half, high = BOLSTER
    out = []
    for side in (1.0, -1.0):
        foot = form.under_at(0.0, x) + 0.9 * hull.WALL
        web = across(side * x - 0.5 * thick).polyline([(foot, 0.0), (top, 0.0), (top, way * far), (foot, way * (far + top - foot))]).close().extrude(thick)
        head = across(side * x - 0.5 * broad).polyline([(top - thick, 0.0), (top, 0.0), (top, way * far), (top - thick, way * (far + thick))]).close().extrude(broad)
        z, aside = way * abs(form.BOW_Z[0]), side * hull.BOLTS[0]
        low = form.under_at(0.0, abs(aside) - half) - 2.0
        boss = across(aside - half).polyline([(low, z - way * half), (high, z - way * half), (high, z + way * half), (low, z + way * (half + high - low))]).close().extrude(2.0 * half)
        out += [web, head, boss.intersect(hull.form(0.5 * hull.WALL))]
    return out


def _squares(half, low, high):
    """The openings of a lattice at 45 degrees over all from `low` to `high` along the hull, `half` a side, as squares on edge, (x, z) of each and what is left of it whole within."""
    side, _round, bar = LATTICE
    r, step = side * math.sqrt(0.5), (side + bar) * math.sqrt(0.5)
    many, long = int((half - r) / step), int((0.5 * (high - low) - r) / step)
    return r, [(i * step, 0.5 * (low + high) + j * step) for i in range(-many, many + 1) for j in range(-long, long + 1) if (i + j) % 2 == 0]


def _latticed(way):
    """([what the belly has over its openings: a second floor, over the scoops' rails that come up through them, its ends rising out of the skin], [what is cut in that and in the
    hump over the motor]): lattices at 45 degrees, for a print stood on its end has no straight edge over an opening. known(shape: how far a floor goes past its opening, mm)"""
    from tools.render import heliquad_scoops as scoops
    (over, thick), out, cuts = FLOOR, [], []
    skin = form.RIBS[3][4] + 0.6 * hull.WALL
    for half, low, high in scoops.let():
        if 0.5 * (low + high) * way < 0.0 or max(abs(low), abs(high)) > END:
            continue
        rise, wide, past = over + thick - skin, half + 8.0, 3.0
        solid = across(-wide).polyline([(skin, low - past - rise), (over + thick, low - past), (over + thick, high + past), (skin, high + past + rise)]).close().extrude(2.0 * wide)
        room = on(skin - 1.0).center(0.0, -0.5 * (low + high)).rect(2.0 * half + 1.0, high - low + 1.0).extrude(over - skin + 1.0)
        out.append(less(solid.intersect(hull.form(0.6 * hull.WALL)).intersect(hull.slab(*sorted((0.0, way * END)))), [room]))
        r, spots = _squares(half, low, high)
        cuts += [on(over - 0.1).polyline([(x + r, -z), (x, r - z), (x - r, -z), (x, -r - z)]).close().extrude(thick + 0.2).edges('|Y').fillet(LATTICE[1]) for x, z in spots]
    low, high, half = AIRED
    r, spots = _squares(half, low, high)
    return out, cuts + [on(HUMP[3] - 2.0 * BACK).polyline([(x + r, -way * z), (x, r - way * z), (x - r, -way * z), (x, -r - way * z)]).close().extrude(4.0 * BACK).edges('|Y').fillet(LATTICE[1]) for x, z in spots]


def _bosses(way):
    """The six bosses the barrels are screwed together through, each on its wall, its lower end in the print a cone. known(shape: the web to the wall, of a boss's breadth)"""
    import cadquery as cq
    r, long = BOSS
    out = []
    for x, y in JOINTS:
        for side in (1.0, -1.0):
            solid = facing(0.0).center(side * x, y).circle(r).extrude(way * long)
            cone = cq.Workplane(obj=cq.Solid.makeCone(r, 0.0, r, cq.Vector(side * x, y, way * long), cq.Vector(0.0, 0.0, way)))
            wall = facing(0.0).center(side * (x + 4.0), y).rect(8.0, 1.6 * r).extrude(way * long)
            out += [solid.union(cone).union(wall).intersect(hull.form(0.5 * hull.WALL))]
    return out


def flanged():
    """Where a motor's four screws are round its axis, (across, along) in its own frame."""
    r = MOUNTED * math.sqrt(0.5)
    return [(a * r, b * r) for a in (1.0, -1.0) for b in (1.0, -1.0)]


def bored(end, ahead, bore=12.0):
    """What is cut through the plate a motor is screwed on, `ahead` of its pair's middle or behind: its shaft's hole, its screws' from the arms' side, countersunk, the rods',
    the clamps' two bolts', the servos' leads'. known(shape: a motor's shaft's hole; how far past its plate a hole is drilled, a rod's through the whole knot, mm)"""
    near, z = form.BULK[0], end * form.HUB_Z + ahead * (form.BULK[0] - 1.0)
    x, up, r = LIGHT
    deep = ahead * (PLATE + 30.0)
    return [facing(z).center(0.0, form.BOOM_Y).circle(bore).extrude(deep), facing(z).pushPoints(rods()).circle(PILLAR[1]).extrude(ahead * 120.0),
            facing(z).pushPoints([(side * CLOSED[0], CLOSED[1]) for side in (1.0, -1.0)]).circle(PILLAR[1] if end * ahead > 0.0 else INSERT[4][0]).extrude(deep),
            facing(z).pushPoints([(side * x, form.BOOM_Y + up) for side in (1.0, -1.0)]).circle(r).extrude(deep),
            *(placed(drilled((a, near, b), (0.0, 1.0, 0.0), 4, 3.0 * PLATE), driven(end, ahead)) for a, b in flanged())]


def _cuts(way):
    """What is cut out of a barrel: its plate's holes and pockets, the trunk's, the funnel's over the fins, the motor's air's, the skids' bolts', the joint's.
    known(shape: a head's and a key's fit in its hole, how far past its face a cut begins, mm)"""
    from machine.aircraft import heliquad_shape_rows as rows
    from tools.render import heliquad_knot as knot, heliquad_scoops as scoops, heliquad_shaped as shaped
    ahead = -way
    name, side_ = next(row[:2] for row in form.ROTORS if row[2] == way and row[3] == ahead)
    (key, tall), (hole, long) = KEY, INSERT[4]
    at = [(side * x, y) for x, y in JOINTS for side in (1.0, -1.0)]
    cuts = [*bored(way, ahead), *shaped.pocketed(rows.INNER, facing(way * (END + 1.0)), -way * (PLATE + 1.5)), knot.keyed(ahead, way, knot.KEYED[2]), knot.rimmed(way, ahead), knot.grooved(side_, way, ahead), *scoops.grilled(name), facing(way * (END + 1.0)).center(*TRUNK).circle(TRUNK_R + EASY).extrude(-way * 3.0 * PLATE)]
    cuts += [shells.stopped(), facing(way * (END + 1.0)).pushPoints(shells.fixed()).circle(INSERT[3][0]).extrude(-way * 3.0 * PLATE)]
    cuts += [on(-hull.OUT).center(side * hull.BOLTS[0], -way * abs(form.BOW_Z[0])).circle(hole).extrude(hull.OUT + form.under_at(0.0, hull.BOLTS[0]) + hull.WALL + 12.0) for side in (1.0, -1.0)]
    if way > 0.0:                                                                            # its screws go in from the pack's side, a key stands round each
        cuts += [facing(-5.0).pushPoints(at).circle(PILLAR[1]).extrude(5.0 + SEAT), facing(SEAT).pushPoints(at).circle(HEADED[0] + 0.3).extrude(END)]
    else:
        cuts += [facing(1.0).pushPoints(at).circle(hole).extrude(-1.0 - tall - long - 1.0), facing(1.0).pushPoints(at).circle(key + 0.15).extrude(-1.0 - tall - 0.2)]
    return cuts


@functools.cache
def barrel(way):
    """The barrel ahead (`way` 1) or aft."""
    from tools.render import heliquad_hatch as hatch
    sheets, diamonds = _latticed(way)
    whole: Any = joined(_side(way), [_hump(way), _plate(way), *_pillars(way), *_cradle(way), *_bosses(way), *hatch.seats(way), *sheets])
    cut: Any = less(whole, [*_cuts(way), *diamonds, *hatch.seated(way)])
    if way > 0.0:
        r, tall = KEY
        keys = facing(0.5).pushPoints([(side * x, y) for x, y in JOINTS for side in (1.0, -1.0)]).circle(r).circle(PILLAR[1]).extrude(-0.5 - tall)
        cut = joined(cut, [keys])
    return max(cut.newObject(list(cut.val().Solids())).vals(), key=lambda v: v.Volume())


def screws():
    """The six screws through the barrels' joint, M4 with a round head, in their inserts. known(shape: how far past an insert a screw ends, its thread)."""
    out, (hole, long), (r, tall) = on(0.0), INSERT[4], HEADED
    for x, y in JOINTS:
        for side in (1.0, -1.0):
            out = out.add(facing(SEAT).center(side * x, y).circle(r).extrude(tall)).add(facing(SEAT).center(side * x, y).circle(2.0).extrude(-SEAT - KEY[1] - long)).add(
                facing(-KEY[1] - 0.2).center(side * x, y).circle(hole).circle(2.05).extrude(-long))
    return out


@functools.cache
def laid():
    """{name: (its group, its ink's name, its solid)}: the two barrels, and their joint's screws."""
    import cadquery as cq
    return {'barrel ahead': ('frame', 'printed', cq.Workplane(obj=barrel(1.0))), 'barrel aft': ('frame', 'printed', cq.Workplane(obj=barrel(-1.0))), 'joint screws': ('inside', 'brass', screws())}
