"""The 700 class helicopter's frame as CAD solids: its printed sides, what they hold, boom, skids.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}
    boom_bar(inside)         # the boom's bar, `inside` mm within its outside

A side is the outline its loads shaped (`heli_plate`), stood as thick as it is printed, less the servo's window, the groove its horn and rod go
in and its screws; the left one is the right one's mirror.
"""
from machine.aircraft.heli700 import form
from tools.render import heli_shapes as hs

#: What a maker says his part weighs, kg: a 6S pack of 5 Ah, the receiver.
PACK_KG, RECEIVER_KG = 0.740, 0.035
#: The shelf the servo ahead stands on: its thickness, how far within the servo's back and front it ends, mm.
SHELF, SHELF_IN = 6.0, 2.0
#: Half a bow's breadth along, mm.
BROAD = 12.0
#: Half a bow, from a side's leg down to its skid and back under, [(out, up)] mm: the pad's about where the bow leaves the side, the foot's
#: about the skid's tube, (share of the way out, off that, up); the pad's screws' heads' room.
PAD = ((6.0, 12.0), (7.0, -8.0))
UNDER = ((0.0, -24.0), (0.0, -15.0))
PAD_IN, SHOULDER, ARMPIT = 0.4, (0.45, -15.0), (0.35, -25.0)
FOOT = ((-9.0, 3.2), (8.0, 2.4), (8.0, 0.8), (-8.0, 0.8))
HEADS = 9.0
#: A skid's tube's wall, mm; where its nose bends, shares of its way ahead and up.
SKID_WALL, NOSE_BEND = 1.0, (0.62, 0.35)
#: The tray's floor: how far it goes past the packs, beside and ahead of them, mm; how its ahead corners are cut off, across and along, within the canopy;
#: where it narrows to go on aft between the sides.
BESIDE, PAST, CORNER, NARROWS = 0.5, 2.0, (14.0, 28.0), 55.5
#: The tray's two webs under it, inside the sides, that take the rail's screws: their thickness and depth, their play there, the boss's half breadth at a
#: screw, mm.
WEB, WEB_DEEP, PLAY, BOSS = 3.5, 13.0, 0.1, 4.5
#: The tray's pockets, a row either side of its middle: how far out their middles, half their breadth, from and to off the packs' aft end, mm.
POCKET_OUT, POCKET_HALF, POCKETS = 14.5, 12.0, ((8.0, 48.0), (62.0, 102.0), (116.0, 140.0))
#: The packs: half the gap between them, their corners' round, mm.
GAP, ROUND = 0.5, 4.0
#: The receiver under the tray between its webs: half its breadth, from and to under that, along, mm.
RECEIVER = (20.0, (-17.0, -1.0), (138.0, 176.0))


def _side():
    """The right side: the outline its loads shaped and the pockets through it, its window, its groove, its screws' holes."""
    from tools.render import heli_plate
    inside, outside = hs.mm(form.SIDE.inside), hs.mm(form.SIDE.outside)
    aft, ahead, foot, floor = hs.mm(form.GROOVE)
    out = hs.slab(heli_plate.outline(), inside, outside)
    out = out.cut(hs.slab([[hs.mm(p) for p in form.SIDE.window]], inside - hs.THROUGH, outside + hs.THROUGH))
    out = out.cut(hs.block((floor, outside + hs.THROUGH), (foot, hs.ALL), (aft, ahead)))
    return hs.screwed(out, inside - hs.THROUGH, outside + hs.THROUGH, form.SCREWS, hs.PASSED)


def _mirrored(solid):
    return solid.mirror('YZ')


def _shelf():
    """The shelf between the sides the servo ahead stands on."""
    side, foot, back = hs.mm(form.SIDE.inside), hs.mm(form.SERVOS.foot), hs.mm(form.SERVOS.back)
    out = hs.block((-side, side), (foot - SHELF, foot), (back + SHELF_IN, back + hs.mm(form.SERVO.deep) - SHELF_IN))
    return hs.screwed(out, -side - hs.THROUGH, side + hs.THROUGH, ('servo',))


def boom_axis(z):
    """The place on the boom's axis at `z`, mm."""
    return 0.0, hs.mm(form.BOOM.y) + form.BOOM.slope * (hs.mm(form.BOOM.root) - z), z


def boom_bar(inside):
    """The boom's bar, `inside` mm within its outside."""
    return hs.bar(boom_axis(hs.mm(form.BOOM.root)), boom_axis(hs.mm(form.BOOM.end)), hs.mm(form.BOOM.r) - inside)


def _boom():
    return boom_bar(0.0).cut(boom_bar(hs.mm(form.BOOM.wall)))


def _clamp(z):
    """A clamp of the boom's root between the sides."""
    side, y, half = hs.mm(form.SIDE.inside), hs.mm(form.BOOM.y), hs.mm(form.CLAMP_HALF)
    return hs.screwed(hs.block((-side, side), (y - half, y + half), hs.mm(z)).cut(boom_bar(0.0)), -side - hs.THROUGH, side + hs.THROUGH, ('boom',))


def _skid(side):
    """A skid: a tube along the ground, its nose turned up."""
    (out, r, aft, ahead), (up, nose), (along, rise) = hs.mm(form.SKIDS[:4]), hs.mm(form.SKIDS.nose), NOSE_BEND
    bend = (side * out, r + rise * (up - r), ahead + along * (nose - ahead))
    tube = hs.bent([(side * out, r, aft), (side * out, r, ahead), bend, (side * out, up, nose)], r)
    return tube.cut(hs.bar((side * out, r, aft - hs.THROUGH), (side * out, r, ahead), r - SKID_WALL))


def _bow(z):
    """A bow from one skid up under the sides to the other: a flat bar bent, a pad for its screws on each side."""
    import cadquery as cq
    (out, r), (x, y), z = hs.mm(form.SKIDS[:2]), hs.mm(form.BOWS.top), hs.mm(z)
    half = ([(x + a, y + b) for a, b in PAD] + [(x + SHOULDER[0] * (out - x), y + SHOULDER[1])] + [(out + a, b * r) for a, b in FOOT]
            + [(x + ARMPIT[0] * (out - x), y + ARMPIT[1])] + [(a, y + b) for a, b in UNDER]
            + [(x - PAD_IN, y + UNDER[1][1]), (x - PAD_IN, y + PAD[0][1])])
    bars = [cq.Workplane('XY', origin=(0.0, 0.0, z - BROAD)).polyline([(side * a, b) for a, b in half]).close().extrude(2.0 * BROAD)
            .cut(hs.bar((side * out, r, z - 2.0 * BROAD), (side * out, r, z + 2.0 * BROAD), r)) for side in (-1.0, 1.0)]
    return hs.screwed(hs.joined(bars), -x - HEADS, x + HEADS, ('skid',), hs.PASSED)


def _tray():
    """The packs' tray: a floor on the sides' rails, its ahead corners off, narrower aft where it runs on between the sides; under it two webs inside
    those, a boss at each of the rail's screws. The floor's top lies on the printer's bed."""
    import cadquery as cq
    (half, _up, long_, packed), (foot, thick, aft), inside = hs.mm(form.PACK), hs.mm(form.TRAY), hs.mm(form.SIDE.inside) - PLAY
    wide, end, (across, along) = 2.0 * half + GAP + BESIDE, packed + long_ + PAST, CORNER
    right = [(inside, aft), (inside, NARROWS), (wide, NARROWS), (wide, end - along), (wide - across, end)]
    plan = [cq.Vector(x, foot, z) for x, z in right + [(-x, z) for x, z in right[::-1]]]
    out = cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(plan, close=True)), cq.Vector(0.0, thick, 0.0)))
    for side in (-1.0, 1.0):
        out = out.union(hs.block((side * (inside - WEB), side * inside), (foot - WEB_DEEP, foot), (aft, end - along)))
        for z, y in form.SCREWS['rail']:
            out = out.union(hs.block((side * (inside - 2.0 * WEB), side * inside), (hs.MM * y - BOSS, foot), (hs.MM * z - BOSS, hs.MM * z + BOSS)))
        for near, far in POCKETS:
            out = out.cut(hs.block((side * (POCKET_OUT - POCKET_HALF), side * (POCKET_OUT + POCKET_HALF)), (foot - hs.THROUGH, foot + thick + hs.THROUGH),
                                   (packed + near, packed + far)))
    return hs.screwed(out, -inside - hs.THROUGH, inside + hs.THROUGH, ('rail',))


def _pack(side):
    (half, up, long_, aft), (foot, thick, _aft) = hs.mm(form.PACK), hs.mm(form.TRAY)
    return hs.block((side * GAP, side * (GAP + 2.0 * half)), (foot + thick, foot + thick + up), (aft, aft + long_)).edges('|Z').fillet(ROUND)


def _receiver():
    half, under, along = RECEIVER
    return hs.block((-half, half), [hs.mm(form.TRAY.foot) + v for v in under], along)


PARTS = {
    'side R': (_side, hs.CARBON, 'paht_cf'), 'side L': (lambda: _mirrored(_side()), hs.CARBON, 'paht_cf'), 'shelf': (_shelf, hs.PRINT, 'paht_cf'),
    'boom': (_boom, hs.CARBON, 'cf'), **{'boom clamp %d' % k: (lambda z=z: _clamp(z), hs.PRINT, 'paht_cf') for k, z in enumerate(form.CLAMPS)},
    'tray': (_tray, hs.PRINT, 'paht_cf'), 'receiver': (_receiver, hs.PRINT, RECEIVER_KG),
    'pack R': (lambda: _pack(1.0), hs.CELLS, PACK_KG), 'pack L': (lambda: _pack(-1.0), hs.CELLS, PACK_KG),
    'skid R': (lambda: _skid(1.0), hs.CARBON, 'cf'), 'skid L': (lambda: _skid(-1.0), hs.CARBON, 'cf'),
    **{'bow %d' % k: (lambda z=z: _bow(z), hs.PRINT, 'paht_cf') for k, z in enumerate(form.BOWS.at)}}
