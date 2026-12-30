"""The palm's prints as CAD solids, mm: a box and a lid a finger, mirrored about the hand's middle.

    parts(layer, inner)              # {name: Part}: a lane's box and lid, in its own axes (`machine.body.hand_form`); `inner` one of the middle two
    rods()                           # {name: Part}: what goes through all four, across the whole hand
    leant(solid)                     # what is drawn on the thumb's face, laid there
    STOOD                            # which way is up as each is printed

A lane's box lies on its side as it is printed, its bores upright: a floor, the palm's back, face and end about it, the tower of the knuckles' rod beside the
finger, the ledges the servo's lugs lie on. The lid shuts it, its posts on the lugs' other side: the servos are held with no screw. Two lids lie back to back
between a pair of fingers and hold their second idlers' pin in their bosses. The middle two boxes have half the thumb and half the wrist's spigot each, one
profile through the hand's width, so what bends the thumb goes along its layers. Four threaded rods hold it all together; the knuckles' and the clutches' lie
shut in between the outer boxes. The palm's face begins where the first phalanx, shut, ends.
"""
import math

from machine.body import hand_form as form
from tools.render import fasteners, hand_drive, hand_finger as hf, hand_shapes as hs
from tools.render.cad_shapes import block, mm

#: A lane's inside, its lid's thickness and the walls', mm; the palm's corners' round and its outer rims, cut aslant.
LID, WALL, ROUND, RIM = (16.6, mm(form.LANE_M)), 1.8, 4.0, 0.8
#: The hand's outside, half of it across, mm.
HALF = mm(form.HALF_WALL_M + 2.0 * form.LANE_M + form.OUTER_M)
#: The palm's outline: its near end off the knuckle's axle, its face, its back, its end at the wrist, mm.
NEAR, FACE, BACK, WRIST = 2.0, mm(form.FACE_OUT_M), -mm(form.BACK_M), mm(form.WRIST_M)
#: What the first phalanx's pad sweeps, shut to its stop: its face off the bone with some air, from where along the bone, mm.
SWEPT, SWEPT_FROM = 12.0, 11.2
#: The knuckles' ridge between the fingers, its radius about their axle; the tower beside a finger's root, from the floor to it, its radius, mm.
RIDGE, TOWER, TOWER_R = mm(form.RIDGE_M), 3.1, 6.2
#: The back's cover over the hubs: from and to off the axle, mm, from and to round it, deg; where it runs into the back.
COVER, COVERED, COVER_TO = (11.2, 12.9), (88.0, 118.0), 9.5
#: The rounds of a side plate's corners, mm: at the cover's end, where that runs into the back, where a finger folds in.
NOSE, RUN_IN, CREASE = 6.0, 4.0, 1.5
#: The four ties, M3: (to the wrist, out of the palm), mm; their bore, a boss about them, their nuts' beds: across flats, deep, and the boss about those.
TIES, TIE, TIE_BORE, TIE_BOSS, NUT_BED, NUT_BOSS = ((9.0, -12.4), (80.5, -11.9), (80.5, 6.2), (68.0, -12.0)), 3.0, 3.4, 3.3, (5.6, 2.7), 4.3
#: What is left of an outer wall over the ends of the rods that lie shut in, mm; the lids' bosses for the second idlers' pin and the clutches' rod: their
#: radii, how far they keep off the wheels' faces.
SKIN, PIN_BOSS, ROD_BOSS, OFF_FACES = 0.8, 4.6, 4.2, 0.2
#: The room about a wheel's tips and about a servo, mm; how far the lands keep off a lug; the least left over the first idler under the shelf.
CLEAR, ROOM, POSTED, OVER_IDLER = 0.4, 0.15, 0.05, 1.0
#: A servo's lugs' lands off its shaft: the rear's from and to, the front's, mm; the pips in the rear holes: across, how far they stand up.
REAR, FRONT, PIP = (17.6, 21.9), (-10.1, -5.9), (2.3, 1.2)
#: The shelf under the front lugs: its foot, how far it goes past the first idler's pin, and either side of it, mm.
SHELF, SHELF_PAST, SHELF_WIDE = 9.6, 2.9, 3.4
#: The thumb: its walls down through the palm, how far its foot spreads, its corners' round, mm; the wrist's spigot in the forearm's tube, 26 mm inside: across,
#: long, its wall, how far in it is rooted.
THUMB_WALL, THUMB_FOOT, THUMB_ROUND, SPIGOT, SPIGOT_WALL, SPIGOT_ROOT = 2.4, 5.0, 5.0, (25.8, 34.0), 3.2, 3.0
#: The palm's pad from and to, its rails; the thumb's pad up the fin from and to, its rails, mm.
PADDED, RAILS = mm((form.PADDED_FROM_M, form.PADDED_TO_M)), (24.0, 38.0, 52.0)
THUMB_PADDED, THUMB_RAILS = mm(form.THUMB_PADDED_M), (18.0, 34.0, 50.0)
#: The way through the lids behind the servos, for the leads: along and out, mm.
LEADS, LEADS_ROUND = ((64.6, 76.8), (-7.0, 2.6)), 3.0
#: What is up as a print stands on its bed.
STOOD = {'box': hf.UP, 'lid': hf.DOWN}

CLUTCH, IDLER, KNUCKLE = mm(form.CLUTCH_AT), mm(form.idler()), (0.0, 0.0)
OTHER = {'back': 'face', 'face': 'back'}


def _swept(x, grown=0.0):
    """What the first phalanx's pad sweeps as the knuckle folds to its stop: nothing of the palm stands there."""
    stop = math.radians(form.TURNS[0])
    off, on = (math.sin(stop), math.cos(stop)), (-math.cos(stop), math.sin(stop))

    def at(along, out):
        return along * on[0] + out * off[0], along * on[1] + out * off[1]
    near, far = SWEPT - grown, 2.0 * hf.FAR
    return hs.stood(x, [at(SWEPT_FROM, near), at(far, near), at(far, -far), at(SWEPT_FROM, -far)])


def _crease():
    """Where the palm's face begins, a finger's way in cut off it: its foot and its top, (y, z)."""
    stop = math.radians(form.TURNS[0])
    foot = (-math.cos(stop) * SWEPT_FROM + math.sin(stop) * SWEPT, math.sin(stop) * SWEPT_FROM + math.cos(stop) * SWEPT)
    return foot, (foot[0] - (FACE - foot[1]) / math.tan(stop), FACE)


def _outline(x, grown=0.0):
    """The palm's outside from the side, its corners round, cut where a finger folds in."""
    body = block(x, (NEAR - grown, WRIST + grown), (BACK - grown, FACE + grown)).edges('|X').fillet(ROUND + grown)
    return hs.less(body, _swept(hf.WHOLE, grown))


def _side(x):
    """A plate as the palm is from the side: the ridge about the knuckles' axle, the back's cover's end, the palm."""
    foot, top = _crease()
    return hs.profile(x, [(WRIST, BACK, ROUND), (COVER_TO, BACK, RUN_IN), (0.0, -COVER[1], RUN_IN), (-RIDGE, -COVER[1] + WALL, NOSE), (-RIDGE, RIDGE, RIDGE - CREASE), (CREASE, RIDGE, CREASE),
                          (*foot, CREASE), (*top, CREASE), (WRIST, FACE, ROUND)])


def _walls(x):
    """A lane's walls about its inside: the palm's back, face and end, the cover over its hub; open where its wheels turn."""
    ring = hs.less(_outline(x), _outline(hf.WHOLE, -WALL), block(hf.WHOLE, (-hf.FAR, COVER_TO - 0.5 * CLEAR), hf.WHOLE))
    run = hs.stood(x, [(0.0, -COVER[1]), (0.0, -COVER[0]), (COVER_TO, BACK + WALL), (COVER_TO, BACK)])
    cover = hs.arched(x, KNUCKLE, COVER, COVERED)
    return hs.less(hs.more(ring, run, cover), hs.bar(hf.WHOLE, 2.0 * COVER[0], KNUCKLE), hs.bar((-hf.FAR, mm(form.FACES_M[0])), _turned(form.STAGES[0][2]), CLUTCH),
                   hs.bar(hf.WHOLE, _turned(form.STAGES[1][1]), IDLER), hs.bar(hf.WHOLE, _turned(form.STAGES[1][0]), CLUTCH))


def _turned(teeth):
    """The diameter a wheel of `teeth` turns in."""
    return 2.0 * (mm(form.tips(teeth)) + CLEAR)


def _lands(layer, x, ends):
    """What a servo's lugs lie on or under, from x[0] to x[1]: a block an end of it, as broad as it is."""
    (y, z), half = mm(form.SERVO_AT[layer]), 0.5 * mm(form.SERVO['drawn']['case'][1])
    foot, top = max(z - half, BACK + WALL + POSTED), min(z + half, FACE - WALL - POSTED)
    return [block(x, (y + low, y + high), (foot, top)) for low, high in ends]


def _servo_room(layer, mirrored=False):
    """The room a servo stands in with its lugs: this lane's own, or `mirrored` the next one's, which reaches into this."""
    said, (y, z), g = form.SERVO['drawn'], mm(form.SERVO_AT[layer]), ROOM
    (long, wide, tall), (lugs, _foot, _top), shaft = mm(said['case']), mm(said['lugs']), mm(said['shaft'])
    (near, far, *_), ear = mm(said['holes']), hand_drive.lugged()
    head = hand_drive.SPLINE_AT + mm(said['spline'][1] + said['ring'][1])
    begins = y + 0.5 * (far - near) - 0.5 * lugs                                                 # known(the lugs' middle is their holes')
    rows = [((head - g, head + tall + g), (y - shaft - g, y - shaft + long + g)), ((ear[0] - POSTED, ear[1] + POSTED), (begins - g, begins + lugs + g))]
    bay = 2.0 * mm(form.LANE_M)
    return [block(tuple(sorted(bay - v for v in x)) if mirrored else x, on, (z - 0.5 * wide - g, z + 0.5 * wide + g)) for x, on in rows]


def _servo_rooms(layer):
    """The rooms of the lane's own servo and of the next one's."""
    return _servo_room(layer) + _servo_room(OTHER[layer], mirrored=True)


def _shelf(layer, ledge):
    """The shelf under the servo's front lugs, off its wall and aslant beneath: the first idler's pin's far end lies in it."""
    import cadquery as cq
    (at, z), y = mm(form.first_idler(layer)), mm(form.SERVO_AT[layer][0])
    wall, way = (BACK + WALL, 1.0) if layer == 'back' else (FACE - WALL, -1.0)
    reach, low, high, root = abs(z - wall) + SHELF_PAST, at - SHELF_WIDE, y + FRONT[1], wall - 0.5 * way * WALL
    under = min(reach, SHELF - hand_drive.FIRST_IDLER[1] - OVER_IDLER)

    def slab(points):
        return cq.Workplane('XZ', origin=(0.0, high, 0.0)).polyline(points).close().extrude(high - low)
    return hs.more(slab([(SHELF, root), (SHELF, wall + way * reach), (ledge, wall + way * reach), (ledge, root)]),
                   slab([(SHELF, root), (SHELF, wall + way * under), (SHELF - under, wall), (SHELF - under, root)]))


def _bored(body, floor, inner):
    """`body` with the bores of the rods and the ties: the rods shut in by an outer wall, the ties' nuts sunk in it."""
    end = -hf.FAR if inner or floor is None else floor + SKIN
    rods = [hs.bar((end, hf.FAR), mm(across) + hf.PLAY, at) for across, at in ((form.KNUCKLE_ROD_M, KNUCKLE), (form.PIN_M, CLUTCH))]
    ties = [hs.bar(hf.WHOLE, TIE_BORE, at) for at in TIES]
    beds = [] if inner or floor is None else [hs.hexed((floor - hf.PAST, floor + NUT_BED[1]), NUT_BED[0], at) for at in TIES]
    return hs.less(body, *rods, *ties, *beds)


def _box(layer, inner):
    """A lane's box."""
    floor, top, ledge = -mm(form.HALF_WALL_M if inner else form.OUTER_M), LID[0], hand_drive.lugged()[0] - POSTED
    plate = _side((floor, 0.0))
    plate = plate if inner else plate.faces('<X').edges().chamfer(RIM)
    body = hs.more(plate, _walls((0.0, top)), hs.bar((0.0, TOWER), 2.0 * TOWER_R, KNUCKLE), *(hs.bar((0.0, top), 2.0 * TIE_BOSS, at) for at in TIES))
    body = body if inner else hs.more(body, *(hs.bar((0.0, TOWER), 2.0 * NUT_BOSS, at) for at in TIES))
    body = hs.more(body, *_lands(layer, (0.0, ledge), (REAR,)), _shelf(layer, ledge))
    body = hs.more(body, *((_thumb((floor, top)), _spigot(floor)) if inner else ()))
    return _served(body, layer, inner, ledge, floor)


def _served(body, layer, inner, ledge, floor):
    """A box's `body` cut for its servo and the wheels between that and the clutch, the pips in the lugs' holes, bored, its rails on."""
    first, own, room = mm(form.first_idler(layer)), mm(form.SERVO_AT[layer]), hand_drive.FIRST_IDLER[1] + OVER_IDLER
    turn = [hs.bar((POSTED, room), _turned(teeth), at) for teeth, at in ((form.STAGES[0][1], first), (form.STAGES[0][0], own))]
    pinned = hs.bar((-hf.FAR if inner else hand_drive.FIRST_PIN[0] - POSTED, ledge), mm(form.PIN_M) + hf.PLAY, first)
    body = hs.less(body, pinned, *turn, *_servo_rooms(layer))
    (across, up), (y, z), (_near, far, apart, _bore) = PIP, own, mm(form.SERVO['drawn']['holes'])
    body = hs.more(body, *(hs.bar((ledge - PIP[1], ledge + up), across, (y + far, z + 0.5 * side * apart)) for side in (-1.0, 1.0)))
    top = LID[0]
    return hs.more(_bored(body, floor, inner), *(hs.rail((floor, top), (at, FACE)) for at in RAILS))


def _lid(layer):
    """A lane's lid: a plate, its posts on the servo's lugs, its bosses for the second idler's pin and the clutch's rod."""
    foot = hand_drive.lugged()[1] + POSTED
    inside = mm(form.FACES_M[1]) + OFF_FACES
    body = hs.more(_side(LID), *_lands(layer, (foot, LID[0]), (REAR, FRONT)), hs.bar((inside, LID[0]), 2.0 * PIN_BOSS, IDLER), hs.bar((inside, LID[0]), 2.0 * ROD_BOSS, CLUTCH))
    way, out = LEADS
    leads = block(hf.WHOLE, way, out).edges('|X').fillet(LEADS_ROUND)
    body = hs.less(body, *_servo_rooms(layer), leads, hs.bar(hf.WHOLE, mm(form.PIN_M) + hf.PLAY, IDLER), hs.bar((-hf.FAR, LID[0]), 2.0 * COVER[0], KNUCKLE))
    return hs.more(_bored(body, None, False), *(hs.rail(LID, (at, FACE)) for at in RAILS))


def leant(solid):
    """What is drawn as the thumb is from the fingers - across it, up it, out of its face -, laid on that face."""
    import cadquery as cq
    lean = math.radians(form.THUMB_LEAN_DEG)
    foot = (0.0, WRIST - mm(form.THUMB_AT_M) - 0.5 * mm(form.THUMB_THICK_M) / math.cos(lean), FACE)
    return cq.Workplane(obj=solid.val().located(cq.Location(cq.Plane(origin=foot, xDir=(1.0, 0.0, 0.0), normal=(0.0, -math.cos(lean), -math.sin(lean))))))


def _thumb(x):
    """Half the thumb across a middle lane, its foot spread on the palm's face, its two sides on through the palm as walls."""
    half, high, thick = 0.5 * mm(form.THUMB_WIDE_M), mm(form.THUMB_M), mm(form.THUMB_THICK_M)
    middle, lean = WRIST - mm(form.THUMB_AT_M), math.tan(math.radians(form.THUMB_LEAN_DEG))
    x_fin = (x[0], half - mm(form.HALF_WALL_M))
    side = 0.5 * thick / math.cos(math.radians(form.THUMB_LEAN_DEG))

    def at(out, z):
        return middle + out - lean * (z - FACE), z
    low, top = FACE - WALL, FACE + high
    fin = hs.stood(x_fin, [at(side, low), at(side, top), at(-side, top), at(-side, low)]).edges('|X and >Z').fillet(THUMB_ROUND)
    foot = hs.stood(x_fin, [(middle - side - THUMB_FOOT, low), (middle - side - THUMB_FOOT, FACE), at(-side, FACE + THUMB_FOOT), at(side, FACE + THUMB_FOOT), (middle + side + THUMB_FOOT, FACE), (middle + side + THUMB_FOOT, low)])
    walls = [block(x, (middle + out, middle + out + THUMB_WALL), (BACK + 0.5 * WALL, FACE - 0.5 * WALL)) for out in (-side, side - THUMB_WALL)]
    return hs.more(fin, foot, *walls, *(leant(hs.rail(x_fin, (up, 0.0))) for up in THUMB_RAILS))


def _spigot(floor):
    """Half the wrist's spigot, its hollow a roof of 45 deg: a round one would hang over its bed."""
    import cadquery as cq
    across, long = SPIGOT
    middle, r = FACE - mm(form.PALM_HALF_M), 0.5 * across
    plane = cq.Workplane('XZ', origin=(floor, WRIST - SPIGOT_ROOT, middle))
    deep = r - SPIGOT_WALL
    hollow = cq.Workplane('XZ', origin=(floor, WRIST - SPIGOT_ROOT - hf.PAST, middle)).polyline([(0.0, -deep), (deep, 0.0), (0.0, deep)]).close().extrude(-(long + SPIGOT_ROOT + 2.0 * hf.PAST))
    return plane.circle(r).extrude(-(long + SPIGOT_ROOT)).cut(hollow).intersect(block((floor, hf.FAR), (0.0, 4.0 * hf.FAR), hf.WHOLE))


def parts(layer, inner):
    """{name: Part} of a lane's box and lid."""
    return {'box': hs.Part(_box(layer, inner), hs.PRINT), 'lid': hs.Part(_lid(layer), hs.PRINT)}


def rods():
    """{name: Part} across the whole hand: the knuckles' rod, the clutches', the two pairs' second idlers' pins, the ties and their nuts."""
    shut, out = HALF - SKIN - hf.PLAY, {}
    out['knuckles rod'] = hs.Part(hs.bar((-shut, shut), mm(form.KNUCKLE_ROD_M), KNUCKLE), hs.STEEL)
    out['clutches rod'] = hs.Part(hs.bar((-shut, shut), mm(form.PIN_M), CLUTCH), hs.STEEL)
    lane, wall = mm(form.LANE_M), mm(form.HALF_WALL_M)
    half = lane - hand_drive.SECOND_PIN
    for name, middle in (('left', -wall - lane), ('right', wall + lane)):
        out['idlers pin ' + name] = hs.Part(hs.bar((middle - half, middle + half), mm(form.PIN_M), IDLER), hs.STEEL)
    flats, high = fasteners.NUT[round(TIE)]
    for k, at in enumerate(TIES):
        out['tie %d' % k] = hs.Part(hs.bar((-HALF + 0.5 * SKIN, HALF - 0.5 * SKIN), TIE, at), hs.STEEL)
        for name, ends in (('left', (NUT_BED[1] - high - HALF, NUT_BED[1] - HALF)), ('right', (HALF - NUT_BED[1], HALF - NUT_BED[1] + high))):
            out['tie nut %d %s' % (k, name)] = hs.Part(hs.hexed(ends, flats, at, TIE), hs.STEEL)
    return out
