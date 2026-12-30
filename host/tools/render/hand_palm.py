"""The palm's prints as CAD solids, mm: a box and a lid a finger, mirrored about the hand's middle.

    parts(layer, inner)              # {name: Part}: a lane's box and lid, in its own axes (`machine.body.hand_form`); `inner` one of the middle two
    rods()                           # {name: Part}: what goes through all four, across the whole hand
    STOOD                            # which way is up as each is printed

A lane's box lies on its side as it is printed, its bores upright: a floor, the palm's back, face and end about it, the tower of the knuckles' rod beside the
finger, the ledges the servo's lugs lie on. The lid shuts it, its posts on the lugs' other side: the servos are held with no screw. Two lids lie back to back
between a pair of fingers and hold their second idlers' pin in their bosses. A tie at the knuckles and the heel's collar at the wrist (`hand_heel`) hold the
four together; the heel is bolted to brass in the boxes' ends. The knuckles' rod and the clutches' lie shut in between the outer boxes. The palm's face begins
where the first phalanx, shut, ends; from there a tongue goes in between that one's rims to the hub's teeth: past it no glove is drawn in.
"""
import math

from machine.body import hand_form as form
from tools.render import fasteners, hand_drive, hand_finger as hf, hand_shapes as hs
from tools.render.cad_shapes import block, mm

#: A lane's inside, its lid's thickness and the walls', mm; the palm's corners' round at the wrist, under the heel's collar, and its outer rims, cut aslant.
LID, WALL, ROUND, RIM = (16.6, mm(form.LANE_M)), 1.8, 2.4, 0.8
#: The hand's outside, half of it across, mm.
HALF = mm(form.HALF_WALL_M + 2.0 * form.LANE_M + form.OUTER_M)
#: The palm's outline: its near end off the knuckle's axle, its face, its back, its lanes' end at the heel, mm.
NEAR, FACE, BACK, WRIST = 2.0, mm(form.FACE_OUT_M), -mm(form.BACK_M), mm(form.LANES_M)
#: What the first phalanx's pad sweeps, shut to its stop: its face off the bone with some air, from where along the bone, mm.
SWEPT, SWEPT_FROM = 12.0, 11.2
#: The knuckles' ridge between the fingers, its radius about their axle; the tower beside a finger's root, from the floor to it, its radius, mm.
RIDGE, TOWER, TOWER_R = mm(form.RIDGE_M), 3.1, 6.2
#: The back's cover over the hubs: from and to off the axle, mm, from and to round it, deg: its end is a finger's stop as that stands straight; where it runs
#: into the back.
COVER, COVERED, COVER_TO = (12.1, 13.8), (88.0, 118.0), 9.5
#: The rounds of a side plate's corners, mm: at the cover's end, where that runs into the back, where a finger folds in.
NOSE, RUN_IN, CREASE = 6.0, 4.0, 1.5
#: The tie at the knuckles, M3: (to the wrist, out of the palm), mm; its bore, a boss about it, its nuts' beds: across flats, deep, and the boss about those.
TIES, TIE, TIE_BORE, TIE_BOSS, NUT_BED, NUT_BOSS = ((9.0, -12.4),), 3.0, 3.4, 3.3, (5.6, 2.7), 4.3
#: The bolts that hold the heel, M3: across a lane from its border and out of the palm, mm, by the lane's layer: the outer lanes' and the inner ones'; the
#: radius of the boss about one's brass insert, and how long that is.
BOLTS, BOLT, BRASS_BOSS, BRASS_DEEP = {'back': ((1.5, 5.4), (1.5, -7.0)), 'face': ((2.0, 2.6),)}, 3, 3.2, 6.1
#: What is left of an outer wall over the ends of the rods that lie shut in, mm; the lids' bosses for the second idlers' pin and the clutches' rod: their
#: radii, how far they keep off the wheels' faces.
SKIN, PIN_BOSS, ROD_BOSS, OFF_FACES = 0.8, 4.6, 4.2, 0.2
#: The room about a wheel's tips and about a servo, mm; how far the lands keep off a lug; the least left over the first idler under the shelf.
CLEAR, ROOM, POSTED, OVER_IDLER = 0.4, 0.15, 0.05, 1.0
#: A servo's lugs' lands off its shaft: the rear's from and to, the front's, mm; the pips in the rear holes: across, how far they stand up.
REAR, FRONT, PIP = (17.6, 21.9), (-10.1, -5.9), (2.3, 1.2)
#: The shelf under the front lugs: how thick its lip is, how far it goes past the first idler's pin, and either side of that, mm.
SHELF_LIP, SHELF_PAST, SHELF_WIDE = 0.6, 2.9, 3.4
#: The tongue before the hub's teeth: across the lane from and to, how far off the axle it ends, mm; its upper edge's two ends, (to the wrist, out of the palm).
TONGUE, TONGUE_OFF, TONGUE_TOP = (8.9, 13.1), 11.0, ((9.0, 4.0), (15.4, 6.1))
#: The palm's pad from and to, its rails, mm.
PADDED, RAILS = mm(form.PADDED_M_FROM_TO), (24.0, 38.0, 52.0)
#: The way out for a servo's leads through its box's end: across the lane, and either side of the servo's middle, mm.
LEADS, LEADS_HALF = (5.6, 10.4), 3.0
#: What is up as a print stands on its bed.
STOOD = {'box': hf.UP, 'lid': hf.DOWN}

CLUTCH, IDLER, KNUCKLE = mm(form.CLUTCH_AT), mm(form.idler()), (0.0, 0.0)
OTHER = {'back': 'face', 'face': 'back'}


def _swept(x, grown=0.0):
    """What the first phalanx's pad sweeps as the knuckle folds to its stop: nothing of the palm stands there."""
    stop = math.radians(form.TURNS['hub'])
    off, on = (math.sin(stop), math.cos(stop)), (-math.cos(stop), math.sin(stop))

    def at(along, out):
        return along * on[0] + out * off[0], along * on[1] + out * off[1]
    near, far = SWEPT - grown, 2.0 * hf.FAR
    return hs.stood(x, [at(SWEPT_FROM, near), at(far, near), at(far, -far), at(SWEPT_FROM, -far)])


def _crease():
    """Where the palm's face begins, a finger's way in cut off it: its foot and its top, (y, z)."""
    stop = math.radians(form.TURNS['hub'])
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
    """The shelf under the servo's front lugs, off its wall, all of it aslant beneath: the first idler's pin's far end lies in it."""
    import cadquery as cq
    (at, z), y = mm(form.first_idler(layer)), mm(form.SERVO_AT[layer][0])
    wall, way = (BACK + WALL, 1.0) if layer == 'back' else (FACE - WALL, -1.0)
    reach, low, high, root = abs(z - wall) + SHELF_PAST, at - SHELF_WIDE, y + FRONT[1], wall - 0.5 * way * WALL
    line = [(ledge, root), (ledge, wall + way * reach), (ledge - SHELF_LIP, wall + way * reach), (ledge - SHELF_LIP - reach, wall), (ledge - SHELF_LIP - reach, root)]
    return cq.Workplane('XZ', origin=(0.0, high, 0.0)).polyline(line).close().extrude(high - low)


def _bored(body, floor, inner):
    """`body` with the bores of the rods and the ties: the rods shut in by an outer wall, the ties' nuts sunk in it."""
    end = -hf.FAR if inner or floor is None else floor + SKIN
    rods = [hs.bar((end, hf.FAR), mm(across) + hf.PLAY, at) for across, at in ((form.KNUCKLE_ROD_M, KNUCKLE), (form.PIN_M, CLUTCH))]
    ties = [hs.bar(hf.WHOLE, TIE_BORE, at) for at in TIES]
    beds = [] if inner or floor is None else [hs.hexed((floor - hf.PAST, floor + NUT_BED[1]), NUT_BED[0], at) for at in TIES]
    return hs.less(body, *rods, *ties, *beds)


def _tongue():
    """The tongue from the palm's crease to the hub's teeth, its foot aslant: a square one would hang over its bed."""
    import cadquery as cq
    (tip, low), (root, high), (x0, x1) = *TONGUE_TOP, TONGUE
    slope = (high - low) / (root - tip)
    foot = cq.Workplane('XY', origin=(0.0, 0.0, -hf.FAR)).polyline([(x1, tip), (x1, root + WALL), (x0 - (root - tip), root + WALL), (x0 - (root - tip), root), (x0, tip)]).close().extrude(2.0 * hf.FAR)
    side = hs.stood(hf.WHOLE, [(tip, low), (root, high), (root + WALL, high + slope * WALL), (root + WALL, 0.0), (tip, 0.0)])
    turning = [hs.bar((-hf.FAR, TONGUE[0] - 2.0 * hf.BESIDE), 2.0 * COVER[0], KNUCKLE), hs.bar(hf.WHOLE, 2.0 * TONGUE_OFF, KNUCKLE), hs.bar(hf.WHOLE, _turned(form.STAGES[1][1]), IDLER),
               hs.bar((-hf.FAR, mm(form.FACES_M[0])), _turned(form.STAGES[0][2]), CLUTCH)]
    return hs.less(foot.intersect(side), *turning)


def _brassed(at, floor):
    """The boss about a bolt's insert in a box's end, rooted in its floor."""
    import cadquery as cq
    x, z = at
    boss = cq.Workplane('XZ', origin=(x, WRIST, z)).circle(BRASS_BOSS).extrude(BRASS_DEEP).union(block((floor, x), (WRIST - BRASS_DEEP, WRIST), (z - BRASS_BOSS, z + BRASS_BOSS)))
    return hs.less(boss, block((-hf.FAR, floor), (0.0, 3.0 * hf.FAR), hf.WHOLE))


def _box(layer, inner):
    """A lane's box."""
    floor, top, ledge = -mm(form.HALF_WALL_M if inner else form.OUTER_M), LID[0], hand_drive.lugged()[0] - POSTED
    plate = _side((floor, 0.0))
    plate = plate if inner else plate.faces('<X').edges().chamfer(RIM)
    body = hs.more(plate, _walls((0.0, top)), hs.bar((0.0, TOWER), 2.0 * TOWER_R, KNUCKLE), *(hs.bar((0.0, top), 2.0 * TIE_BOSS, at) for at in TIES))
    body = body if inner else hs.more(body, *(hs.bar((0.0, TOWER), 2.0 * NUT_BOSS, at) for at in TIES))
    body = hs.more(body, *_lands(layer, (0.0, ledge), (REAR,)), _shelf(layer, ledge))
    body = hs.more(body, _tongue(), *(_brassed(at, floor) for at in BOLTS[layer]))
    return _served(body, layer, inner, ledge, floor)


def _served(body, layer, inner, ledge, floor):
    """A box's `body` cut for its servo and the wheels between that and the clutch, the pips in the lugs' holes, bored, its rails on."""
    first, own, room = mm(form.first_idler(layer)), mm(form.SERVO_AT[layer]), hand_drive.FIRST_IDLER[1] + OVER_IDLER
    turn = [hs.bar((POSTED, room), _turned(teeth), at) for teeth, at in ((form.STAGES[0][1], first), (form.STAGES[0][0], own))]
    pinned = hs.bar((-hf.FAR if inner else hand_drive.FIRST_PIN[0] - POSTED, ledge), mm(form.PIN_M) + hf.PLAY, first)
    body = hs.less(body, pinned, *turn, *_servo_rooms(layer))
    (across, up), (y, z), (_near, far, apart, _bore) = PIP, own, mm(form.SERVO['drawn']['holes'])
    body = hs.more(body, *(hs.bar((ledge - PIP[1], ledge + up), across, (y + far, z + 0.5 * side * apart)) for side in (-1.0, 1.0)))
    top, middle = LID[0], own[1]
    body = hs.less(_bored(body, floor, inner), *(fasteners.seat((x, WRIST, z), (0.0, -1.0, 0.0), BOLT, 0.0) for x, z in BOLTS[layer]),
                   block(LEADS, (WRIST - 2.0 * WALL, WRIST + hf.PAST), (middle - LEADS_HALF, middle + LEADS_HALF)))
    return hs.more(body, *(hs.rail((floor, top), (at, FACE)) for at in RAILS))


def _lid(layer):
    """A lane's lid: a plate, its posts on the servo's lugs, its bosses for the second idler's pin and the clutch's rod."""
    foot = hand_drive.lugged()[1] + POSTED
    inside = mm(form.FACES_M[1]) + OFF_FACES
    body = hs.more(_side(LID), *_lands(layer, (foot, LID[0]), (REAR, FRONT)), hs.bar((inside, LID[0]), 2.0 * PIN_BOSS, IDLER), hs.bar((inside, LID[0]), 2.0 * ROD_BOSS, CLUTCH))
    body = hs.less(body, *_servo_rooms(layer), hs.bar(hf.WHOLE, mm(form.PIN_M) + hf.PLAY, IDLER), hs.bar((-hf.FAR, LID[0]), 2.0 * COVER[0], KNUCKLE))
    return hs.more(_bored(body, None, False), *(hs.rail(LID, (at, FACE)) for at in RAILS))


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
