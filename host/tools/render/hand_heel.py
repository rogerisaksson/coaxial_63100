"""The hand's heel as CAD solids, mm: the wrist's end, the thumb's hinge and what swings it.

    parts()                          # {a part's name: its Part} in the hand's own axes: the heel, the root's plate and cover, its drive, its rod, its screws
    rooted(solid)                    # a solid of the root's drive's own lane laid in the hand's axes
    STOOD                            # {a print's name: which way is up on its bed}

The heel stands on the lanes' end as it is printed, the wrist up: a plate bolted to the brass in the four boxes, shoulders of 45 deg to the spigot in the
forearm's tube, hollow. At the index's side it goes out as far and carries the thumb: the hinge lies on the palm's face, 45 deg off the hand's length, so
that no face cut along it or square to it leans more than a print may. The root's servo stands on edge in a room of its own, put in from the side of its
wheels; the plate and the cover over those are built as the metacarpal's (`hand_thumb`). The hinge's rod goes from the cover through the clutch's sleeve, which
the thumb's barrel is bonded on, into a post beside that. Next to the post the heel's face is flat: the thumb's foot stands on it.
"""
from machine.body import hand_form as form
from tools.render import fasteners, hand_drive, hand_finger as hf, hand_palm, hand_shapes as hs, hand_thumb as ht
from tools.render.cad_shapes import block, mm, prism

#: The heel's near end, the lanes', and its end at the wrist, off the knuckles; its plate's thickness, its walls', its edges', mm.
NEAR, END, PLATE, WALL, EDGE = mm(form.LANES_M), mm(form.HEEL_M), 3.0, 2.4, 1.0
#: How far in from the little finger's side the hollow begins at the plate, clear of the bolts' heads; how far a screw goes into its brass, mm.
CORNERED, BITES = 8.4, 5.0
#: The spigot in the forearm's tube, 26 mm inside: across, long, its bore's radius; the wrist's middle out of the knuckles' axles' plane.
SPIGOT, BORE, MIDDLE = (25.8, 34.0), 9.7, mm(form.FACE_OUT_M - form.PALM_HALF_M)
#: How far down the back the side that carries the hinge goes, out of the palm.
CARRIED = -11.0
#: Along the root's drive's lane, mm: the cover's floor; the servo's room's floor; the hinge's rod's end, the post's from and to.
FLOOR, SHUT, ROD_TO, POST = 3.0, 35.0, 22.0, (18.2, 22.5)
#: The walls about the servo's room, the post's radius and its foot's, how far down that goes; the room round the thumb's barrel.
ROOMED, POSTED, TROUGH = 1.4, (4.8, 5.6, 7.0), 6.4
#: The cover's and the plate's screws, M3 into brass: (into the palm, to the index's side) off the hinge; an ear's radius about one, a head's room, how deep
#: that is sunk off the cover's face.
SCREWS, EAR, HEAD, SUNK = ((17.4, 3.0), (15.9, -10.3), (17.2, -30.4)), 4.2, 6.1, 4.6
#: The room of a bolt's head and its key along the hand.
KEYED = 6.0
#: The ways through the plate for the leads of the fingers' servos, half their breadth and half their height; the hollow under the hinge ends at this height.
LEADS_HALF, HOLLOW_TOP = (2.4, 3.0), 6.0
#: What is up as a print stands on its bed: the plate and the cover lie on their outer sides (`_way`).
STOOD = {'heel': hf.ON_END, 'root plate': tuple(-v for v in ht.HINGE_WAY), 'root cover': tuple(-v for v in ht.HINGE_WAY)}

AXLES = ht.stage(form.ROOT_SERVO_AT)
#: The root's drive's lane's nought in the hand's axes; its ways across, from the cover into the hand, and out of its wheels' plane, to the index's side.
NOUGHT = tuple(a + mm(form.ROOT_BORDER_M) * w for a, w in zip(ht.HINGE, ht.HINGE_WAY))
INWARD, SIDEWARD = tuple(-v for v in ht.HINGE_WAY), ht.HINGE_SIDE


def rooted(solid):
    """A solid of the root's drive's lane in the hand's axes."""
    return hs.laid(solid, NOUGHT, INWARD, SIDEWARD)


def _spot(along, side):
    """The place in the hand's plan `along` the hinge off HINGE_AT to the wrist's corner and to its `side`, the index's, (x, y)."""
    return tuple(a + along * w + side * t for a, w, t in zip(ht.HINGE[:2], ht.HINGE_WAY, ht.HINGE_SIDE))


def _stood(corners, z, edge=0.0):
    """A plan's outline stood from z[0] to z[1]."""
    return prism(corners, 'z', *z, edge=edge)


#: Along the hinge the heel ends at the root's plate; to the side the servo's room's outer wall is there.
_SEAT = mm(form.ROOT_BORDER_M) - ht.PLATE[1]
_SERVO_SIDES = (mm(form.ROOT_SERVO_AT[1]) - 0.5 * mm(form.SERVO['drawn']['case'][1]) - ht.ROOM - ROOMED, mm(form.ROOT_SERVO_AT[1]) + 0.5 * mm(form.SERVO['drawn']['case'][1]) + ht.ROOM + ROOMED)


def _outside():
    """The heel's outside: the palm's breadth drawn in to the spigot, the side that carries the hinge, the servo's room's walls, the post, the spigot."""
    half, across, z = hand_palm.HALF, 0.5 * SPIGOT[0], (hand_palm.BACK, hand_palm.FACE)
    corner = _spot(_SEAT, _SERVO_SIDES[0])
    index = (half, sum(corner) - half)                                                            # where the plate's plane meets the palm's side
    main = _stood([(-half, NEAR), (half, NEAR), index, corner, (END - corner[1] + corner[0], END), (-across, END), (-half, END + across - half)], z, EDGE)
    side = _stood([(half - 2.0 * EDGE, NEAR), (half, NEAR), (0.5 * (sum(index) + half - NEAR), 0.5 * (sum(index) - half + NEAR)), index, (half - 2.0 * EDGE, index[1])], (CARRIED, z[1]), EDGE)
    post = hs.link(POST, (0.0, 0.0), POSTED[0], (POSTED[2], 0.0), POSTED[1])
    return hs.less(hs.more(main, side, *(rooted(room) for room in _walls()), rooted(post), _round(0.5 * SPIGOT[0], END - WALL, END + SPIGOT[1])),
                   block((-3.0 * hf.FAR, 3.0 * hf.FAR), (0.0, NEAR), hf.WHOLE))


def _round(r, near, far):
    """A round bar along the wrist's middle."""
    import cadquery as cq
    return cq.Workplane('XZ', origin=(0.0, near, MIDDLE)).circle(r).extrude(near - far)


def _walls():
    """The servo's room's outside in its lane: about its lugs, about its case."""
    return [block((ht.PLATE[1], end), (low - ROOMED, high + ROOMED), _SERVO_SIDES) for (_x, (low, high)), end in zip(ht.servo_spans(AXLES[2][0]), (ht.LEDGE + ROOMED, SHUT))]


def _hollows():
    """The two hollows: from the plate up to the spigot's bore, its roof a cone; under the hinge, its roof along that."""
    import cadquery as cq
    low, back = NEAR + PLATE, hand_palm.BACK + WALL
    foot, inner = _spot(mm(form.ROOT_BORDER_M) - SHUT, _SERVO_SIDES[0]), _spot(mm(form.ROOT_BORDER_M) - SHUT, _SERVO_SIDES[1])
    along, half = END, hand_palm.HALF - WALL
    room = _stood([(CORNERED - hand_palm.HALF, low), (sum(foot) - low, low), foot, (foot[0] + along - foot[1], along), (-half, along), (-half, low + 2.0 * WALL)], (back, hand_palm.FACE - WALL))
    top = END - WALL
    cone = cq.Workplane('XY').polyline([(0.0, 0.0), (BORE + top, 0.0), (BORE, top), (0.0, top)]).close().revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)).translate((0.0, 0.0, MIDDLE))
    ends = _SEAT - 2.0 * WALL
    side = _stood([(inner[0] + low - inner[1], low), (half, low), (half, sum(_spot(ends, 0.0)) - half), _spot(ends, _SERVO_SIDES[1])], (back, HOLLOW_TOP))
    return room.intersect(cone), side


def _bolts():
    """Where the heel's bolts go into the lanes' brass, (across the hand, out of the palm)."""
    return [(border + way * x, z) for border, way, layer in ((mm(edge), way, layer) for edge, way, layer in form.lanes()) for x, z in hand_palm.BOLTS[layer]]


def _keyed(x, z):
    """What a bolt is cut: its shank's hole through the plate, its head's and its key's room from there to the wrist."""
    import cadquery as cq
    seat = NEAR + PLATE
    return [cq.Workplane('XZ', origin=(x, far, z)).circle(r).extrude(far - near) for r, near, far in ((fasteners.PASSED[hand_palm.BOLT], NEAR - hf.PAST, seat + hf.PAST), (0.5 * KEYED, seat, END + SPIGOT[1] + hf.PAST))]


def _leads():
    """The ways through the plate behind the four fingers' servos."""
    half, high = LEADS_HALF
    out = []
    for edge, way, layer in form.lanes():
        x, z = mm(edge) + way * 0.5 * sum(hand_palm.LEADS), mm(form.SERVO_AT[layer][1])
        out.append(block((x - half, x + half), (NEAR - hf.PAST, NEAR + PLATE + hf.PAST), (z - high, z + high)))
    return out


def _heel():
    """The heel."""
    turning = [hs.bar((ht.PLATE[1], ht.BARREL[0]), 2.0 * ht.RINGS, (0.0, 0.0)), hs.bar((ht.BARREL[0] - hf.AIR, POST[0]), 2.0 * TROUGH, (0.0, 0.0)), hs.bar((0.0, ROD_TO + hf.PLAY), mm(form.KNUCKLE_ROD_M) + hf.PLAY, (0.0, 0.0))]
    brass = [fasteners.seat((ht.PLATE[1], y, z), (1.0, 0.0, 0.0), hand_palm.BOLT, 0.0) for y, z in SCREWS]
    about = [hs.bar((ht.PLATE[1], ht.PLATE[1] + 2.0 * hand_palm.BRASS_DEEP), 2.0 * hand_palm.BRASS_BOSS, at) for at in SCREWS]
    seat = rooted(block((-3.0 * hf.FAR, ht.PLATE[1]), hf.WHOLE, hf.WHOLE))
    bosses = [hs.less(rooted(solid), block((-3.0 * hf.FAR, 3.0 * hf.FAR), (0.0, NEAR), hf.WHOLE)) for solid in about]
    rooms = [_turned_servo(solid) for solid in ht.servo_rooms(AXLES[2][0])]
    body = hs.less(_outside(), *_hollows(), _round(BORE, END - 2.0 * WALL, END + SPIGOT[1] + hf.PAST), *_leads())
    body = hs.less(hs.more(body, *bosses), *(rooted(solid) for solid in rooms + turning + brass), *(cut for at in _bolts() for cut in _keyed(*at)), seat)
    return body


def _turned_servo(solid):
    """A servo's room at the side its shaft stands."""
    return solid.translate((0.0, 0.0, AXLES[2][1]))


def prints():
    """{name: Part} of the heel's three prints."""
    (low, high), sides = ht.servo_spans(AXLES[2][0])[0][1], _SERVO_SIDES
    ears = [(at, EAR, on) for at, on in zip(SCREWS, ((0.0, 0.0), AXLES[1], AXLES[2]))]
    passed = [hs.bar(hf.WHOLE, 2.0 * fasteners.PASSED[hand_palm.BOLT], at) for at in SCREWS]
    plate = ht.plated(AXLES, [block(ht.PLATE, (low - ROOMED, high + ROOMED), sides), *(hs.link(ht.PLATE, at, r, on, r) for at, r, on in ears)])
    cover = ht.covered(AXLES, FLOOR, ears)
    said = {'heel': _heel(), 'root plate': rooted(hs.less(plate, *passed)), 'root cover': rooted(hs.less(cover, *passed, *(hs.bar((-FLOOR - hf.PAST, SUNK - FLOOR), HEAD, at) for at in SCREWS)))}
    return {name: hs.Part(solid, hs.PRINT) for name, solid in said.items()}


def parts():
    """{name: Part} of the heel: its prints, the root's drive, its rod, the screws and the bolts and their brass."""
    out = {**prints(), **{'root ' + name: hs.Part(rooted(part.solid), part.of) for name, part in hand_drive.thumbed(form.ROOT_SERVO_AT, ht.BARREL[1]).items()}}
    out['root rod'] = hs.Part(rooted(hs.bar((ht.SKIN - FLOOR, ROD_TO), mm(form.KNUCKLE_ROD_M), (0.0, 0.0))), hs.STEEL)
    m = hand_palm.BOLT
    for k, (y, z) in enumerate(SCREWS):
        out['root screw %d' % k] = hs.Part(rooted(fasteners.capped((SUNK - FLOOR, y, z), (1.0, 0.0, 0.0), m, ht.PLATE[1] - SUNK + FLOOR + fasteners.SUNK + BITES)), hs.STEEL)
        out['root brass %d' % k] = hs.Part(rooted(fasteners.insert((ht.PLATE[1], y, z), (1.0, 0.0, 0.0), m)), hs.BRASS)
    for k, (x, z) in enumerate(_bolts()):
        out['heel bolt %d' % k] = hs.Part(fasteners.capped((x, NEAR + PLATE, z), (0.0, -1.0, 0.0), m, PLATE + fasteners.SUNK + BITES), hs.STEEL)
        out['heel brass %d' % k] = hs.Part(fasteners.insert((x, NEAR, z), (0.0, -1.0, 0.0), m), hs.BRASS)
    return out
