"""The thumb's metacarpal as CAD solids, mm: a shell for its servo, a plate and a cover.

    parts()                          # {a part's name: its Part} in its lane's own axes (`machine.body.hand_form`): its prints, its drive, its rod, its ties
    placed(solid, swung)             # a solid of that lane laid in the hand's axes, swung back so many deg from where it stands against the fingers
    onto(solid)                      # a solid of the thumb's own digit's axes (`hand_finger`) laid in the metacarpal's lane
    housed(x, stage, air), plated(...), covered(...)      # what goes round a stage's three wheels: the heel's root's drive is built so as well
    STOOD                            # {a print's name: which way is up on its bed}

The servo goes into the shell from the side of its wheels, its lugs on a ledge there, and the plate shuts it in: the idler's pin has one end in the plate and
one in the cover. The phalanx stands between the plate's collar and the shell's tower; the clutch's sleeve goes through its wall into its hub, and all of it
turns on one rod from the cover to the tower. The shell's back runs over the hub as the palm does over a finger's, and stops the phalanx straight there.

What the thumb swings on lies aslant through the shell's foot: a barrel bonded on the root's clutch's sleeve, a root from there into the shell's back, a foot
that stands on the heel's face where the thumb is opposed: what the hand holds presses it there. Barrel, root and foot are cut along the hinge's own ways,
45 deg to the bed the shell is printed on: none of it hangs.
"""
import math

from machine.body import hand_form as form
from tools.render import hand_drive, hand_finger as hf, hand_palm, hand_shapes as hs
from tools.render.cad_shapes import block, mm

#: Along the lane, mm: the plate between the wheels and the servo, the cover's floor, the shell from the plate to its own floor's two faces, the ledge the
#: servo's lugs lie on, the end of the plate's collar about the clutch, the face of the tower beside the phalanx.
PLATE, FLOOR, SHELL, LEDGE, COLLAR_TO, TOWER_FROM = (4.5, 5.65), 2.0, (5.65, 33.3, 35.1), 12.75, 11.0, 26.3
#: The room about a wheel's tips, a wall about that; about the clutch's rings; about the servo; what is left over a rod's end, mm.
CLEAR, WALL, RINGS, ROOM, SKIN = 0.4, 1.2, 9.4, 0.15, 0.8
#: The shell's outline from the side, (to the root, out of the pad), mm: its face and its back, that thicker to the root, where the hinge's root goes in.
OUTLINE = ((0.0, 8.0), (32.0, 8.0), (39.6, 1.6), (39.6, -12.2), (36.0, -13.4), (22.0, -8.2), (0.0, -8.2))
#: The tower's radius, its foot's, and how far that goes up it.
TOWER = (4.6, 7.6, 4.0)
#: Where the back's cover over the hub runs into the back, off the joint.
COVER_TO = 12.0
#: The ties, M2, off the middle joint, the first two through the cover as well; the bosses about them, and about their heads and their nuts.
TIES, BOSS, ENDED = ((11.2, 8.4), (23.6, -8.6), (33.4, -9.0)), 2.1, 3.0
#: The hinge's barrel: from and to along it, off the root's drive's border, its radius; the root's half breadth, how far up the bones it goes; how far to the
#: thumb's back the foot goes that stands on the heel's face.
BARREL, BARREL_R, ROOT_HALF, ROOT_TO, FOOT_TO = (7.9, 17.9), 6.0, 6.0, 11.5, 11.8
#: What the shell leaves about the hinge: round the root's wheels' housing, round its clutch's spring, round the post, each its radius and from and to along it.
KEPT = ((12.5, -hf.FAR, 5.95), (8.6, 5.9, 7.5), (5.2, 17.9, hf.FAR))
#: What is up as a print stands on its bed.
STOOD = {'metacarpal shell': hf.DOWN, 'metacarpal plate': hf.UP, 'metacarpal cover': hf.UP}

JOINT, SERVO_AT, STAGE = (0.0, 0.0), mm(form.THUMB_SERVO_AT), (form.STAGES[0][2], form.STAGES[0][1], form.STAGES[0][0])
#: The thumb's pad's middle across the lane; the hand's own axes' nought off the physics' (`form.WRIST_M`), mm.
MIDDLE, OFF = mm(form.THUMB_LANE_M + form.PADDED_M), (0.0, mm(form.WRIST_M), mm(form.FACE_OUT_M - form.PALM_HALF_M))
#: The hinge's way to the wrist's outer corner, and square to it in the palm's plane to the index's side.
HINGE_WAY, HINGE_SIDE = (math.sqrt(0.5), math.sqrt(0.5), 0.0), (math.sqrt(0.5), -math.sqrt(0.5), 0.0)
ACROSS, ROOTWARD, OUT = form.opposed()


def _dot(a, b):
    return sum(p * q for p, q in zip(a, b))


def in_hand(at):
    """A place of the physics', m, in the hand's own axes, mm."""
    return tuple(1e3 * a + b for a, b in zip(at, OFF))


#: The hinge's place in the hand's axes; where the metacarpal's lane has its nought there: the middle joint, less how far its pad's middle is across.
HINGE = in_hand(form.HINGE_AT)
NOUGHT = tuple(r - mm(form.METACARPAL_M) * b - MIDDLE * x for r, b, x in zip(in_hand(form.THUMB_ROOT_M), ROOTWARD, ACROSS))


def owned(at):
    """A place of the hand's axes in the metacarpal's lane."""
    off = [a - b for a, b in zip(at, NOUGHT)]
    return tuple(_dot(off, axis) for axis in (ACROSS, ROOTWARD, OUT))


def _turned(way):
    """A way of the hand's axes in the metacarpal's lane."""
    return tuple(_dot(way, axis) for axis in (ACROSS, ROOTWARD, OUT))


def placed(solid, swung=0.0):
    """A solid of the metacarpal's lane in the hand's axes, `swung` deg back from where the thumb stands against the fingers."""
    out, (x, y, z), (a, b, c) = hs.laid(solid, NOUGHT, ACROSS, OUT), HINGE, HINGE_WAY
    return out.rotate((x, y, z), (x + a, y + b, z + c), swung) if swung else out


def onto(solid):
    """A solid of the thumb's digit's own axes in the metacarpal's lane."""
    return solid.translate((mm(form.THUMB_LANE_M), -hf.HUBS['thumb'][0], 0.0))


def stage(servo_at):
    """The axles of a drive of the thumb's in its lane, mm: its clutch's, its idler's, its servo's."""
    return JOINT, mm(form.thumbed(servo_at)), mm(servo_at)


def housed(x, axles, air):
    """What goes round a stage's three wheels from x[0] to x[1], `air` off their tips."""
    return hs.hull(x, [(at, mm(form.tips(teeth)) + air) for at, teeth in zip(axles, STAGE)])


def plated(axles, outside):
    """The plate between a stage's wheels and its servo: its outline round the wheels and `outside`, open for the clutch and the servo's ring, bored for the pin."""
    (clutch, idler, servo), ring = axles, mm(form.SERVO['drawn']['ring'][0])
    return hs.less(hs.more(housed(PLATE, axles, CLEAR + WALL), *outside), hs.bar(hf.WHOLE, 2.0 * RINGS, clutch), hs.bar(hf.WHOLE, ring + 2.0 * CLEAR, servo),
                   hs.bar(hf.WHOLE, mm(form.PIN_M) + hf.PLAY, idler))


def covered(axles, floor, ears):
    """The cover over a stage's wheels: a floor and a rim, its `ears` [(where, its radius, the axle it is joined to)] from the bed up, the rod's and the pin's
    ends shut in its floor."""
    (clutch, idler, _servo), whole = axles, (-floor, PLATE[0] - hf.BESIDE)
    body = hs.less(hs.more(housed(whole, axles, CLEAR + WALL), *(hs.link(whole, at, r, on, r) for at, r, on in ears)), housed((0.0, whole[1] + hf.PAST), axles, CLEAR))
    body = hs.more(body, *(hs.bar(whole, 2.0 * r, at) for at, r, _on in ears))
    turning = [hs.bar((0.0, whole[1] + hf.PAST), 2.0 * (mm(form.tips(teeth)) + CLEAR), at) for at, teeth in zip(axles, STAGE)]
    return hs.less(body, *turning, *(hs.bar((SKIN - floor, whole[1]), mm(across) + hf.PLAY, at) for across, at in ((form.KNUCKLE_ROD_M, clutch), (form.PIN_M, idler))))


def servo_spans(y):
    """Of the room of a servo whose shaft stands at `y`, [(from and to along the lane, from and to along the servo)]: its lugs', from its wheels' side to the ledge,
    and its case's."""
    (long, _wide, _tall), shaft, lugs = mm(form.SERVO['drawn']['case']), mm(form.SERVO['drawn']['shaft']), mm(form.SERVO['drawn']['lugs'][0])
    begins = hand_drive.lugs_from(y)
    return [((PLATE[0], LEDGE), (begins - ROOM, begins + lugs + ROOM)), ((PLATE[0], SHELL[1]), (y - shaft - ROOM, y - shaft + long + ROOM))]


def servo_rooms(y):
    """That room, the servo's breadth across."""
    half = 0.5 * mm(form.SERVO['drawn']['case'][1]) + ROOM
    return [block(x, along, (-half, half)) for x, along in servo_spans(y)]


def _hinged(solid):
    """A solid of the hinge's own axes - along it from the root's drive's border in, from the thumb's back to its pad's side, up its bones - in the metacarpal's lane."""
    at = tuple(a + mm(form.ROOT_BORDER_M) * w for a, w in zip(HINGE, HINGE_WAY))
    along, up = _turned(tuple(-v for v in HINGE_WAY)), _turned(tuple(-v for v in ROOTWARD))
    share = _dot(along, up)
    up = tuple(u - share * a for u, a in zip(up, along))
    return hs.laid(solid, owned(at), along, up)


def _kept():
    """The room the shell leaves about the hinge for what turns there and what stands still."""
    return [_hinged(hs.bar((near, far), 2.0 * r)) for r, near, far in KEPT]


def _rooted():
    """The hinge's barrel, the root from it into the shell, the foot beside that, cut by the heel's face."""
    foot, root = block(BARREL, (-FOOT_TO, 0.0), (-2.0 * BARREL_R, ROOT_TO)), block(BARREL, (-ROOT_HALF, ROOT_HALF), (0.0, ROOT_TO))
    face = hs.laid(block((-hf.FAR, hf.FAR), (-hf.FAR, hf.FAR), (-hf.FAR, 0.0)), owned((HINGE[0], HINGE[1], mm(form.FACE_OUT_M))), _turned((1.0, 0.0, 0.0)), _turned((0.0, 0.0, 1.0)))
    return hs.more(hs.less(_hinged(foot), face), _hinged(root), _hinged(hs.bar(BARREL, 2.0 * BARREL_R)))


def _arch(x):
    """The back's cover over the hub, and the way from it into the back."""
    (near, far), (_first, deep) = hand_palm.COVER, (0.0, -OUTLINE[-1][1])
    run = hs.stood(x, [(0.0, -far), (0.0, -near), (COVER_TO, WALL - deep), (COVER_TO, -deep)])
    return hs.more(hs.arched(x, JOINT, hand_palm.COVER, hand_palm.COVERED), run)


def _shell():
    """The shell: the box about the servo, the tower of the rod's far end, the back over the hub, the hinge's root."""
    near, floor, end = SHELL
    (thin, wide, high), whole = TOWER, (near, end)
    nuts = (end - hf.NUT_BED[1] - WALL, end)
    box = hs.more(hs.stood(whole, OUTLINE), _arch(whole), *(hs.bar(whole, 2.0 * BOSS, at) for at in TIES), *(hs.bar(nuts, 2.0 * ENDED, at) for at in TIES))
    turning = hs.bar((-hf.FAR, TOWER_FROM + high), 2.0 * hand_palm.COVER[0], JOINT)
    tower = hs.more(hs.bar((TOWER_FROM, end), 2.0 * thin, JOINT), hs.link((floor, end), JOINT, wide, (COVER_TO, 0.0), wide), _coned((TOWER_FROM + high - (wide - thin), TOWER_FROM + high), thin, wide), hs.bar((TOWER_FROM + high, end), 2.0 * wide, JOINT))
    body = hs.more(hs.less(box, turning, hs.bar((TOWER_FROM + high, floor), 2.0 * hand_palm.COVER[0], JOINT)), tower, _rooted())
    body = hs.less(body, *_kept(), *servo_rooms(SERVO_AT[0]), _hinged(hs.bar((-hf.FAR, hf.FAR), hand_drive.SEAT + hf.PLAY)), hs.bar((-hf.FAR, end - SKIN), mm(form.KNUCKLE_ROD_M) + hf.PLAY, JOINT),
                   *(hs.bar(hf.WHOLE, hf.SCREW_BORE, at) for at in TIES), *(hs.hexed((end - hf.NUT_BED[1], end + hf.PAST), hf.NUT_BED[0], at) for at in TIES))
    middle = (MIDDLE - mm(form.PAD_HALF_M) + hf.PAST, MIDDLE + mm(form.PAD_HALF_M) - hf.PAST)
    return hs.more(body, *(hs.rail(middle, (at, OUTLINE[0][1])) for at in hand_pads_rails()))


def hand_pads_rails():
    from tools.render import hand_pads
    return hand_pads.METACARPAL_RAILS


def _coned(x, near, far):
    """A cone about the joint's axle from the radius `near` at x[0] to `far` at x[1]."""
    import cadquery as cq
    return cq.Workplane('XY').polyline([(x[0], 0.0), (x[0], near), (x[1], far), (x[1], 0.0)]).close().revolve(360.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))


def prints():
    """{name: Part} of the metacarpal's three prints."""
    axles, boss = stage(form.THUMB_SERVO_AT), 2.0 * BOSS
    plate = hs.less(plated(axles, [hs.stood(PLATE, OUTLINE), *(hs.bar(PLATE, boss, at) for at in TIES)]), *_kept(), *(hs.bar(hf.WHOLE, hf.SCREW_BORE, at) for at in TIES))
    plate = hs.more(plate, hs.bar((PLATE[0], COLLAR_TO), 2.0 * (RINGS + WALL), JOINT, 2.0 * RINGS))
    ears = [(at, ENDED, on) for at, on in zip(TIES[:2], (JOINT, axles[2]))]
    cover = hs.less(covered(axles, FLOOR, ears), *(hs.bar(hf.WHOLE, hf.SCREW_BORE, at) for at in TIES[:2]), *(hs.bar((-FLOOR - hf.PAST, hf.HEAD_BED[1] - FLOOR), hf.HEAD_BED[0], at) for at in TIES[:2]))
    said = {'metacarpal shell': _shell(), 'metacarpal plate': plate, 'metacarpal cover': cover}
    return {name: hs.Part(solid, hs.PRINT) for name, solid in said.items()}


def tied(name, at, begins, ends):
    """{name: Part} of a tie of M2 from its head's underside at `begins` to its nut in the bed at `ends`, and that nut."""
    (head, high), (flats, thick) = hf.HEAD, hf.NUT
    screw = hs.more(hs.bar((begins - high, begins), head, at), hs.bar((begins, ends - hf.PLAY), hf.SCREW, at))
    return {name: hs.Part(screw, hs.STEEL), name + ' nut': hs.Part(hs.hexed((ends - hf.NUT_BED[1], ends - hf.NUT_BED[1] + thick), flats, at, hf.SCREW), hs.STEEL)}


def parts():
    """{name: Part} of the metacarpal: its prints, its drive, its rod, its ties."""
    drive = {'thumb ' + name: part for name, part in hand_drive.thumbed(form.THUMB_SERVO_AT, mm(form.THUMB_LANE_M + form.FACES_M[1])).items()}
    face = tuple(mm(form.THUMB_LANE_M + at) for at in form.FACES_M)
    out = {**prints(), **drive, 'thumb rod': hs.Part(hs.bar((SKIN - FLOOR, SHELL[2] - SKIN), mm(form.KNUCKLE_ROD_M), JOINT), hs.STEEL),
           'hub': hs.Part(hand_drive.wheel(form.HUB, face, JOINT, 0.0, bore=hand_drive.SEAT), hs.STEEL)}
    for k, at in enumerate(TIES):
        out.update(tied('metacarpal tie %d' % k, at, hf.HEAD_BED[1] - FLOOR if k < 2 else PLATE[0], SHELL[2]))
    return out
