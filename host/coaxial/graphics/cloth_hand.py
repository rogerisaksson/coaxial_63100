"""What a hand's glove meets: a few convex shells about its bones, and where they stand as it is posed.

    shells = cloth_hand.shells()                          # {segment: [corners (n, 3) in its frame]}, the left hand's
    placed = cloth_hand.placed(turns, swung)              # {segment: (turn, spot)}, the hand's own axes, m

The segments are the palm, its heel, the drive that swings the thumb, the forearm's end, the thumb's metacarpal and each digit's bones (`bone`), as
`machine.body.hand_form` has them. A bone's frame stands on the joint it begins at, its y back along it to the wrist, its x at its pad's middle: so
the cloth's world takes it as it takes a shank (`cloth_shells`). A bone is one shell from its joint to the next, its pad's face ahead and its back
behind; the numbers of the backs are the solids' (`tools/render/hand_finger.py`), held to them by test_hand_solids.
"""
import math

from coaxial.graphics.cloth_cut import numpy
from machine.body import hand, hand_form as form

#: The palm, its heel, the drive of the thumb's root and the forearm's end; the thumb's metacarpal. A bone's name's end (`cloth_world.LIMBS`).
PALM, HEEL, ROOT, WRIST, METACARPAL, BONE = 'palm', 'heel', 'root', 'wrist', 'metacarpal', '_bone'
FIXED = (PALM, HEEL, ROOT, WRIST)
#: How far behind its axles' plane a bone's back stands at the joint it begins at and at the one ahead, m: a finger's first with its shoulder, its second,
#: a tip; the thumb's first.
BACKS_M = {'hub': (12.0e-3, 9.7e-3), 'middle': (8.6e-3, 8.6e-3), 'last': (7.8e-3, 7.0e-3)}
#: How round a tip's end is where it turns into the pad's face and into the back, m.
TIP_R_M = 5.0e-3
#: The heel from the lanes' end in (across the hand, to the wrist off the knuckles), m, and how high its thumb's side stands out of the palm; the housing
#: of the drive there: (into the palm, to the index's side) off the hinge, a circle's radius, from and to along the hinge; the forearm's tube, its radius
#: and how far up it the glove may come, m.
HEEL_AT, HEEL_HIGH_M = ((-40e-3, 66e-3), (40e-3, 66e-3), (48.7e-3, 75e-3), (24.4e-3, 99.4e-3), (13e-3, 97e-3), (-13e-3, 97e-3), (-40e-3, 70e-3)), 13.2e-3
HOUSED = (((0.0, 0.0), 12.1e-3), ((9.05e-3, -20.05e-3), 6.1e-3), ((17.4e-3, 3.0e-3), 4.2e-3), ((17.2e-3, -30.4e-3), 4.2e-3))
HOUSED_M, TUBE_R_M, UP_M = (-3e-3, 15e-3), 15e-3, 0.075
#: The metacarpal about its lane, m: from and to across, its housing's radius about the joint, its face's height, its back's at the root, its root's end.
BOXED_M, ROUND_M, FACE_M, BACK_AT_M, ENDS_M = (-20.4e-3, 16.8e-3), 12.1e-3, 13.0e-3, 13.4e-3, 39.6e-3
#: Where the palm's back begins past the knuckles, m; how far short of the metacarpal's end its face ends, and how high its end stands there.
BACK_FROM_M, SHORT_M, END_HIGH_M = 8e-3, 8e-3, 2e-3
#: How many corners a round is told by.
SIDES = 10


def bone(digit, n):
    """The segment of a digit's `n`th bone, its tip 3."""
    return '%s%d%s' % (digit, n, BONE)


def bones(digit):
    """[(its segment, the joint it begins at, how long it is, its pad (`form.pads`))] of a digit, m, from its hub out."""
    return [(bone(digit, hand.NUMBERS[joint]), joint, long, pad) for joint, long, pad in zip(form.joints(digit), form.lengths(digit), form.pads(digit))]


#: All of them, in the order the glove's world has them.
SEGMENTS = (*FIXED, METACARPAL, *(seg for digit in form.DIGITS for seg, *_rest in bones(digit)))


def _ring(at, r, first=0.0, last=2.0 * math.pi):
    """Corners round `at` in a bone's plane: (along, out)."""
    return [(at[0] + r * math.cos(a), at[1] + r * math.sin(a)) for a in (first + (last - first) * k / SIDES for k in range(SIDES))]


def _stood(corners, x):
    """The `corners` (along, out) stood across from x[0] to x[1]: (2 n, 3)."""
    return numpy().array([(across, along, out) for across in x for along, out in corners])


def _phalanx(joint, long, pad):
    """A bone's shell in its frame."""
    (_near, _far, out), (root, end), half = pad, BACKS_M[joint], form.PAD_HALF_M
    tip = joint == 'last'
    r, last = 0.5 * (out + root), 0.5 * (out + end)
    ahead = [at for z in (out - TIP_R_M, TIP_R_M - end) for at in _ring((TIP_R_M - long, z), TIP_R_M)] if tip else _ring((-long, 0.5 * (out - end)), last)
    return _stood(_ring((0.0, 0.5 * (out - root)), r) + ahead, (-half, half))


def shells():
    """{segment: [corners (n, 3) in its own frame, m]} of the left hand."""
    np = numpy()
    half, high = form.HALF_WALL_M + 2.0 * form.LANE_M + form.OUTER_M, hand.knuckle()
    knuckles = _stood(_ring((-form.WRIST_M, high), form.RIDGE_M), (-half, half))
    pad = [(form.PADDED_M_FROM_TO[k] - form.WRIST_M, form.PALM_HALF_M + form.PAD_M) for k in (0, 1)]
    back = [(form.LANES_M - form.WRIST_M, -form.PALM_HALF_M), (BACK_FROM_M - form.WRIST_M, -form.PALM_HALF_M), (form.LANES_M - form.WRIST_M, form.PALM_HALF_M)]
    heel = np.array([(x, y - form.WRIST_M, z) for x, y in HEEL_AT for z in (-form.PALM_HALF_M, high + HEEL_HIGH_M if x > 0.0 else form.PALM_HALF_M)])
    housed = np.array([(along, y, z) for (into, side), r in HOUSED for y, z in _ring((into, side), r) for along in HOUSED_M])
    tube = np.array([(x, y, z) for x, z in _ring((0.0, 0.0), TUBE_R_M) for y in (form.HEEL_M - form.WRIST_M, form.HEEL_M - form.WRIST_M + UP_M)])
    joint = _stood(_ring((0.0, 0.5 * (FACE_M - ROUND_M)), 0.5 * (FACE_M + ROUND_M)), BOXED_M)
    end = _stood([(ENDS_M - SHORT_M, FACE_M), (ENDS_M, END_HIGH_M), (ENDS_M, -BACK_AT_M)], BOXED_M)
    out = {PALM: [np.vstack([knuckles, _stood(pad + back, (-half, half))])], HEEL: [heel], ROOT: [housed], WRIST: [tube], METACARPAL: [np.vstack([joint, end])]}
    out.update({seg: [_phalanx(joint_at, long, pad_at)] for digit in form.DIGITS for seg, joint_at, long, pad_at in bones(digit)})
    return out


def _folded(deg):
    """The turn of a bone folded by `deg` on its joint: its end toward its pad's side."""
    np, (c, s) = numpy(), (math.cos(math.radians(deg)), math.sin(math.radians(deg)))
    return np.array([[1.0, 0.0, 0.0], [0.0, c, s], [0.0, -s, c]])


def _about(way, deg):
    """The turn by `deg` about the way `way`."""
    np = numpy()
    x, y, z = way
    cross, a = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]]), math.radians(deg)
    return np.eye(3) + math.sin(a) * cross + (1.0 - math.cos(a)) * cross @ cross


def _root():
    """(turn, spot) of the drive that swings the thumb: along its hinge from the cover in, into the palm, to the index's side."""
    np, a = numpy(), math.sqrt(0.5)
    way = np.array([a, a, 0.0])
    return np.stack([-way, (0.0, 0.0, -1.0), (a, -a, 0.0)], 1), np.array(form.HINGE_AT) + form.ROOT_BORDER_M * way


def placed(turns=None, swung=form.SWINGS_DEG):
    """{segment: (turn, spot)} of the left hand in its own axes - x to the thumb's side, y to the forearm off the wrist, z out of the palm, m -, its digits
    folded by `turns` {digit: a deg each bone, from the hub out}, its thumb swung back `swung` deg from where it stands against the fingers."""
    np, still = numpy(), (numpy().eye(3), numpy().zeros(3))
    out = {PALM: still, HEEL: still, WRIST: still, ROOT: _root()}
    axes, way = hand.hinged()
    swing, hinge = _about(way, swung), np.array(form.HINGE_AT)
    base = swing @ np.array(axes).T
    joint = hinge + swing @ (np.array(form.THUMB_ROOT_M) - form.METACARPAL_M * np.array(axes[1]) - hinge)
    out[METACARPAL] = base, joint
    starts = {digit: (np.eye(3), np.array([x, -form.WRIST_M, hand.knuckle()])) for digit, x in zip(form.FINGERS, form.across())}
    starts['thumb'] = base, joint
    for digit, (turn, spot) in starts.items():
        for (seg, _joint, long, _pad), deg in zip(bones(digit), (turns or {}).get(digit, (0.0, 0.0, 0.0))):
            turn = turn @ _folded(deg)
            out[seg] = turn, spot
            spot = spot - long * turn[:, 1]
    return out
