"""The hand's form: its wheels, their axles, its palm, thumb and heel, for solids and physics.

    form.bones('index')                     # [(the joint behind, the one ahead, the axles off the joint behind, m)] of a digit, its tip's print aside
    form.pads('index')                      # [(from, to, how far out)] a bone's pad off the joint behind it, m, the tip's the last
    form.CLUTCH_AT, form.SERVO_AT           # a finger's drive's axles in the palm, (to the wrist, out of the palm) off the knuckle's, m
    form.lanes()                            # [(its border, m across the hand, the way in from it, the servo's layer)] a finger
    form.opposed(), form.HINGE_AT           # the thumb's own axes as it stands against the fingers; a place on what it swings on
    form.ratio(), form.slips(grip)          # how many turns the servo makes one of a hub's; what a clutch is set to, N m

A digit is one chain of stock wheels from a hub on its first joint's axle to a wheel fixed in its tip. A micro servo turns a finger's hub, two stages between
them, and on the second's shaft sits a clutch: the big wheel between two rings under a disc spring, held by a circlip, so that neither the servo's teeth nor
the finger's bear more than it lets by. Two fingers share a bay: their servos lie across the hand, one over the other, each finger's stages at its own border.
The thumb has two servos, a stage each and the same clutch: one in its metacarpal turns its hub, one in the palm's heel swings the whole of it on a hinge that
lies on the palm's face. A stop bears it where it stands against the fingers: what the hand holds presses it there, and no servo.

A lane's own axes: across from its drive's border, to the wrist, out of the palm; the knuckle's axle at nought. The metacarpal's and the root's drive's are such
lanes too, off the thumb's middle joint and off the hinge.
"""
import math

from machine import libm
from machine.body import mechatronics

#: The wheels as bought (`library/gears.toml`) and the servo (`library/servos.toml`).
_LIB = mechatronics.library()
BOUGHT, SERVO = _LIB['gears']['steel_m05'], _LIB['servos']['STS3032']
MODULE_M, FACE_M, LONG_M = (float(BOUGHT[key]) for key in ('module_m', 'face_m', 'long_m'))
#: The teeth of the wheels on a digit's joints: its hub's, its middle joint's, its last's, which is fixed in the tip.
HUB, MIDDLE, LAST = 40, 24, 16
WHEELS = {'hub': HUB, 'middle': MIDDLE, 'last': LAST}
#: The digits: the fingers as they stand across the hand, and the thumb at the index's side, which has no middle joint past its hub's.
FINGERS = ('little', 'ring', 'middle', 'index')
DIGITS = (*FINGERS, 'thumb')
#: The idlers of each one's phalanges between two joints: with four sizes of wheels its bones are a human's (Buryanov and Kotiuk, 2010), the little finger's
#: second 10 mm longer.
FAR = (12, 12, 12)
IDLERS = {'index': ((16, 12, 16), FAR), 'middle': ((16, 24, 16), FAR), 'ring': ((16, 16, 16), FAR), 'little': (FAR, FAR), 'thumb': (FAR,)}
#: From the last joint to the tip's print's end, m.
TIPS_M = {'index': 15.5e-3, 'middle': 17.5e-3, 'ring': 17.5e-3, 'little': 13.5e-3, 'thumb': 25e-3}
#: The two stages from the servo to a finger's hub: a pinion, an idler and a wheel each; the first's wheel is the clutch's, the second's the hub. The thumb's one.
STAGES = ((16, 16, 40), (16, 16, HUB))
#: What a pair of wheels in mesh passes on, its pins' drag with it.
PASSED_ON = 0.96
#: The rods' and the pins' diameters, m: the knuckles', the other wheels', the pins' of the smallest idlers.
KNUCKLE_ROD_M, PIN_M, SMALL_PIN_M = 4e-3, 3e-3, 2e-3
#: The smallest wheel, whose bore takes a pin of 2 mm.
SMALL = 12


def tips(teeth):
    """The radius over the tips of a wheel of `teeth`, m."""
    return MODULE_M * (0.5 * teeth + 1.0)


def apart(a, b):
    """How far apart the axles of two wheels in mesh stand, m."""
    return 0.5 * MODULE_M * (a + b)


def run(*teeth):
    """The axles of a line of wheels in mesh, m off the first's, to the fingers' end."""
    return tuple(-sum(apart(a, b) for a, b in zip(teeth[:n], teeth[1:n + 1])) for n in range(1, len(teeth)))


def joints(digit):
    """A digit's joints from its hub out, each by its wheel's name."""
    return ('hub', 'middle', 'last') if len(IDLERS[digit]) > 1 else ('hub', 'last')


def bones(digit):
    """[(the joint behind, the one ahead, the axles off the joint behind, m: its idlers', then the joint's ahead)] a phalanx of `digit`, its tip aside."""
    names = joints(digit)
    return [(behind, ahead, run(WHEELS[behind], *idlers, WHEELS[ahead])) for behind, ahead, idlers in zip(names, names[1:], IDLERS[digit])]


def lengths(digit):
    """A digit's bones' lengths, m: from joint to joint, the last from its joint to its pad's end."""
    return (*(-axles[-1] for _behind, _ahead, axles in bones(digit)), TIPS_M[digit] - PAD_SHORT_M['end'])


#: A bone's pad: how far past the joint behind it begins, how far short of the joint ahead it ends - past the tip's print's end -, m; how far out of the axles'
#: plane its face is, by what is ahead; the thumb's two, thicker: what is wide met the bare print of its joint first else, and slid.
PAD_FROM_M, PAD_SHORT_M = {'hub': 11.5e-3, 'middle': 11.8e-3, 'last': 6.6e-3}, {'middle': 11.8e-3, 'last': 6.4e-3, 'end': -2e-3}
PAD_OUT_M, THUMB_OUT_M = {'middle': 11.6e-3, 'last': 11.2e-3, 'end': 11.0e-3}, {'last': 13.0e-3, 'end': 12.5e-3}


def pads(digit):
    """[(from, to, how far out of the axles' plane its face is)] each bone's pad off the joint behind it, m, the tip's the last."""
    names, out = (*joints(digit), 'end'), THUMB_OUT_M if digit == 'thumb' else PAD_OUT_M
    return [(-PAD_FROM_M[behind], PAD_SHORT_M[ahead] - (long + PAD_SHORT_M['end'] * (ahead == 'end')), out[ahead])
            for behind, ahead, long in zip(names, names[1:], lengths(digit))]


#: A lane's breadth, half the wall between the middle two, the outer walls', m; where across its lane a finger's wheels' faces stand, and
#: its pads' middle: so four fingers stand evenly.
LANE_M, HALF_WALL_M, OUTER_M, FACES_M, PADDED_M = 18.5e-3, 1e-3, 2e-3, (9e-3, 9e-3 + FACE_M), 8.75e-3
#: The palm off the knuckle's axle, m: its printed face out of it, its back, its lanes' end and its heel's; from where to where on its pad lies: short of that
#: the first phalanx folds in.
FACE_OUT_M, BACK_M, LANES_M, HEEL_M, PADDED_M_FROM_TO = tips(HUB) + 0.5e-3, 16.9e-3, 66.3e-3, 96e-3, (18.5e-3, 59.2e-3)
#: How far the wrist's middle, the physics' nought, stands from the knuckles' axle, m.
WRIST_M = 86e-3
#: A clutch's axle; the servos' two layers' shafts, the one at the palm's back and the one at its face: (to the wrist, out of the palm), m.
CLUTCH_AT = (21.6e-3, -3.0e-3)
SERVO_AT = {'back': (42.5e-3, -9.0e-3), 'face': (42.5e-3, 3.4e-3)}
#: Half the palm's thickness: the wrist's middle, the forearm's own, lies half way between its face and its back.
PALM_HALF_M = 0.5 * (FACE_OUT_M + BACK_M)
#: Which layer a finger's servo lies in, the four across the hand.
LAYERS = ('back', 'face', 'face', 'back')
#: The pads' thickness, m, the thumb's, half a digit's pad's breadth; the ridges about the knuckles' axle, bare print between the fingers and at either side: their radius,
#: m; the ears at a digit's other joints.
PAD_M, THUMB_PAD_M, PAD_HALF_M = 3e-3, 5e-3, 8.7e-3
RIDGE_M, EARS_M = 11.8e-3, {'middle': 7.8e-3, 'last': 5.8e-3}
#: How far each joint folds, deg: the hub's of a finger and of the thumb, the others'.
TURNS = {'hub': 110.0, 'middle': 105.0, 'last': 75.0}
THUMB_TURNS = 60.0

#: The thumb as it stands against the fingers, off the wrist's middle (to the index's side, to the wrist, out of the forearm's axis), m: where its metacarpal's
#: line begins; how long that is, to the thumb's middle joint; how far it leans in over the palm and to the fingers, deg.
THUMB_ROOT_M, METACARPAL_M, LEANS_DEG = (42e-3, -16e-3, 14e-3), 49e-3, (12.0, 5.0)
#: What it swings on: a place on the hinge's line, m, that lies on the palm's face, 45 deg off the hand's length to the wrist's outer corner: across it no face
#: of the heel's leans more than a print may. How far it swings back to where it rests beside the index, deg.
HINGE_AT, HINGE_DEG, SWINGS_DEG = (34e-3, -16e-3, 18e-3), 45.0, 60.0
#: The thumb's middle joint's drive in its metacarpal: how far that lane's border is off its finger's own, m; the servo's shaft off the joint (to the root, out of the
#: pad), m. The root's in the heel: its border along the hinge, m past HINGE_AT; its servo's shaft off the hinge (into the palm, to the index's side), m.
THUMB_LANE_M, THUMB_SERVO_AT = 9.6e-3, (18.0e-3, 0.0)
ROOT_BORDER_M, ROOT_SERVO_AT = 19.5e-3, (9.05e-3, -20.05e-3)
#: The metacarpal's pad, off the middle joint to the root: from, to, how far out of the bones' plane its face is, m.
METACARPAL_PAD_M = (14.4e-3, 27.4e-3, 13.0e-3)

#: A clutch lets by so much of what a finger's grip asks at the most: two rings, bronze on greased steel, their outside and inside, m, the friction they are
#: reckoned with; a disc spring (DIN 2093), outside, inside, thickness, height, m. The thumb's two are the same clutch, set alike.
SLIPS, RINGS_M, RUBS, DISC_M = 1.3, (18e-3, 10e-3), 0.10, (16e-3, 8.2e-3, 0.6e-3, 1.05e-3)
#: Steel's modulus, Pa, and Poisson's number, of a disc spring.
DISC_PA, DISC_POISSON = 206e9, 0.3


def opposed():
    """The thumb's own axes in the hand's, as it stands against the fingers: across it, to its root along its bones, out of its pad."""
    into, on = (libm.tan(math.radians(deg)) for deg in LEANS_DEG)
    long = math.sqrt(1.0 + libm.sq(into) + libm.sq(on))
    root = (into / long, on / long, -1.0 / long)
    out = (-root[0] * -root[1], libm.sq(root[1]) - 1.0, -root[2] * -root[1])                      # to the fingers, less what of that goes along the bones
    far = math.sqrt(sum(libm.sq(v) for v in out))
    out = tuple(v / far for v in out)
    return (root[1] * out[2] - root[2] * out[1], root[2] * out[0] - root[0] * out[2], root[0] * out[1] - root[1] * out[0]), root, out


def meeting(p, q, from_p, from_q, side):
    """Where an axle stands `from_p` off p and `from_q` off q, on the left (+1) or the right (-1) of the way from p to q."""
    far = math.dist(p, q)
    on = (libm.sq(from_p) - libm.sq(from_q) + libm.sq(far)) / (2.0 * far)                       # known(two circles' common chord)
    off, way = side * math.sqrt(max(0.0, libm.sq(from_p) - libm.sq(on))), ((q[0] - p[0]) / far, (q[1] - p[1]) / far)
    return p[0] + on * way[0] - off * way[1], p[1] + on * way[1] + off * way[0]


def idler():
    """Where the second stage's idler stands, between the clutch and the hub."""
    pinion, between, hub = STAGES[1]
    return meeting((0.0, 0.0), CLUTCH_AT, apart(hub, between), apart(between, pinion), 1.0)


def first_idler(layer):
    """Where the first stage's idler stands, between the servo of `layer` and the clutch: on the outer side, off the other servo's way."""
    pinion, between, wheel = STAGES[0]
    return meeting(CLUTCH_AT, SERVO_AT[layer], apart(wheel, between), apart(between, pinion), 1.0 if layer == 'face' else -1.0)


def thumbed(servo_at):
    """Where the idler of a drive of the thumb's stands, between its servo's shaft at `servo_at` and its clutch at nought: at the metacarpal's back, off its pad."""
    pinion, between, wheel = STAGES[0]
    return meeting((0.0, 0.0), servo_at, apart(wheel, between), apart(between, pinion), -1.0)


def lanes():
    """[(its drive's border, m across the hand off its middle; the way in from it, 1 or -1; its servo's layer)] a finger: the outer two
    driven at the hand's sides, the inner two at its middle."""
    out = HALF_WALL_M + 2.0 * LANE_M
    return [(border, way, layer) for (border, way), layer in zip(((-out, 1.0), (-HALF_WALL_M, -1.0), (HALF_WALL_M, 1.0), (out, -1.0)), LAYERS)]


def across():
    """Where across the hand the fingers' pads' middles are, m."""
    return [border + way * PADDED_M for border, way, _layer in lanes()]


def ratio(stages=len(STAGES)):
    """How many turns the servo makes one of a hub's, `stages` between them: a finger's two, the thumb's one."""
    return math.prod(wheel / pinion for pinion, _between, wheel in STAGES[:stages])


def pace(stages=len(STAGES)):
    """The fastest a hub turns, nothing in its way, rad/s: the servo at its higher voltage."""
    return math.radians(60.0) / min(float(s) for s in SERVO['seconds_60deg']) / ratio(stages)          # known(a servo's time is told for 60 degrees)


def servo_nm(hub_nm, stages=len(STAGES)):
    """What the servo gives to turn its hub with `hub_nm`, N m: two pairs in mesh a stage between them."""
    return hub_nm / ratio(stages) / libm.power(PASSED_ON, 2.0 * stages)


def holding_nm(hub_nm, stages=len(STAGES)):
    """What the servo bears of `hub_nm` at its hub, N m, as that stands still: the pairs' friction is with it then."""
    return hub_nm / ratio(stages) * libm.power(PASSED_ON, 2.0 * stages)


def slips(grip_nm):
    """What a clutch on its shaft is set to, N m, for a hand's grip of `grip_nm`."""
    pinion, _between, hub = STAGES[1]
    return SLIPS * grip_nm / len(LAYERS) * pinion / hub / libm.sq(PASSED_ON)


def pressed(grip_nm):
    """How hard the disc spring is to press the clutch's rings, N, for that: both rings rub."""
    outer, inner = (0.5 * v for v in RINGS_M)
    mean = 2.0 / 3.0 * (libm.cube(outer) - libm.cube(inner)) / (libm.sq(outer) - libm.sq(inner))      # known(a ring's mean radius of friction)
    return slips(grip_nm) / (2.0 * RUBS * mean)


def sprung(squeezed):
    """The force of the clutch's disc spring `squeezed` m, N (Almen and Laszlo)."""
    outer, inner, thick, high = DISC_M
    over, cone, share = outer / inner, (high - thick) / thick, squeezed / thick
    shape = libm.sq((over - 1.0) / over) / ((over + 1.0) / (over - 1.0) - 2.0 / libm.log(over)) / math.pi              # known(Almen and Laszlo's)
    stiff = 4.0 * DISC_PA / (1.0 - libm.sq(DISC_POISSON)) * libm.power(thick, 4.0) / (shape * libm.sq(outer))      # known(Almen and Laszlo's)
    return stiff * share * ((cone - share) * (cone - 0.5 * share) + 1.0)                                       # known(Almen and Laszlo's)
