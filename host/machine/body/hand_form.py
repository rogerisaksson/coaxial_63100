"""The hand's form: its wheels, their axles, its palm and thumb, for its solids and its physics.

    form.FIRST, form.SECOND                 # how far off the knuckle's axle a finger's axles stand, m: each its idlers', then its joint's
    form.CLUTCH_AT, form.SERVO_AT           # a finger's drive's axles in the palm, (to the wrist, out of the palm) off the knuckle's, m
    form.lanes()                            # [(its border, m across the hand, the way in from it, the servo's layer)] a finger
    form.ratio(), form.slips(grip)          # how many turns the servo makes one of a hub's; what a clutch is set to, N m

A finger is one chain of stock wheels from a hub on the knuckle's axle to a wheel fixed in its tip. A micro servo turns the hub, two
stages between them, and on the second's shaft sits a clutch: the big wheel between two rings under a disc spring, held by a
circlip, so that neither the servo's teeth nor the finger's bear more than it lets by. Two fingers share a bay: their servos lie across
the hand, one over the other, each finger's stages at its own border. All of it rides on rods that stand still.

A lane's own axes: across from its drive's border, to the wrist, out of the palm; the knuckle's axle at nought.
"""
import math

from machine import libm
from machine.body import mechatronics

#: The wheels as bought (`library/gears.toml`) and the servo (`library/servos.toml`).
_LIB = mechatronics.library()
BOUGHT, SERVO = _LIB['gears']['steel_m05'], _LIB['servos']['STS3032']
MODULE_M, FACE_M, LONG_M = (float(BOUGHT[key]) for key in ('module_m', 'face_m', 'long_m'))
#: The hub's teeth, the middle joint's wheel's, the last's, which is fixed in the tip; the idlers' in the first phalanx and in the second.
HUB, MIDDLE, LAST, IDLERS = 40, 24, 16, ((16, 16, 16), (12, 12, 12))
#: The two stages from the servo to the hub: a pinion, an idler and a wheel each; the first's wheel is the clutch's, the second's the hub.
STAGES = ((16, 16, 40), (16, 16, HUB))
#: What a pair of wheels in mesh passes on, its pins' drag with it.
PASSED_ON = 0.96
#: The rods' and the pins' diameters, m: the knuckles', the other wheels', the second phalanx's idlers'.
KNUCKLE_ROD_M, PIN_M, SMALL_PIN_M = 4e-3, 3e-3, 2e-3


def tips(teeth):
    """The radius over the tips of a wheel of `teeth`, m."""
    return MODULE_M * (0.5 * teeth + 1.0)


def apart(a, b):
    """How far apart the axles of two wheels in mesh stand, m."""
    return 0.5 * MODULE_M * (a + b)


def _run(start, teeth):
    """The axles of a line of wheels in mesh, m off the first's at `start`, to the fingers' end."""
    out = []
    for a, b in zip(teeth, teeth[1:]):
        start -= apart(a, b)
        out.append(start)
    return tuple(out)


#: Off the knuckle's axle along the finger, m: the first phalanx's idlers and the middle joint; the second's and the last joint; the tip's end.
FIRST = _run(0.0, (HUB, *IDLERS[0], MIDDLE))
SECOND = _run(FIRST[-1], (MIDDLE, *IDLERS[1], LAST))
TIP_M = 0.0175
#: A lane's breadth, half the wall between the middle two, the outer walls', m; where across its lane a finger's wheels' faces stand, and
#: its pads' middle: so four fingers stand evenly.
LANE_M, HALF_WALL_M, OUTER_M, FACES_M, PADDED_M = 18.5e-3, 1e-3, 2e-3, (9e-3, 9e-3 + FACE_M), 8.75e-3
#: The palm off the knuckle's axle, m: its printed face out of it, its back, its end at the wrist; from where on its pad lies: short of that the
#: first phalanx folds in.
FACE_OUT_M, BACK_M, WRIST_M, PADDED_FROM_M = tips(HUB) + 0.5e-3, 16.9e-3, 86e-3, 18.5e-3
#: A clutch's axle; the servos' two layers' shafts, the one at the palm's back and the one at its face: (to the wrist, out of the palm), m.
CLUTCH_AT = (21.6e-3, -3.0e-3)
SERVO_AT = {'back': (42.5e-3, -9.0e-3), 'face': (42.5e-3, 3.4e-3)}
#: Half the palm's thickness: the wrist's middle, the forearm's own, lies half way between its face and its back.
PALM_HALF_M = 0.5 * (FACE_OUT_M + BACK_M)
#: Which layer a finger's servo lies in, the four across the hand.
LAYERS = ('back', 'face', 'face', 'back')
#: The thumb, a fin of the palm's own that no drive turns: how far from the wrist its middle meets the palm's face, how high it stands, how wide along
#: what is held and how thick, m; how far it leans to the fingers, deg.
THUMB_AT_M, THUMB_M, THUMB_WIDE_M, THUMB_THICK_M, THUMB_LEAN_DEG = 14e-3, 65e-3, 28e-3, 14e-3, 10.0
#: The pads' thickness, m: on the fingers and the palm, on the thumb; half a finger's pad's breadth.
PAD_M, THUMB_PAD_M, PAD_HALF_M = 3e-3, 4e-3, 8.7e-3
#: The three phalanges' pads: from and to along the finger off the knuckle's axle, and how far out of the axles' plane their faces are, m; to where up the
#: thumb and along the palm the others go.
PADS_M = ((-11.5e-3, -28.2e-3, 11.6e-3), (-51.8e-3, -61.6e-3, 11.2e-3), (-74.6e-3, -87.5e-3, 11.0e-3))
PADDED_TO_M, THUMB_PADDED_M = 59.2e-3, (6.4e-3, 61.5e-3)
#: The ridges about the knuckles' axle, bare print between the fingers and at either side: their radius, m; the ears at a finger's two other joints.
RIDGE_M, EARS_M = 10.6e-3, (7.0e-3, 6.5e-3)
#: How far each joint folds, deg.
TURNS = (110.0, 105.0, 75.0)

#: A clutch lets by so much of what a finger's grip asks at the most: two rings, bronze on greased steel, their outside and inside, m, the friction they are
#: reckoned with; a disc spring (DIN 2093), outside, inside, thickness, height, m.
SLIPS, RINGS_M, RUBS, DISC_M = 1.3, (18e-3, 10e-3), 0.10, (16e-3, 8.2e-3, 0.6e-3, 1.05e-3)
#: Steel's modulus, Pa, and Poisson's number, of a disc spring.
DISC_PA, DISC_POISSON = 206e9, 0.3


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


def lanes():
    """[(its drive's border, m across the hand off its middle; the way in from it, 1 or -1; its servo's layer)] a finger: the outer two
    driven at the hand's sides, the inner two at its middle."""
    out = HALF_WALL_M + 2.0 * LANE_M
    return [(border, way, layer) for (border, way), layer in zip(((-out, 1.0), (-HALF_WALL_M, -1.0), (HALF_WALL_M, 1.0), (out, -1.0)), LAYERS)]


def across():
    """Where across the hand the fingers' pads' middles are, m."""
    return [border + way * PADDED_M for border, way, _layer in lanes()]


def ratio():
    """How many turns the servo makes one of a hub's."""
    return math.prod(wheel / pinion for pinion, _between, wheel in STAGES)


def pace():
    """The fastest a hub turns, nothing in its way, rad/s: the servo at its higher voltage."""
    return math.radians(60.0) / min(float(s) for s in SERVO['seconds_60deg']) / ratio()          # known(a servo's time is told for 60 degrees)


def servo_nm(finger_nm):
    """What the servo gives to turn its finger's hub with `finger_nm`, N m: four pairs in mesh between them."""
    return finger_nm / ratio() / libm.power(PASSED_ON, 2.0 * len(STAGES))


def holding_nm(finger_nm):
    """What the servo bears of `finger_nm` at the hub, N m, as the finger stands still: the pairs' friction is with it then."""
    return finger_nm / ratio() * libm.power(PASSED_ON, 2.0 * len(STAGES))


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
