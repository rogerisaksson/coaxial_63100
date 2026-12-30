"""The robot's hand in its physics: five digits, servos behind slip clutches, a thumb on a hinge.

    hand.finger('index'), hand.thumb(), hand.palm()                 # its parts as MuJoCo's XML, `side` before their names: 'right_' its mirror
    hand.drives(torque), hand.driven(drive)                         # its drives as a grip of `torque` asks them; one's rotor and its chain
    hand.padded(model, held, across, torque)                        # each pad a spring of its own on the bar held

The measures are the solids' (`machine.body.hand_form`, `tools/render/hand_solids.py`). A hub on a digit's first joint turns idlers in its first phalanx, those a
wheel free on the next joint's axis, that one the idlers of the second, and the last wheel is fixed in the tip. Between two joints' wheels stands
an odd count of idlers, so every wheel on a joint turns as the hub does. A phalanx turned about its joint under a wheel that stands still rolls round it;
added up along the chain (virtual work gives the same) the hub's angle is

    h = q1 + (middle / hub) q2 + (last / hub) q3                                                     (teeth, `shares`)

so the joints' torques stand to the hub's as those shares do whatever stands in a phalanx's way: one stopped, the others close on. One force goes along the
teeth of the whole chain, the hub's torque over its radius. Between a servo and what it turns a clutch slips past so many times the grip (`form.SLIPS`): what a
blow asks more of the teeth, it lets by. The servo turned back opens the digit, bands over its outer joints straighten them.

The thumb has a hub and a last joint, and swings on a hinge of its own on the palm's face. Where it stands against the fingers a stop bears it: what is held
presses it there, and its root's servo has next to nothing to hold.

What is held is met by the pads, flat and 3 mm proud, of soft urethane printed with a little infill so that they sink in; between them by bare print: the
ears of the joints, the ridges about the knuckles, the housing of the thumb's wheels. Each pad's contact is its own spring (`padded`).

The hand's frame is the robot's hand segment's: x to the robot's left, y up from the fingers to the wrist, z out of the palm, the forearm's axis at nought; the
thumb at the left hand's left.
"""
import math
from typing import NamedTuple

from machine import libm
from machine.body import hand_form as form

#: The hand's pads by their geoms' names' first words - the palm's, the thumb's three, the fingers' three -; those of bare print.
PARTS, BARE = ('palm', 't0', 't1', 't3', 'f1', 'f2', 'f3'), 'bare'
#: The fingers, side by side; the inertia laid on a joint, kg m2: a pad on so light a tip rings faster than the step else.
FINGERS, JOINT_KG_M2 = len(form.FINGERS), 1e-4
#: What each part of the left hand weighs with all it carries, as the solids do (`hand_solids.weighed`), kg; its middle off its joint - the palm's off the
#: wrist, the metacarpal's off its root, a phalanx's off its pads' middle across -, across, to the wrist and out of the palm, m; about that along each, kg m2.
#: Every finger has the same second.
SECOND = (0.01007, (0.0012, -0.0147, -0.0001), (6.09e-07, 3e-07, 5.71e-07))
WEIGHS = {'palm': (0.3753, (0.0048, -0.0449, 0.0018), (0.000385, 0.000246, 0.000583)),
          'metacarpal': (0.07087, (-0.0032, -0.0367, -0.0008), (1.56e-05, 9.05e-06, 2.08e-05)),
          'little 1': (0.01737, (0.0011, -0.0212, -0.0003), (2.93e-06, 5.6e-07, 2.79e-06)), 'little 2': SECOND,
          'little 3': (0.004968, (0.0008, -0.0038, 0.0004), (1.78e-07, 1.12e-07, 1.93e-07)),
          'ring 1': (0.02193, (0.0011, -0.0241, -0.0002), (4.28e-06, 6.68e-07, 4.12e-06)), 'ring 2': SECOND,
          'ring 3': (0.005866, (0.0008, -0.0056, 0.0005), (3.09e-07, 1.47e-07, 3.23e-07)),
          'middle 1': (0.02515, (0.0011, -0.0260, -0.0002), (5.39e-06, 7.47e-07, 5.2e-06)), 'middle 2': SECOND,
          'middle 3': (0.005866, (0.0008, -0.0056, 0.0005), (3.09e-07, 1.47e-07, 3.23e-07)),
          'index 1': (0.02032, (0.0011, -0.0231, -0.0003), (3.8e-06, 6.32e-07, 3.65e-06)), 'index 2': SECOND,
          'index 3': (0.005414, (0.0008, -0.0047, 0.0005), (2.38e-07, 1.29e-07, 2.53e-07)),
          'thumb 1': (0.01258, (0.0011, -0.0156, -0.0000), (1.4e-06, 4.85e-07, 1.28e-06)),
          'thumb 3': (0.007762, (0.0008, -0.0093, 0.0009), (7.26e-07, 2.39e-07, 7.22e-07))}
#: What the glove over it weighs, as it is cut (`coaxial/graphics/cloth_glove.py`), laid on the palm, kg.
GLOVE_KG = 0.0257
#: What the bands over their backs pull the joints straight with, N m/rad: the middle's the stiffer, so that the tip curls after the knuckle has pressed. A
#: hub has none: its servo turns it back.
OPENS = {'hub': 0.0, 'middle': 0.12, 'last': 0.06}
#: The number a phalanx goes by, by the joint it begins at: a thumb has no second.
NUMBERS = {'hub': 1, 'middle': 2, 'last': 3}
#: One joint alone turns till it meets the palm, deg (`finger`, `curl`).
ALONE_DEG = 150.0
#: A servo's rotor, a coreless one of ten millimetres, kg m2: a guess till one is measured.
ROTOR_KG_M2 = 1e-8
#: The pads' infill and their urethane's modulus solid, Pa: a 60A's by a 70A's 1.7 MPa at 20 % (its maker's sheet) and the two's stresses at 100 %, 1.5 and
#: 3.6. An infill leaves its share to FILL_POWER of it: a printed 82A reads 86 Shore A solid and 44 at a tenth, 14.3 and 2.0 MPa by Gent's rule. At a
#: fifth 0.88 MPa, 24 Shore A: a handlebar grip's.
FILL, SOLID_PA, FILL_POWER = 0.2, 3.5e6, 0.857
#: A pad's stiffness along its face over that into it: rubber's in shear over its own. The pads' contacts' impedance, MuJoCo's: from 0.5 to 0.9 every hold
#: reads the same.
ACROSS, GIVING = 1.0 / 3.0, 0.7
#: Where a hand aims to have a bar: in the crease between the palm's pad and a finger folded square, so far off its pad, and the air left before the palm's
#: pad, m; what is wide lies against the thumb.
OFF_CREASE_M, AIR_M = 8e-3, 0.004
#: What a N m of grip lays on what bears a thing held, N, the middle of all that is tried: a phalanx, one of the thumb's three bones, the palm.
PRESSES = {'finger': 3.6, 'thumb': 13.0, 'palm': 25.0}
#: The grip's torque, all fingers', N m: all that is tried stays through the walk by it, on something smooth as well. The thumb's at its hub over that; what its
#: root's servo presses it onto its stop with, and swings it back, N m.
GRIP_NM, THUMB_SHARE, SWING_NM = 4.0, 0.095, 0.3
#: The pads' friction: a soft urethane film's at rest on dry steel is 0.8 to 1.5, a printed one's sliding 0.5; the bare print's. The joints' stops' time
#: constant, s, and impedance.
SKIN, SMOOTH_PRINT, STOP_S, STOPPED = 0.7, 0.25, 0.002, '0.98 0.999 0.0005'
#: A step, s: at a quarter of it every hold reads the same.
STEP_S = 0.0005
#: How a clutch grips, MuJoCo's: its time constant, s, and impedance.
CLUTCHED = 'solreffriction="0.002 1" solimpfriction="0.98 0.999 0.0005"'
#: The thumb's bare print, as the solids have it, off its pads' middle and its middle joint: the housing of its wheels, from and to across and its radius; the
#: shell between its pad and its root, half its breadth and where its middle is, how far out of the bones' plane its face is, from and to along it, m.
HOUSED_M, SHELL_M = (-20.35e-3, -13.9e-3, 12.1e-3), (14.7e-3, 2.0e-3, 8.0e-3, 11.0e-3, 32.0e-3)


class Drive(NamedTuple):

    """One of a hand's drives: whose it is, what it turns {a joint: its share of the drive's torque}, how many stages of wheels it has, its torque there, and
    what its clutch lets by, N m."""

    name: str
    joints: dict
    stages: int
    nm: float
    slips: float


def _share(joint):
    """What a joint's torque is over its hub's."""
    return form.WHEELS[joint] / form.HUB


def shares(digit='index'):
    """Each joint's torque over the hub's, {its number among the bones, 1 to 3: its share}."""
    return {number: _share(joint) for joint, number in NUMBERS.items() if joint in form.joints(digit)}


def knuckle():
    """How far out of the forearm's axis the knuckles' axle stands, m."""
    return form.PALM_HALF_M - form.FACE_OUT_M


def along(torque):
    """The force along the chain's teeth, N, a finger's, as the hand grips with `torque`, N m."""
    return torque / FINGERS / (0.5 * form.MODULE_M * form.HUB)


def rotor(stages=len(form.STAGES)):
    """A servo's rotor as what it turns feels it, kg m2."""
    return ROTOR_KG_M2 * libm.sq(float(form.SERVO['ratio']) * form.ratio(stages))


def rubs(friction):
    """A geom's friction, sliding, turning, rolling."""
    return ' friction="%g 0.005 0.0001"' % friction


def smooth(friction=SMOOTH_PRINT):
    """Bare print's friction, its own whatever meets it: of two alike in rank the rougher would count."""
    return rubs(friction) + ' priority="1"'


def _hand(side):
    """1 for the left hand, -1 for the right, its mirror."""
    return -1.0 if side.startswith('right') else 1.0


def laden(part, way=1.0):
    """What `part` weighs (WEIGHS), its body's, the palm's its glove's with it; `way` -1 for one that is the mirror of what was weighed."""
    kg, (x, y, z), about = WEIGHS[part]
    kg += GLOVE_KG * (part == 'palm')
    return '<inertial pos="%g %g %g" mass="%g" diaginertia="%g %g %g"/>' % (way * x, y, z, kg, *about)


def hinge(name, turn, opens):
    """A joint about a digit's breadth, its band opening it, its stop."""
    return ('<joint name="%s" type="hinge" axis="-1 0 0" range="0 %g" limited="true" stiffness="%g" damping="0.002" armature="%g" '
            'solreflimit="%g 1" solimplimit="%s"/>' % (name, turn, opens, JOINT_KG_M2, STOP_S, STOPPED))


def _slab(name, half, along_it, out, meets):
    """A pad: a slab from its bones' middle to its face `out`, m, from and to along it as told."""
    near, far = along_it
    return '<geom name="%s" type="box" size="%g %g %g" pos="0 %g %g"%s/>' % (name, half, 0.5 * abs(near - far), 0.5 * out, 0.5 * (near + far), 0.5 * out, meets)


def _round(name, across, at, r, meets):
    """Bare print about a joint's axle: from and to across, how far along the bone, its radius, m."""
    return '<geom name="%s" type="cylinder" fromto="%g %g 0 %g %g 0" size="%g"%s/>' % (name, across[0], at, across[1], at, r, meets)


def _bones(digit, side, meets, turns, bent=()):
    """A digit's phalanges as nested bodies off its hub, their pads and the ears past them; the outer two fixed at `bent`, deg, where told."""
    letter, names, longs, text = 'ft'[digit == 'thumb'], form.joints(digit), form.lengths(digit), ''
    way = _hand(side) * (form.lanes()[form.FINGERS.index(digit)][1] if digit in form.FINGERS else 1.0)
    for k, (joint, (near, far, out), long) in enumerate(zip(names, form.pads(digit), longs)):
        n, at, fixed = NUMBERS[joint], -longs[k - 1] if k else 0.0, bool(bent) and k > 0
        part = '%s%s%d_%s' % (side, letter, n, digit)
        text += '<body name="%s" pos="0 %g 0"%s>' % (part, at, ' euler="%g 0 0"' % -bent[k - 1] if fixed else '') if k else ''
        text += laden('%s %d' % (digit, n), way) + ('' if fixed else hinge('%sq%d_%s' % (side, n, digit), ALONE_DEG if bent else turns[joint], OPENS[joint]))
        text += _slab(part, form.PAD_HALF_M, (near, far), out, meets[0])
        if k + 1 < len(names):
            half = 0.5 * form.PAD_HALF_M
            text += _round('%s%s%d_%s' % (side, BARE, n + 1, digit), (-half, half), -long, form.EARS_M[names[k + 1]], meets[1])
    return text + '</body>' * (len(names) - 1)


def finger(digit, curl=(), side='', meets=('', '')):
    """A finger in the palm's frame: three phalanges on three joints, or their outer two fixed at `curl`, deg, on one; `side`
    before its parts' names, `meets` the pads' contact attributes and the bare print's."""
    border, way, _layer = form.lanes()[form.FINGERS.index(digit)]
    return '<body name="%sf1_%s" pos="%g %g %g">%s</body>' % (side, digit, _hand(side) * (border + way * form.PADDED_M), -form.WRIST_M, knuckle(), _bones(digit, side, meets, form.TURNS, curl))


def hinged(side=''):
    """(the thumb's own axes in the hand's, as it stands against the fingers; the way of its hinge, about which it swings back), of the hand of `side`."""
    hand, lean = _hand(side), math.radians(form.HINGE_DEG)
    across, root, out = form.opposed()
    return ((across[0], *(hand * v for v in across[1:])), (hand * root[0], *root[1:]), (hand * out[0], *out[1:])), (libm.sin(lean), hand * libm.cos(lean), 0.0)


def _hinged(side):
    """The metacarpal's joint: the hinge on the palm's face, its stop where the thumb is opposed, nought."""
    axes, way = hinged(side)
    off = [a - b for a, b in zip(form.HINGE_AT, form.THUMB_ROOT_M)]
    off[0] *= _hand(side)
    axis, at = ([sum(p * q for p, q in zip(v, row)) for row in axes] for v in (way, off))
    return ('<joint name="%sq0_thumb" type="hinge" axis="%g %g %g" pos="%g %g %g" range="0 %g" limited="true" damping="0.002" armature="%g" solreflimit="%g 1" solimplimit="%s"/>'
            % (side, *axis, *at, form.SWINGS_DEG, JOINT_KG_M2, STOP_S, STOPPED))


def thumb(side='', meets=('', '')):
    """The thumb in the palm's frame, where it stands against the fingers: its metacarpal on the hinge, its two phalanges."""
    (across, root, _out), _way = hinged(side)
    hand, (x, y, z), long = _hand(side), form.THUMB_ROOT_M, form.METACARPAL_M
    begins, ends, face = form.METACARPAL_PAD_M
    half, middle, high, near, far = SHELL_M
    text = '<body name="%st0_thumb" pos="%g %g %g" xyaxes="%g %g %g %g %g %g">' % (side, hand * x, y, z, *across, *root) + laden('metacarpal', hand) + _hinged(side)
    text += _slab(side + 't0_thumb', form.PAD_HALF_M, (begins - long, ends - long), face, meets[0])
    text += _round('%s%s0_thumb' % (side, BARE), tuple(hand * v for v in HOUSED_M[:2]), -long, HOUSED_M[2], meets[1])
    text += '<geom name="%s%s9_thumb" type="box" size="%g %g %g" pos="%g %g 0"%s/>' % (side, BARE, half, 0.5 * (far - near), high, hand * middle, 0.5 * (near + far) - long, meets[1])
    text += _round('%s%s1_thumb' % (side, BARE), (-0.5 * form.PAD_HALF_M, 0.5 * form.PAD_HALF_M), -long, form.RIDGE_M, meets[1])
    return text + '<body name="%st1_thumb" pos="0 %g 0">%s</body></body>' % (side, -long, _bones('thumb', side, meets, {**form.TURNS, 'hub': form.THUMB_TURNS}))


def palm(side='', meets=('', '')):
    """The palm's weight with its heel's, its pad on its block, and the ridges about the knuckles' axle: between the fingers, at the middle and at either side."""
    (begins, ends), low = form.PADDED_M_FROM_TO, 2.0 * form.PALM_HALF_M
    outside = form.HALF_WALL_M + 2.0 * form.LANE_M + form.OUTER_M
    text = laden('palm', _hand(side))
    text += '<geom name="%spalm" type="box" size="%g %g %g" pos="0 %g %g"%s/>' % (
        side, outside, 0.5 * (ends - begins), 0.5 * (low + form.PAD_M), 0.5 * (begins + ends) - form.WRIST_M, 0.5 * form.PAD_M, meets[0])
    lids, middle, outer = form.HALF_WALL_M + form.LANE_M, form.HALF_WALL_M, 0.5 * form.OUTER_M
    for n, (x, wide) in enumerate(((-outside + outer, outer), (-lids, middle), (0.0, middle), (lids, middle), (outside - outer, outer))):
        text += '<geom name="%s%s0_%d" type="cylinder" fromto="%g %g %g %g %g %g" size="%g"%s/>' % (
            side, BARE, n, x - wide, -form.WRIST_M, knuckle(), x + wide, -form.WRIST_M, knuckle(), form.RIDGE_M, meets[1])
    return text


def clear(across, high):
    """How far up the palm, m, the middle of a bar `across` m lies clear of the opposed thumb, `high` m over the forearm's axis: off the housing of its wheels."""
    (_across, _root, (a, b, c)), (x, y, z), far = form.opposed(), form.THUMB_ROOT_M, HOUSED_M[2]
    off = (form.HALF_WALL_M + 2.0 * form.LANE_M + form.OUTER_M - x - far * a) * a + (high - z - far * c) * c
    return y + far * b + (0.5 * across - off) / b


def seat(across, missed=(0.0, 0.0), thumbed=True):
    """Where the middle of a bar `across` m lies as an open hand has it before the palm, (x, y, z) m in the hand's frame, `missed` m up
    the palm and off it from where the hand aimed: in the crease a folded finger makes, or against the thumb's pad where that comes first."""
    up = -form.WRIST_M + form.PAD_OUT_M['middle'] + 0.5 * across + OFF_CREASE_M + missed[0]
    high = form.PALM_HALF_M + form.PAD_M + 0.5 * across + AIR_M + missed[1]
    return 0.0, min(up, clear(across, high)) if thumbed else up, high


def sunk(force, across, wide, pad=form.PAD_M):
    """How deep, m, a bar `across` m presses a pad `pad` m thick and `wide` m along it with `force`, N: a bed of springs."""
    bed = SOLID_PA * libm.power(FILL, FILL_POWER) / pad
    return libm.power(force / (bed * wide * 4.0 / 3.0 * math.sqrt(across)), 2.0 / 3.0)             # known(a round bar's in Winkler's bed)


def _give(part, across, torque):
    """The stiffness of the pad on `part` where a bar `across` m meets it, N/m a contact as the hand grips with `torque`; a flat face meets the bar in two."""
    kind = {'p': 'palm', 't': 'thumb', 'f': 'finger'}[part[0]]
    force = PRESSES[kind] * torque
    pad = form.THUMB_PAD_M if kind == 'thumb' else form.PAD_M
    return 0.5 / (sunk(force, across, 2.0 * form.PAD_HALF_M * (FINGERS if kind == 'palm' else 1.0), pad) / (1.5 * force))                  # known(the tangent of a power of 3 / 2)


def _spring(m, g, held, across, torque, side):
    """The contact spring of the pad `g` of `m` on the body `held`, a bar `across` m, as MuJoCo's direct form has it (`padded`)."""
    light = m.body_invweight0[m.body(held).id][0] + m.body_invweight0[int(m.geom_bodyid[g])][0]
    spring = (1.0 - GIVING) * float(light) * _give(m.geom(g).name.removeprefix(side).split('_')[0], across, torque)
    return -spring, -2.0 * math.sqrt(ACROSS * spring / m.opt.impratio)


def _is_pad(name, side):
    """Whether the geom `name` is a pad of the hand of `side`, one of its PARTS."""
    return name.startswith(side) and name.removeprefix(side).split('_')[0] in PARTS


def padded(m, held, across, torque, side=''):
    """`m` with each pad of its hand, `side` before its name, a spring of its own on the bar `held`, `across` m: as stiff as the pad
    into it, and ACROSS of that along its face, where `machine.world.stiction` lays a contact's spring by its damper B as (B / 2)^2."""
    pads = [g for g in range(m.ngeom) if _is_pad(m.geom(g).name, side)]
    m.geom_solref[pads] = [_spring(m, g, held, across, torque, side) for g in pads]
    m.geom_solimp[pads, :2], m.geom_priority[pads] = GIVING, 1
    return m


def drives(torque=GRIP_NM, thumbed=True):
    """The hand's drives as it grips with `torque`, N m, its four fingers' all: theirs, the thumb's own and its root's, or theirs alone."""
    each, set_to = torque / FINGERS, form.slips(torque)
    fingers = [Drive(digit, {'q%d_%s' % (n, digit): share for n, share in shares(digit).items()}, len(form.STAGES), each, form.SLIPS * each) for digit in form.FINGERS]
    own_ones = [Drive('thumb', {'q%d_thumb' % n: share for n, share in shares('thumb').items()}, 1, THUMB_SHARE * torque, set_to), Drive('root', {'q0_thumb': -1.0}, 1, SWING_NM, set_to)]
    return fingers + own_ones * thumbed


def driven(drive, clutch=True, side='', turning=1.0):
    """(a drive's servo, its chain's tendon): the servo's rotor - or `turning` of them - on the chain through the clutch, or its inertia laid on the chain itself
    where `clutch` is not."""
    drag, inertia = drive.nm / form.pace(drive.stages), rotor(drive.stages) * turning
    chain = ''.join('<joint joint="%s%s" coef="%g"/>' % (side, joint, share) for joint, share in drive.joints.items())
    if not clutch:
        return '', '<fixed name="%schain_%s" armature="%g" damping="%g">%s</fixed>' % (side, drive.name, inertia, drag, chain)
    body = ('<body name="%srotor_%s" pos="0 %g 0"><joint name="%sh_%s" type="hinge" axis="-1 0 0" damping="%g" armature="%g"/>'
            '<geom type="sphere" size="0.001" mass="1e-6" contype="0" conaffinity="0"/></body>' % (side, drive.name, -form.WRIST_M, side, drive.name, drag, inertia))
    tendon = '<fixed name="%schain_%s" frictionloss="%g" %s><joint joint="%sh_%s" coef="-1"/>%s</fixed>' % (side, drive.name, drive.slips, CLUTCHED, side, drive.name, chain)
    return body, tendon


def own(side='', thumbed=True):
    """The hand's bodies that never touch each other, by pairs: its palm and its fingers; its thumb's among themselves and the palm. The thumb meets the fingers."""
    names, bones = [side + 'palm', *('%sf%d_%s' % (side, n, digit) for digit in form.FINGERS for n in shares(digit))], ['%st%d_thumb' % (side, n) for n in (0, 1, 3)]
    rows = [names, [side + 'palm', *bones]] if thumbed else [names]
    return [(a, b) for row in rows for n, a in enumerate(row) for b in row[n + 1:]]
