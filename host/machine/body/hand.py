"""The robot's hand in its physics: four fingers, a micro servo and a slip clutch each, a fixed thumb.

    hand.finger(k), hand.thumb(), hand.palm(), hand.driven(k)       # its parts as MuJoCo's XML, `side` before their names
    hand.padded(model, held, across, torque)                        # each pad a spring of its own on the bar held

The measures are the solids' (`machine.body.hand_form`, `tools/render/hand_solids.py`). A hub on the knuckle's axis turns idlers in the first phalanx, those a
wheel free on the middle joint's axis, that one the idlers of the second, and the last wheel is fixed in the last phalanx. Between two joints' wheels stands
an odd count of idlers, so every wheel on a joint turns as the hub does. A phalanx turned about its joint under a wheel that stands still rolls round it;
added up along the chain (virtual work gives the same) the hub's angle is

    h = q1 + (middle / hub) q2 + (last / hub) q3                                                     (teeth, `shares`)

so the joints' torques stand to the hub's as those shares do whatever stands in a phalanx's way: one stopped, the others close on. One force goes along the
teeth of the whole chain, the hub's torque over its radius. Between the servo and the hub a clutch slips past so many times the grip (`form.SLIPS`): what a
blow asks more of the teeth, it lets by. The servo turned back opens the finger, bands over its two outer joints straighten them.

What is held is met by the pads, flat and 3 mm proud, of soft urethane printed with a little infill so that they sink in; between them by bare print: the
ears of the two joints, the ridges about the knuckles. Each pad's contact is its own spring (`padded`).

The hand's frame is the robot's hand segment's: y up from the fingers to the wrist, z out of the palm, the forearm's axis at nought.
"""
import math

from machine import libm
from machine.body import hand_form as form, structural

#: The hand's parts by their geoms' names' first words; those of bare print.
PARTS, BARE = ('palm', 'thumb', 'f1', 'f2', 'f3'), 'bare'
#: The fingers, side by side; the inertia laid on a joint, kg m2: a pad on so light a tip rings faster than the step else.
FINGERS, JOINT_KG_M2 = len(form.LAYERS), 1e-4
#: What each part weighs with all it carries, as the solids do (`hand_solids.weighed`), the palm's servos, wheels and thumb with it: kg; its middle off its
#: joint, the palm's off the wrist, to the wrist and out of the palm, m; about that across the hand, along it and out of it, kg m2.
WEIGHS = {'palm': (0.3585, (-0.0480, 0.0041), (3.69e-4, 2.52e-4, 4.55e-4)), 'f1': (0.0216, (-0.0252, -0.0001), (3.65e-6, 6.02e-7, 3.55e-6)),
          'f2': (0.0108, (-0.0160, -0.0001), (7.26e-7, 3.17e-7, 7.09e-7)), 'f3': (0.0050, (-0.0064, 0.0006), (2.81e-7, 1.29e-7, 2.78e-7))}
#: What the bands over their backs pull the joints straight with, N m/rad: the middle's the stiffer, so that the tip curls after the knuckle has pressed. The
#: knuckle has none: its servo turns it back.
OPENS = (0.0, 0.12, 0.06)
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
#: pad, m; what is wide lies against the thumb's.
OFF_CREASE_M, AIR_M = 2e-3, 0.004
#: What a N m of grip lays on what bears a thing held, N, the middle of all that is tried: a phalanx, the thumb and the palm.
PRESSES = {'finger': 3.6, 'thumb': 17.5, 'palm': 25.0}
#: The grip's torque, all fingers', N m: all that is tried stays through the walk by it, on something smooth as well.
GRIP_NM = 4.0
#: The pads' friction: a soft urethane film's at rest on dry steel is 0.8 to 1.5, a printed one's sliding 0.5; the bare print's. The joints' stops' time
#: constant, s, and impedance.
SKIN, SMOOTH_PRINT, STOP_S, STOPPED = 0.7, 0.25, 0.002, '0.98 0.999 0.0005'
#: A step, s: at a quarter of it every hold reads the same.
STEP_S = 0.0005
#: How a clutch grips, MuJoCo's: its time constant, s, and impedance.
CLUTCHED = 'solreffriction="0.002 1" solimpfriction="0.98 0.999 0.0005"'


def shares():
    """Each joint's torque over the hub's: the knuckle's, the middle's, the last's."""
    return 1.0, form.MIDDLE / form.HUB, form.LAST / form.HUB


def lengths():
    """The phalanges' lengths, m: the last from its joint to its pad's end."""
    middle, last = -form.FIRST[-1], -form.SECOND[-1]
    return middle, last - middle, -form.PADS_M[-1][1] - last


def knuckle():
    """How far out of the forearm's axis the knuckles' axle stands, m."""
    return form.PALM_HALF_M - form.FACE_OUT_M


def along(torque):
    """The force along the chain's teeth, N, a finger's, as the hand grips with `torque`, N m."""
    return torque / FINGERS / (0.5 * form.MODULE_M * form.HUB)


def rotor():
    """A finger's servo's rotor as the knuckle feels it, kg m2."""
    return ROTOR_KG_M2 * libm.sq(float(form.SERVO['ratio']) * form.ratio())


def rubs(friction):
    """A geom's friction, sliding, turning, rolling."""
    return ' friction="%g 0.005 0.0001"' % friction


def smooth(friction=SMOOTH_PRINT):
    """Bare print's friction, its own whatever meets it: of two alike in rank the rougher would count."""
    return rubs(friction) + ' priority="1"'


def laden(part):
    """What `part` weighs (WEIGHS), its body's."""
    kg, at, about = WEIGHS[part]
    return '<inertial pos="0 %g %g" mass="%g" diaginertia="%g %g %g"/>' % (*at, kg, *about)


def hinge(name, turn, opens):
    """A joint about the hand's width, its band opening it, its stop."""
    return ('<joint name="%s" type="hinge" axis="-1 0 0" range="0 %g" limited="true" stiffness="%g" damping="0.002" armature="%g" '
            'solreflimit="%g 1" solimplimit="%s"/>' % (name, turn, opens, JOINT_KG_M2, STOP_S, STOPPED))


def _phalanx(names, n, joint, meets):
    """The `n`th phalanx's pad, a slab from its bones' middle to its face, and the ears of the joint past it, bare print; off its own joint at `joint`, m."""
    near, far, out = form.PADS_M[n]
    pad = '<geom name="%sf%d%s" type="box" size="%g %g %g" pos="0 %g %g"%s/>' % (
        *names, form.PAD_HALF_M, 0.5 * (near - far), 0.5 * out, 0.5 * (near + far) - joint, 0.5 * out, meets[0])
    if n == len(form.EARS_M):
        return pad
    at, half = (form.FIRST[-1], form.SECOND[-1])[n] - joint, 0.5 * form.PAD_HALF_M
    return pad + '<geom name="%s%s%d%s" type="cylinder" fromto="%g %g 0 %g %g 0" size="%g"%s/>' % (names[0], BARE, n + 1, names[2], -half, at, half, at, form.EARS_M[n], meets[1])


def finger(k, curl=(), side='', meets=('', '')):
    """The `k`th finger in the palm's frame: three phalanges on three joints, or their outer two fixed at `curl`, deg, on one; `side`
    before its parts' names, `meets` the pads' contact attributes and the bare print's."""
    x, joints, turns = form.across()[k], (0.0, form.FIRST[-1], form.SECOND[-1]), (ALONE_DEG, 0.0, 0.0) if curl else form.TURNS
    bent, text = ('', *(' euler="%g 0 0"' % -deg for deg in curl or (0.0, 0.0))), ''
    for n, (at, turn, opens) in enumerate(zip(joints, turns, OPENS)):
        place = (0.0, at - joints[n - 1], 0.0) if n else (x, -form.WRIST_M, knuckle())
        text += '<body name="%sf%d_%d" pos="%g %g %g"%s>%s%s%s' % (
            side, n + 1, k, *place, bent[n], laden('f%d' % (n + 1)), hinge('%sq%d_%d' % (side, n + 1, k), turn, opens) * bool(turn), _phalanx((side, n + 1, '_%d' % k), n, at, meets))
    return text + '</body>' * len(joints)


def palm(side='', meets=('', '')):
    """The palm's weight, its pad on its block, and the ridges about the knuckles' axle: between the fingers, at the middle and at either side."""
    near, half = form.WRIST_M - form.PADDED_FROM_M, 0.5 * (2.0 * form.PALM_HALF_M + form.PAD_M)
    outside = form.HALF_WALL_M + 2.0 * form.LANE_M + form.OUTER_M
    text = laden('palm') + '<geom name="%spalm" type="box" size="%g %g %g" pos="0 %g %g"%s/>' % (
        side, outside, 0.5 * near, half, -0.5 * near, 0.5 * form.PAD_M, meets[0])
    lids, middle, outer = form.HALF_WALL_M + form.LANE_M, form.HALF_WALL_M, 0.5 * form.OUTER_M
    for n, (x, wide) in enumerate(((-outside + outer, outer), (-lids, middle), (0.0, middle), (lids, middle), (outside - outer, outer))):
        text += '<geom name="%s%s0_%d" type="cylinder" fromto="%g %g %g %g %g %g" size="%g"%s/>' % (
            side, BARE, n, x - wide, -form.WRIST_M, knuckle(), x + wide, -form.WRIST_M, knuckle(), form.RIDGE_M, meets[1])
    return text


def thumb(side='', meets=('', '')):
    """The fin on the palm's heel, the palm's own: its pad on the fingers' side."""
    lean, thick = math.radians(form.THUMB_LEAN_DEG), form.THUMB_THICK_M + form.THUMB_PAD_M
    aslant, up = libm.sin(lean), libm.cos(lean)
    return '<geom name="%sthumb" type="box" pos="0 %g %g" size="%g %g %g" euler="%g 0 0"%s/>' % (
        side, -form.THUMB_AT_M - 0.5 * (form.THUMB_M * aslant + form.THUMB_PAD_M * up), form.PALM_HALF_M + 0.5 * (form.THUMB_M * up - form.THUMB_PAD_M * aslant),
        0.5 * form.THUMB_WIDE_M, 0.5 * thick, 0.5 * form.THUMB_M, form.THUMB_LEAN_DEG, meets[0])


def clear(across, high):
    """How far up the palm, m, the middle of a bar `across` m lies clear of the thumb's pad, `high` m over the palm's print."""
    lean = math.radians(form.THUMB_LEAN_DEG)
    return -form.THUMB_AT_M - (0.5 * (across + form.THUMB_THICK_M) + form.THUMB_PAD_M + high * libm.sin(lean)) / libm.cos(lean)


def seat(across, missed=(0.0, 0.0), thumbed=True):
    """Where the middle of a bar `across` m lies as an open hand has it before the palm, (x, y, z) m in the hand's frame, `missed` m up
    the palm and off it from where the hand aimed: in the crease a folded finger makes, or against the thumb's pad where that comes first."""
    up = -form.WRIST_M + form.PADS_M[0][2] + 0.5 * across + OFF_CREASE_M + missed[0]
    high = form.PALM_HALF_M + form.PAD_M + 0.5 * across + AIR_M + missed[1]
    return 0.0, min(up, clear(across, high - form.PALM_HALF_M)) if thumbed else up, high


def sunk(force, across, wide, pad):
    """How deep, m, a bar `across` m presses a pad `pad` m thick and `wide` m along it with `force`, N: a bed of springs."""
    bed = SOLID_PA * libm.power(FILL, FILL_POWER) / pad
    return libm.power(force / (bed * wide * 4.0 / 3.0 * math.sqrt(across)), 2.0 / 3.0)             # known(a round bar's in Winkler's bed)


def _give(part, across, torque):
    """The stiffness of the pad on `part` where a bar `across` m meets it, N/m a contact as the hand grips with `torque`; a flat face
    meets the bar in two, the thumb's with its print's bending behind it."""
    wide, pad = {'thumb': (form.THUMB_WIDE_M, form.THUMB_PAD_M), 'palm': (2.0 * form.PAD_HALF_M * FINGERS, form.PAD_M)}.get(part, (2.0 * form.PAD_HALF_M, form.PAD_M))
    force = PRESSES.get(part, PRESSES['finger']) * torque
    soft = sunk(force, across, wide, pad) / (1.5 * force)                                    # known(the tangent of a power of 3 / 2)
    section = form.THUMB_WIDE_M * libm.cube(form.THUMB_THICK_M)
    post = libm.cube(0.5 * across + form.PAD_M) / (0.25 * 1e9 * structural.PAHT_CF[0] * section)                # known(a cantilever's)
    return 0.5 / (soft + post * (part == 'thumb'))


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


def driven(k, torque=GRIP_NM, coefs=None, count=FINGERS, clutch=True, side=''):
    """(the `k`th finger's servo, its chain's tendon) of `count` driven with `torque`: the servo's rotor on the chain, its joints by `coefs`
    (`shares` where none are told), through the clutch, which slips at `form.SLIPS` of that - or its inertia laid on the chain itself where `clutch` is not."""
    drag, turning = torque / count / form.pace(), rotor() * FINGERS / count
    chain = ''.join('<joint joint="%sq%d_%d" coef="%g"/>' % (side, i + 1, k, share) for i, share in enumerate(coefs or shares()))
    if not clutch:
        return '', '<fixed name="%schain%d" armature="%g" damping="%g">%s</fixed>' % (side, k, turning, drag, chain)
    body = ('<body name="%srotor%d" pos="0 %g 0"><joint name="%sh%d" type="hinge" axis="-1 0 0" damping="%g" armature="%g"/>'
            '<geom type="sphere" size="0.001" mass="1e-6" contype="0" conaffinity="0"/></body>' % (side, k, -form.WRIST_M, side, k, drag, turning))
    tendon = '<fixed name="%schain%d" frictionloss="%g" %s><joint joint="%sh%d" coef="-1"/>%s</fixed>' % (
        side, k, form.SLIPS * torque / count, CLUTCHED, side, k, chain)
    return body, tendon


def own(side=''):
    """The hand's bodies that never touch each other, by pairs."""
    names = [side + 'palm', *('%sf%d_%d' % (side, i, k) for k in range(FINGERS) for i in (1, 2, 3))]
    return [(a, b) for n, a in enumerate(names) for b in names[n + 1:]]
