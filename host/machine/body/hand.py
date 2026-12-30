"""The robot's hand: four fingers on one drive, a chain of gears in each, a fixed thumb, soft pads.

    hand.finger(k), hand.thumb(), hand.palm(), hand.driven(k)       # its parts as MuJoCo's XML, `side` before their names
    hand.padded(model, held, across, torque)                        # each pad a spring of its own on the bar held

A hub on the knuckle's axis turns idlers in the first phalanx, those a wheel free on the middle joint's axis, that one the
idlers of the second, and the last wheel is fixed in the last phalanx. Between two joints' wheels stands an odd count of
idlers, so every wheel on a joint turns as the hub does. A phalanx turned about its joint under a wheel that stands still rolls
round it; added up along the chain (virtual work gives the same) the hub's angle is

    h = q1 + (middle / hub) q2 + (last / hub) q3                                                     (teeth, `shares`)

so the joints' torques stand to the hub's as those shares do whatever stands in a phalanx's way: one stopped, the others close
on. One force goes along the teeth of the whole chain, the hub's torque over its radius. Between the drive and the hub stands
a spring (SERIES): with the drive stiff on the chain a mug's ear that rattled in the robot's walk struck the teeth with 5.5
times the grip's torque. A weak spring a joint opens the finger.

The wheels and their pins are steel; the phalanges and the palm are printed, PAHT-CF, with no support and no overhang: a phalanx
a tray - one wall beside the wheels, the floor to what is held - and a lid, the other wall, each flat on the bed; the palm and
its thumb, a fin, one profile on its side, so that what bends the thumb goes along its layers. At the middle joint two
phalanges' walls lap, half a wall each; the last wheel is one piece with its journals and a tang into the tip. What they bear and
how they hold: tools/sim/finger.py, tools/sim/grips.py.

What meets the held wears a pad of soft urethane, printed with a little infill so that it sinks in, a handlebar grip's pattern
on its face: for its friction, of which a full bottle wants 0.4. Each pad's contact is its own spring (`padded`).

The hand's frame is the robot's hand segment's: y up from the fingers to the wrist, z out of the palm.
"""
import math

from machine import libm
from machine.body import drives, mechatronics, structural

#: The teeth's module and the wheels' face, m; the hub's teeth, the middle joint's wheel's and the last's; the idlers' in the
#: first phalanx and in the second. A wheel under LEAST_TEETH, its profile shifted, is undercut to nothing.
MODULE_M, FACE_M, HUB, MIDDLE, LAST, LEAST_TEETH = 0.4e-3, 8.5e-3, 50, 26, 13, 13
IDLERS = ((20, 20, 20), (13, 13, 13))
#: The steel pins, across, m: the idlers' and the middle joint's; what covers a wheel's tips, m.
PIN_M, LAP_PIN_M, COVER_M = 2.5e-3, 4e-3, 0.5e-3
#: The hand's parts by their geoms' names' first words.
PARTS = ('palm', 'thumb', 'f1', 'f2', 'f3')
#: The fingers, side by side; their half depth, m; the last phalanx from its joint to its tip, m (Buchholz' share of a hand of
#: 0.16 m, as the robot's is); the phalanges' weights, wheels, pins and print, kg; the inertia laid on a joint, kg m2: a pad on
#: so light a tip rings faster than the step else.
FINGERS, HALF_M, TIP_M, PHALANX_KG, JOINT_KG_M2 = 4, 7.5e-3, 15.5e-3, (0.017, 0.015, 0.004), 1e-4
#: The palm's weight, its print, the hubs and the pad, and the thumb's, kg.
PALM_KG, THUMB_KG = 0.133, 0.031
#: How far each joint turns, deg - the knuckle past the square: stopped at 95 it stood on its stop, the bar off the palm -; the
#: springs that open them, N m/rad: the middle's the stiffest, so that the tip curls after the knuckle has pressed.
TURNS, OPENS = (110.0, 105.0, 75.0), (0.02, 0.12, 0.06)
#: The spring between the drive and a finger's hub, N m/rad - 10 deg at the grip's torque -, and its damping, N m s/rad.
SERIES, SERIES_D = 8.6, 0.07
#: The palm: from the wrist to the knuckles and its half thickness, m. One joint alone turns till it meets it, deg.
PALM_M, PALM_HALF_M, ALONE_DEG = 0.086, 0.012, 150.0
#: The thumb, a fin that no drive turns: how far from the wrist it stands on the palm, how high, how wide along what is held and
#: how thick, m, and how far it leans to the fingers, deg.
THUMB_AT_M, THUMB_M, THUMB_WIDE_M, THUMB_THICK_M, THUMB_LEAN_DEG = 0.016, 0.065, 0.028, 0.014, 10.0
#: The pads' thickness, m, on the fingers and the palm and on the thumb, and their infill. Their urethane's modulus solid, Pa: a
#: 60A's by a 70A's 1.7 MPa at 20 % (its maker's sheet) and the two's stresses at 100 %, 1.5 and 3.6. An infill leaves its share
#: to FILL_POWER of it: a printed 82A reads 86 Shore A solid and 44 at a tenth, 14.3 and 2.0 MPa by Gent's rule. At a fifth
#: 0.88 MPa, 24 Shore A: a handlebar grip's.
PAD_M, THUMB_PAD_M, FILL, SOLID_PA, FILL_POWER = 3e-3, 4e-3, 0.2, 3.5e6, 0.857
#: A pad's stiffness along its face over that into it: rubber's in shear over its own. The pads' contacts' impedance, MuJoCo's:
#: from 0.5 to 0.9 every hold reads the same.
ACROSS, GIVING = 1.0 / 3.0, 0.7
#: Where a hand aims to have a bar: a share of its width up the palm from the knuckles, the air left before the palm's pad, m.
UP_THE_PALM, AIR_M = 0.25, 0.004
#: What a N m of grip lays on the parts as a mug is held, N: on one phalanx, on the thumb and on the palm.
PRESSES = {'finger': 4.7, 'thumb': 20.0, 'palm': 18.0}
#: The grip's torque, all fingers', N m, and the fastest a hand closes, rad/s.
GRIP_NM, PACE = 6.0, 6.0
#: The pads' friction: a soft urethane film's at rest on dry steel is 0.8 to 1.5, a printed one's sliding 0.5. The joints' stops'
#: time constant, s, and impedance.
SKIN, STOP_S, STOPPED = 0.7, 0.002, '0.98 0.999 0.0005'
#: A step, s: at a quarter of it every hold reads the same.
STEP_S = 0.0005


def shares():
    """Each joint's torque over the hub's: the knuckle's, the middle's, the last's."""
    return 1.0, MIDDLE / HUB, LAST / HUB


def lengths():
    """The phalanges' lengths, m: the first two what their wheels' pitch circles, each touching the next, stand apart."""
    first, second = (MODULE_M * (0.5 * a + sum(between) + 0.5 * b) for a, between, b in ((HUB, IDLERS[0], MIDDLE), (MIDDLE, IDLERS[1], LAST)))
    return first, second, TIP_M


def tips(teeth):
    """The radius over the tips of a wheel of `teeth`, m."""
    return MODULE_M * (0.5 * teeth + 1.0)


def knuckle():
    """How far over the palm's middle the knuckle's axis stands, m: the hub's cover flush with the palm."""
    return PALM_HALF_M - tips(HUB) - COVER_M


def along(torque):
    """The force along the chain's teeth, N, a finger's, as the hand grips with `torque`, N m."""
    return torque / FINGERS / (0.5 * MODULE_M * HUB)


def wall():
    """What a printed wall is thick at the least, m (`materials.toml`): a phalanx's two, a wheel's face between them."""
    return float(mechatronics.materials()['print_wall_m'])


def rotor():
    """The drive's rotor and its gearbox's input as the knuckle feels them, kg m2: the gripper's of the build, which the robot's law
    holds and does not drive (`drives.armature` says none of it)."""
    joint = 'left_gripper'
    box = drives.box(joint)
    return (1.0 + float(box.get('input_j_share', drives.wave_box(box).input_j_share))) * drives.of(joint)[1].rotor * libm.sq(drives.ratio(joint))


def hinge(name, turn, opens):
    """A joint about the hand's width, its spring opening it, its stop."""
    return ('<joint name="%s" type="hinge" axis="-1 0 0" range="0 %g" limited="true" stiffness="%g" damping="0.002" armature="%g" '
            'solreflimit="%g 1" solimplimit="%s"/>' % (name, turn, opens, JOINT_KG_M2, STOP_S, STOPPED))


def _phalanx(name, length, kg, meets):
    """A phalanx's inner side, its pad on it: as round as the finger is deep, the pad's thickness nearer what is held."""
    return '<geom name="%s" type="capsule" fromto="0 0 %g 0 %g %g" size="%g" mass="%g"%s/>' % (name, PAD_M, -length, PAD_M, HALF_M, kg, meets)


def finger(k, curl=(), side='', meets=''):
    """The `k`th finger in the palm's frame: three phalanges on three joints, or their outer two fixed at `curl`, deg, on one; `side`
    before its parts' names, `meets` its geoms' contact attributes."""
    first, second, tip = lengths()
    x, turns = 2.0 * HALF_M * (k - 0.5 * (FINGERS - 1)), (ALONE_DEG, 0.0, 0.0) if curl else TURNS
    bent = ('', *(' euler="%g 0 0"' % -deg for deg in curl or (0.0, 0.0)))
    text = ''.join('<body name="%sf%d_%d" pos="%g %g %g"%s>%s%s' % (
        side, i + 1, k, 0.0 if i else x, y, 0.0 if i else knuckle(), bent[i], hinge('%sq%d_%d' % (side, i + 1, k), turn, opens) * bool(turn),
        _phalanx('%sf%d_%d' % (side, i + 1, k), length, kg, meets))
        for i, (y, length, turn, opens, kg) in enumerate(zip((-PALM_M, -first, -second), (first, second, tip - HALF_M), turns, OPENS, PHALANX_KG)))
    return text + '</body>' * len(PHALANX_KG)


def palm(side='', meets=''):
    """The palm's block with its pad."""
    return '<geom name="%spalm" type="box" size="%g %g %g" pos="0 %g %g" mass="%g"%s/>' % (
        side, FINGERS * HALF_M, 0.5 * PALM_M, PALM_HALF_M + 0.5 * PAD_M, -0.5 * PALM_M, 0.5 * PAD_M, PALM_KG, meets)


def thumb(side='', meets=''):
    """The fin on the palm's heel, the palm's own: its pad on the fingers' side."""
    aslant, up, thick = libm.sin(math.radians(THUMB_LEAN_DEG)), libm.cos(math.radians(THUMB_LEAN_DEG)), THUMB_THICK_M + THUMB_PAD_M
    return '<geom name="%sthumb" type="box" pos="0 %g %g" size="%g %g %g" euler="%g 0 0" mass="%g"%s/>' % (
        side, -THUMB_AT_M - 0.5 * (THUMB_M * aslant + THUMB_PAD_M * up), PALM_HALF_M + 0.5 * (THUMB_M * up - THUMB_PAD_M * aslant),
        0.5 * THUMB_WIDE_M, 0.5 * thick, 0.5 * THUMB_M, THUMB_LEAN_DEG, THUMB_KG, meets)


def clear(across, high):
    """How far up the palm, m, the middle of a bar `across` m lies clear of the thumb's pad, `high` m over the palm's print."""
    lean = math.radians(THUMB_LEAN_DEG)
    return -THUMB_AT_M - (0.5 * (across + THUMB_THICK_M) + THUMB_PAD_M + high * libm.sin(lean)) / libm.cos(lean)


def seat(across, missed=(0.0, 0.0), thumbed=True):
    """Where the middle of a bar `across` m lies as an open hand has it before the palm, (x, y, z) m in the hand's frame, `missed` m up
    the palm and off it from where the hand aimed; laid further up than the thumb lets it, it lies against the thumb's pad."""
    up, high = -PALM_M + UP_THE_PALM * across + missed[0], PALM_HALF_M + PAD_M + 0.5 * across + AIR_M + missed[1]
    return 0.0, min(up, clear(across, high - PALM_HALF_M)) if thumbed else up, high


def sunk(force, across, wide, pad):
    """How deep, m, a bar `across` m presses a pad `pad` m thick and `wide` m along it with `force`, N: a bed of springs."""
    bed = SOLID_PA * libm.power(FILL, FILL_POWER) / pad
    return libm.power(force / (bed * wide * 4.0 / 3.0 * math.sqrt(across)), 2.0 / 3.0)             # known(a round bar's in Winkler's bed)


def _give(part, across, torque):
    """The stiffness of the pad on `part` where a bar `across` m meets it, N/m a contact as the hand grips with `torque`; a flat face
    meets the bar in two, the thumb's with its print's bending behind it."""
    wide, pad, contacts = {'thumb': (THUMB_WIDE_M, THUMB_PAD_M, 2), 'palm': (2.0 * HALF_M * FINGERS, PAD_M, 2)}.get(part, (2.0 * HALF_M, PAD_M, 1))
    force = PRESSES.get(part, PRESSES['finger']) * torque
    soft = sunk(force, across, wide, pad) / (1.5 * force)                                    # known(the tangent of a power of 3 / 2)
    post = libm.cube(0.5 * across + PAD_M) / (0.25 * 1e9 * structural.PAHT_CF[0] * THUMB_WIDE_M * libm.cube(THUMB_THICK_M))   # known(a cantilever's)
    return 1.0 / (soft + post * (part == 'thumb')) / contacts


def _spring(m, g, held, across, torque, side):
    """The contact spring of the pad `g` of `m` on the body `held`, a bar `across` m, as MuJoCo's direct form has it (`padded`)."""
    light = m.body_invweight0[m.body(held).id][0] + m.body_invweight0[int(m.geom_bodyid[g])][0]
    spring = (1.0 - GIVING) * float(light) * _give(m.geom(g).name.removeprefix(side), across, torque)
    return -spring, -2.0 * math.sqrt(ACROSS * spring / m.opt.impratio)


def _is_pad(name, side):
    """Whether the geom `name` is of the hand of `side`, one of its PARTS."""
    return name.startswith(side) and name.removeprefix(side).split('_')[0] in PARTS


def padded(m, held, across, torque, side=''):
    """`m` with each pad of its hand, `side` before its name, a spring of its own on the bar `held`, `across` m: as stiff as the pad
    into it, and ACROSS of that along its face, where `machine.world.stiction` lays a contact's spring by its damper B as (B / 2)^2."""
    pads = [g for g in range(m.ngeom) if _is_pad(m.geom(g).name, side)]
    m.geom_solref[pads] = [_spring(m, g, held, across, torque, side) for g in pads]
    m.geom_solimp[pads, :2], m.geom_priority[pads] = GIVING, 1
    return m


def driven(k, torque=GRIP_NM, coefs=None, count=FINGERS, spring=True, side=''):
    """(the `k`th finger's rotor, its chain's tendon) of `count` driven with `torque`: the rotor on the chain, its joints by `coefs`
    (`shares` where none are told), through the spring - or its inertia laid on the chain itself where `spring` is not."""
    each, drag, turning = FINGERS / count, torque / count / PACE, rotor() / count
    chain = ''.join('<joint joint="%sq%d_%d" coef="%g"/>' % (side, i + 1, k, share) for i, share in enumerate(coefs or shares()))
    if not spring:
        return '', '<fixed name="%schain%d" armature="%g" damping="%g">%s</fixed>' % (side, k, turning, drag, chain)
    body = ('<body name="%srotor%d" pos="0 %g 0"><joint name="%sh%d" type="hinge" axis="-1 0 0" damping="%g" armature="%g"/>'
            '<geom type="sphere" size="0.001" mass="1e-6" contype="0" conaffinity="0"/></body>' % (side, k, -PALM_M, side, k, drag, turning))
    tendon = '<fixed name="%schain%d" stiffness="%g" springlength="0" damping="%g"><joint joint="%sh%d" coef="-1"/>%s</fixed>' % (
        side, k, SERIES * each, SERIES_D * each, side, k, chain)
    return body, tendon


def own(side=''):
    """The hand's bodies that never touch each other, by pairs."""
    names = [side + 'palm', *('%sf%d_%d' % (side, i, k) for k in range(FINGERS) for i in (1, 2, 3))]
    return [(a, b) for n, a in enumerate(names) for b in names[n + 1:]]
