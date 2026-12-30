#!/usr/bin/env python3
"""A finger of three joints on one drive: a chain of gears closes it round what it holds.

    python tools/sim/finger.py          # its gears, the lengths they give it, what its teeth and pins bear

A hub on the knuckle's axis turns idlers in the first phalanx, those a wheel free on the middle joint's axis, that one the
idlers of the second, and the last wheel is fixed in the last phalanx. Between two joints' wheels stands an odd count of
idlers, so every wheel on a joint turns as the hub does. A phalanx turned about its joint under a wheel that stands still rolls
round it; added up along the chain (virtual work gives the same) the hub's angle is

    h = q1 + (middle / hub) q2 + (last / hub) q3                                                     (teeth, `shares`)

so the joints' torques stand to the hub's as those shares do whatever stands in a phalanx's way: one stopped, the others close
on. One force goes along the teeth of the whole chain, the hub's torque over its radius. Between the drive and the hub stands
a spring (SERIES): the drive's rotor, 0.063 kg m2 at the knuckle, was stiff on the chain else, and a bar that rattled in the
robot's walk struck the teeth with 17 times the grip's torque. A weak spring a joint opens the finger.

Three hands are laid here on one palm (`model`): `mitten`, the robot's as it stands, one capsule on one joint, let turn;
`stiff`, the new fingers with their curl fixed and no gear; `geared`. From the first to the second is the shape, from the
second to the third the chain alone. How they hold: tools/sim/grips.py.
"""
import math
import os
import sys
from typing import NamedTuple

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

#: The teeth's module and the wheels' face, m; the hub's teeth, the middle joint's wheel's and the last's; the idlers' in the
#: first phalanx and in the second. A wheel under LEAST_TEETH, its profile shifted, is undercut to nothing.
MODULE_M, FACE_M, HUB, MIDDLE, LAST, LEAST_TEETH = 0.4e-3, 10e-3, 50, 26, 13, 13
IDLERS = ((20, 20, 20), (13, 13, 13))
#: The steel pins the wheels run on, across, m; what covers a wheel's tips, m.
PIN_M, COVER_M = 2.5e-3, 0.5e-3
#: The Lewis form factor of a tooth of 20 deg pressure on a wheel of LAST teeth, the chain's weakest (Shigley's table).
LEWIS = 0.261
#: The fingers, side by side; their half depth, m; the last phalanx from its joint to its tip, m (Buchholz' share of a hand of
#: 0.16 m, as the robot's is); the phalanges' weights, kg.
FINGERS, HALF_M, TIP_M, PHALANX_KG = 4, 7.5e-3, 15.5e-3, (0.012, 0.007, 0.004)
#: How far each joint turns, deg - the knuckle past the square: stopped at 95 it stood on its stop, the bar off the palm -; the
#: springs that open them, N m/rad: the middle's the stiffest, so that the tip curls after the knuckle has pressed.
TURNS, OPENS = (110.0, 105.0, 75.0), (0.02, 0.12, 0.06)
#: The spring between the drive and a finger's hub, N m/rad - 10 deg at the grip's torque -, and its damping, N m s/rad.
SERIES, SERIES_D = 8.6, 0.07
#: The stiff fingers' curl at their two outer joints, deg: of seven the one that held a rail best and the mug as well.
CURL = (40.0, 25.0)
#: The palm: from the wrist to the knuckles and its half thickness, m. One joint alone turns till it meets it, deg.
PALM_M, PALM_HALF_M, ALONE_DEG = 0.086, 0.012, 150.0
#: The grip's torque, all fingers', N m, and the fastest a hand closes, rad/s.
GRIP_NM, PACE = 6.0, 6.0
#: The skin's friction at rest (the robot's hands' in `machine.body.mjcf`); the contacts' time constant, s, and impedance.
SKIN, CONTACT_S, IMPEDANCE = 1.0, 0.002, '0.98 0.999 0.0005'
#: A step, s: at a quarter of it every hold reads the same.
STEP_S = 0.0005
HANDS = ('mitten', 'stiff', 'geared')
#: Half a bar's length, m.
BAR_HALF_M = 0.06


class Held(NamedTuple):

    """What is held: a bar's diameter, m, its weight, kg, and where its middle is laid, (y, z) m."""

    across: float
    kg: float
    at: tuple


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


def stressed(torque):
    """{member: (its stress, what it may bear), MPa} as the hand grips with `torque`: the weakest tooth's root and an idler's
    pin, its two meshes' forces one way, borne at both ends."""
    from tools.render import hip_laid
    root = along(torque) / (FACE_M * MODULE_M * LEWIS)
    bent = (2.0 * along(torque) * FACE_M / 8.0) / (math.pi * PIN_M ** 3 / 32.0)        # known(a beam's moment under an even load, a round pin's modulus)
    return {'tooth': (1e-6 * root, hip_laid.ROOT_MPA), 'pin': (1e-6 * bent, hip_laid.YIELD_MPA)}


def most_nm():
    """The torque, N m, at which the first of the hand's members (`stressed`) bears all it may."""
    return min(may / got for got, may in stressed(1.0).values())


def rotor():
    """The drive's rotor and its gearbox's input as the knuckle feels them, kg m2: the robot's gripper's own drive's, that its
    build holds and does not drive (`drives.armature` says none of it)."""
    from machine.body import drives
    joint = 'left_gripper'
    box = drives.box(joint)
    return (1.0 + float(box.get('input_j_share', drives.wave_box(box).input_j_share))) * drives.of(joint)[1].rotor * drives.ratio(joint) ** 2


def _joint(name, turn, opens, more=''):
    """A joint about the hand's width, its spring opening it, its stop as hard as its contacts."""
    return ('<joint name="%s" type="hinge" axis="-1 0 0" range="0 %g" limited="true" stiffness="%g" damping="0.002" armature="1e-5"%s/>'
            % (name, turn, opens, more))


def _phalanx(length, half, kg):
    return '<geom type="capsule" fromto="0 0 0 0 %g 0" size="%g" mass="%g"/>' % (-length, half, kg)


def _finger(k, geared):
    """The `k`th finger in the palm's frame: three phalanges on three joints, or curled for good on one."""
    first, second, tip = lengths()
    x = 2.0 * HALF_M * (k - 0.5 * (FINGERS - 1))
    joints = [_joint('q%d_%d' % (i + 1, k), turn if geared else ALONE_DEG, opens) if geared or i == 0 else ''
              for i, (turn, opens) in enumerate(zip(TURNS, OPENS))]
    curls = ['', ''] if geared else [' euler="%g 0 0"' % -deg for deg in CURL]
    bodies = zip((-PALM_M, -first, -second), (first, second, tip - HALF_M), joints, ['', *curls], PHALANX_KG)
    text = ''.join('<body name="f%d_%d" pos="%g %g %g"%s>%s%s' % (
        i + 1, k, 0.0 if i else x, y, 0.0 if i else knuckle(), curl, joint, _phalanx(length, HALF_M, kg))
        for i, (y, length, joint, curl, kg) in enumerate(bodies))
    return text + '</body>' * len(PHALANX_KG)


def _mitten():
    """The robot's fingers as they stand (`figure.BODY`): one capsule on the knuckle."""
    from machine.body import figure
    half, near, far = next(row[1:] for row in figure.BODY if row[0] == 'fingers')
    return '<body name="f1_0" pos="0 %g %g">%s<geom type="capsule" fromto="0 %g 0 0 %g 0" size="%g" mass="%g"/></body>' % (
        -PALM_M, knuckle(), _joint('q1_0', ALONE_DEG, OPENS[0]), near[1], far[1], half, sum(PHALANX_KG))


def _driven(hand, k, count, torque, spring):
    """(the `k`th finger's rotor, its chain's tendon, its motor) of `count`: the rotor on the chain through the spring, or on the
    chain itself where `spring` is not."""
    each = FINGERS / count
    drag, turning = torque / count / PACE, rotor() / count
    coefs = ''.join('<joint joint="q%d_%d" coef="%g"/>' % (i + 1, k, share) for i, share in enumerate(shares() if hand == 'geared' else (1.0,)))
    if not spring:
        return '', '<fixed name="chain%d" armature="%g" damping="%g">%s</fixed>' % (k, turning, drag, coefs), '<motor tendon="chain%d"/>' % k
    body = ('<body name="rotor%d" pos="0 0.1 -0.1"><joint name="h%d" type="hinge" axis="-1 0 0" damping="%g" armature="%g"/>'
            '<geom type="sphere" size="0.001" mass="1e-6" contype="0" conaffinity="0"/></body>' % (k, k, drag, turning))
    tendon = '<fixed name="chain%d" stiffness="%g" springlength="0" damping="%g"><joint joint="h%d" coef="-1"/>%s</fixed>' % (
        k, SERIES * each, SERIES_D * each, k, coefs)
    return body, tendon, '<motor joint="h%d"/>' % k


def model(hand, held, torque=GRIP_NM, friction=SKIN, spring=True):
    """MuJoCo's model of the `hand` (HANDS) about what is `held` (`Held`), driven with `torque`, N m, its palm still: y along the
    hand from the fingers to the wrist, z out of the palm; no gravity but what is laid on (`grips.Grip.shaken_by`)."""
    from machine import libm_bound
    count = 1 if hand == 'mitten' else FINGERS
    fingers = _mitten() if hand == 'mitten' else ''.join(_finger(k, hand == 'geared') for k in range(count))
    rotors, tendons, motors = zip(*(_driven(hand, k, count, torque, spring) for k in range(count)))
    own = [body for body in ('palm', *('f%d_%d' % (i, k) for k in range(count) for i in (1, 2, 3) if count > 1 or i == 1))]
    apart = ''.join('<exclude body1="%s" body2="%s"/>' % (a, b) for n, a in enumerate(own) for b in own[n + 1:]
                    if a != 'palm' or b.startswith('f1_'))
    return libm_bound.mujoco().MjModel.from_xml_string(
        '<mujoco><compiler angle="degree"/><option timestep="%g" gravity="0 0 0" integrator="implicitfast" cone="elliptic" impratio="10"/>'
        '<default><joint solreflimit="%g 1" solimplimit="%s"/><geom friction="%g 0.005 0.0001" condim="4" solref="%g 1" solimp="%s"/></default>'
        '<worldbody><body name="palm"><geom type="box" size="%g %g %g" pos="0 %g 0"/><geom type="cylinder" size="%g %g" pos="0 %g %g" euler="0 90 0"/>'
        '%s</body><body name="held" pos="0 %g %g"><freejoint name="held"/><geom name="held" type="cylinder" size="%g %g" euler="0 90 0" mass="%g"/>'
        '</body>%s</worldbody><tendon>%s</tendon><actuator>%s</actuator><contact>%s</contact></mujoco>' % (
            STEP_S, CONTACT_S, IMPEDANCE, friction, CONTACT_S, IMPEDANCE, FINGERS * HALF_M, 0.5 * PALM_M, PALM_HALF_M, -0.5 * PALM_M,
            tips(HUB) + COVER_M, FINGERS * HALF_M, -PALM_M, knuckle(), fingers, *held.at, 0.5 * held.across, BAR_HALF_M, held.kg,
            ''.join(rotors), ''.join(tendons), ''.join(motors), apart))


def main():
    first, second, tip = lengths()
    print('teeth: hub %d, idlers %s, middle %d, idlers %s, last %d; module %.1f mm' % (HUB, IDLERS[0], MIDDLE, IDLERS[1], LAST, 1e3 * MODULE_M))
    print('phalanges %.1f, %.1f, %.1f mm; the hub %.1f mm over its tips; torques 1 : %.2f : %.2f' % (
        1e3 * first, 1e3 * second, 1e3 * tip, 1e3 * 2.0 * tips(HUB), *shares()[1:]))
    for member, (got, may) in stressed(GRIP_NM).items():
        print('%-6s %5.0f MPa of %3.0f at the grip\'s %g N m: x%.1f' % (member, got, may, GRIP_NM, may / got))
    print('the hand bears %.0f N m at the most' % most_nm())
    return 0


if __name__ == '__main__':
    sys.exit(main())
