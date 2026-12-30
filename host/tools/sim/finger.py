#!/usr/bin/env python3
"""The robot's hand alone: what its members bear, and four hands on one palm to read side by side.

    python tools/sim/finger.py          # its gears, the lengths they give it, what its teeth, pins and prints bear

The hands (`model`), all padded alike: `mitten`, the robot's as it stands, one capsule on one joint, let turn; `stiff`, the hand's
fingers with their curl fixed and no gear; `geared`; and `thumbed`, the thumb besides. From one to the next is the shape, the
chain and the thumb alone. How they hold: tools/sim/grips.py.
"""
import math
import os
import sys
from typing import NamedTuple

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

from machine.body import hand, structural  # noqa: E402
from tools.render import hip_laid  # noqa: E402

#: The teeth's pressure angle, deg, and the Lewis form factor of such a tooth on a wheel of LAST teeth, the chain's weakest
#: (Shigley's table).
PRESSURE_DEG, LEWIS = 20.0, 0.261
#: What a N m of grip lays on the parts at the most, over what is held (`grips.BARS`): N on a finger's two outer phalanges, and
#: N m at the thumb's root in the robot's walk.
OUTER_N, THUMB_NM = 11.0, 1.7
#: The stiff fingers' curl at their two outer joints, deg: of seven the one that held a rail best.
CURL = (40.0, 25.0)
#: The step, s, the hand's own.
STEP_S = hand.STEP_S
HANDS = ('mitten', 'stiff', 'geared', 'thumbed')
#: Half a bar's length, m.
BAR_HALF_M = 0.06


class Held(NamedTuple):

    """What is held: a bar's diameter, m, its weight, kg, and where its middle is laid, (y, z) m."""

    across: float
    kg: float
    at: tuple


def _tray():
    """The section modulus of a phalanx's tray, m3: a wall as deep as the finger and the floor its first wheels leave; no lid."""
    deep, thick = 2.0 * hand.HALF_M, hand.HALF_M - hand.tips(max(hand.IDLERS[0])) - hand.COVER_M
    side, floor, off = hand.wall() * deep, hand.FACE_M * thick, hand.HALF_M - 0.5 * thick
    middle = floor * off / (side + floor)                                               # known(the parts' middle by their areas)
    inertia = side * (deep ** 2 / 12.0 + middle ** 2) + floor * (thick ** 2 / 12.0 + (off - middle) ** 2)       # known(Steiner)
    return inertia / (hand.HALF_M + middle)


def _round(across):
    """The section modulus of a round bar, m3."""
    return math.pi * across ** 3 / 32.0                                                 # known(a round section's)


def stressed(torque):
    """{member: (its stress, what it may bear), MPa} as the hand grips with `torque`. Of steel the weakest tooth's root and an
    idler's pin, its two meshes' forces one way, borne at both ends. Of the print the walls that pin bears on; the half walls at
    the middle joint, which bear the teeth's force on its wheel and what presses the phalanges past it; a phalanx bent by all of
    its finger's torque; and the thumb's root."""
    force, printed = hand.along(torque), structural.PAHT_CF[2]
    lapped = force / math.cos(math.radians(PRESSURE_DEG)) + OUTER_N * torque
    rows = {'tooth': (force / (hand.FACE_M * hand.MODULE_M * LEWIS), hip_laid.ROOT_MPA),
            'pin': (2.0 * force * hand.FACE_M / 8.0 / _round(hand.PIN_M), hip_laid.YIELD_MPA),      # known(a beam's moment under an even load)
            'wall': (force / (hand.PIN_M * hand.wall()), printed),
            'lap': (lapped / (hand.LAP_PIN_M * hand.wall()), printed),
            'phalanx': (torque / hand.FINGERS / _tray(), printed),
            'thumb': (THUMB_NM * torque / (hand.THUMB_WIDE_M * hand.THUMB_THICK_M ** 2 / 6.0), printed)}      # known(a rectangle's modulus)
    return {member: (1e-6 * got, may) for member, (got, may) in rows.items()}


def most_nm():
    """The torque, N m, at which the first of the hand's members (`stressed`) bears all it may."""
    return min(may / got for got, may in stressed(1.0).values())


def _mitten():
    """The robot's fingers as they stand (`figure.BODY`): one capsule on the knuckle."""
    from machine.body import figure
    half, near, far = next(row[1:] for row in figure.BODY if row[0] == 'fingers')
    return '<body name="f1_0" pos="0 %g %g">%s<geom name="f1_0" type="capsule" fromto="0 %g 0 0 %g 0" size="%g" mass="%g"/></body>' % (
        -hand.PALM_M, hand.knuckle(), hand.hinge('q1_0', hand.ALONE_DEG, hand.OPENS[0]), near[1], far[1], half, sum(hand.PHALANX_KG))


def model(which, held, torque=hand.GRIP_NM, friction=hand.SKIN, spring=True):
    """MuJoCo's model of `which` hand (HANDS) about what is `held` (`Held`), driven with `torque`, N m, its palm still: y along the
    hand from the fingers to the wrist, z out of the palm; no gravity but what is laid on (`grips.Grip.shaken_by`). Laid further up
    the palm than the thumb lets it, a bar lies against the thumb."""
    from machine import libm_bound
    count, thumbed, (up, high) = 1 if which == 'mitten' else hand.FINGERS, which == 'thumbed', held.at
    up = min(up, hand.clear(held.across, high + hand.PAD_M - hand.PALM_HALF_M)) if thumbed else up
    fingers = _mitten() if which == 'mitten' else ''.join(hand.finger(k, CURL if which == 'stiff' else ()) for k in range(count))
    coefs = hand.shares() if which in ('geared', 'thumbed') else (1.0,)
    rotors, tendons = zip(*(hand.driven(k, torque, coefs, count, spring) for k in range(count)))
    motors = ''.join('<motor joint="h%d"/>' % k if spring else '<motor tendon="chain%d"/>' % k for k in range(count))
    apart = ''.join('<exclude body1="%s" body2="%s"/>' % pair for pair in (hand.own() if count > 1 else [('palm', 'f1_0')]))
    return hand.padded(libm_bound.mujoco().MjModel.from_xml_string(
        '<mujoco><compiler angle="degree"/><option timestep="%g" gravity="0 0 0" integrator="implicitfast" cone="elliptic" impratio="10"/>'
        '<default><geom friction="%g 0.005 0.0001" condim="4"/></default><worldbody><body name="palm">%s</body>'
        '<body name="held" pos="0 %g %g"><freejoint name="held"/><geom name="held" type="capsule" size="%g %g" euler="0 90 0" mass="%g"/>'
        '</body></worldbody><tendon>%s</tendon><actuator>%s</actuator><contact>%s</contact></mujoco>' % (
            STEP_S, friction, hand.palm() + hand.thumb() * thumbed + fingers + ''.join(rotors), up, high + hand.PAD_M, 0.5 * held.across,
            BAR_HALF_M, held.kg, ''.join(tendons), motors, apart)), 'held', held.across, torque)


def main():
    first, second, tip = hand.lengths()
    print('teeth: hub %d, idlers %s, middle %d, idlers %s, last %d; module %.1f mm' % (
        hand.HUB, hand.IDLERS[0], hand.MIDDLE, hand.IDLERS[1], hand.LAST, 1e3 * hand.MODULE_M))
    print('phalanges %.1f, %.1f, %.1f mm; the hub %.1f mm over its tips; torques 1 : %.2f : %.2f' % (
        1e3 * first, 1e3 * second, 1e3 * tip, 1e3 * 2.0 * hand.tips(hand.HUB), *hand.shares()[1:]))
    for member, (got, may) in stressed(hand.GRIP_NM).items():
        print('%-7s %5.0f MPa of %3.0f at the grip\'s %g N m: x%.1f' % (member, got, may, hand.GRIP_NM, may / got))
    print('the hand bears %.0f N m at the most' % most_nm())
    return 0


if __name__ == '__main__':
    sys.exit(main())
