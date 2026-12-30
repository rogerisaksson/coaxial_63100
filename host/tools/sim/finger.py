#!/usr/bin/env python3
"""The robot's hand alone: what its members bear, and four hands on one palm to read side by side.

    python tools/sim/finger.py          # its gears, the lengths they give it, its drive, what its teeth, pins and prints bear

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

from machine.body import hand, hand_form as form, structural  # noqa: E402
from tools.render import hand_drive, hand_finger as hf, hand_palm  # noqa: E402
from tools.render.cad_shapes import mm  # noqa: E402

#: The Lewis form factor of a tooth of 20 degrees by its wheel's teeth (Shigley's table).
LEWIS = {12: 0.245, 16: 0.296, 24: 0.337, 40: 0.389}
#: What a N m of grip lays on the parts at the most, over what is held (`grips.BARS`): N on a finger's two outer phalanges, and
#: N m at the thumb's root as the robot's walk, or a blow of 6 g, shakes the hand.
OUTER_N, THUMB_NM = 8.1, 1.6
#: How a tooth's life falls with its load, through-hardened steel's (ISO 6336-3), and the cycles its table's figure is for.
LIFE_POWER, LIFE_AT = 6.2, 3e6
#: What a hardened dowel (ISO 8734, 550 to 650 HV) may bear in bending, MPa: half its strength, some 3.2 times its hardness.
DOWEL_MPA = 950.0
#: The stiff fingers' curl at their two outer joints, deg: of seven the one that held a rail best.
CURL = (40.0, 25.0)
#: The step, s, the hand's own.
STEP_S = hand.STEP_S
HANDS = ('mitten', 'stiff', 'geared', 'thumbed')
#: Half a bar's length, m: past the hand's own sides.
BAR_HALF_M = 0.07


class Held(NamedTuple):

    """What is held: a bar's diameter, m, its weight, kg, and where its middle is laid, (y, z) m."""

    across: float
    kg: float
    at: tuple


def _round(across):
    """The section modulus of a round bar, mm3."""
    return math.pi * across ** 3 / 32.0                                                 # known(a round section's)


def _pin(load, across):
    """(a phalanx's idler's pin's bending, what its right wall bears of it, what its left), MPa: `load` N in the middle of the wheel's face."""
    left, right = 0.5 * (hf.LEFT + hf.BOSSED), 0.5 * (hf.ROOM[1] + hf.RIGHT)
    face = mm(form.FACES_M)
    middle, far = 0.5 * sum(face), right - left
    share = (middle - left) / far
    bends = load * (share * (right - middle) - 0.125 * (face[1] - face[0]))             # known(a beam's, its load spread over the face)
    return bends / _round(across), share * load / across / (hf.RIGHT - hf.ROOM[1]), (1.0 - share) * load / across / (hf.BOSSED - hf.LEFT)


def _socket(load):
    """What the bosses of two lids back to back bear of their pin, MPa, one finger's idler alone loaded: a pin held at one end."""
    inside = mm(form.FACES_M[1]) + hand_palm.OFF_FACES
    long, over, across = 2.0 * (hand_palm.LID[1] - inside), inside - 0.5 * sum(mm(form.FACES_M)), mm(form.PIN_M)
    return load / (across * long) * (4.0 + 6.0 * over / long)                           # known(a pin held at one end, its bed's edge)


def stressed(torque):
    """{member: (its stress, what it may bear), MPa} as the hand grips with `torque`. Of steel the smallest wheel's tooth's root and its pin. Of the print
    the walls that pin bears on, the right ear at the middle joint, which bears the teeth's force on its wheel and what presses the phalanges past it, the lids'
    bosses round their pin, and the thumb's root."""
    force, printed = hand.along(torque), structural.PAHT_CF[2]
    teeth, both, small = min(form.IDLERS[1]), 2.0 * force, mm(form.SMALL_PIN_M)
    pin, right, left = _pin(both, small)
    _bends, ear, _left = _pin(both + OUTER_N * torque / hand.FINGERS, mm(form.PIN_M))
    x0, x1, _r = hf.OUTER['middle'][1]
    section = form.THUMB_WIDE_M * form.THUMB_THICK_M ** 2 / 6.0                         # known(a rectangle's modulus)
    return {'tooth': (1e-6 * force / (form.FACE_M * form.MODULE_M * LEWIS[teeth]), float(form.BOUGHT['root_mpa'][1])), 'pin': (pin, DOWEL_MPA),
            'wall': (max(right, left), printed), 'ear': (ear * (hf.RIGHT - hf.ROOM[1]) / (x1 - x0), printed), 'lids': (_socket(both), printed),
            'thumb': (1e-6 * THUMB_NM * torque / section, printed)}


def most_nm():
    """The torque, N m, at which the first of the hand's members (`stressed`) bears all it may."""
    return min(may / got for got, may in stressed(1.0).values())


def grips():
    """How many times over the hand may grip with all its torque before its smallest tooth is worn out by bending."""
    got, _yields = stressed(hand.GRIP_NM)['tooth']
    return LIFE_AT * (float(form.BOUGHT['root_mpa'][0]) / got) ** LIFE_POWER


def _mitten():
    """The robot's fingers as they stand (`figure.BODY`): one capsule on the knuckle."""
    from machine.body import figure
    half, near, far = next(row[1:] for row in figure.BODY if row[0] == 'fingers')
    return '<body name="f1_0" pos="0 %g %g">%s<geom name="f1_0" type="capsule" fromto="0 %g 0 0 %g 0" size="%g" mass="%g"/></body>' % (
        -form.WRIST_M, hand.knuckle(), hand.hinge('q1_0', hand.ALONE_DEG, hand.OPENS[0]), near[1], far[1], half, sum(kg for part, (kg, _at, _about) in hand.WEIGHS.items() if part != 'palm'))


def model(which, held, torque=hand.GRIP_NM, friction=hand.SKIN, clutch=True):
    """MuJoCo's model of `which` hand (HANDS) about what is `held` (`Held`), driven with `torque`, N m, its palm still: y along the
    hand from the fingers to the wrist, z out of the palm; no gravity but what is laid on (`grips.Grip.shaken_by`)."""
    from machine import libm_bound
    count, thumbed = 1 if which == 'mitten' else hand.FINGERS, which == 'thumbed'
    meets = ('', hand.smooth(min(friction, hand.SMOOTH_PRINT)))
    fingers = _mitten() if which == 'mitten' else ''.join(hand.finger(k, CURL if which == 'stiff' else (), meets=meets) for k in range(count))
    coefs = hand.shares() if which in ('geared', 'thumbed') else (1.0,)
    rotors, tendons = zip(*(hand.driven(k, torque, coefs, count, clutch) for k in range(count)))
    motors = ''.join('<motor joint="h%d"/>' % k if clutch else '<motor tendon="chain%d"/>' % k for k in range(count))
    apart = ''.join('<exclude body1="%s" body2="%s"/>' % pair for pair in (hand.own() if count > 1 else [('palm', 'f1_0')]))
    return hand.padded(libm_bound.mujoco().MjModel.from_xml_string(
        '<mujoco><compiler angle="degree"/><option timestep="%g" gravity="0 0 0" integrator="implicitfast" cone="elliptic" impratio="10"/>'
        '<default><geom%s condim="4"/></default><worldbody><body name="palm">%s</body>'
        '<body name="held" pos="0 %g %g"><freejoint name="held"/><geom name="held" type="capsule" size="%g %g" euler="0 90 0" mass="%g"/>'
        '</body></worldbody><tendon>%s</tendon><actuator>%s</actuator><contact>%s</contact></mujoco>' % (
            STEP_S, hand.rubs(friction), hand.palm(meets=meets) + hand.thumb(meets=meets) * thumbed + fingers + ''.join(rotors), *held.at, 0.5 * held.across,
            BAR_HALF_M, held.kg, ''.join(tendons), motors, apart)), 'held', held.across, torque)


def main():
    first, second, tip = hand.lengths()
    print('the hub %d teeth, idlers %s, the middle wheel %d, idlers %s, the last %d, module %g mm' % (
        form.HUB, form.IDLERS[0], form.MIDDLE, form.IDLERS[1], form.LAST, 1e3 * form.MODULE_M))
    print('phalanges %.1f, %.1f and %.1f mm; the hub %.1f mm over its tips; the joints share its torque as 1 : %.2f : %.2f' % (
        1e3 * first, 1e3 * second, 1e3 * tip, 1e3 * 2.0 * form.tips(form.HUB), *hand.shares()[1:]))
    each = hand.GRIP_NM / hand.FINGERS
    print('a servo gives %.2f of its %.2f N m to grip and %.3f to hold, %.3f rated, through %.2f; a finger shut in %.1f s; a clutch slips at %.2f N m, pressed with %.0f N, its spring squeezed %.2f mm gives %.0f' % (
        form.servo_nm(each), max(form.SERVO['stall_nm']), form.holding_nm(each), form.SERVO['rated_nm'], form.ratio(), sum(math.radians(turn) * share for turn, share in zip(form.TURNS, hand.shares())) / form.pace(),
        form.slips(hand.GRIP_NM), form.pressed(hand.GRIP_NM), hand_drive.SQUEEZED, form.sprung(1e-3 * hand_drive.SQUEEZED)))
    for torque, said in ((hand.GRIP_NM, 'at the grip'), (form.SLIPS * hand.GRIP_NM, 'as the clutches slip')):
        for member, (got, may) in stressed(torque).items():
            print('%-7s %5.0f MPa of %3.0f %s, %.1f N m: x%.1f' % (member, got, may, said, torque, may / got))
    print('the first gives way at %.1f N m; the smallest tooth is good for %.1f million grips' % (most_nm(), 1e-6 * grips()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
