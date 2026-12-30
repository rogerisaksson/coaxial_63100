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
from tools.render import hand_drive, hand_finger as hf, hand_heel, hand_palm, hand_thumb  # noqa: E402
from tools.render.cad_shapes import mm  # noqa: E402

#: The Lewis form factor of a tooth of 20 degrees by its wheel's teeth (Shigley's table).
LEWIS = {12: 0.245, 16: 0.296, 24: 0.337, 40: 0.389}
#: What a N m of grip lays on the parts at the most, over what is held (`grips.BARS`): N on a finger's two outer phalanges, and
#: N m at the thumb's root square to its hinge and onto its stop, as the robot's walk, or a blow of 6 g, shakes the hand.
OUTER_N, THUMB_NM, STOP_NM = 8.1, 1.4, 0.95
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
    bosses round their pin; of the thumb its root over the hinge, bent along that, the cover the hinge's rod ends in and the foot on its stop."""
    force, printed = hand.along(torque), structural.PAHT_CF[2]
    teeth, both, small = form.SMALL, 2.0 * force, mm(form.SMALL_PIN_M)
    pin, right, left = _pin(both, small)
    _bends, ear, _left = _pin(both + OUTER_N * torque / hand.FINGERS, mm(form.PIN_M))
    x0, x1, _r = hf.EARS['middle'][0][1]
    (begins, ends), foot = hand_thumb.BARREL, hand_thumb.FOOT_TO
    section = (hand_thumb.ROOT_HALF + foot) * (ends - begins) ** 2 / 6.0                # known(a rectangle's modulus)
    shut_in = hand_heel.FLOOR - hand_thumb.SKIN
    apart = 0.5 * (hand_heel.POST[0] + hand_heel.ROD_TO) + 0.5 * shut_in                # the rod's two bearings: in the post and in the cover
    treads = (ends - begins) * (foot - hand_thumb.BARREL_R) * 0.5 * (foot + hand_thumb.BARREL_R)
    return {'tooth': (1e-6 * force / (form.FACE_M * form.MODULE_M * LEWIS[teeth]), float(form.BOUGHT['root_mpa'][1])), 'pin': (pin, DOWEL_MPA),
            'wall': (max(right, left), printed), 'ear': (ear * (hf.RIGHT - hf.ROOM[1]) / (x1 - x0), printed), 'lids': (_socket(both), printed),
            'thumb': (1e3 * THUMB_NM * torque / section, printed), 'hinge': (1e3 * THUMB_NM * torque / apart / (mm(form.KNUCKLE_ROD_M) * shut_in), printed),
            'foot': (1e3 * STOP_NM * torque / treads, printed)}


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
    kg = sum(row[0] for part, row in hand.WEIGHS.items() if part.split()[0] in form.FINGERS)
    return '<body name="f1_index" pos="0 %g %g">%s<geom name="f1_index" type="capsule" fromto="0 %g 0 0 %g 0" size="%g" mass="%g"/></body>' % (
        -form.WRIST_M, hand.knuckle(), hand.hinge('q1_index', hand.ALONE_DEG, hand.OPENS['hub']), near[1], far[1], half, kg)


def drives(which, torque):
    """The drives of `which` hand as it grips with `torque`: the capsule has one for all, stiff fingers turn on their knuckles alone."""
    if which == 'mitten':
        return [hand.Drive('index', {'q1_index': 1.0}, len(form.STAGES), torque, form.SLIPS * torque)]
    some = hand.drives(torque, which == 'thumbed')
    return [drive._replace(joints={'q1_' + drive.name: 1.0}) for drive in some] if which == 'stiff' else some


def model(which, held, torque=hand.GRIP_NM, friction=hand.SKIN, clutch=True):
    """MuJoCo's model of `which` hand (HANDS) about what is `held` (`Held`), its palm still: a motor on each of its `drives`, closing it; y along the
    hand from the fingers to the wrist, z out of the palm; no gravity but what is laid on (`grips.Grip.shaken_by`)."""
    from machine import libm_bound
    thumbed, some = which == 'thumbed', drives(which, torque)
    meets = ('', hand.smooth(min(friction, hand.SMOOTH_PRINT)))
    fingers = _mitten() if which == 'mitten' else ''.join(hand.finger(digit, CURL if which == 'stiff' else (), meets=meets) for digit in form.FINGERS)
    rotors, tendons = zip(*(hand.driven(drive, clutch, turning=hand.FINGERS / (1 if which == 'mitten' else hand.FINGERS)) for drive in some))
    motors = ''.join('<motor joint="h_%s"/>' % drive.name if clutch else '<motor tendon="chain_%s"/>' % drive.name for drive in some)
    apart = ''.join('<exclude body1="%s" body2="%s"/>' % pair for pair in ([('palm', 'f1_index')] if which == 'mitten' else hand.own(thumbed=thumbed)))
    return hand.padded(libm_bound.mujoco().MjModel.from_xml_string(
        '<mujoco><compiler angle="degree"/><option timestep="%g" gravity="0 0 0" integrator="implicitfast" cone="elliptic" impratio="10"/>'
        '<default><geom%s condim="4"/></default><worldbody><body name="palm">%s</body>'
        '<body name="held" pos="0 %g %g"><freejoint name="held"/><geom name="held" type="capsule" size="%g %g" euler="0 90 0" mass="%g"/>'
        '</body></worldbody><tendon>%s</tendon><actuator>%s</actuator><contact>%s</contact></mujoco>' % (
            STEP_S, hand.rubs(friction), hand.palm(meets=meets) + (hand.thumb(meets=meets) if thumbed else '') + fingers + ''.join(rotors), *held.at, 0.5 * held.across,
            BAR_HALF_M, held.kg, ''.join(tendons), motors, apart)), 'held', held.across, torque)


def main():
    for digit in form.DIGITS:
        print('%-7s the hub %d teeth, idlers %s, to a last of %d: bones of %s mm, the tip with its pad; the joints share its torque as %s' % (
            digit, form.HUB, ' and '.join('-'.join(map(str, some)) for some in form.IDLERS[digit]), form.LAST, ', '.join('%.1f' % mm(long) for long in form.lengths(digit)),
            ' : '.join('%.2g' % share for share in hand.shares(digit).values())))
    for drive in hand.drives()[-3:]:
        turns = {'thumb': form.THUMB_TURNS + form.TURNS['last'] * hand.shares('thumb')[3], 'root': form.SWINGS_DEG}.get(
            drive.name, sum(form.TURNS[joint] * share for joint, share in zip(form.joints('index'), hand.shares().values())))
        print('%-7s %.2f N m of a servo that gives %.3f of its %.2f to it and bears %.3f of the %.3f it is rated for as it holds, through %.2f; shut in %.1f s; its clutch slips at %.2f' % (
            drive.name, drive.nm, form.servo_nm(drive.nm, drive.stages), max(form.SERVO['stall_nm']), form.holding_nm(drive.nm, drive.stages), form.SERVO['rated_nm'], form.ratio(drive.stages),
            math.radians(turns) / form.pace(drive.stages), drive.slips))
    print('a clutch slips at %.2f N m on its shaft, pressed with %.0f N, its spring squeezed %.2f mm gives %.0f' % (
        form.slips(hand.GRIP_NM), form.pressed(hand.GRIP_NM), hand_drive.SQUEEZED, form.sprung(1e-3 * hand_drive.SQUEEZED)))
    for torque, said in ((hand.GRIP_NM, 'at the grip'), (form.SLIPS * hand.GRIP_NM, 'as the clutches slip')):
        for member, (got, may) in stressed(torque).items():
            print('%-7s %5.0f MPa of %3.0f %s, %.1f N m: x%.1f' % (member, got, may, said, torque, may / got))
    print('the first gives way at %.1f N m; the smallest tooth is good for %.1f million grips' % (most_nm(), 1e-6 * grips()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
