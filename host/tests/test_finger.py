#!/usr/bin/env python3
"""The robot's hand (machine/body/hand.py): its gears, what it bears and how it holds.

The chain's wheels, rolled one on the next, turn as the joints' shares say; its idlers stand odd, no wheel is undercut or past
the finger it lies in; its teeth, its pins and its print bear the grip and not the drive's all, so a hand's torque is held.
Pulled the way it holds least, it bears more than the robot's capsule on something smooth; with a thumb it keeps a mug and a
bottle that go without. A hand presses on what it holds and nowhere on itself: a thumb whose root stood in the palm, held there
as in a vice, once kept what the grip did not. A finer step holds the same. What a grip lays on the parts is what their strength
was reckoned from. A blow on what it holds reaches its teeth through the spring before the drive."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from tools.dev.focus import chosen
from gynoid_kit import Report

#: The chain is rolled from this many postures; what two reckonings of an angle may part by, rad.
POSTURES, SAME_RAD = 50, 1e-12
#: Something as smooth as a printed pad sliding on steel.
SMOOTH = 0.5
#: How many times the capsule's strength the finger has on a thin bar at the least.
STRONGER = 2.0
#: How many times over the members bear the grip; how many of its weights a thing that is kept bears any way; the most of a pad's
#: thickness that is pressed out of it.
TWICE, WEIGHTS, PRESSED = 2.0, 5.0, 0.5
#: How near a hold at half the step comes, as a share.
FINER = 0.15
#: What a grip lays on the parts comes this near what their strength was reckoned from (`finger.OUTER_N`, `THUMB_NM`), and no more.
NEAR = 0.6
#: A blow as the robot's walk gives its hand (`grips.shaken`): this much for so long, one each so long, all in s; its samples.
BLOW_M_S2, BLOW_S, EVERY_S, SHAKEN_S, SAMPLES = 60.0, 0.010, 0.2, 1.2, 10
#: The most the chain may bear of it over the grip's torque with the spring, and what it bears without at the least.
SPARED, STRUCK = 1.6, 2.0


def _passed_on(angle, teeth):
    """What a turn of `angle` of the first of a row of wheels in mesh, of `teeth`, turns the last."""
    for one, onto in zip(teeth, teeth[1:]):
        angle *= -one / onto                        # known(two wheels in mesh turn against each other, by their teeth)
    return angle


def _rolled(h, q1, q2):
    """The last phalanx's turn, rad, as the wheels roll one on the next: the hub at `h`, the first two joints at `q1` and `q2`."""
    from machine.body import hand as f
    middle = _passed_on(h - q1, (f.HUB, *f.IDLERS[0], f.MIDDLE))            # each wheel told on the phalanx it runs on
    return _passed_on(middle - q2, (f.MIDDLE, *f.IDLERS[1], f.LAST))


def _blows():
    """(times, s; the weight in the hand's frame, m/s2): a blow along each of the hand's axes in turn, to and fro."""
    times = np.arange(0.0, SHAKEN_S, BLOW_S / SAMPLES)
    weight = np.tile([0.0, -9.81, 0.0], (len(times), 1))
    for k in range(round(SHAKEN_S / EVERY_S)):
        into = ((times - (k + 0.5) * EVERY_S) / BLOW_S).clip(0.0, 1.0)
        weight[:, k % 3] += (-1.0) ** k * BLOW_M_S2 * np.sin(math.pi * into)
    return times, weight


def test_the_wheels_turn_as_the_joints_share(report):
    """The chain rolled wheel by wheel from random postures against `hand.shares`; its wheels' counts and sizes."""
    from machine import sown
    from machine.body import hand as f
    postures = sown.uniform(np.random.default_rng(7), 0.0, 1.5, (POSTURES, 3))
    apart = max(abs(h - sum(share * q for share, q in zip(f.shares(), (q1, q2, _rolled(h, q1, q2))))) for h, q1, q2 in postures)
    report.check("rolled one on the next, the wheels turn the hub by the joints' shares", apart < SAME_RAD, apart)
    wheels = (*f.IDLERS[0], f.MIDDLE, *f.IDLERS[1], f.LAST)
    report.check('odd idlers between two joints, no wheel undercut, each within its finger with a wall on either side, the hub flush with the palm',
                 all(len(some) % 2 for some in f.IDLERS) and min(wheels) >= f.LEAST_TEETH
                 and max(map(f.tips, wheels)) + f.COVER_M <= f.HALF_M and f.FACE_M + 2.0 * f.wall() <= 2.0 * f.HALF_M
                 and math.isclose(f.knuckle() + f.tips(f.HUB) + f.COVER_M, f.PALM_HALF_M), (wheels, f.knuckle()))


def test_its_members_bear_the_grip_and_no_more(report):
    """Every member, of steel and of print, twice over at the grip's torque; the drive's peak is past them."""
    from machine.body import drives, hand as f
    from tools.sim import finger
    margins = {member: may / got for member, (got, may) in finger.stressed(f.GRIP_NM).items()}
    report.check("the teeth, the pins and the print bear the grip's torque twice over", min(margins.values()) >= TWICE, margins)
    report.check("the drive's all is past what they bear: the hand's torque is to be held",
                 f.GRIP_NM < finger.most_nm() < drives.peak('left_gripper'), (finger.most_nm(), drives.peak('left_gripper')))


def test_it_holds_by_its_shape(report):
    """On something smooth the finger's least pull against the capsule's."""
    from tools.sim import grips
    smooth = {(hand, bar): grips.Grip(hand, grips.laid(bar), friction=SMOOTH).grasped().strength() for hand in ('mitten', 'geared') for bar in ('ear', 'lever')}
    report.check('on something smooth it bears twice what the capsule does on a thin bar, and keeps a lever the capsule loses',
                 smooth['geared', 'ear'] >= STRONGER * smooth['mitten', 'ear'] > 0.0
                 and smooth['geared', 'lever'] >= WEIGHTS * 9.81 * grips.BARS['lever'][1] > smooth['mitten', 'lever'], smooth)


def test_a_thumb_keeps_a_mug_and_a_bottle(report):
    """The grip's own torque on both, smooth, with the thumb and without; at half the step; what the hand presses on itself; its pads."""
    from machine.body import hand as f
    from tools.sim import finger, grips
    held = {(hand, bar): grips.Grip(hand, grips.laid(bar), friction=SMOOTH).grasped() for hand in ('geared', 'thumbed') for bar in ('mug', 'bottle')}
    pulled = {key: grip.strength() for key, grip in held.items()}
    report.check('smooth, a mug and a bottle bear five of their weights any way by the thumb, and are lost without',
                 all(pulled['thumbed', bar] >= WEIGHTS * 9.81 * grips.BARS[bar][1] and pulled['geared', bar] == 0.0 for bar in ('mug', 'bottle')), pulled)
    report.check('the hand presses on what it holds and nowhere on itself', all(len(grip.touches()) == grip.d.ncon for grip in held.values()),
                 {key: (len(grip.touches()), grip.d.ncon) for key, grip in held.items()})
    coarse, finger.STEP_S = finger.STEP_S, 0.5 * finger.STEP_S
    try:
        finer = grips.Grip('thumbed', grips.laid('mug'), friction=SMOOTH).grasped().strength()
    finally:
        finger.STEP_S = coarse
    report.check('at half the step the mug is held as hard', abs(finer / pulled['thumbed', 'mug'] - 1.0) <= FINER, (finer, pulled['thumbed', 'mug']))
    sunk = {(bar, part): f.sunk(f.PRESSES[part] * f.GRIP_NM, grips.BARS[bar][0], wide, pad) / pad for bar, part, wide, pad in (
        ('ear', 'finger', 2.0 * f.HALF_M, f.PAD_M), ('bottle', 'finger', 2.0 * f.HALF_M, f.PAD_M), ('bottle', 'thumb', f.THUMB_WIDE_M, f.THUMB_PAD_M))}
    report.check('the pads sink in and are not pressed through', 0.0 < min(sunk.values()) and max(sunk.values()) <= PRESSED, sunk)
    levers = [grips.Grip('geared', grips.laid('lever', missed)).grasped().pressed_by() for missed in grips.MISSED_M]
    outer = max(by.get('f2', 0.0) + by.get('f3', 0.0) for by in levers) / f.FINGERS / f.GRIP_NM
    _slipped, _chain, root = held['thumbed', 'bottle'].shaken_by(*_blows())
    report.check('what a grip lays on the outer phalanges, and a blow at the root of the thumb, is what their strength was reckoned from',
                 NEAR * finger.OUTER_N <= outer <= finger.OUTER_N and NEAR * finger.THUMB_NM <= root / f.GRIP_NM <= finger.THUMB_NM, (outer, root))


def test_the_spring_spares_the_teeth(report):
    """Blows as the walk's landings give, on a thin bar at every place: the chain's most over the grip's torque, the drive on it
    through its spring and stiff."""
    from tools.sim import grips
    read = {spring: [grips.Grip('geared', grips.laid('ear', missed), spring=spring).grasped().shaken_by(*_blows())[:2] for missed in grips.MISSED_M]
            for spring in (True, False)}
    slipped, most = map(max, zip(*read[True]))
    report.check('through the spring a blow is little to the teeth, and what is held stays where it was', most <= SPARED and slipped < grips.MOVED_M, read[True])
    report.check('the drive stiff on the chain, it strikes them twice over and more', max(row[1] for row in read[False]) >= STRUCK, read[False])


ROSTER = (test_the_wheels_turn_as_the_joints_share, test_its_members_bear_the_grip_and_no_more, test_it_holds_by_its_shape,
          test_a_thumb_keeps_a_mug_and_a_bottle, test_the_spring_spares_the_teeth)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
