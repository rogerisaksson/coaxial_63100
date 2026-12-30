#!/usr/bin/env python3
"""The robot's hand in its physics (machine/body/hand.py): its gears, what it bears and holds.

The chain's wheels, stock ones, rolled one on the next, turn as the joints' shares say. Teeth, pins and print bear the grip half
again and all that the clutches let by; a servo at its stall would give more than they bear, and turns a clutch well before that.
Pulled the way it holds least, the hand bears more than the robot's capsule on something smooth; with a thumb it keeps a mug and
a bottle that go without. A hand presses on what it holds and nowhere on itself: a thumb whose root stood in the palm, held there
as in a vice, once kept what the grip did not. What it holds presses the thumb onto its stop, by its pads and not by the bare print
of its joint: that met a bottle first once, and lost it. A finer step holds the same. What a grip lays on the parts is what their
strength was reckoned from. A blow on what it holds never reaches the teeth harder than the clutches slip. Turned back, it lets go."""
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
MARGIN, WEIGHTS, PRESSED = 1.5, 5.0, 0.5
#: How near a hold at half the step comes, as a share.
FINER = 0.15
#: How many times over the thumb's pads bear of a bottle what its bare print does; how far a thumb may give off its stop, deg.
ON_PADS, OFF_STOP = 5.0, 1.0
#: A human's bones, m, the thumb's metacarpal and proximal, the fingers' proximal ones from the little finger on (Buryanov and Kotiuk, 2010), and how near.
HUMAN_M, NEAR_M = {'metacarpal': 46.2e-3, 'thumb': 31.6e-3, 'little': 32.7e-3, 'ring': 41.4e-3, 'middle': 44.6e-3, 'index': 39.8e-3}, 3e-3
#: What a grip lays on the parts comes this near what their strength was reckoned from (`finger.OUTER_N`, `THUMB_NM`, `STOP_NM`), and no more.
NEAR = 0.6
#: A blow as the robot's walk gives its hand (`grips.shaken`): this much for so long, one each so long, all in s; its samples.
BLOW_M_S2, BLOW_S, EVERY_S, SHAKEN_S, SAMPLES = 60.0, 0.010, 0.2, 1.2, 10
#: How near its setting a clutch slips, a share.
SLIPPED = 0.02
#: The clutch's disc spring by its maker's table: N at a share of its cone's height; how near the formula comes.
MAKERS_N, READ = {0.25: 172.0, 0.5: 304.0, 0.75: 410.0}, 0.01
#: A finger turned open stands no further from straight, rad.
STRAIGHT = 0.02


def _passed_on(angle, teeth):
    """What a turn of `angle` of the first of a row of wheels in mesh, of `teeth`, turns the last."""
    for one, onto in zip(teeth, teeth[1:]):
        angle *= -one / onto                        # known(two wheels in mesh turn against each other, by their teeth)
    return angle


def _rolled(digit, h, turns):
    """The last phalanx's turn, rad, as the wheels of `digit` roll one on the next: the hub at `h`, the joints before the last at `turns`."""
    from machine.body import hand_form as f
    names = f.joints(digit)
    for behind, ahead, idlers, q in zip(names, names[1:], f.IDLERS[digit], turns):
        h = _passed_on(h - q, (f.WHEELS[behind], *idlers, f.WHEELS[ahead]))            # each wheel told on the phalanx it runs on
    return h


def _blows():
    """(times, s; the weight in the hand's frame, m/s2): a blow along each of the hand's axes in turn, to and fro."""
    times = np.arange(0.0, SHAKEN_S, BLOW_S / SAMPLES)
    weight = np.tile([0.0, -9.81, 0.0], (len(times), 1))
    for k in range(round(SHAKEN_S / EVERY_S)):
        into = ((times - (k + 0.5) * EVERY_S) / BLOW_S).clip(0.0, 1.0)
        weight[:, k % 3] += (-1.0) ** k * BLOW_M_S2 * np.sin(math.pi * into)
    return times, weight


def test_the_wheels_turn_as_the_joints_share(report):
    """Each digit's chain rolled wheel by wheel from random postures against `hand.shares`; its wheels' counts, each the library's; its bones a human's."""
    from machine import sown
    from machine.body import hand, hand_form as f
    postures = sown.uniform(np.random.default_rng(7), 0.0, 1.5, (POSTURES, 3))
    apart = {digit: max(abs(h - sum(share * q for share, q in zip(hand.shares(digit).values(), (*turns, _rolled(digit, h, turns)))))
                        for h, *some in postures for turns in [some[:len(f.IDLERS[digit])]]) for digit in f.DIGITS}
    report.check("rolled one on the next, the wheels of every digit turn its hub by the joints' shares", max(apart.values()) < SAME_RAD, apart)
    idlers = [some for rows in f.IDLERS.values() for some in rows]
    wheels = {*f.WHEELS.values(), *(teeth for some in idlers for teeth in some), *(teeth for stage in f.STAGES for teeth in stage)}
    report.check('odd idlers between two joints, every wheel one the library sells, the hub under the face of the palm',
                 all(len(some) % 2 for some in idlers) and wheels <= {int(teeth) for teeth in f.BOUGHT['wheels']} and f.tips(f.HUB) < f.FACE_OUT_M, wheels)
    off = {name: (f.METACARPAL_M if name == 'metacarpal' else f.lengths(name)[0]) - long for name, long in HUMAN_M.items()}
    report.check("with those wheels its bones are a human's", max(map(abs, off.values())) <= NEAR_M, off)


def test_its_members_bear_what_its_clutches_let_by(report):
    """Every member, of steel and of print, at the grip's torque and as the clutches slip; a servo at its stall; the clutch's spring."""
    from machine.body import hand, hand_form as f
    from tools.render import hand_drive
    from tools.sim import finger
    margins, stall = {member: may / got for member, (got, may) in finger.stressed(hand.GRIP_NM).items()}, max(float(nm) for nm in f.SERVO['stall_nm'])
    report.check("the teeth, the pins and the print bear the grip's torque half again", min(margins.values()) >= MARGIN, margins)
    slips, breaks = f.SLIPS * hand.GRIP_NM, finger.most_nm()
    report.check('a clutch slips before the first of them gives way, and a servo at its stall would break it',
                 slips < breaks < hand.FINGERS * stall / f.servo_nm(1.0), (slips, breaks, hand.FINGERS * stall / f.servo_nm(1.0)))
    each = hand.GRIP_NM / hand.FINGERS
    report.check('a servo turns its finger to the grip with less than half of what it can, and its clutch round',
                 f.servo_nm(each) < 0.5 * stall and f.servo_nm(slips / hand.FINGERS) < stall, (f.servo_nm(slips / hand.FINGERS), stall))
    held = {drive.name: f.holding_nm(drive.nm, drive.stages) for drive in hand.drives()}
    report.check('held shut, every servo stands within what it is rated to give for good, and turns its clutch round',
                 max(held.values()) <= float(f.SERVO['rated_nm']) and all(f.servo_nm(drive.slips, drive.stages) < stall for drive in hand.drives()), (held, f.SERVO['rated_nm']))
    _outer, _inner, thick, high = f.DISC_M
    read = {share: f.sprung(share * (high - thick)) for share in MAKERS_N}
    report.check("the disc spring's force is its maker's, and squeezed as it is drawn it presses as the slip asks",
                 all(abs(read[share] / n - 1.0) < READ for share, n in MAKERS_N.items())
                 and abs(f.sprung(1e-3 * hand_drive.SQUEEZED) / f.pressed(hand.GRIP_NM) - 1.0) < READ, (read, f.pressed(hand.GRIP_NM)))


def test_it_holds_by_its_shape(report):
    """On something smooth the finger's least pull against the capsule's."""
    from tools.sim import grips
    smooth = {(hand, bar): grips.Grip(hand, grips.laid(bar), friction=SMOOTH).grasped().strength() for hand in ('mitten', 'geared') for bar in ('ear', 'lever')}
    report.check('on something smooth it bears twice what the capsule does on a thin bar, and keeps a lever the capsule loses',
                 smooth['geared', 'ear'] >= STRONGER * smooth['mitten', 'ear'] > 0.0
                 and smooth['geared', 'lever'] >= WEIGHTS * 9.81 * grips.BARS['lever'][1] > smooth['mitten', 'lever'], smooth)


def test_a_thumb_keeps_a_mug_and_a_bottle(report):
    """The grip's own torque on both, smooth, with the thumb and without; at half the step; what the hand presses on itself; its pads."""
    from machine.body import hand as made, hand_form as f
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
    finger_pad, thumb_pad = (2.0 * f.PAD_HALF_M, f.PAD_M), (2.0 * f.PAD_HALF_M, f.THUMB_PAD_M)
    sunk = {(bar, part): made.sunk(made.PRESSES[part] * made.GRIP_NM, grips.BARS[bar][0], *pad) / pad[1]
            for bar, part, pad in (('ear', 'finger', finger_pad), ('bottle', 'finger', finger_pad), ('bottle', 'thumb', thumb_pad))}
    report.check('the pads sink in and are not pressed through', 0.0 < min(sunk.values()) and max(sunk.values()) <= PRESSED, sunk)
    levers = [grips.Grip('geared', grips.laid('lever', missed)).grasped().pressed_by() for missed in grips.MISSED_M]
    outer = max(by.get('f2', 0.0) + by.get('f3', 0.0) for by in levers) / made.FINGERS / made.GRIP_NM
    bottle = held['thumbed', 'bottle']
    _slipped, _chain, shut, off, square = bottle.shaken_by(*_blows())
    lays = {'outer': (outer, finger.OUTER_N), 'square': (square / made.GRIP_NM, finger.THUMB_NM), 'stop': (shut / made.GRIP_NM, finger.STOP_NM)}
    report.check('what a grip lays on the outer phalanges, and a blow at the root of the thumb, is what their strength was reckoned from',
                 all(NEAR * said <= got <= said for got, said in lays.values()), lays)
    by, swung = bottle.pressed_by(), math.degrees(float(bottle.d.qpos[bottle.m.joint('q0_thumb').qposadr[0]]))
    report.check('a bottle lies on the pads of the thumb and not on its bare joint, and presses it onto its stop: its servo holds next to nothing',
                 by.get('t0', 0.0) + by.get('t1', 0.0) + by.get('t3', 0.0) >= ON_PADS * sum(n for part, n in by.items() if part.startswith(made.BARE))
                 and off < made.SWING_NM and swung < OFF_STOP, (by, off, swung))


def test_the_clutch_spares_the_teeth(report):
    """Blows as the walk's landings give, on a thin bar at every place: the chain's most over the grip's torque, the drive on it
    through its clutch and stiff; then the servos turned back."""
    from machine.body import hand, hand_form as f
    from tools.sim import finger, grips
    holds = {clutch: [grips.Grip('geared', grips.laid('ear', missed), clutch=clutch).grasped() for missed in grips.MISSED_M] for clutch in (True, False)}
    read = {clutch: [grip.shaken_by(*_blows())[:2] for grip in some] for clutch, some in holds.items()}
    slipped, most = map(max, zip(*read[True]))
    report.check('a blow strikes the teeth no harder than the clutch slips, and what is held stays where it was',
                 most <= f.SLIPS * (1.0 + SLIPPED) and slipped < grips.MOVED_M, read[True])
    report.check('the drive stiff on the chain, it strikes harder than the first of the members bears', max(row[1] for row in read[False]) * hand.GRIP_NM > finger.most_nm(), read[False])
    folded = [grip.opened() for grip in holds[True]]
    report.check('turned back as long as it took to close, the hand is open and holds nothing',
                 max(folded) < STRAIGHT and not any(grip.pressed_by() for grip in holds[True]), folded)


ROSTER = (test_the_wheels_turn_as_the_joints_share, test_its_members_bear_what_its_clutches_let_by, test_it_holds_by_its_shape,
          test_a_thumb_keeps_a_mug_and_a_bottle, test_the_clutch_spares_the_teeth)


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
