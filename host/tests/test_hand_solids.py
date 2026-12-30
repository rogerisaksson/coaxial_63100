#!/usr/bin/env python3
"""The robot's hand as CAD solids (tools/render/hand_solids.py) against its physics and what is bought.

Every part is one closed body; none stands in another, the hand laid and its fingers folded, wheel in mesh with wheel; no print
asks for a support. The physics weighs what the solids do and has its pads where theirs are; a finger's wheels, rolled on as it
folds, turn the hub by the joints' shares; the wheels are as wide over their tips as their maker says, the servo as large as its,
and the bands pull the outer joints straight as the physics has it."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report

#: What the physics' weights and the solids' may part by, a share; their middles, m; their inertias, a share; a corner's place, mm.
KG, AT_M, ABOUT, SAME_MM = 0.01, 3e-4, 0.03, 1e-3
#: What the turn of the hub, rolled from the tip back, may part from the joints' shares by, deg; how near a band pulls what it is to.
SAME_DEG, PULLS = 1e-9, 0.05


def test_every_part_is_whole_and_can_be_printed(report):
    """Bodies not sound, or in pieces; prints that hang; how many parts there are."""
    from tools.render import hand_shapes as hs, hand_solids
    hand_solids.built()
    broken, hangs, count = hand_solids.unsound(), hand_solids.hanging(), len(hand_solids.solids())
    report.check('every part is one sound body', not broken and count > 0, broken or count)
    report.check('no print asks for a support or a larger printer', not hangs, hangs)
    printed = {hs.PRINT, hs.SOFT}
    kinds, all_of_it = hand_solids.stood(), sum(part.of in printed for part in hand_solids.solids().values())
    report.check('every print and every soft part is told how it is stood', sum(count for _part, _up, count in kinds.values()) == all_of_it, (all_of_it, {name: row[2] for name, row in kinds.items()}))


def test_no_part_stands_in_another(report):
    """The hand as it is laid, its fingers straight."""
    from tools.render import hand_solids
    hand_solids.built()
    hits = hand_solids.crossing()
    report.check('no part of the hand stands in another, wheel in mesh with wheel', not hits, hits)


def test_an_outer_finger_folds_free(report):
    """A finger whose servo lies at the palm's back, half shut and at its stops, its wheels rolled on."""
    _folds(report, 'back')


def test_an_inner_finger_folds_free(report):
    """One whose servo lies at the palm's face."""
    _folds(report, 'face')


def _folds(report, layer):
    from tools.render import hand_solids
    hand_solids.built()
    hits = hand_solids.folding(layer)
    report.check('folded as far as each joint goes it runs into nothing: servo at the %s' % layer, not hits, hits)


def test_the_physics_weighs_what_the_solids_do(report):
    """`hand.WEIGHS` against `hand_solids.weighed`; the pads' boxes against the pads."""
    from machine.body import hand, hand_form as form
    from tools.render import hand_solids
    from tools.render.cad_shapes import mm
    got, off = hand_solids.weighed(), []
    for name, (kg, at, about) in hand.WEIGHS.items():
        own, where, turning = got[name]
        off += [name] * (abs(kg / own - 1.0) > KG or max(abs(a - b) for a, b in zip(at, where)) > AT_M or max(abs(a / b - 1.0) for a, b in zip(about, turning)) > ABOUT)
    report.check("each part's weight, its middle and its inertia are its solids'", not off and set(got) == set(hand.WEIGHS), (off, got))
    faces = {}
    for name, (near, _far, out) in zip(('pad 1', 'pad 2', 'tip pad'), form.PADS_M):
        (left, right), (_end, begins), (_foot, face) = _spread(hand_solids.unit('finger')[name].solid)
        faces[name] = (face - mm(out), begins - mm(near), right - left - 2.0 * mm(form.PAD_HALF_M))
    report.check("the fingers' pads are where the physics has them", all(max(map(abs, row)) < SAME_MM for row in faces.values()), faces)


def test_the_wheels_and_the_servo_are_the_ones_sold(report):
    """The chain rolled back from the tip at every pose; each wheel's tips; the servo's case; the bands' pull."""
    from machine.body import hand, hand_form as form
    from tools.render import hand_finger, hand_pads, hand_solids
    from tools.render.cad_shapes import mm
    turned = {turns: hand_finger.rolled(turns)['hub'] + sum(share * turn for share, turn in zip(hand.shares(), turns)) for turns in hand_solids.POSES}
    report.check("the wheels, rolled on as a finger folds, turn the hub by the joints' shares", all(abs(v) < SAME_DEG for v in turned.values()), turned)
    parts, wide, clutch = {**hand_solids.unit('finger'), **hand_solids.unit('drive back')}, {}, mm(form.CLUTCH_AT)
    for name, teeth, at in (*((name, teeth, (y, 0.0)) for name, teeth, y, _n in hand_finger.chain()), ('servo pinion', form.STAGES[0][0], mm(form.SERVO_AT['back'])),
                            ('clutch wheel', form.STAGES[0][2], clutch), ('pinion', form.STAGES[1][0], clutch)):
        wide[name] = max(math.dist((v.Y, v.Z), at) for v in parts[name].solid.val().Vertices()) - mm(form.tips(teeth))
    report.check('every wheel is as wide over its tips as a wheel of its teeth', all(abs(v) < SAME_MM for v in wide.values()) and len(wide) > len(form.STAGES), wide)
    _tall, *sides = (high - low for low, high in _spread(parts['servo'].solid))
    said = mm((form.SERVO['drawn']['lugs'][0], form.SERVO['drawn']['case'][1]))
    report.check("the servo's lugs and case are its maker's", max(abs(own - of) for own, of in zip(sides, said)) < SAME_MM, (sides, said))
    pulls = {joint: hand_pads.pull(joint, 1.0, hand.SOLID_PA) / said - 1.0 for joint, said in zip(hand_finger.JOINTS, hand.OPENS[1:])}
    report.check('the bands pull the two outer joints straight as the physics has it', all(abs(v) < PULLS for v in pulls.values()), pulls)


def _spread(solid):
    """From and to where a solid's corners stand along each axis, mm: the kernel's own box has a play that parts by platform."""
    corners = [(v.X, v.Y, v.Z) for v in solid.val().Vertices()]
    return [(min(along), max(along)) for along in zip(*corners)]


ROSTER = (test_every_part_is_whole_and_can_be_printed, test_no_part_stands_in_another, test_an_outer_finger_folds_free, test_an_inner_finger_folds_free,
          test_the_physics_weighs_what_the_solids_do, test_the_wheels_and_the_servo_are_the_ones_sold)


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
