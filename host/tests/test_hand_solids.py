#!/usr/bin/env python3
"""The robot's hand as CAD solids (tools/render/hand_solids.py) against its physics and what is bought.

Every part is one closed body; none stands in another, the hand laid, its digits folded, its thumb swung back, wheel in mesh with wheel; no print
asks for a support. The physics weighs what the solids do and has its pads, its thumb's stop and its bare print where theirs are; a digit's wheels, rolled on
as it folds, turn the hub by the joints' shares; beside every wheel at a joint the print stands prouder than its teeth, so that a glove meets none; the glove is knitted to the
hand and goes round every bone of it, open and shut; the wheels
are as wide over their tips as their maker says, the servo as large as its, and the bands pull the outer joints straight as the physics has it."""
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
#: How far out of the shell its glove lies on a corner of a bone may stand, mm: of steel and print, of a soft pad, which the knit presses in. How far the
#: glove's threads are drawn out at the most, all but a hundredth of them, a share: elastane gives twice its length; how deep a bone may stand in it, mm.
OUT_MM, SOFT_OUT_MM, DRAWN_OUT, SUNK_MM = 1.5, 2.0, 0.25, 4.0
#: How much prouder than a wheel's teeth the print beside it is at the least, a slot as broad as the wheels' room, spanned by a knit a millimetre thick, mm.
PROUD_MM = 1.2


def test_every_part_is_whole_and_can_be_printed(report):
    """Bodies not sound, or in pieces; prints that hang; how many parts there are."""
    from tools.render import hand_shapes as hs, hand_solids
    hand_solids.built()
    broken, hangs, whole = hand_solids.unsound(), hand_solids.hanging(), hand_solids.solids()
    report.check('every part is one sound body', not broken and len(whole) > 0, broken or len(whole))
    report.check('no print asks for a support or a larger printer', not hangs, hangs)
    kinds, all_of_it = hand_solids.stood(), sum(part.of in (hs.PRINT, hs.SOFT) for part in whole.values())
    report.check('every print and every soft part is told how it is stood', len(kinds) == all_of_it, (all_of_it, len(kinds)))


def test_no_part_stands_in_another_from_the_little_finger_to_the_middle_one(report):
    """The hand as it is laid, its fingers straight: a lane with the next one, the heel and what goes across."""
    _laid(report, ('little', 'ring'))


def test_no_part_stands_in_another_about_the_index_and_the_thumb(report):
    """The other half."""
    _laid(report, ('index', 'thumb'))


def _laid(report, names):
    from tools.render import hand_solids
    hand_solids.built()
    hits = [line for name in names for line in hand_solids.crossing(name)]
    report.check('no part of the hand stands in another about its %s, wheel in mesh with wheel' % ' and its '.join(names), not hits, hits)


def test_the_little_finger_folds_free(report):
    """Half shut and at its stops, its wheels rolled on: the shortest, its servo at the palm's back."""
    _folds(report, 'little')


def test_the_ring_finger_folds_free(report):
    """One whose servo lies at the palm's face."""
    _folds(report, 'ring')


def test_the_middle_finger_folds_free(report):
    """The longest."""
    _folds(report, 'middle')


def test_the_index_folds_free(report):
    """The one beside the thumb."""
    _folds(report, 'index')


def test_the_thumb_folds_free(report):
    """On its own metacarpal."""
    _folds(report, 'thumb')


def _folds(report, name):
    from tools.render import hand_solids
    hand_solids.built()
    hits = hand_solids.folding(name)
    report.check('folded as far as each joint goes the %s runs into nothing' % name, not hits, hits)


def test_the_thumb_swings_half_way_free(report):
    """Back from where it stands against the fingers."""
    _swings(report, 1, 3)


def test_the_thumb_swings_to_its_rest_free(report):
    """To where it rests beside the index."""
    _swings(report, 3, 4)


def _swings(report, first, last):
    from machine.body import hand_form as form
    from tools.render import hand_solids
    hand_solids.built()
    some = hand_solids.SWUNG[first:last]
    hits = [line for swung in some for line in hand_solids.swinging(swung)]
    report.check('swung back by %s deg of %g the thumb runs into nothing' % (' and '.join('%g' % v for v in some), form.SWINGS_DEG), not hits and max(hand_solids.SWUNG) == form.SWINGS_DEG, hits)


def test_the_physics_weighs_what_the_solids_do(report):
    """`hand.WEIGHS` against `hand_solids.weighed`; the pads' boxes against the pads; the thumb's bare print."""
    from machine.body import hand, hand_form as form
    from tools.render import hand_finger as hf, hand_solids, hand_thumb
    from tools.render.cad_shapes import mm
    got, off = hand_solids.weighed(), []
    for name, (kg, at, about) in hand.WEIGHS.items():
        own, where, turning = got[name]
        off += [name] * (abs(kg / own - 1.0) > KG or max(abs(a - b) for a, b in zip(at, where)) > AT_M or max(abs(a / b - 1.0) for a, b in zip(about, turning)) > ABOUT)
    report.check("each part's weight, its middle and its inertia are its solids'", not off and set(got) == set(hand.WEIGHS), (off, got))
    faces = {}
    for digit in form.DIGITS:
        begins = [y for y, _z in (hf.HUBS[digit], hf.JOINTS['middle'], hf.JOINTS['last'])]
        names = ('pad 1', 'pad 2', 'tip pad') if digit in form.FINGERS else ('pad 1', 'tip pad')
        for name, y, (near, _far, out) in zip(names, begins if digit in form.FINGERS else begins[::2], form.pads(digit)):
            (left, right), (_end, first), (_foot, face) = _spread(hand_solids.digit(digit)[name].solid)
            faces[digit, name] = (face - mm(out), first - y - mm(near), right - left - 2.0 * mm(form.PAD_HALF_M))
    report.check("the digits' pads are where the physics has them", all(max(map(abs, row)) < SAME_MM for row in faces.values()) and len(faces) == len(got) - 2, faces)
    (left, _right), _along, (_back, face) = _spread(hand_solids.unit('metacarpal')['metacarpal cover'].solid)
    said = mm(hand.HOUSED_M)
    report.check("the housing of the thumb's wheels stands as far across as the physics has it, and no further out than it says",
                 abs(left - hand_thumb.MIDDLE - said[0]) < SAME_MM and face <= said[2] + SAME_MM, (left - hand_thumb.MIDDLE, face, said))


def test_the_thumb_stands_on_its_stop(report):
    """The thumb's foot on the heel's face where it is opposed, and off it swung back."""
    from machine.body import hand_form as form
    from tools.render import hand_solids, hand_thumb
    from tools.render.cad_shapes import mm
    hand_solids.built()
    shell, heel = hand_solids.unit('metacarpal')['metacarpal shell'].solid, hand_solids.unit('heel')['heel'].solid
    on, off = ([(v.X, v.Y, v.Z) for v in hand_thumb.placed(shell, swung).val().Vertices()] for swung in (0.0, form.SWINGS_DEG))
    face, trod = mm(form.FACE_OUT_M), [at for at in on if abs(at[2] - mm(form.FACE_OUT_M)) < SAME_MM]
    report.check("opposed, four corners of its foot stand on the heel's face, and swung back none of them does",
                 len(trod) >= 4 and all(off[on.index(at)][2] > face + 1.0 for at in trod), (trod, [off[on.index(at)] for at in trod]))
    apart = float(hand_thumb.placed(shell, 0.0).val().distance(heel.val()))
    report.check('the foot touches the heel there', apart < SAME_MM, apart)


def test_no_glove_meets_a_tooth(report):
    """At every joint the ears or the rims beside its wheel against the teeth's tips, about its axle."""
    from machine.body import hand_form as form
    from tools.render import hand_finger as hf
    from tools.render.cad_shapes import mm
    beside = {'hub': hf.RIMMED, 'middle': min(row[2] for row in hf.EARS['middle'][1]), 'last': min(row[2] for row in hf.EARS['last'][0])}
    proud = {joint: r - mm(form.tips(form.WHEELS[joint])) for joint, r in beside.items()}
    report.check("beside a joint's wheel the print stands prouder than its teeth", min(proud.values()) >= PROUD_MM, proud)


def test_its_glove_is_knitted_to_it(report):
    """The glove hung on the hand it is knitted to, and the hand shut on a mug in it: how far it is drawn out, whether it goes round each bone, how deep a bone
    stands in it, what it weighs."""
    from coaxial.graphics import cloth_glove, cloth_gloved, cloth_hand, cloth_weight
    from machine.body import hand, hand_form as form
    cut, own = cloth_gloved.cut(), cloth_gloved.fitted()
    kg = float(cloth_weight.weighs(cut).sum())
    report.check("the hand's physics carries what its glove weighs as it is knitted", abs(kg / hand.GLOVE_KG - 1.0) < KG, (kg, hand.GLOVE_KG))
    shut = {**dict.fromkeys(form.FINGERS, (48.0, 42.0, 30.0)), 'thumb': (2.0, 50.0)}
    for said, corners, placed in (('hung on the hand', own.corners(), cloth_hand.placed(cloth_glove.RELAXED, cloth_glove.SWUNG)),
                                  ('the hand shut on a mug', cloth_gloved.moved_to(shut, 0.0), cloth_hand.placed(shut, 0.0))):
        long, deep = _drawn_out(cut, corners), _stands_in(corners, placed)
        report.check('%s it is drawn out and not torn, and no bone stands in it' % said, long < DRAWN_OUT and max(deep.values()) < SUNK_MM, (long, max(deep.items(), key=lambda row: row[1])))
    report.check('it goes round every bone', own.whole() and own.round_all() == 1.0, own.round_all())


def _drawn_out(cut, corners):
    """How much longer a glove's threads are than they were knitted, all but the worst hundredth, a share."""
    import numpy as np
    ends = corners[cut.threads]
    return float(np.percentile(np.linalg.norm(ends[:, 0] - ends[:, 1], axis=1) / cut.lengths - 1.0, 99))


def _stands_in(corners, placed):
    """{a segment of the hand: how deep the glove's `corners` lie in its shell at the most, mm}."""
    from coaxial.graphics import cloth_hand
    from scipy.spatial import ConvexHull
    out = {}
    for seg, (shell,) in cloth_hand.shells().items():
        faces, (turn, spot) = ConvexHull(shell).equations, placed[seg]
        out[seg] = float(-1e3 * (((corners - spot) @ turn) @ faces[:, :3].T + faces[:, 3]).max(axis=1).min())
    return out


def test_the_shells_its_glove_lies_on_are_the_hand(report):
    """The shells the glove's world has for the hand against the solids: how far a corner of a digit's bone, or of the palm, stands out of its own."""
    import numpy as np
    from coaxial.graphics import cloth_hand
    from machine.body import hand, hand_form as form
    from scipy.spatial import ConvexHull
    from tools.render import hand_finger as hf, hand_shapes as hs, hand_solids
    from tools.render.cad_shapes import mm
    hand_solids.built()
    shells, out = {seg: ConvexHull(shell) for seg, (shell,) in cloth_hand.shells().items()}, {}
    for digit in form.DIGITS:
        starts = {1: hf.HUBS[digit][0], 2: hf.JOINTS['middle'][0], 3: 0.0}
        for name, part in hand_solids.digit(digit).items():
            n = hf.phalanx(name, digit)
            corners, far = np.array([v.toTuple() for v in part.solid.val().Vertices()]), []
            on = [k for k in sorted(hand.shares(digit)) if k >= n]
            for bone in on[:2] if name.endswith('band') else (n,):                             # a band's far end lies in the next bone's groove
                faces = shells[cloth_hand.bone(digit, bone)].equations
                far.append(((corners - (mm(form.PADDED_M), starts[bone], 0.0)) @ faces[:, :3].T + 1e3 * faces[:, 3]).max(axis=1))
            out[cloth_hand.bone(digit, n), name] = float(np.min(far, axis=0).max()) - (SOFT_OUT_MM if part.of == hs.SOFT else OUT_MM)
    worst = sorted(((round(far, 2), *key) for key, far in out.items()), reverse=True)[:6]
    report.check("no bone's print or pad stands out of the shell its glove lies on by more than the knit gives", worst[0][0] <= 0.0, worst)
    report.check('those shells are the palm, the heel, the thumb and every bone', len(shells) == len(cloth_hand.SEGMENTS) == 5 + sum(len(hand.shares(digit)) for digit in form.DIGITS), len(shells))


def test_the_wheels_and_the_servo_are_the_ones_sold(report):
    """The chains rolled back from the tip at every pose; each wheel's tips; the servo's case; the bands' pull."""
    from machine.body import hand, hand_form as form
    from tools.render import hand_finger, hand_pads, hand_solids
    from tools.render.cad_shapes import mm
    turned = {(digit, turns): hand_finger.rolled(digit, turns)['hub'] + sum(share * turns[n - 1] for n, share in hand.shares(digit).items())
              for digit in form.DIGITS for turns in (hand_solids.POSES if digit in form.FINGERS else hand_solids.THUMB_POSES)}
    report.check("the wheels, rolled on as a digit folds, turn the hub by the joints' shares", all(abs(v) < SAME_DEG for v in turned.values()), turned)
    parts, wide, clutch = {**hand_solids.digit('index'), **hand_solids.unit('drive back')}, {}, mm(form.CLUTCH_AT)
    rows = [(name, teeth, (y, 0.0)) for name, teeth, y, _n in hand_finger.chain('index')[1:]] + [('hub', form.HUB, (0.0, 0.0))]
    for name, teeth, at in (*rows, ('servo pinion', form.STAGES[0][0], mm(form.SERVO_AT['back'])), ('clutch wheel', form.STAGES[0][2], clutch), ('pinion', form.STAGES[1][0], clutch)):
        wide[name] = max(math.dist((v.Y, v.Z), at) for v in parts[name].solid.val().Vertices()) - mm(form.tips(teeth))
    report.check('every wheel is as wide over its tips as a wheel of its teeth', all(abs(v) < SAME_MM for v in wide.values()) and len(wide) > len(form.STAGES), wide)
    _tall, *sides = (high - low for low, high in _spread(parts['servo'].solid))
    said = mm((form.SERVO['drawn']['lugs'][0], form.SERVO['drawn']['case'][1]))
    report.check("the servo's lugs and case are its maker's", max(abs(own - of) for own, of in zip(sides, said)) < SAME_MM, (sides, said))
    pulls = {joint: hand_pads.pull(joint, 1.0, hand.SOLID_PA) / hand.OPENS[joint] - 1.0 for joint in hand_finger.JOINTS}
    report.check('the bands pull the two outer joints straight as the physics has it', all(abs(v) < PULLS for v in pulls.values()), pulls)


def _spread(solid):
    """From and to where a solid's corners stand along each axis, mm: the kernel's own box has a play that parts by platform."""
    corners = [(v.X, v.Y, v.Z) for v in solid.val().Vertices()]
    return [(min(along), max(along)) for along in zip(*corners)]


ROSTER = (test_every_part_is_whole_and_can_be_printed, test_no_part_stands_in_another_from_the_little_finger_to_the_middle_one, test_no_part_stands_in_another_about_the_index_and_the_thumb,
          test_the_little_finger_folds_free, test_the_ring_finger_folds_free, test_the_middle_finger_folds_free, test_the_index_folds_free, test_the_thumb_folds_free,
          test_the_thumb_swings_half_way_free, test_the_thumb_swings_to_its_rest_free, test_the_physics_weighs_what_the_solids_do, test_the_thumb_stands_on_its_stop,
          test_no_glove_meets_a_tooth, test_its_glove_is_knitted_to_it, test_the_shells_its_glove_lies_on_are_the_hand, test_the_wheels_and_the_servo_are_the_ones_sold)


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
