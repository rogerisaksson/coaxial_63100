"""A program's first beat by what carries a joint, for `test_move_handover`.

The bed's side entry from poses whose elbows lie 7 and 37 deg off its first; a joint nearer the pelvis never sped by one
further out.
"""
#: The elbows' flexion a lie's program has found them at, deg, and the shoulders' beside it; a leg's hip and knee there.
ELBOWS, SHOULDERS, HIP, KNEE = (7.3, 31.7, 37.1), (25.6, 11.7, 10.1), -65.0, 90.0
#: The trunk's and the neck's pace in the program made up for the nearer joint's check, deg/s, and how far off each starts.
SLOW, FAST, OFF = 10.0, 200.0, 40.0


def _from(elbow, shoulder):
    """The pose a program begins at, deg, every joint: its arms as told, its legs sat."""
    import numpy as np
    from machine.process import paced
    start = np.zeros(len(paced.INDEX))
    for side in ('left_', 'right_'):
        for joint, deg in (('elbow', elbow), ('shoulder', shoulder), ('hip', HIP), ('knee', KNEE)):
            start[paced.INDEX[side + joint]] = deg
    return start


def test_a_programs_first_beat_is_paced_by_what_carries_a_joint(report):
    """`paced.paced` on the bed's side entry: from elbows 7 to 37 deg off its first pose the beat is its shoulders'
    pace's, a second apart at most, where each elbow's own pace asked 1.5 to 7.4 s; and a joint nearer the pelvis takes
    its own pace's time whatever a joint it carries does."""
    import numpy as np
    from machine.process import joints, paced
    beats = joints.PROGRAMS['bed_side_entry']
    first = [paced.paced(beats, _from(e, s))[0][1] for e, s in zip(ELBOWS, SHOULDERS)]
    own = [e / (beats[1][2]['left_elbow'] / beats[1][1]) for e in ELBOWS]
    made = (('first', 1e-3, {'spine': 0.0, 'neck': 0.0}), ('then', 1.0, {'spine': SLOW, 'neck': FAST}))
    trunk, neck = np.zeros(len(paced.INDEX)), np.zeros(len(paced.INDEX))
    trunk[paced.INDEX['spine']] = neck[paced.INDEX['neck']] = OFF
    report.check('the bed\'s side entry begun with its elbows %s deg off: its first beat %s s (their own pace asked %s); '
                 'a trunk %g deg off a program that moves it %g deg/s and its neck %g: %.2f s, the neck %.2f s'
                 % (ELBOWS, [round(v, 2) for v in first], [round(v, 1) for v in own], OFF, SLOW, FAST,
                    paced.paced(made, trunk)[0][1], paced.paced(made, neck)[0][1]),
                 max(first) - min(first) < 1.0 and max(first) < 2.0 and max(own) > 7.0
                 and abs(paced.paced(made, trunk)[0][1] - OFF / SLOW) < 1e-9
                 and abs(paced.paced(made, neck)[0][1] - OFF / FAST) < 1e-9, '')
