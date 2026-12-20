"""The robot's arm worn: guards on the elbow's mount, its tee's sleeve laid over, what cuts through.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/arm_worn.py OUT.png

The elbow's mount as elbow_mount draws it, the upper arm's tube on up to its foot under the shoulder's mount
(`shoulder_mount`, the arm hanging) and the forearm's down to the wrist, in the upper arm's frame at the elbow's
pivot as the page lays the robot (`gynoid.body`): the elbow's mount's x the page's, its stack's middle and way
(`elbow_mount.stack`) undone, and its bend the page's (`placing`); the shoulder's sketch turned about the arm's
line onto the page's. The robot's guards lie where its page lays them - a shoulder's cap and one down each arm
(`leg_worn.worn`), each strut, or a hoop's leg where the build clips a guard on one, stood on what it meets first,
the upper arm's clear of what turns with the forearm through the elbow's travel (`_swept`): an elbow's cap over its
drive's gable stays off the forearm bent its most; over them the likeness's tee's sleeve, laid as leg_worn
lays the jeans (`leg_worn.draped`). What still cuts through what is counted as leg_worn counts it.
"""
import argparse
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import elbow_mount as em  # noqa: E402
from tools.render import knee_mount as km  # noqa: E402
from tools.render import leg_worn as lw  # noqa: E402
from tools.render import mounting as m  # noqa: E402

#: The likeness's part the tee's sleeve is.
SLEEVE = 'like_left_upper_arm'
#: How many corners a tube is drawn with.
TUBE_N = 40


@functools.lru_cache(maxsize=8)
def _arm_body(robot, dressed, like):
    """Cached `(body, part_names, owner, index)` for `laid`."""
    import numpy as np
    from coaxial.graphics import gynoid
    _ = robot
    body = gynoid.body(dressed=dressed, like=like, plates=True)
    every = [p[0] for p in body.parts]
    owner = np.repeat(np.arange(len(every)), [len(p[5][1]) for p in body.parts])
    return body, every, owner, body.index.astype(int)


@functools.lru_cache(maxsize=8)
def _rest_joints(robot, like):
    """Cached `(shoulder, wrist)` at rest (`dressed=False, angles=None`)."""
    import numpy as np
    body, every, _owner, _index = _arm_body(robot, False, like)
    root = ((0.0, 0.0, 0.0), np.eye(3))
    frames = body.frames_at({}, root)
    turn, elbow = frames[every.index('left_upper_arm')][0], frames[every.index('left_forearm')][1]
    shoulder, wrist = ((frames[every.index(n)][1] - elbow) @ turn for n in ('left_upper_arm', 'left_hand'))
    return shoulder, wrist


def laid(dressed, names, angles=None):
    """({part: tris}, shoulder, wrist): the page's parts `names` of the robot posed `angles` (else at rest), each in
    the upper arm's frame at the elbow's pivot, and the shoulder's and the wrist's joints there."""
    import numpy as np
    from coaxial.graphics import likeness
    from machine.body import mechatronics
    if not dressed and not names and not angles:
        sh, wr = _rest_joints(mechatronics.ROBOT, likeness.FOUND)
        return {}, sh.copy(), wr.copy()
    body, every, owner, index = _arm_body(mechatronics.ROBOT, bool(dressed), likeness.FOUND)
    root = ((0.0, 0.0, 0.0), np.eye(3))
    frames = body.frames_at(angles or {}, root)
    pos, _n = body.pose(angles or {}, root=root, _frames=frames)
    turn, elbow = frames[every.index('left_upper_arm')][0], frames[every.index('left_forearm')][1]
    local = (pos - elbow) @ turn
    parts = {n: lw.tris(local, index[owner == every.index(n)], body.materials) for n in names}
    shoulder, wrist = ((frames[every.index(n)][1] - elbow) @ turn for n in ('left_upper_arm', 'left_hand'))
    return parts, shoulder, wrist


@functools.lru_cache(maxsize=8)
def _placing_cached(robot, like):
    """Cached `(turn, shift, bend)` for `robot` and `like`."""
    import numpy as np
    from machine.body import drives, skeleton
    _ = (robot, like)
    names = [p for p, *_ in drives.along('left_elbow')]
    xs = [(float(c[2][0]), c[5]) for c in skeleton.cans() if c[0] == 'left_elbow']
    way = 1.0 if xs[names.index('gear')][0] > sum(x for x, _h in xs) / len(xs) else -1.0
    mid = 0.5 * (min(way * x - h for x, h in xs) + max(way * x + h for x, h in xs))
    _p, _s, hand = laid(False, (), {'left_elbow': 90.0})
    # known(form: a point down the forearm, m)
    swept = km.turn([(np.array([[0.0, -0.2, 0.0]] * 3), (0, 0, 0))], 90.0)[0][0][0, 2]
    bend = 1.0 if (hand[2] > 0.0) == (swept > 0.0) else -1.0
    return np.diag([way, 1.0, bend]), np.array([mid, 0.0, 0.0]), bend


def placing():
    """(turn, shift, bend): the sketch's frame to the page's - its x mirrored where its stack runs the other way and
    shifted by its middle, its z mirrored where the page's elbow bends the forearm the other way."""
    from coaxial.graphics import likeness
    from machine.body import mechatronics
    turn, shift, bend = _placing_cached(mechatronics.ROBOT, likeness.FOUND)
    return turn.copy(), shift.copy(), bend


@functools.lru_cache(maxsize=16)
def _arm_cached(robot, like, flex, roll, turn):
    """Cached `{name: tuple(tris)}` of the arm at `(flex, roll, turn)`: known(form: the carbon collar round
    the forearm's tube's end at the wrist, m)."""
    import numpy as np
    from tools.render import shoulder_mount as sm, shoulder_rolled as sr
    _ = (robot, like)
    turn_p, shift, bend = placing()
    _page, shoulder, wrist = laid(False, ())

    def placed(tris):                                    # into the page's frame, faces kept outward
        return [(((tri + shift) @ turn_p)[::int(np.linalg.det(turn_p))], c) for tri, c in tris]
    parts, cables, _still, _turned = em.bodies(flex=flex)
    _still_parts, _gear, arm_in, arm_out = em.stack()
    over = em.laid()[12]
    face_t, face_s = over + em.ARM_SADDLE_M + em.ARM_SEAT_M, -(over + em.ROTOR_AIR + em.ROTOR_M + em.ARM_SEAT_M)
    top, at = float(shoulder[1]) - sr.laid()['down'] - em.ARM_FLANGE_M, (float(shift[0] * turn_p[0, 0]), 0.0)
    collar = m.prism(m.circle(arm_out + 0.0022, TUBE_N, at), float(wrist[1]) + 0.002, float(wrist[1]) + 0.014, em.CARBON)
    forearm = m.prism(m.circle(arm_out, TUBE_N, at), float(wrist[1]) + 0.004, face_s - em.ARM_FLANGE_M, em.CARBON) + collar
    out = {'elbow': placed(parts), 'hose': placed(cables),
           'upper arm tube': m.prism(m.circle(arm_in, TUBE_N, at), face_t + em.ARM_FLANGE_M, top, em.CARBON),
           'forearm tube': km.turn(forearm, bend * flex)}
    if turn:
        rx = km.rx(-turn)
        out = {k: [((t - shoulder) @ rx.T + shoulder, col) for t, col in v] for k, v in out.items()}
    if roll:
        piv_a = shoulder + np.array([-sr.X_ABD, 0.0, 0.0])
        c_r, s_r = math.cos(math.radians(roll)), math.sin(math.radians(roll))
        rz = np.array([[c_r, -s_r, 0.0], [s_r, c_r, 0.0], [0.0, 0.0, 1.0]])
        out = {k: [((t - piv_a) @ rz.T + piv_a, col) for t, col in v] for k, v in out.items()}
    out.update({'shoulder ' + name: [(tri * (-1.0, 1.0, -1.0) + shoulder, c) for tri, c in tris]
                for name, tris in sm.posed(turn, roll).items()})
    return {k: tuple(v) for k, v in out.items()}


def arm(flex=0.0, roll=0.0, turn=0.0):
    """{name: tris} of the arm, the elbow's frame: the elbow's mount and its hose, the upper arm's tube up to its
    foot under the shoulder's mount, that mount ('shoulder ...'), the forearm's tube down to the wrist; the forearm
    bent `flex` deg, pitched `turn` deg and the arm raised `roll` deg about the shoulder's abduction axis."""
    from coaxial.graphics import likeness
    from machine.body import mechatronics
    got = _arm_cached(mechatronics.ROBOT, likeness.FOUND, float(flex), float(roll), float(turn))
    return {k: list(v) for k, v in got.items()}


def _swept(step=40.0):
    """[(tri, colour)]: what turns with the forearm - the elbow's output side and the forearm's tube - through the
    elbow's travel `step` deg at a time (`drives.TRAVEL`), the elbow's frame."""
    import numpy as np
    from machine.body import drives
    turn, shift, bend = placing()
    tube, (low, high) = arm()['forearm tube'], drives.TRAVEL['elbow']
    out = []
    for flex in np.append(np.arange(low, high, step), high):
        parts, _cables, still, _turned = em.bodies(flex=float(flex))
        out += [(((tri + shift) @ turn)[::int(np.linalg.det(turn))], c) for tri, c in parts[len(still):]]
        out += km.turn(tube, bend * float(flex))
    return out


@functools.lru_cache(maxsize=8)
def _guarded_cached(robot, like):
    """Cached `{segment: tuple(tris)}` of the arm's guards."""
    import numpy as np
    _ = robot
    if not like:
        return {'left_upper_arm': (), 'left_forearm': ()}
    got = lw.worn(arm(), {'left_upper_arm': laid(False, ())[1], 'left_forearm': np.zeros(3)},
                  {'left_upper_arm': 'upper arm tube', 'left_forearm': 'forearm tube'}, {'left_upper_arm': _swept()})
    return {k: tuple(v) for k, v in got.items()}


def guarded() -> dict[str, list[Any]]:
    """{segment: tris}: the arm's guards, laid clear of the whole arm - the shoulder's mount with it -, the upper
    arm's of what turns with the forearm through the elbow's travel too (`_swept`)."""
    from coaxial.graphics import likeness
    from machine.body import mechatronics
    return {k: list(v) for k, v in _guarded_cached(mechatronics.ROBOT, likeness.FOUND).items()}


def capped():
    """How many triangle pairs of the upper arm's guards and the shoulder's mount cross, the arm hanging."""
    from tools.render import clips
    return clips.crossed(guarded()['left_upper_arm'], [t for k, v in arm().items() if k.startswith('shoulder ')
                                                        for t in v])


def dressed(flex=0.0):
    """({name: tris} the arm and its guards ('guards ...'), the sleeve laid over them, the farthest it moved, m), the
    forearm bent `flex` deg the way the page bends it. The shoulder's mount is left out: the guards stand clear of it
    (`capped`), and it lies under the tee's body, which no sketch here wears."""
    sleeve, _shoulder, _wrist = laid(True, (SLEEVE,))
    put = guarded()
    bare = dict({k: v for k, v in arm(flex).items() if not k.startswith('shoulder ')},
                **{'guards upper arm': put['left_upper_arm'],
                   'guards forearm': km.turn(put['left_forearm'], placing()[2] * flex)})
    laid_over, moved = lw.draped(sleeve[SLEEVE], *([t for k, v in bare.items() if k.startswith('guards ') == worn
                                                    for t in v] for worn in (False, True)))
    return bare, laid_over, moved


def main(argv=None):
    """The arm's sheet, its guards on and in its tee: known(form: its views, deg)."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out')
    args = parser.parse_args(argv)
    bare, sleeve, push = dressed()
    bent, bent_sleeve, bent_push = dressed(90.0)
    told, bent_told = lw.counted(bare, sleeve), lw.counted(bent, bent_sleeve)
    every, bent_all = [t for v in bare.values() for t in v], [t for v in bent.values() for t in v]
    mount = [t for k, v in arm().items() if k.startswith('shoulder ') for t in v]
    views = (('from ahead', 35.0, 12.0), ('from the side', 90.0, 6.0), ('from behind', -145.0, 12.0))
    rows = [[('guards on, ' + name, every + mount, yaw, pitch) for name, yaw, pitch in views]
            + [('the elbow bent 90 deg', bent_all + mount, 70.0, 12.0)],
            [('in its tee, ' + name, every + sleeve, yaw, pitch) for name, yaw, pitch in views]
            + [('the elbow bent 90 deg', bent_all + bent_sleeve, 70.0, 12.0)]]
    lw.sheet(args.out, "arm worn: the robot's guards on the elbow's mount and tubes, the likeness's tee laid over them -"
             " out %.0f mm at the most; cutting through: %s, bent %s" % (1e3 * push, told, bent_told), rows)
    print(args.out, 'sleeve out %.1f / %.1f mm; crossing %s, bent %s; guards x shoulder %d'
          % (1e3 * push, 1e3 * bent_push, told, bent_told, capped()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
