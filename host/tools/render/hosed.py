#!/usr/bin/env python3
"""The build's hoses as its figure carries them: the sketches' spans laid in its segments' frames.

    python -X utf8 tools/render/hosed.py --write     # machine/world/hoses/<build>.toml
    page = hosed.text()                              # what the file holds, laid anew
    told = hosed.checked()                           # the file, the hoses' bends, their fittings held, what is drawn

A sketch's hose across a joint (`knee_hose.span`, `elbow_hosed.span`, `hip_clamped.hoses`: its fittings, in the
joint's frame with it straight) is laid where the robot's figure carries it (`figure.SEGMENTS`): its still side on the
frame the joint turns on, its turning side on the one the joint turns - a segment's, or, a joint before a segment's
last, the stage's of the joint's own name (`_sides`) -, as the sketch stands on the drive (`spans`: its x the
drive's own or turned about, its middle where the drive's is, its z mirrored where the figure turns the frame below
the other way than that x; or the turn laying the sketch's frame in the joint's) - the one below as it stands with
the joint straight, whatever turn the figure rests that segment at. The hose is as long as its fittings stand apart
at their farthest through the joint's own travel as the figure turns it (the build's stops, the sketch's own where
the build states none), and `hung.SPARE_M`; laid only where its least bending radius through the sketch's travel
(`hung.least`) keeps the hose's own (`materials.toml` [hoses]). `machine.world.hoses` reads the file; a test holds
it to this.
"""
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

NOTICE = "The build's hoses across its joints: written by host/tools/render/hosed.py, not by hand."
#: The time the figure's hosed joints are swept from straight to their travel's end in, and from that end to the
#: other, s, and the frames each is drawn in.
SWEPT_S, FRAMES = 1.0, 30
#: Each hose's joint, the left side's.
JOINTS = {'knee': 'left_knee', 'elbow': 'left_elbow', 'hip': 'left_hip', 'hip_yaw': 'left_hip_yaw', 'shoulder_roll': 'left_shoulder_roll'}


def path(robot=None):
    """Where the build's hoses are written."""
    from machine.body import mechatronics
    from machine.world import hoses
    return os.path.join(hoses.LAID, (robot or mechatronics.ROBOT) + '.toml')


def spans():
    """{name: (the sketch's span, its lay on the drive)}: the build's hoses as sketched - a lay (way, mid), the
    sketch's x against the drive's own and its middle off the drive's, or the turn (3 by 3) laying the sketch's frame
    in the joint's."""
    from tools.render import elbow_hosed as eh, elbow_mount as em, hip_clamped as hc, knee_hose, shoulder_rolled as sr
    hip = hc.hoses()
    return {'knee': (knee_hose.span(), (1.0, 0.0)), 'elbow': (eh.span(), em.axis()),
            'hip': hip['pitch'], 'hip_yaw': hip['yaw'], 'shoulder_roll': (sr.span(), sr.lain())}


def _sides(joint):
    """(above, below, axis, sign, offset, rest, anchor): the frame `joint` turns (`below`: its segment's, or - a joint before
    the segment's last - the stage's of its own name), the one it turns it on, the figure's axis and sign of it, where
    `below` stands on `above`, m, the turn the figure rests it at there, deg (`figure.frames`: a segment's place
    and rest turn are its first joint's), and where in it the joint's axis goes through (`figure.ANCHORS`)."""
    from machine.body import figure
    from machine.errors import MachineError
    for name, parent, joints, offset, rest, *_mass in figure.SEGMENTS:
        names = [j for j, _axis, _sign in joints]
        if joint in names:
            k = names.index(joint)
            return (names[k - 1] if k else parent, joint if k < len(names) - 1 else name, joints[k][1], joints[k][2],
                    offset if not k else (0.0, 0.0, 0.0), rest if not k else 0.0, figure.ANCHORS.get(joint, (0.0, 0.0, 0.0)))
    raise MachineError('the figure has no joint %s' % joint)


def _lain(name, span, lay):
    """(turn, mid, travel): a sketch's frame in its joint's as the figure stands - a point `turn` @ (it, its x `mid`
    on) - and the joint's travel as the figure turns it, deg: the build's stops, the sketch's own where it states
    none. A (way, mid) lay's z goes by the figure's turn's sign, so the sketch bends the way the figure does."""
    import numpy as np
    from machine.body import drives
    from machine.errors import MachineError
    _above, below, axis, sign, *_where = _sides(JOINTS[name])
    turn, mid = (np.asarray(lay, float), 0.0) if np.ndim(lay) == 2 else (np.diag([lay[0], 1.0, sign]), lay[1])
    sense = sign * float(turn[:, 0] @ np.eye(3)['xyz'.index(axis)])        # the sketch's x along the figure's axis
    if abs(abs(sense) - 1.0) > 1e-9:
        raise MachineError('%s turns %s about %s, not about its sketch\'s x' % (JOINTS[name], below, axis))
    travel = drives.TRAVEL.get(drives.kind(JOINTS[name])) or tuple(sorted(sense * q for q in span['travel']))
    return turn, mid, travel


def laid():
    """{name: {'kind', 'length', 'from', 'to', 'off'}}: each hose in the figure's frames, m; 'off' the cylinders on the segment it leaves, [centre,
    axis, radius, half its length], that its sketch keeps it off, where its two outlets come to face each other ('faces'): there it goes from one
    side to the other, and with none it went through the drive. Those on the other segment the figure turns further than the sketch does,
    into a fitting."""
    import numpy as np
    from machine.body import figure, mechatronics
    from machine.errors import MachineError
    from tools.render import hung
    made, out = mechatronics.materials()['hoses'], {}
    for name, (span, lay) in sorted(spans().items()):
        above, below, axis, sign, stands, rest, through = _sides(JOINTS[name])
        (turn, mid, (lo, hi)), offset, anchor = _lain(name, span, lay), np.array(stands), np.array(through)
        least, own = hung.least(span), float(made[span['kind']][4])
        if least < own:
            raise MachineError("the %s's hose bends at %.1f mm, under its %.1f" % (name, 1e3 * least, 1e3 * own))
        c, s = math.cos(math.radians(rest)), math.sin(math.radians(rest))
        rested = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])       # the figure's rest turn, about z
        carried = np.eye(3) if axis == 'z' else rested                        # a hinge it tilts bears its drive tilted (`elbow_carried`)

        def put(side, at, point=True):
            """A sketch's point - or, not a `point`, a way - on `side` in its frame."""
            q = carried @ turn @ np.array([at[0] + mid * point, at[1], at[2]])
            return q + (offset + rested @ anchor) * point if side == 'still' else rested.T @ q + anchor * point

        def end(fitting) -> list[Any]:
            side, at, leaves = fitting
            return [above if side == 'still' else below, put(side, at), put(side, leaves, False)]
        ends = end(span['from']), end(span['to'])
        apart = max(float(np.linalg.norm(offset + rested @ (anchor + np.array(figure.AXES[axis](math.radians(sign * turned)))
                                                            @ (ends[1][1] - anchor)) - ends[0][1]))
                    for turned in np.r_[np.arange(lo, hi, 1.0), hi])
        solids: list[Any] = list(span['solids'])
        off = [[put('still', centre), put('still', way, False), radius, half] for side, centre, way, radius, half in solids
               if side == 'still' and span.get('faces')]
        out[name] = {'kind': span['kind'], 'length': round(apart + hung.spare(span), 4), 'from': ends[0], 'to': ends[1], 'off': off}
    return out


def text(done=None):
    """The file's text."""
    def told(vector):
        return '[%s]' % ', '.join('%.6f' % (round(float(q), 6) + 0.0) for q in vector)

    def fitting(end):
        return '["%s", %s, %s]' % (end[0], told(end[1]), told(end[2]))
    lines = ['# ' + NOTICE,
             '# Each: its kind (materials.toml [hoses]), its length m, the fitting it leaves and the one it goes into -',
             "# [segment, its mouth, the way the hose leaves it], m in the segment's frame - and the cylinders it keeps off on",
             "# the segment it leaves, [centre, axis, radius, half its length]. The left side's; the right's its mirror."]
    for name, hose in sorted((done or laid()).items()):
        lines += ['', '[%s]' % name, 'kind = "%s"' % hose['kind'], 'length = %.4f' % hose['length'],
                  'from = ' + fitting(hose['from']), 'to = ' + fitting(hose['to']),
                  'off = [%s]' % ', '.join('[%s, %s, %.6f, %.6f]' % (told(at), told(way), radius, half) for at, way, radius, half in hose['off'])]
    return '\n'.join(lines) + '\n'


def outputs():
    """[path]: each build's hoses' file there is."""
    from machine.body import mechatronics
    return [path(robot) for robot in mechatronics.robots() if os.path.exists(path(robot))]


def checked():
    """{'laid': the build's file is this tool's output, 'bends': {hose: (the least radius it bends at through its
    joint's travel, the hose's own least) mm}, 'held': (how far a hose's end stands off its fitting at the most as
    the page carries them - `machine.world.hoses`, its links by the robot's world's step, the figure's hosed joints
    swept from straight to their travel's far end and from there to its near one, SWEPT_S s and FRAMES frames each
    -, a hose's radius) mm, 'drawn': {'leg', 'arm':
    (the least radius any hose its sketch draws bends at, the longest stretch one laid still lies free between
    holds) mm} read off what is drawn (`tees.tightest`, `tees.loosest`), 'free': the longest that may be, mm}."""
    import numpy as np
    from coaxial.graphics import gynoid
    from machine.body import mechatronics, peripherals
    from machine.world import hoses
    from tools.render import elbow_mount as em, hung, knee_hose, leg_clamped as lc, tees
    with open(path(), encoding='utf-8') as f:
        same = f.read() == text()
    made = mechatronics.materials()['hoses']
    bends = {name: (round(1e3 * hung.least(span), 1), 1e3 * float(made[span['kind']][4]))
             for name, (span, _lay) in spans().items()}
    travel = {JOINTS[name][len('left_'):]: _lain(name, span, lay)[2] for name, (span, lay) in spans().items()}
    leg = dict(knee_hose.knee(0.0), **knee_hose.ankle(lc.under(), lc.shank()['fork']))
    arm, cables, _still, _turned = em.bodies()
    still = [t for name, tris in leg.items() if name != 'knee hose' for t in tris]       # all but the one hung
    drawn = {'leg': (tees.tightest(still + leg['knee hose']), tees.loosest(still)),
             'arm': (tees.tightest(arm + cables), tees.loosest(arm))}
    who, laid_ = gynoid.body(False, None, None, True), hoses.spans()
    index = {seg: [part[0] for part in who.parts].index(seg) for s in laid_ for seg in (s['from'][0], s['to'][0])}

    def posed(share):
        """The fittings' frames, the hosed joints `share` of the way from straight to their travel's far end - past
        1, on from there to its near one."""
        frames = who.frames_at({side + joint: share * hi if share <= 1.0 else hi + (share - 1.0) * (lo - hi)
                              for side in ('left_', 'right_') for joint, (lo, hi) in travel.items()}, None)
        return {seg: frames[i] for seg, i in index.items()}
    world, off = hoses.World(laid_, posed(0.0), step=float(peripherals.world()['step_s'])), 0.0
    for k in range(1, 2 * FRAMES + 1):
        poses = posed(k / FRAMES)
        world.follow(poses, SWEPT_S / FRAMES)
        for span, line in zip(laid_, world.lines()):
            for end, at in ((span['from'], line[0]), (span['to'], line[-1])):
                turn, put = poses[end[0]]
                off = max(off, float(np.linalg.norm(turn @ np.array(end[1]) + put - at)))
    return {'laid': same, 'bends': bends,
            'held': (round(1e3 * off, 2), 1e3 * min(float(made[s['kind']][0]) for s in laid_)),
            'drawn': {k: tuple(round(1e3 * q, 1) for q in v) for k, v in drawn.items()},
            'free': round(1e3 * tees.unheld(), 1)}


if __name__ == '__main__':
    from tools.cores import written
if __name__ == '__main__' and '--write' not in sys.argv[1:]:
    sys.exit(__doc__)
if __name__ == '__main__':
    page = text()
    os.makedirs(os.path.dirname(path()), exist_ok=True)
    written(path(), page)
    print('%s: %d lines' % (path(), page.count('\n')))
