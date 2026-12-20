"""The neck's and the head's boards' bay hung on the pack's front, where a build stands them there.

    parts = bay_hung.parts()       # {'bay', 'bay clamp', 'bay guard', 'bay lid', 'bay leads'} or None

A build whose twin of boards (`drives.BOARDS`) stands nearer its pack's front face than its spine's tube has no
length of that tube for a clamp - the trunk's drives' seat, the abduction drives' saddles and the neck's block
take all of the tube - so the bay rides the pack: a foot plate on the pack's case, a stub and a puck before the
plate, the neck's board on the puck and the head's before the neck's, one guard round both, the lid ahead. The
parts are the tube's bay's (`neck_mount`), turned about: the same puck, guard and lid, the bay's frame's x toward
the robot's back. The foot is a CAD prism (`primitives`), the puck's drums the drive's own.
"""
import math
from typing import Any

from tools.render import clamped as cl
from tools.render import elbow_mount as em
from tools.render import knee_loads as kl
from tools.render import neck_laid as nl

#: The hung bay's x in the torso's: toward the back - its puck behind its boards -; its y is the torso's, up.
AWAY = (0.0, 0.0, -1.0)
#: The foot plate's thickness on the pack's case and the stub between the plate and the puck, m: a plate as
#: thick as a heat-set insert's collar asks, a stub a nozzle's eight layers high for the screws' heads' room.
FOOT_M, STUB_M = 0.004, 0.003
#: How much narrower than the puck its stub is, the foot plate's corners' round, and how much thicker than a
#: drive's band's wall the puck's rim is - the tube's bay's rim -, m.
STEP_M, ROUND_M, RIM_M = 0.006, 0.003, 0.0045


def _face():
    """The pack's front face's z in the torso's frame, m; None where the build lays no pack as built."""
    from tools.render import pack_laid
    lay: Any = pack_laid.laid()
    return None if lay is None else max(float(at[2]) + 0.5 * float(lay['box'][2]) for at in lay['at'])


def hung():
    """Whether the build's bay rides its pack: its boards stand nearer the pack's front than the spine's tube."""
    face = _face()
    if face is None:
        return False
    seat: Any = nl.laid()['seat']
    bay: Any = nl.placed()['bay']
    return bool(min(bay[1], bay[2]) - face < seat[1] - seat[2] - max(bay[1], bay[2]))


def parts():
    """{'bay', 'bay clamp', 'bay guard', 'bay lid', 'bay leads'}: the twin hung on the pack's front, the torso's
    frame - 'bay clamp' its foot plate -; None where the bay rides the spine's tube (`hung`)."""
    if not hung():
        return None
    import numpy as np
    from tools.render import boards, covered as cv, hip_clamped as hc, primitives
    lay: Any = nl.laid()
    st: Any = nl.stacks()
    bay: Any = nl.placed()['bay']
    face: Any = _face()
    by, (low, high) = float(bay[0]), sorted((float(bay[1]), float(bay[2])))     # the board by the pack, the one ahead
    at = (0.0, by, float(face) + FOOT_M)
    r_b, half, can = st['board'][0], 0.5 * st['board'][1], lay['head']['can']
    wall = 1e-3 * kl.WALL + RIM_M
    front, rear = (at[2] - low - half, at[2] - low + half), (at[2] - high - half, at[2] - high + half)
    drive = hc.drive({'board': rear + (r_b,), 'motor': (front[1], -STUB_M, can), 'gear': (-STUB_M, 0.0, can - STEP_M)},
                     wall, math.pi, leave=math.pi)
    rim = cl.turned([(front[1], can - 0.001, can + wall), (-STUB_M, can - 0.001, can + wall)], 0.5 * math.pi)
    puck = [(tri, em.FRAME if colour in (em.SERVO, em.GEAR, em.OUTPUT) else colour)
            for tri, colour in drive['still'] + drive['ring']] + rim
    turn = cv.turned((-cv.edge(r_b, can + wall), 0.0))   # the nearer board's lugs across from the farther's
    twin = (boards.placed(front[0], front[1], (0.0, 0.0, r_b), front[1], turn)
            or em.drum(r_b, front[0], front[1], em.BOARD))
    side = can + wall
    foot = [(-side, by - side), (side, by - side), (side, by + side), (-side, by + side)]
    plate = [(t, em.FRAME) for t in primitives.rounded(foot, at[2] - FOOT_M, at[2], 2, ROUND_M)]
    up = (0.0, 1.0, 0.0)
    spin, home = np.array([AWAY, up, np.cross(AWAY, up)]), np.array(at)

    def put(tris):                                       # from the bay's frame to the torso's
        return [(tri @ spin + home, colour) for tri, colour in tris]
    leads = drive['leads'] + boards.leads(front[0], front[1], (0.0, 0.0, r_b), front[1], turn, can + wall)
    return {'bay': put(puck + twin), 'bay clamp': plate, 'bay guard': put(drive['guard']),
            'bay lid': put(drive['lid']), 'bay leads': put(leads)}
