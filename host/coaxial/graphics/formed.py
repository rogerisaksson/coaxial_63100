"""The form under the robot's guards: its bust's rise on the chest, its hip's on each thigh.

    rise = formed.under()           # {'torso': corners (n, 3), 'left_thigh': .., 'right_thigh': ..}, each its frame's

A guard is a slab of foam on the surface under it (`guards.laid`), and over a drive that surface was the drive's flat
face and the air past it: the chest's two cups stood as flat as the drives' gearboxes, a thigh's pad as flat as its
drive's can. Here that surface is drawn the way the body it stands for runs. A side's bust rises in a long slope from
under the collar to its fullest two thirds down and turns in short under that; between the two sides it only dips. A
hip's rise is bent round the thigh's outside, fullest just under the hip's joint and run out down the thigh to
nothing, so the leg's line from the hip to the knee has no step. Over the bust the chest leans back to the neck as a
breastbone does: the trunk's front there was a crossbar 50 mm behind the shoulders' horns, and a guard laid on it
fell in between them. The guards are the robot's own honeycomb, laid on these as on any surface and no nearer its
mechanism than before; nothing is added to the robot but foam under them.
"""
import math

from machine.body.guards import SLIM

#: A rise is told in ACROSS columns and DOWN rows: a guard's surface is read a row each 15 mm and a sector each 15 deg.
ACROSS, DOWN = 48, 28
#: The bust's rise, the torso's frame, m: the plane it rises from - a guard stands no nearer the linkage than its own
#: air, whatever this says -; its middle's height, its half width, and how far it reaches up and down from its middle.
BUST_Z, BUST_Y, BUST_HALF, BUST_UP, BUST_DOWN = 0.104, 0.222, 0.106, 0.060, 0.064
#: The powers its upper and lower edges are rounded by; how far its upper edge dips at the breastbone, m, what of its
#: reach down its lower edge gives up there, and how wide either is, m.
BUST_ROUND, NECK_M, GORE, GORE_M = (2.3, 2.6), 0.010, 0.30, 0.026
#: A side's fullest: how far out from the breastbone, m, how proud, m, and how far down the rise, a share; what of that
#: the rise keeps at the breastbone, and the power its fall to its side is rounded by.
FULL_X, FULL_M, FULL_DOWN, VALLEY, FALL = 0.057, 0.009, 0.63, 0.42, 1.5
#: The chest over the bust, the torso's frame, m: how far ahead it stands at its foot, its foot's height, how much it leans
#: back a metre up, its top's height - under the neck's column - and its half width, inside the shoulders' horns.
YOKE_Z, YOKE_Y, YOKE_LEAN, YOKE_TOP, YOKE_HALF = 0.116, 0.280, 0.62, 0.340, 0.092
#: The chest is told a point each YOKE_M.
YOKE_M = 0.004
#: A hip's rise, the left thigh's frame: its top's height and its length down the thigh, m, the axis it is bent round
#: ahead of the frame's, m, how far round that it reaches ahead of straight out and behind it, deg, and how proud, m.
HIP_TOP, HIP_LONG, HIP_Z, HIP_AHEAD, HIP_BEHIND, HIP_M = 0.042, 0.262, -0.004, 50.0, 60.0, 0.014
#: How far from that axis it rises from, m - past the corners of the thigh's drive (79 mm) -, down to what share of its
#: length, and at its foot, m: the drive's face is 61.5 mm out. Where down its length it is widest and fullest, a share,
#: and the power its outline's ends are rounded by.
HIP_R, HIP_KEPT, HIP_FOOT_R, HIP_DOWN, HIP_ROUND = 0.0815, 0.55, 0.066, 0.30, 0.72


def _skewed(share):
    """The power that carries `share` to a half: a rise and a fall told on (0, 1) has its top at `share` with it."""
    return math.log(0.5) / math.log(share)


def _grid(edge, face):
    """(n, 3): a rise's corners on a grid - `edge(u)` the column at u in (-1, 1): its place across and its two ends
    (v0, v1); `face(u, t)` how proud it stands there, t from 0 at v0 to 1 at v1 -, (across, v, proud) each."""
    from coaxial.model.blocks import numpy as np
    us = np.sin(np.linspace(-0.5 * math.pi, 0.5 * math.pi, ACROSS + 1))     # close at the two ends, where a side turns
    ts = np.linspace(0.0, 1.0, DOWN + 1)
    ends = np.array([edge(float(u)) for u in us])
    v = ends[:, 1:2] + ts[None] * (ends[:, 2:3] - ends[:, 1:2])
    proud = np.array([[face(float(u), float(t)) for t in ts] for u in us])
    return np.stack([np.broadcast_to(ends[:, :1], v.shape), v, proud], 2).reshape(-1, 3)


def _bust_edge(u):
    """The bust's column at `u`: its place across, its upper end and its lower, m in the torso's frame."""
    gore = math.exp(-(u * BUST_HALF / GORE_M) ** 2)
    up = BUST_UP * (1.0 - abs(u) ** BUST_ROUND[0]) ** (1.0 / BUST_ROUND[0]) - NECK_M * gore
    down = BUST_DOWN * (1.0 - abs(u) ** BUST_ROUND[1]) ** (1.0 / BUST_ROUND[1]) * (1.0 - GORE * gore)
    return u * BUST_HALF, BUST_Y + up, BUST_Y - down


def _bust_face(u, t):
    """How proud the bust stands at (`u`, `t`), m: down it a long slope to its fullest and a short turn in under that,
    across it a dip at the breastbone and a round fall to its side."""
    x = abs(u) * BUST_HALF
    if x < FULL_X:
        across = VALLEY + (1.0 - VALLEY) * 0.5 * (1.0 - math.cos(math.pi * x / FULL_X))
    else:
        across = math.cos(0.5 * math.pi * ((x - FULL_X) / (BUST_HALF - FULL_X)) ** FALL)
    return FULL_M * across * math.sin(math.pi * t ** _skewed(FULL_DOWN))


def _hip_edge(u):
    """A hip's column at `u`, told down its length: its height, m in the left thigh's frame, and its two ends round the
    thigh, rad from straight out toward behind."""
    share = 0.5 * (u + 1.0)
    wide = math.sin(math.pi * share ** _skewed(HIP_DOWN)) ** HIP_ROUND
    return HIP_TOP - share * HIP_LONG, -math.radians(HIP_AHEAD) * wide, math.radians(HIP_BEHIND) * wide


def _hip_face(u, t):
    """How proud a hip stands at (`u`, `t`), m: an arch round it, fullest at HIP_DOWN of its length and run out to
    nothing at its foot."""
    return HIP_M * math.sin(math.pi * (0.5 * (u + 1.0)) ** _skewed(HIP_DOWN)) * 4.0 * t * (1.0 - t)


def bust():
    """(n, 3): the bust's rise in the torso's frame, m."""
    return _grid(_bust_edge, _bust_face) + (0.0, 0.0, BUST_Z)


def yoke():
    """(n, 3): the chest over the bust in the torso's frame, m: a face leant back from YOKE_Z ahead at its foot."""
    from coaxial.model.blocks import numpy as np
    x, y = (a.ravel() for a in np.meshgrid(np.arange(-YOKE_HALF, YOKE_HALF + YOKE_M, YOKE_M), np.arange(YOKE_Y, YOKE_TOP + YOKE_M, YOKE_M)))
    return np.stack([x, y, YOKE_Z - (y - YOKE_Y) * YOKE_LEAN], 1)


def hip(side):
    """(n, 3): a hip's rise in its thigh's frame, m (`side` 1 the left's, -1 the right's): from HIP_R of its axis down
    to HIP_KEPT of its length, drawn in to HIP_FOOT_R at its foot."""
    from coaxial.model.blocks import numpy as np
    y, about, proud = _grid(_hip_edge, _hip_face).T
    past = np.clip(((HIP_TOP - y) / HIP_LONG - HIP_KEPT) / (1.0 - HIP_KEPT), 0.0, 1.0)
    r = HIP_R - (HIP_R - HIP_FOOT_R) * 0.5 * (1.0 - np.cos(math.pi * past)) + proud
    return np.stack([side * r * np.cos(about), y, HIP_Z - r * np.sin(about)], 1)


def under():
    """{segment: corners (n, 3)}: what each segment's surface rises to under its guards. The trunk's is told as its
    guards read a trunk - before they draw it in to SLIM of its reach (`guards.laid`) -, so the bust and the chest over it
    stand where told."""
    from coaxial.model.blocks import numpy as np
    return {'torso': np.vstack([bust(), yoke()]) / (SLIM, 1.0, SLIM), 'left_thigh': hip(1.0), 'right_thigh': hip(-1.0)}
