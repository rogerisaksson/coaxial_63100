"""Cloth swung on the robot's page: a fold a pendulum as long as it stands off the robot beneath.

    swung.held(body, bare)                               # the body's cloth weighed once: its corners, their slack
                                                         # and each one's pendulum's rate
    laid = swung.worn(body, laid, t, travel, bare)       # a pose's cloth swung at the world's time `t`, in place

A garment's corner (`lit.WOVEN`) stands some way off the robot beneath (`slack`: to the nearest of the bare robot's
points, both at rest): a fold hangs from where the cloth leaves the robot, a pendulum that long, and swings no
further than back onto the robot; two corners' slacks differ by no more than the corners stand apart (a distance
to the one robot each), so the sheet between a tight corner and a loose one is not torn. Each corner follows the place the pose lays it at (`drape.bent`'s) as that
pendulum's bob would, the swing critically damped: off that place by the corner's slack times the place's
acceleration over gravity's - a jolt of 1 g lays the fold on the robot -, back on it at rest and at a steady pace,
however fast the page draws: a frame is the exact step of the place's acceleration held through it. The swing is
kept a body a drawing process and begun anew, none, past a gap GAP_S in the page's time or as that time goes back.
Cloth with no slack does not move; a still - no time - is drawn as laid.
"""
from coaxial.graphics.hoses import GAP_S
from coaxial.graphics.lit import WOVEN


def slack(body, bare):
    """(corners, slack, rate): `body`'s cloth corners that stand off the robot beneath, how far each does, m - to
    the nearest of `bare`'s points (the robot bare, sampled a dot apart), both at rest - and the rate of a pendulum
    that long under the robot's world's gravity, rad/s, a row a corner."""
    import numpy as np
    from scipy.spatial import KDTree
    from machine.body import peripherals
    root = ((0.0, 0.0, 0.0), np.eye(3))
    cloth = np.flatnonzero(body.materials & WOVEN)
    off = (KDTree(bare.pose({}, dense=True, root=root)[0]).query(body.pose({}, root=root)[0][cloth])[0]
           if len(cloth) else np.zeros(0))
    cloth, off = cloth[off > 0.0], off[off > 0.0]
    return cloth, off, np.sqrt(float(peripherals.mujoco()['gravity']) / off)[:, None]


def held(body, bare):
    """`body`, its cloth weighed (`slack`) where it was not yet: `bare()` the robot bare."""
    if body.slack is None:
        body.slack = slack(body, bare())
    return body


def _stepped(kept, t, at, loose, w):
    """The swing `kept` (time, places, their pace, each corner's way off its place, that way's rate) a frame on, the
    corners' places now `at`: each a critically damped pendulum of rate `w`, its place's acceleration held through
    the frame, no further off than `loose`."""
    import numpy as np
    was, there, pace, off, rate = kept
    dt = t - was
    now = (at - there) / dt
    push = (now - pace) / dt if pace is not None else 0.0
    rest = -push / (w * w)
    k = rate + w * (off - rest)
    fade = np.exp(-w * dt)
    off, rate = rest + fade * (off - rest + k * dt), fade * (rate - w * k * dt)
    near = np.minimum(1.0, loose / np.maximum(np.linalg.norm(off, axis=1), 1e-12))[:, None]
    return t, at, now, off * near, rate * near


def worn(body, laid, t, travel, bare):
    """`laid` (places, normals: a pose of `body`'s, drawn `travel` (x, z) off where it stands) with its cloth swung
    at the robot's world's time `t`, in place; as given at no time."""
    if t is None:
        return laid
    import numpy as np
    cloth, loose, w = held(body, bare).slack
    if not len(cloth):
        return laid
    at = laid[0][cloth] + (travel[0], 0.0, travel[1])
    kept = body.swing
    if kept is None or not 0.0 <= t - kept[0] <= GAP_S:
        kept = (t, at, None, np.zeros_like(at), np.zeros_like(at))
    elif t > kept[0]:
        kept = _stepped(kept, t, at, loose, w)
    body.swing = kept
    laid[0][cloth] += kept[3]
    return laid
