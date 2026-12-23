"""What each board's BNO085 feels on the robot: its 9 axes and its attitude.

The BNO085's specific force, rate and the earth's field, its own frame, and its attitude (`native_body`), from
where the spec lays the board (`drives.board`, `drives.mount`).

    imus = sil_imu.Imus(world, joints, names)   # the boards' places, laid once
    imus.felt(world, out)                       # (n, 13): accel m/s^2, gyro rad/s, field uT, quat i j k real

A board rides its segment: on a remote bay where `[boards]` lays one, on its drive's mount where `[mounts]` does,
else at its joint on the segment before it. A board's specific force is its point's acceleration less gravity, the
point's speed differenced over the pass; its field the BNO085 twin's own (world_bno085.c FIELD, z up); its
attitude the twin's world from its segment's - the robot's world y up, the twin's z.
"""
import numpy as np

from machine import blas
from machine.body import compile as body_compile, drives

#: The earth's field as the BNO085 twin lays it, uT in its world (x east, y north, z up: world_bno085.c FIELD).
FIELD_UT = np.array([22.0, -3.0, 41.0])
#: The twin's world from the robot's: x along x, the twin's y the robot's -z, its z the robot's y (up).
TO_TWIN = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
GRAVITY = np.array([0.0, -body_compile.G_M_S2, 0.0])


def _quat(r):
    """(i, j, k, real) of rotation matrices `r` (n, 3, 3)."""
    w = 0.5 * np.sqrt(np.maximum(0.0, 1.0 + r[:, 0, 0] + r[:, 1, 1] + r[:, 2, 2]))
    x = 0.5 * np.sqrt(np.maximum(0.0, 1.0 + r[:, 0, 0] - r[:, 1, 1] - r[:, 2, 2]))
    y = 0.5 * np.sqrt(np.maximum(0.0, 1.0 - r[:, 0, 0] + r[:, 1, 1] - r[:, 2, 2]))
    z = 0.5 * np.sqrt(np.maximum(0.0, 1.0 - r[:, 0, 0] - r[:, 1, 1] + r[:, 2, 2]))
    x = np.copysign(x, r[:, 2, 1] - r[:, 1, 2])
    y = np.copysign(y, r[:, 0, 2] - r[:, 2, 0])
    z = np.copysign(z, r[:, 1, 0] - r[:, 0, 1])
    return np.stack([x, y, z, w], axis=1)


class Imus:

    """The boards' BNO085s on the robot `world`, one a joint of `joints` (indices into `JOINTS`)."""

    def __init__(self, world, joints, names):
        m = world.model
        body, at, joint = [], [], []
        for name in names:
            where = drives.board(name) or drives.mount(name)
            jnt = m.joint(name).id
            body.append(m.body(where[0]).id if where is not None else int(m.body_parentid[m.jnt_bodyid[jnt]]))
            at.append(where[1] if where is not None else (0.0, 0.0, 0.0))
            joint.append(-1 if where is not None else jnt)
        self.joints = list(joints)
        self.body: np.ndarray = np.array(body, int)
        self.at: np.ndarray = np.array(at, float)
        self.joint: np.ndarray = np.array(joint, int)
        self.was, self.speed, self.time = None, None, None

    def _points(self, d):
        """Each board's point in the world, m."""
        r = d.xmat[self.body].reshape(-1, 3, 3)
        pts = d.xpos[self.body] + blas.einsum('nij,nj->ni', r, self.at)
        on_axis = self.joint >= 0
        pts[on_axis] = d.xanchor[self.joint[on_axis]]
        return r, pts

    def felt(self, world, out):
        """Each board's 13 readings into `out` (n, 13), the passes since the last differenced."""
        d = world.data
        r, pts = self._points(d)
        span = None if self.time is None else float(d.time) - self.time
        if span is None or span <= 0.0:
            speed, accel = np.zeros_like(pts), np.zeros_like(pts)
        else:
            speed = (pts - self.was) / span
            accel = np.zeros_like(pts) if self.speed is None else (speed - self.speed) / span
        self.was, self.speed, self.time = pts, speed, float(d.time)
        rt = np.transpose(r, (0, 2, 1))
        spin = d.cvel[self.body, :3]
        out[:, 0:3] = blas.einsum('nij,nj->ni', rt, accel - GRAVITY)
        out[:, 3:6] = blas.einsum('nij,nj->ni', rt, spin)
        out[:, 6:9] = blas.einsum('nij,j->ni', rt, blas.mm(TO_TWIN.T, FIELD_UT))
        out[:, 9:13] = _quat(blas.einsum('ij,njk->nik', TO_TWIN, r))
        return out
