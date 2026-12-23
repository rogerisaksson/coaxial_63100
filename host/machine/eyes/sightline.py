"""Where the robot's eyes look from its head: bearings on a point, whether a look reaches or shows it.

    across, down, vergence = sightline.toward(head, point)     # rad, within the eyes' reach
    sightline.reached(head, point); sightline.shows(head, gz, point); sightline.gazed(head, gz)

`head` is the robot's head {pos, quat} and `gz` its gaze (across, down, vergence), rad (`machine.eyes.gaze`).
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.eyes import gimbal
from machine.eyes.epipolar import F
from machine.eyes.gimbal import DOWN_DEG, EYES, turned
from machine.eyes.stereo import BASELINE_M, H, W

#: Eye gimbal reach across, pitch window and vergence ceiling at `NEAR_M`, rad.
YAW, PITCH, VERGE = math.radians(50.0), (math.radians(-25.0), math.radians(35.0)), 2.0 * libm.arctan(BASELINE_M / 2.0 / 0.7)
_EX, _EY, _EZ = float(EYES[0]), float(EYES[1]), float(EYES[2])
_DOWN_RAD = math.radians(DOWN_DEG)
#: Under a diagonal's sum a root is taken of: rounding may leave it below zero.
_QUAT_DIAG_FLOOR = 1e-18


def frame(q):
    """The rotation of quaternion `q` (w, x, y, z)."""
    w, x, y, z = (float(v) for v in q)
    return np.array([[1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
                        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
                        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)]])


def quat(R):
    """The quaternion (w, x, y, z) of rotation `R`, its w not negative."""
    r00, r01, r02 = float(R[0, 0]), float(R[0, 1]), float(R[0, 2])
    r10, r11, r12 = float(R[1, 0]), float(R[1, 1]), float(R[1, 2])
    r20, r21, r22 = float(R[2, 0]), float(R[2, 1]), float(R[2, 2])
    tr = r00 + r11 + r22
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        w, x, y, z = 0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = 2.0 * math.sqrt(max(_QUAT_DIAG_FLOOR, 1.0 + r00 - r11 - r22))
        w, x, y, z = (r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s
    elif r11 > r22:
        s = 2.0 * math.sqrt(max(_QUAT_DIAG_FLOOR, 1.0 + r11 - r00 - r22))
        w, x, y, z = (r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s
    else:
        s = 2.0 * math.sqrt(max(_QUAT_DIAG_FLOOR, 1.0 + r22 - r00 - r11))
        w, x, y, z = (r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s
    q = np.array([w, x, y, z], dtype=float)
    n = float(blas.norm(q))
    if not (n > 1e-12 and math.isfinite(n)):
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    q /= n
    if q[0] < 0.0 or (q[0] == 0.0 and any(v < 0.0 for v in q[1:] if v != 0.0) and next((v for v in q[1:] if v != 0.0), 1.0) < 0.0):
        q = -q
    return q


def bearings(head, point):
    """(across, down, vergence) rad the robot's eyes look at world `point` with from its `head` {pos, quat}."""
    w, x, y, z = (float(v) for v in head['quat'])
    pos = head['pos']
    px, py, pz = float(point[0]) - float(pos[0]), float(point[1]) - float(pos[1]), float(point[2]) - float(pos[2])
    dx = (1.0 - 2.0 * (y * y + z * z)) * px + 2.0 * (x * y + w * z) * py + 2.0 * (x * z - w * y) * pz - _EX
    dy = 2.0 * (x * y - w * z) * px + (1.0 - 2.0 * (x * x + z * z)) * py + 2.0 * (y * z + w * x) * pz - _EY
    dz = 2.0 * (x * z + w * y) * px + 2.0 * (y * z - w * x) * py + (1.0 - 2.0 * (x * x + y * y)) * pz - _EZ
    a0, a1 = libm.arctan2(dx, dz), libm.arctan2(dx + BASELINE_M, dz)
    diff = math.remainder(a1 - a0, math.tau)
    down = libm.arctan2(-dy, math.hypot(dx + 0.5 * BASELINE_M, dz)) - _DOWN_RAD
    return math.remainder(a0 + 0.5 * diff, math.tau), down, diff


def toward(head, point, told=None):
    """(across, down, vergence) rad of `bearings` (or `told` of them) within the robot's eyes' reach."""
    a, d, v = told or bearings(head, point)
    return max(-YAW, min(YAW, a)), max(PITCH[0], min(PITCH[1], d)), max(0.0, min(VERGE, v))


def reached(head, point, told=None):
    """Whether the robot's eyes reach world `point` from its `head` (`bearings`, or `told`, in YAW and PITCH)."""
    a, d, _v = told or bearings(head, point)
    return abs(a) <= YAW and PITCH[0] <= d <= PITCH[1]


def heading(head):
    """rad: the robot's `head`'s bearing across the floor, the world's (its z's)."""
    w, x, y, z = (float(v) for v in head['quat'])
    return libm.arctan2(2.0 * (x * z + w * y), 1.0 - 2.0 * (x * x + y * y))


def shows(head, gz, point):
    """Whether a look at gaze `gz` from the robot's `head` shows world `point`: ahead of its left eye, within
    its view."""
    eye = gazed(head, gz)
    d = blas.mm(gimbal.mounted().T, blas.mm(frame(eye['quat']).T, np.asarray(point, float) - eye['pos']) - np.asarray(EYES, float))
    return bool(d[2] < 0.0 and 2.0 * F * abs(d[0]) <= -d[2] * W and 2.0 * F * abs(d[1]) <= -d[2] * H)


def gazed(head, gz):
    """Virtual head `{pos, quat}` turned by `gz[:2]` about the left eye (`EYES`)."""
    R = frame(head['quat'])
    turn = blas.mm(R, turned(gz[:2]))
    eye = np.asarray(head['pos'], float) + blas.mm(R, np.asarray(EYES, float))
    return {'pos': eye - blas.mm(turn, np.asarray(EYES, float)), 'quat': quat(turn)}
