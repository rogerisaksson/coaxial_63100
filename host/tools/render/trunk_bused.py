"""The legs' trunks from the pelvis's frame to the yaw drives' crosses: an outlet and a hose each.

    buses = trunk_bused.laid(stood)     # {'left bus', 'right bus': [(tri, colour)]}, the trunk's joint's frame

The bus comes down the spine to the pelvis and on, a trunk a leg, to each hip's yaw drive's cross on its lid, in at
the cross's arm aimed back and in (`hip_crossed.COME`, `hip_clamped.inlet`). What the trunk's joint sweeps as the chest bows is
the room ahead of the pelvis; so the trunk leaves the pelvis's frame - the yoke's side, the frame's plates - where a
level line back from the cross's inlet meets it: an outlet there (`_outlet`), its pipe out of the face and bent up
that line, and the hose laid still from its fitting into the cross (`tees.laid`), clipped where it lies long. Each
side the other's mirror. `trunk_worn.bused` holds them clear of what moves with the trunk.
"""
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import hip_clamped as hc  # noqa: E402
from tools.render import knee_mount as km  # noqa: E402
from tools.render import tees  # noqa: E402
from tools.render import trunk_laid as tl  # noqa: E402

#: How far a leg's trunk's outlet stands off the pelvis's frame: its collar's two faces either side of the frame's
#: face, m.
COLLAR_M = (0.0012, 0.0015)


def _met(start, way, tris):
    """(how far along `way` (a unit) from `start` a line first meets `tris` [(tri, colour)], the face it meets - its
    unit normal against the line), or None where it meets none ahead."""
    import numpy as np
    t = np.array([tri for tri, _c in tris], float)
    e1, e2 = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
    p = np.cross(way, e2)
    det = (e1 * p).sum(axis=1)
    ok = np.abs(det) > 1e-15
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    s = start - t[:, 0]
    u = (s * p).sum(axis=1) * inv
    q = np.cross(s, e1)
    v = (q @ way) * inv
    far = (e2 * q).sum(axis=1) * inv
    hit = ok & (u >= 0.0) & (v >= 0.0) & (u + v <= 1.0) & (far > 0.0)
    if not hit.any():
        return None
    k = int(np.flatnonzero(hit)[np.argmin(far[hit])])
    n = np.cross(e1[k], e2[k])
    n /= np.linalg.norm(n)
    return float(far[k]), (n if n @ way < 0.0 else -n)


def _outlet(face, out, toward):
    """([(tri, colour)], the fitting's end): a trunk's outlet on a frame's face at `face` - its collar either side of
    the face, its pipe out along `out` (a unit, the face's) for `tees.STUB_M`, bent round `tees.PIPE`'s radius toward
    `toward` (a unit) and on a leg and its fitting that way."""
    import numpy as np
    rb, r = tees.PIPE
    turn = math.acos(float(np.clip(out @ toward, -1.0, 1.0)))
    across = toward - (out @ toward) * out
    across = across / max(float(np.linalg.norm(across)), 1e-12)
    bend = face + tees.STUB_M * out
    path = [face, bend] + [bend + rb * (math.sin(a) * out + (1.0 - math.cos(a)) * across)
                           for a in np.linspace(0.0, turn, 9)[1:]]
    end = path[-1] + (tees.PIPE_LEG + tees.FITTING[0]) * toward
    tris = km.rod(face - COLLAR_M[1] * out, face + COLLAR_M[0] * out, tees.COLLAR_R, tees.PIPE_INK)
    for a, b in zip(path[:-1], path[1:]):
        tris += km.rod(a, b, r, tees.PIPE_INK)
    tris += km.rod(path[-1], end - tees.FITTING[0] * toward, r, tees.PIPE_INK)
    return tris + km.rod(end - tees.FITTING[0] * toward, end, tees.FITTING[1], tees.PIPE_INK), end


def laid(stood):
    """{'left bus', 'right bus': [(tri, colour)]} in the trunk's joint's frame: each leg's trunk out of what stands
    with the pelvis (`stood` {part: tris}, the joint's frame) to its yaw drive's cross (`hip_clamped.inlet`) - an
    outlet where a level line from the cross's inlet along its way first meets that frame (`_outlet`: out of the face
    and bent back up that line toward the cross), the hose laid still from its fitting to the inlet (`tees.laid`) and
    clipped where it lies longer than `tees.unheld` tells."""
    import numpy as np
    from machine.errors import MachineError
    j, hip = (np.asarray(v, float) for v in tl.joint())
    mouth, way = hc.inlet()
    mouth = mouth + hip - j
    level = np.array([way[0], 0.0, way[2]]) / math.hypot(way[0], way[2])
    stood = [t for tris in stood.values() for t in tris]
    met = _met(mouth, level, stood)
    if met is None:
        raise MachineError("the trunk's line from the yaw drive's cross meets none of the pelvis's frame")
    tris, end = _outlet(mouth + met[0] * level, met[1], -level)
    line = tees.laid(end, -level, mouth, way)
    still = stood + [(tri + hip - j, c) for tris in hc.links()['pelvis'].values() for tri, c in tris]
    tris += tees.hose(line) + tees.clipped(line, still)
    return {'left bus': tris, 'right bus': [(tri * (-1.0, 1.0, 1.0), c) for tri, c in tris]}
