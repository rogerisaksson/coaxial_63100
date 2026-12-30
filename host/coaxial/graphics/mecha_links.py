"""The coaxial build's linkages as they move: a crank turned where its rod holds it, a rod on its pins.

    links = mecha_links.linked()                 # {key: (crank's segment, its pin's circle, the rod's ball, length, ...)}
    mecha_links.posed(parts, placed, frames)     # every 'coaxcrank_*' and 'coaxrod_*' part's (turn, spot) filled

A rod is as long as it is drawn at rest and its two ends are pins: one on the crank its drive turns, one a ball on
the segment the joint moves. So where the segments stand (`placed`) the crank's pin is the one point of its circle
about its drive's axis - the segment's x, the chest's drives' its z - that the rod reaches from the ball: the circle cut by the rod's
sphere, the cut nearer its rest taken. The crank's parts turn about the drive's axis by that angle, the rod lies from the
ball to the pin - no joint's angle is asked, the chain closes on the places alone, so a rod neither stretches nor
leaves its pins whatever moves the robot.
"""
import functools
import math
from typing import Any

from machine.body import figure
from machine.body.figure import SHANK


@functools.lru_cache(maxsize=1)
def linked():
    """{key: (the crank's segment, the middle of its pin's circle and the way from it to the pin at rest, in that
    segment's frame, the ball's segment and its place there, the rod's length, `_about` its axis)}, m: the trunk's two rods ('spine',
    'spine_roll': cranks on the chest, balls on the pelvis), each ankle's two ('<side>_ankle', '<side>_ankle_roll':
    cranks on the shank, balls on the foot) and each shoulder's ('<side>_shoulder_roll': crank on the chest, ball on the gimbal)."""
    from coaxial.model.blocks import numpy as np
    from machine.body import skeleton
    from tools.render import shoulder_kinematics as sk, trunk_laid as tl
    joint, over, hub = np.asarray(tl.joint()[0], float), np.array([0.0, tl.raised(), 0.0]), np.asarray(tl.HUB, float)
    out = {}
    cranks: Any = tl.cranked(0.0, 0.0)
    for key, (_bearing, pin, ball) in zip(('spine', 'spine_roll'), cranks):
        pin, ball = np.asarray(pin, float), np.asarray(ball, float)
        mid = np.array([pin[0], hub[1], hub[2]])
        out[key] = ('torso', over + mid, pin - mid, 'pelvis', joint + ball, float(np.linalg.norm(pin - ball)), _about(0))
    for side, sign in (('left', 1.0), ('right', -1.0)):
        for kind in ('ankle', 'ankle_roll'):
            _seg, axle, pin, _bend, ball = skeleton.rod('left_', kind)
            axle, pin, ball = (np.asarray(v, float) * (sign, 1.0, 1.0) for v in (axle, pin, ball))
            mid = np.array([pin[0], axle[1], axle[2]])
            out['%s_%s' % (side, kind)] = (side + '_shank', mid, pin - mid, side + '_foot', ball + (0.0, SHANK, 0.0),
                                           float(np.linalg.norm(pin - ball)), _about(0))
        _th, pin, ball, _way = sk.crank_at(0.0)
        turn, spot = figure.frames({}, (0.0, 0.0, 0.0), figure.IDENT)[side + '_shoulder_roll'][::-1]
        mirror, chest = np.array([sign, 1.0, 1.0]), np.asarray(figure.frames({}, (0.0, 0.0, 0.0), figure.IDENT)['torso'][0], float)
        mid = np.array([*sk.AXIS, sk.Z_ROD])
        out[side + '_shoulder_roll'] = ('torso', mirror * mid, mirror * (pin - mid), side + '_shoulder_roll',      # the stage: held where clothes cover all it wears
                                        (mirror * ball + chest - spot) @ np.asarray(turn, float), float(np.linalg.norm(pin - ball)), _about(2))
    return out


def _about(k):
    """(k, what a turn about the `k`-th axis keeps, what its cosine turns and what its sine): a turn is the first and so much of the others."""
    from coaxial.model.blocks import numpy as np
    one, (i, j) = np.eye(3), ((k + 1) % 3, (k + 2) % 3)
    kept = np.outer(one[k], one[k])
    return k, kept, one - kept, np.outer(one[j], one[i]) - np.outer(one[i], one[j])


def swung(placed):
    """{key: (the crank's segment's turn, its circle's middle, the angle its crank has turned off its rest, rad, its
    pin, the ball, the ball's segment's turn)}, world: each linkage closed on where the segments stand."""
    from coaxial.model.blocks import numpy as np
    out = {}
    for key, (seg_c, mid, arm, seg_b, ball, long_, (axis, *_turns)) in linked().items():
        (turn_c, spot_c), (turn_b, spot_b) = placed[seg_c], placed[seg_b]
        c, b, r = spot_c + turn_c @ mid, spot_b + turn_b @ ball, float(np.linalg.norm(arm))
        e1 = turn_c @ (arm / r)
        e2 = np.cross(turn_c[:, axis], e1)
        d = c - b
        p, q = float(d @ e1), float(d @ e2)
        want = (long_ * long_ - float(d @ d) - r * r) / (2.0 * r)
        base, half = math.atan2(q, p), math.acos(max(-1.0, min(1.0, want / max(math.hypot(p, q), 1e-12))))
        phi = min((math.remainder(base + half, math.tau), math.remainder(base - half, math.tau)), key=abs)
        out[key] = (turn_c, c, phi, c + r * (math.cos(phi) * e1 + math.sin(phi) * e2), b, turn_b)
    return out


def posed(parts_, placed, frames):
    """Fill the orthonormal (turn, spot) of every crank ('coaxcrank_<key>': about its circle's middle, turned with
    its drive) and every rod ('coaxrod_<key>': from its ball, its y to its pin, its x along the crank's axis) of `parts_` into `frames`."""
    from coaxial.model.blocks import numpy as np
    at = swung(placed)
    for i, (name, parent, *_rest) in enumerate(parts_):
        kind, _, key = name.partition('_')
        if parent != '*' or key not in at:
            continue
        (turn_c, c, phi, pin, ball, turn_b), (axis, kept, along, across) = at[key], linked()[key][6]
        if kind == 'coaxcrank':
            frames[i] = (turn_c @ (kept + math.cos(phi) * along + math.sin(phi) * across), c)
        elif kind == 'coaxrod':
            u = (pin - ball) / max(float(np.linalg.norm(pin - ball)), 1e-9)
            x = turn_b[:, axis] - float(turn_b[:, axis] @ u) * u
            x /= max(float(np.linalg.norm(x)), 1e-9)
            frames[i] = (np.column_stack([x, u, np.cross(x, u)]), ball)
