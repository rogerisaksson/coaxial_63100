#!/usr/bin/env python3
"""What holds each of the robot's drives, standing.

A bone, a gimbal, the boom or the trunk's frame touching its drum, or its own collars and struts
between (`machine.body.skeleton.HELD`); a drum held by nothing floats (the hip's
roll drum, the ankles', the toes').

    python tools/sim/held.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from coaxial.model.blocks import numpy as np
from tools.sim import fit


def _structure(name):
    """Whether a part holds drums: a gimbal, the boom, the trunk's frame, a collar, a hung segment's bone."""
    from machine.body import skeleton
    root = name[len('bone_'):].rstrip('+').split('>')[0]
    return (name.startswith(('gimbal_', 'collar_', 'frame_', 'bone_pelvis>pelvis'))
            or name.startswith('bone_') and root.split('_', 1)[-1] in skeleton.HUNG)


def _dense(part):
    """Points over a part close enough to find what touches it."""
    if part[0] == 'tube':
        return fit.part_points(part, 24)[0]
    _k, c, ax, r, half = part
    along = [c + t * half * ax for t in np.linspace(-1.0, 1.0, 15)]
    return np.concatenate([fit.part_points(('drum', at, ax, r, 0.0))[0] for at in along]
                          + [np.array(along)])


def _reached(parts_, holding, stack, mine, touch):
    """The parts of `holding` within `touch` of a drive's `stack`, or of those of its own holders `mine` that touch it or
    one another."""
    pts = np.concatenate([_dense(q) for q in stack])
    reach = [p for p in holding if fit.gap(pts, parts_[p]) <= touch]
    for h in mine:
        dots = _dense(parts_[h])
        if any(fit.gap(dots, q) <= touch for q in stack) or any(
                fit.gap(dots, parts_[g]) <= touch for g in mine if g != h):
            reach += [p for p in holding if fit.gap(dots, parts_[p]) <= touch]
    return reach


def held_by(touch=0.001):
    """{joint: [parts]}: standing, the robot's left's and its trunk's drums and the structure holding
    each - a bone, a gimbal, the boom, the trunk's frame, a bone's collar - touching it or through
    its own collars and struts, within `touch`; never a rod, a drum, a board, nor a wire through a
    segment's middle (a straight bone where `skeleton.HUNG` has none)."""
    from machine.body import figure
    parts_, _rides = fit.parts(figure.stand())
    holding, out = [p for p in parts_ if _structure(p)], {}
    for name in parts_:
        if not name.startswith('drive_') or name.startswith('drive_right_'):
            continue
        joint = name[len('drive_'):]
        # The drive's stack's parts one drum (`drives.along`): its gearbox's and its inverter's with it.
        stack = [parts_[k + joint] for k in ('drive_', 'gear_', 'inv_') if k + joint in parts_]
        mine = [h for h in parts_ if h.startswith('held_' + joint) and h[len('held_' + joint):]
                .strip('+') == '']
        out[joint] = sorted({p.rstrip('+') for p in _reached(parts_, holding, stack, mine, touch)})
    return out


def main():
    for joint, by in held_by().items():
        print('%-18s %s' % (joint, ', '.join(by) if by else 'nothing'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
