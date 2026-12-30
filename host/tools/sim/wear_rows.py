#!/usr/bin/env python3
"""A drive's identification misfit on the robot's walk, split by what could carry it.

The drive's rows (`sysid.rows`) against the build's own model, the misfit regressed on the joint's speed and its sign and on
its box's terms (`drives.boxes`).

    python tools/sim/wear_rows.py left_ankle            # test_wear's walk as built, 12 s at 0.69 m/s

test_wear's first phase stepped on the worker (`worker.stepped`): each step's edge array and drives' torques, as the
wear filter is told them, and the drive's box as `gearbox.Boxes.named` reads it - read only, nothing wrapped. The rows
read where the model holds (`sysid.free`), each row's misfit the torque less the build's model (`sysid.stepped`), its
share each column explains by least squares and the rms left.
"""
import argparse
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: test_wear's walk: its length, s, and speed, m/s, told at 1 s.
WALK_S, SPEED = 12.0, 0.69


def walked(joint):
    """(ys, taus, boxes) of test_wear's walk as built: the edge arrays, the drives' torques a step, `joint`'s box a step."""
    import numpy as np
    from machine.body import mjcf
    from machine.body.figure import JOINTS
    from machine.process import worker
    from machine.world import physics
    physics.ROOM, physics.SIGHT, mjcf.STAND = 0.0, 0.0, 0.0
    try:
        s = worker.session()
    finally:
        mjcf.STAND = 1.0
    g, world = s['g'], s['g']['world']
    ys, taus, boxes, told = [], [], [], False
    i = JOINTS.index(joint)
    while g['t'] < WALK_S and s['fallen_at'] is None:
        if g['t'] >= 1.0 and not told:
            worker.apply(s, {'twist': (SPEED, 0.0, 0.0)})
            told = True
        worker.stepped(s)
        ys.append(g['sense'].copy())
        taus.append(world.motor.copy())
        d = world.data
        b = world.boxes.named(d.ctrl, d.qvel[world.vadr], world.motor, world.gains[:, 0]).get(joint, {})
        boxes.append([b.get(k, 0.0) for k in ('asked', 'drive', 'rel_rad_s', 'hat', 'passed')])
    ys.append(g['sense'].copy())
    return np.array(ys), np.array(taus), np.array(boxes), i


def main(argv=None):
    import numpy as np
    from machine import blas
    from machine.identify import sysid
    from machine.senses import edge
    from machine.stack import wbc
    from machine.world import physics
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('joint', help='a driven joint (`figure.JOINTS`)')
    p.add_argument('--every', type=int, default=4, help='a row every this many steps (`wear_movers.EVERY`)')
    args = p.parse_args(argv)
    ys, taus, boxes, j = walked(args.joint)
    body = wbc.Body(identified=False)
    lay: Any = sysid.laid(body)
    k = lay['drives'].index(args.joint)
    Y, tau = sysid.rows(lay, body, ys, taus, physics.STEP_S, args.every)
    held = sysid.free(lay, ys, args.every)[:, k]
    left = (tau - blas.mm(Y, sysid.stepped(lay, sysid.truth(lay, body.m))))[:, k][held]
    at = np.arange(0, len(ys) - 1, args.every)[held]
    qd = ys[at, edge.QD][:, j]
    b = boxes[at]
    cols = {'sign(qd)': np.sign(qd), 'qd': qd, 'rel': b[:, 2], 'drive-asked': b[:, 1] - b[:, 0], 'passed-hat': b[:, 4] - b[:, 3]}
    print('%s: %d rows read of %d, misfit rms %.3f N m, mean %+.3f' % (args.joint, held.sum(), len(held), np.sqrt(np.mean(left ** 2)), left.mean()))
    for name, col in cols.items():
        design = np.column_stack([col, np.ones_like(col)])
        coef, *_ = blas.lstsq(design, left)
        rest = left - blas.mm(design, coef)
        print('  alone %-12s coef %+9.4f  rms left %.3f N m  (%.0f %% explained)' % (
            name, coef[0], np.sqrt(np.mean(rest ** 2)), 100.0 * (1.0 - np.mean(rest ** 2) / np.mean((left - left.mean()) ** 2))))
    design = np.column_stack(list(cols.values()) + [np.ones(len(left))])
    coef, *_ = blas.lstsq(design, left)
    rest = left - blas.mm(design, coef)
    print('  all together: %s  rms left %.3f N m' % (', '.join('%s %+.4f' % (n, c) for n, c in zip(cols, coef)), np.sqrt(np.mean(rest ** 2))))
    return 0


if __name__ == '__main__':
    sys.exit(main())
