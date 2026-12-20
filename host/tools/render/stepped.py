"""A maker's STEP made the model the drawing reads: its axis up z, its foot at z = 0, metres.

    python -X utf8 tools/render/stepped.py UNIT.step "G8108 unit" [--clip MM] [--longer MM] [--flip] [--out DIR]

A drive's model lies beside the tree, never in it (`coaxial.graphics.bells`: motors/ beside the repo, a maker's
file the maker's own): this lays one there from the maker's STEP (CadQuery's kernel reads it,
`host/requirements.txt`). The file's faces are told in triangles (`faces`) and stood (`stood`): the axis the
unit is round about set up z, the unit middled on it, its wider end - its foot, where its board sits - at z = 0 and
its output's face up. `--clip` takes the first millimetres off its foot: the maker's own driver, where the file
is the unit with it and the robot's board stands there instead. `--longer` lays millimetres in at the middle of
what stays of its motor (its lowest MOTOR_SHARE): a sibling with a longer motor in the same housing, rebuilt where
its maker gives no file for it - told in the model's first line, a rebuilt model a rebuilt one. The model's name
is what `bells` finds it by: the kind's word (`G8108`), and `unit` where it is motor and gearbox in one.
"""
import argparse
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: How near a face its triangles lie, mm; the share of a clipped unit's length its motor is, from its foot - where
#: a longer motor's millimetres go in, at its middle.
FINE, MOTOR_SHARE = 0.3, 0.5
#: The shares of a unit's height its low and its high end are told at.
LOW_TO, HIGH_FROM = 0.1, 0.9


def faces(path, fine=FINE):
    """(n, 3, 3) mm: the triangles of every face of the STEP at `path`, its own frame - solids or bare surfaces."""
    import cadquery as cq
    import numpy as np
    out, shapes = [], cq.importers.importStep(path).vals()
    for shape in shapes:
        solid: Any = shape
        corners, triangles = solid.tessellate(fine)
        points = np.array([(v.x, v.y, v.z) for v in corners])
        out.append(points[np.array(triangles)])
    return np.concatenate(out)


def stood(tris, flip=False):
    """`tris` (n, 3, 3) stood as a model is read: the axis the unit is round about up z (the one its two other
    widths are most alike across), middled on it, its wider end at z = 0 - `flip` the other."""
    import numpy as np
    points = tris.reshape(-1, 3)
    wide = points.max(axis=0) - points.min(axis=0)
    up = min(range(3), key=lambda k: abs(wide[(k + 1) % 3] - wide[(k + 2) % 3]))
    order = [(up + 1) % 3, (up + 2) % 3, up]
    out = tris[:, :, order] - np.append(0.5 * (points.max(axis=0) + points.min(axis=0))[order[:2]], points[:, up].min())
    z, r = out[..., 2].ravel(), np.hypot(out[..., 0], out[..., 1]).ravel()
    tall = float(z.max())
    low, high = (float(r[band].max()) for band in (z < LOW_TO * tall, z > HIGH_FROM * tall))
    if (low < high) != flip:                             # its wider end down
        out = out[:, ::-1] * (1.0, -1.0, -1.0) + (0.0, 0.0, tall)
    return out


def clipped(tris, low):
    """`tris` less its first `low` mm from its foot: what lay below is laid flat on the new foot."""
    import numpy as np
    out = tris.copy()
    out[..., 2] = np.maximum(out[..., 2], low) - low
    return out


def longer(tris, by):
    """`tris` with `by` mm laid in at the middle of its motor (MOTOR_SHARE of its length from its foot): all above
    that lifted, the walls across it drawn out."""
    out = tris.copy()
    at = 0.5 * MOTOR_SHARE * float(out[..., 2].max())
    out[..., 2] += (out[..., 2] > at) * by
    return out


def written(tris, path, said):
    """The model laid at `path`: an OBJ of `tris` (mm) in metres, `said` its first line."""
    import numpy as np
    points, index = np.unique(np.round(1e-3 * tris.reshape(-1, 3), 6), axis=0, return_inverse=True)
    lines = ['# ' + said, 'o motor'] + ['v %.6f %.6f %.6f' % tuple(p) for p in points]
    lines += ['f %d %d %d' % tuple(f) for f in index.reshape(-1, 3) + 1]
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines) + '\n')
    return path


def main(argv=None):
    import numpy as np
    from coaxial.graphics import bells, wavefront
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('step')
    parser.add_argument('name', help="the model's name: its kind's word, 'unit' where it is motor and gearbox")
    parser.add_argument('--clip', type=float, default=0.0, help="mm off its foot: the maker's own driver")
    parser.add_argument('--longer', type=float, default=0.0, help='mm laid in at the middle of its motor')
    parser.add_argument('--flip', action='store_true', help='its other end is its foot')
    parser.add_argument('--out', help='the folder it is laid in: motors/ beside the tree unless told')
    args = parser.parse_args(argv)
    tris = clipped(stood(faces(args.step), args.flip), args.clip)
    if args.longer:
        tris = longer(tris, args.longer)
    beside = [os.path.join(root, 'motors') for root in wavefront.roots(None, bells.BESIDE)]
    folder = args.out or next((f for f in beside if os.path.isdir(f)), beside[0])
    said = '%s: axis z, foot at z = 0, metres%s%s' % (
        os.path.basename(args.step), ', %g mm of its foot taken off' % args.clip if args.clip else '',
        ', REBUILT %g mm longer in its motor - no file of its maker\'s' % args.longer if args.longer else '')
    z, r = tris[..., 2].ravel(), np.hypot(tris[..., 0], tris[..., 1]).ravel()
    rows = ['%5.1f mm up: %5.1f mm wide' % (level, 2.0 * float(r[np.abs(z - level) < 1.0].max(initial=0.0)))
            for level in np.linspace(0.0, float(z.max()), 9)]
    print('%d triangles, %.1f mm tall, %.1f mm wide\n  %s' % (len(tris), float(z.max()), 2.0 * float(r.max()),
                                                           '\n  '.join(rows)))
    print(written(tris, os.path.join(folder, args.name + '.obj'), said))
    return 0


if __name__ == '__main__':
    sys.exit(main())
