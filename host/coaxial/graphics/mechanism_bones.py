"""The robot's bones as built: each segment's tubes, plates and collars, its hip's gimbal, as meshes."""
from coaxial.graphics.lit import paint
from coaxial.graphics.shapes import drum, ellipsoid, limb, loft
from machine.body.figure import ANKLE_H, BALL, FOREARM, HEEL, SHANK, THIGH, UPPER_ARM
from machine.body.skeleton import BOOM, collars, gimbal, held, runs, trunk

#: The colours: the carbon's, the rods' and their ball joints' steel, the quick-releases' printed
#: polymer - violet, off the heat's ramp: orange read as a warm hip - and
#: each drive's drum by its frame (`drives.FRAMES`).
CARBON, ROD, STEEL, POLYMER = (92, 94, 106), (214, 214, 224), (246, 246, 246), (150, 100, 220)
#: The share of z in a line from which a ring about it is laid by x.
UPRIGHT = 0.9


def tube(a, b, radius, material):
    """A tube from `a` to `b` in its segment's frame, its ends rounded."""
    from coaxial.model.blocks import numpy as np
    a, b = np.asarray(a, float), np.asarray(b, float)
    y = (a - b) / np.linalg.norm(a - b)
    x = np.cross(y, (0.0, 0.0, 1.0) if abs(y[2]) < UPRIGHT else (1.0, 0.0, 0.0))
    x = x / np.linalg.norm(x)
    c, t, u, m = limb(float(np.linalg.norm(b - a)), radius, radius, radius, material)
    return c @ np.stack([x, y, np.cross(x, y)], 1).T + a, t, u, m


def _join(meshes):
    """One mesh of `meshes`."""
    from coaxial.model.blocks import numpy as np
    at = np.cumsum([0] + [len(c) for c, *_ in meshes[:-1]])
    return (np.concatenate([c for c, *_ in meshes]),
            np.concatenate([t + k for (_c, t, _u, _m), k in zip(meshes, at)]),
            np.concatenate([u for _c, _t, u, _m in meshes]),
            np.concatenate([m for *_, m in meshes]))


def gimbal_rings(side, stage):
    """[(offset, mesh)]: the hip's gimbal on `stage` (`skeleton.gimbal`), in its frame."""
    s, steel = (1.0 if side == 'left_' else -1.0), paint(STEEL)
    tubes, rings = gimbal(stage)
    out = [((0.0, 0.0, 0.0), tube((s * a[0],) + a[1:], (s * b[0],) + b[1:], r, steel))
           for a, b, r in tubes]
    return out + [((s * c[0],) + c[1:], drum(r, 2.0 * half, axis, steel))
                  for c, axis, r, half in rings]


def hung_tubes(side, seg):
    """[mesh]: `seg`'s tubes through HUNG's points and its collars, its frame."""
    s, c = (1.0 if side == 'left_' else -1.0), paint(CARBON)
    out = [tube(a, b, r, c) for a, b, r in runs(seg, s)]
    for at, r, half in collars(side, seg):
        corners, t, u, m = drum(r, 2.0 * half, 'x', c)
        out.append((corners + at, t, u, m))
    return out


def held_parts(side):
    """[(name, rides, offset, mesh)]: `side`'s collars in the printed polymer, its struts, posts
    and the ankle's cross in carbon and steel (`skeleton.held`), and with the left's the trunk's
    frame (`skeleton.trunk`), its bearings and band steel."""
    out = []
    framed = [(f + '_frame', f, sh) for f, sh in trunk()] if side == 'left_' else []
    for k, (name, rides, shape) in enumerate(held(side) + framed):
        if shape[0] == 'ring':
            _kind, centre, axis, r, half = shape
            letter = 'xyz'[[abs(a) for a in axis].index(1.0)]
            ink = paint(STEEL) if name.endswith(('_cross', '_frame')) else paint(POLYMER)
            out.append(('held%d_%s' % (k, name), rides, centre, drum(r, 2.0 * half, letter, ink)))
        else:
            _kind, a, b, r = shape
            out.append(('held%d_%s' % (k, name), rides, (0.0, 0.0, 0.0),
                        tube(a, b, r, paint(CARBON))))
    return out


def bone_meshes():
    """{segment: mesh}: each segment as its carbon tubes and plates, the limbs', the feet's and
    the trunk's as parts (`hung_tubes`, `held_parts`).
    known(form: each tube's radius and ends, each plate's half axes and place, m)."""
    c = paint(CARBON)
    out = {'pelvis': _join([tube(a, b, BOOM[0], c) for a, b in zip(BOOM[1], BOOM[1][1:])]),
           'torso': emptied(loft([(0.0, 0.02, 0.02), (0.39, 0.02, 0.02)], c,
                                  poles=(-0.005, 0.395))),
           'neck': emptied(loft([(0.0, 0.013, 0.013), (0.065, 0.013, 0.013)], c,
                                 poles=(-0.003, 0.068))),
           'head': ellipsoid((0.0, 0.095, 0.012), (0.05, 0.06, 0.06), c, rows=8)}
    for side in ('left_', 'right_'):
        out.update({side + 'upper_arm': emptied(limb(UPPER_ARM, 0.012, 0.012, 0.012, c)),
                    side + 'forearm': emptied(limb(FOREARM, 0.01, 0.01, 0.01, c)),
                    side + 'hand': ellipsoid((0.0, -0.035, 0.0), (0.012, 0.035, 0.02), c, rows=6),
                    side + 'fingers': ellipsoid((0.0, -0.03, 0.0), (0.009, 0.03, 0.015), c,
                                                rows=6),
                    side + 'thigh': emptied(limb(THIGH, 0.016, 0.016, 0.016, c)),
                    side + 'shank': emptied(limb(SHANK, 0.014, 0.014, 0.014, c)),
                    side + 'foot': emptied(ellipsoid(
                        (0.0, 0.012 - ANKLE_H, (BALL - HEEL) / 2.0),
                        (0.034, 0.01, (BALL + HEEL) / 2.0), c, rows=6)),
                    side + 'toes': ellipsoid((0.0, 0.0, 0.03), (0.032, 0.008, 0.03), c, rows=6)})
    return out


def emptied(mesh):
    """A mesh with no corners: a segment kept for its frame, not drawn."""
    c, t, u, m = mesh
    return c[:0], t[:0], u[:0], m[:0]
