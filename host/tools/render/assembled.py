"""The robot's bought drives as a CAD assembly: each unit a solid at its joint, laid as one STEP.

    COAXIAL_ROBOT=<build> python -X utf8 tools/render/assembled.py [OUT.step] [OUT.png]   # motors/assembly/ beside the tree

What a mount is drawn against, for a CAD program to open: every drive of the build whose motor's model is a whole
unit (`coaxial.graphics.bells.whole`: the maker's own model beside the tree, or one rebuilt from its sibling's,
`tools/render/stepped.py`) stands where the robot's mechanism draws it (`mechanism.parts`: its segment, its place
there, its axis), the robot at rest in its pelvis's frame (`weighed.frames`), millimetres. A unit is the solid its
model's outline turns (`turned`): what stands outside every corner of the model at each height - its true width
and length, its bores and its screws' holes not drawn. A drive with no unit's model is left out and told. The
file is the build's, never the tree's: it holds its maker's shapes.
"""
import functools
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import primitives  # noqa: E402

#: How fine a model's outline is told along its axis, mm.
STEP = 0.25
#: The picture's side, px, and the room round the units in it as a share of their longest side.
PICTURE_PX, HALF_SHARE = 1100, 0.55


@functools.lru_cache(maxsize=None)
def turned(path):
    """[(z, r)] mm: the outline the model at `path` turns - at each STEP up its axis the widest any of its
    triangles reaches there -, from its foot to its face, closed on its axis."""
    import numpy as np
    from coaxial.graphics import wavefront
    corners, groups, _at = wavefront.read(path)
    at = 1e3 * corners[np.vstack([t for _names, t in groups])]
    wide = np.hypot(at[..., 0], at[..., 1]).max(axis=1)
    low, high = at[..., 2].min(axis=1), at[..., 2].max(axis=1)
    levels = np.arange(0.0, float(high.max()) + STEP, STEP)
    reach = np.zeros(len(levels) - 1)
    first = np.clip((low / STEP).astype(int), 0, len(reach) - 1)
    last = np.clip(np.ceil(high / STEP).astype(int), 1, len(reach))
    for a, b, r in zip(first, last, wide):
        reach[a:max(b, a + 1)] = np.maximum(reach[a:max(b, a + 1)], r)
    out = [(0.0, 0.0)]
    for k, r in enumerate(reach):
        out += [(float(levels[k]), float(r)), (float(levels[k + 1]), float(r))]
    return out + [(float(levels[-1]), 0.0)]


@functools.lru_cache(maxsize=None)
def unit(kind, tall):
    """A motor of `kind`'s whole unit as a CadQuery solid, mm: its model's outline turned about z, its foot at
    z = 0; None where no whole unit's model is found for it."""
    import cadquery as cq
    from coaxial.graphics import bells
    if not bells.whole(kind):
        return None
    points = [(r, z) for z, r in turned(bells.model(kind, tall))]
    keep = [points[0]] + [p for p, q in zip(points[1:], points) if p != q]
    return cq.Workplane('XZ').polyline(keep).close().revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0))


def placed():
    """[(joint, its motor's kind, the unit's length m, its foot's place (3,) and the way it faces (3,) mm, the
    pelvis's frame at rest)]: every driven joint as the mechanism draws its motor."""
    import numpy as np
    from coaxial.graphics import drums
    from machine.body import drives
    from tools.render import weighed
    frames, out = weighed.frames(), []
    for name, parent, offset, _mesh in drums.drums():
        joint = name[len('drive_'):]
        axis = np.asarray(drums.AXES[joint][0], float)
        (_m, _r0, a0, l0), (_g, _r1, a1, l1) = (p for p in drives.along(joint) if p[0] != 'board')
        long, middle = l0 + l1, 0.5 * (a0 - 0.5 * l0 + a1 + 0.5 * l1)
        turn, at = frames[parent]
        way = turn @ axis * float(np.sign(axis.sum()))
        foot = at + turn @ (np.asarray(offset, float) + axis * middle) - 0.5 * long * way
        out.append((joint, drives.of(joint)[0], long, 1e3 * foot, way))
    return out


def assembly():
    """(The build's units as a CadQuery assembly, the joints left out for want of a unit's model)."""
    import cadquery as cq
    import numpy as np
    out, missed = cq.Assembly(name='drives'), []
    for joint, kind, long, foot, way in placed():
        part: Any = unit(kind, round(long, 4))
        if part is None:
            missed.append(joint)
            continue
        across = np.cross(way, (0.0, 0.0, 1.0) if abs(way[2]) < primitives.ALONG else (1.0, 0.0, 0.0))
        plane = cq.Plane(origin=tuple(foot), xDir=tuple(across / np.linalg.norm(across)), normal=tuple(way))
        out.add(part, name='%s %s' % (joint, kind), loc=cq.Location(plane))
    return out, missed


def _pictured(got, path):
    """The units as they stand, seen from the front left, drawn at `path`."""
    import numpy as np
    from tools.render import elbow_mount as em, mounting
    whole: Any = got.toCompound()
    corners, triangles = whole.tessellate(0.5)
    points = 1e-3 * np.array([(v.x, v.y, v.z) for v in corners])
    low, high = points.min(axis=0), points.max(axis=0)
    mounting.draw([(t, em.FRAME) for t in points[np.array(triangles)]], yaw=30.0, pitch=12.0, px=PICTURE_PX,
                  half=HALF_SHARE * float((high - low).max()), centre=tuple(0.5 * (low + high))).save(path)


def _told(kind, joints):
    """The line of a drive's `kind`: its joints, its unit's size, or that it has none and is left out."""
    from coaxial.graphics import bells
    if not bells.whole(kind):
        return '  %-7s %2d: %s%s' % (kind, len(joints), 'no unit\'s model', ' - left out')
    return '  %-7s %2d: %s%s' % (kind, len(joints), 'its unit %.1f mm wide, %.1f long' % (
        2.0 * max(r for _z, r in turned(bells.model(kind, 1.0))), max(z for z, _r in turned(bells.model(kind, 1.0)))), '')


def main(argv=None):
    from coaxial.graphics import bells, wavefront
    from machine.body import mechatronics
    args = sys.argv[1:] if argv is None else argv
    paths, pictures = ([a for a in args if a.lower().endswith(end)] for end in ('.step', '.png'))
    beside = [os.path.join(root, 'motors') for root in wavefront.roots(None, bells.BESIDE)]
    folder = os.path.join(next((f for f in beside if os.path.isdir(f)), beside[0]), 'assembly')
    path = paths[0] if paths else os.path.join(folder, mechatronics.ROBOT + '.step')
    got, missed = assembly()
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    got.export(path)
    rows = placed()
    print('%d units of %d drives laid in %s' % (len(rows) - len(missed), len(rows), path))
    for kind in sorted({k for _j, k, *_ in rows}):
        print(_told(kind, [j for j, k, *_ in rows if k == kind]))
    for picture in pictures[:1]:
        _pictured(got, picture)
        print(picture)
    return 0


if __name__ == '__main__':
    sys.exit(main())
