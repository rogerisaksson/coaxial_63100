"""A ribbed piece as the solid it prints: its plan drawn up its bed, rounded, chamfered, bored.

    python -X utf8 tools/render/ribbed_solid.py [OUT.png [OUT.step]]   # two trial pieces sized, drawn, read, told
    part, missed = ribbed_solid.solid(got)       # a CadQuery solid, mm, its print's way up z; what the kernel refused

What `ribbed.sized` asks of a case made the piece a printer lays (CadQuery on its OCCT kernel,
`host/requirements.txt`: imported where called). One plan - the room's sides a closed wall of the build's own
depth, a side's column solid where it asks half of itself or more, the columns kept through their whole height,
a round boss about every fastener, the ribs (`ribbed.ribs`) - has every corner rounded a wall and a half: the
nozzle turns through an arc where a corner would stop it. Drawn up the room's height, its top's edges are
chamfered a line - an edge lying down takes a chamfer, a fillet there would hang -, what else is kept is laid on
as its voxels stack, and all of it is kept within the room. Then the fasteners (`ribbed.bossed`) are bored along
the print's way: a tie rod's clearance bore through the piece, an insert's pocket down from its top, the insert's
length and a line deep. `faces` gives the solid's triangles in the bed's frame for `solids.printable` and the
sketches' renderer; `plated` tells whether the piece goes on the printer's plate (`prints`) - one that does not,
or that prints better apart, is to be split where a flat face lets tie rods and inserts join it again.
"""
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_topo as kt  # noqa: E402
from tools.render import lattice, ribbed, topo  # noqa: E402
from tools.render.ribbed import LINE, SOLID  # noqa: E402


def _laid(mask, h):
    """A CadQuery sketch of a plan's cells `mask` [across, deep], h mm a side: each row's runs a rectangle, fused."""
    import cadquery as cq
    import numpy as np
    sketch = cq.Sketch()
    for j in range(mask.shape[1]):
        turns = np.flatnonzero(np.diff(np.r_[False, mask[:, j], False]))
        for a0, a1 in zip(turns[::2], turns[1::2]):
            sketch = sketch.reset().push([(0.5 * (a0 + a1) * h, (j + 0.5) * h)]).rect((a1 - a0) * h, h)
    return sketch.reset().clean()


def _stacked(grid, h):
    """A CadQuery solid of the voxels `grid` [across, up, deep]: its layers that are alike one prism each, None
    where it has none."""
    import cadquery as cq
    import numpy as np
    out, k = None, 0
    while k < grid.shape[1]:
        j = k + 1
        while j < grid.shape[1] and np.array_equal(grid[:, j, :], grid[:, k, :]):
            j += 1
        if grid[:, k, :].any():
            block = cq.Workplane('XY').workplane(offset=k * h).placeSketch(_laid(grid[:, k, :], h)).extrude((j - k) * h)
            out = block if out is None else out.union(block)
        k = j
    return out


def solid(got):
    """(A sized case as a CadQuery solid, mm, its print's way up z - x across, y deep -, what the kernel refused to
    round or to chamfer): its plan drawn up the room's height, rounded, chamfered, the rest of what is kept laid
    on, all within the room, its fasteners bored."""
    import cadquery as cq
    import numpy as np
    h, room, kept, joined = got['h'], got['room'], got['kept'], got.get('joined', [])
    a, d = np.meshgrid((np.arange(room.shape[0]) + 0.5) * h, (np.arange(room.shape[2]) + 0.5) * h, indexing='ij')
    round_ = np.zeros(a.shape, bool)                     # the bosses' columns: drawn round, not as their voxels
    for _kind, size, across, deep in joined:
        round_ |= np.hypot(a - across, d - deep) <= ribbed.boss(size)[0]
    through = (kept.all(axis=1) & room.all(axis=1) & ~round_) | (got['skin'] >= SOLID)
    plan = _laid(room.any(axis=1), h).reset().wires().offset(-lattice.wall(), mode='s')
    if through.any():
        plan = plan.reset().face(_laid(through, h))
    for _kind, size, across, deep in joined:
        plan = plan.reset().push([(across, deep)]).circle(ribbed.boss(size)[0])
    for way, p, q, thick in ribbed.ribs(got):
        plan = plan.reset().push([(0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1]))]).rect(math.dist(p, q), thick, angle=way)
    plan, missed = plan.reset().clean(), []
    try:
        plan = plan.reset().vertices().fillet(1.5 * lattice.wall())
    except Exception as fault:                           # the kernel rounds every corner or none: told, not hidden
        missed.append('corners not rounded: %s' % type(fault).__name__)
    part = cq.Workplane('XY').placeSketch(plan).extrude(room.shape[1] * h)
    try:
        part = part.faces('>Z').edges().chamfer(LINE)
    except Exception as fault:
        missed.append('top not chamfered: %s' % type(fault).__name__)
    rest = _stacked(kept & ~through[:, None, :] & ~round_[:, None, :], h)
    if rest is not None:
        part = part.union(rest)
    tall = room.shape[1] * h
    for kind, size, across, deep in joined:           # bored along the print's way
        _r, clear, bore, length = ribbed.boss(size)
        low, width = (0.0, clear) if kind == 'rod' else (tall - length - LINE, bore)
        part = part.cut(cq.Workplane('XY').workplane(offset=low).center(across, deep).circle(0.5 * width)
                        .extrude(tall - low))
    within = _stacked(room, h)
    assert within is not None, 'a case with no room'
    return part.intersect(within), missed


def faces(part, fine=0.05):
    """(n, 3, 3) mm in the bed's frame (across, up, deep): a CadQuery solid's faces, within `fine` mm of them."""
    import numpy as np
    shape: Any = part.val()
    corners, triangles = shape.tessellate(fine)
    points = np.array([(v.x, v.z, v.y) for v in corners])
    return points[np.array(triangles)][:, ::-1]


def plated(got):
    """((across, deep, tall) mm the piece takes on its bed, whether the printer's plate holds it): `prints`' plate."""
    import numpy as np
    from tools.render import prints
    cells = np.argwhere(got['room'])
    took = tuple(float(v) * got['h'] for v in (cells.max(axis=0) - cells.min(axis=0) + 1)[[0, 2, 1]])
    return took, bool(max(took[:2]) <= 1e3 * prints.PLATE_M and took[2] <= 1e3 * prints.TALL_M)


def main(argv=None):
    """The two trial pieces sized, drawn and told: known(form: the plate's rods and its insert, mm, the pictures' side, px,
    and their half width, mm to m)."""
    import cadquery as cq
    from tools.render import elbow_mount as em, mounting, solids
    paths = (sys.argv[1:] if argv is None else argv)[:2]
    rods = [('rod', 'M4', x, z) for x in (10.0, 86.0) for z in (8.0, 40.0)]
    code = 0
    for case in (topo.trial(), ribbed.bossed(ribbed.plate(), rods + [('insert', 'M4', 48.0, 24.0)])):
        got, again = ribbed.fitted(case, ribbed.sized(case), log=print)
        part, missed = solid(got)
        tris, shape = faces(part), part.val()
        audit, took = solids.printable(tris), plated(got)
        print('\n'.join(['%s:' % case['name']] + ribbed.told(got)))
        print('  as drawn: %d ribs, %d fasteners, %.1f g, margin x%.2f, %.2f cm2 hung, %.0f x %.0f x %.0f mm %s the plate; %s'
              % (len(ribbed.ribs(got)), len(got['joined']), float(getattr(shape, 'Volume')()) * 1e-9 * kt.DENSITY * 1e3,
                 again['margin'], audit['over_cm2'], *took[0], 'on' if took[1] else 'PAST',
                 '; '.join(missed) or 'every corner rounded, its top chamfered'))
        code |= int(again['margin'] < 1.0)
        for k, path in enumerate(paths):
            name = '%s-%s%s' % (os.path.splitext(path)[0], case['name'], os.path.splitext(path)[1])
            if k:
                cq.exporters.export(part, name)
            else:
                low, high = tris.reshape(-1, 3).min(axis=0), tris.reshape(-1, 3).max(axis=0)
                mounting.draw([(1e-3 * t, em.FRAME) for t in tris], yaw=35.0, pitch=40.0, px=1100,
                              half=0.62e-3 * float((high - low).max()), centre=tuple(0.5e-3 * (low + high))).save(name)
            print('  ' + name)
    return code


if __name__ == '__main__':
    sys.exit(main())
