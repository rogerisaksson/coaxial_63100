"""A frame build's pelvis held: its airs, its prints' overhang, its hose, its frame's loads.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_bought python -X utf8 tools/render/pelvis_held.py --write
    python -X utf8 tools/render/pelvis_held.py --check       # every build's file there is, against BOUNDS

What a redraw of the pelvis is judged by, measured once and written beside the build
(`machine/body/held/<build>.toml`), so no reading is lost between two runs:

- `crossed`: the hips' yaw's hose (`hip_crossed`) - its length, the least radius it bends at through the yaw's
  sweep, its kind's own least;
- `aired`: the least air of that hose and of the yaw's link, through the yaw's sweep (`trunk_room.YAWED`), off the
  chest's lowest sweep over the hip (`lowest`: every pose of the trunk's travel, a column a cell), off each piece
  of the pelvis's frame and off the legs' buses; and of what moves with the trunk off what stands
  (`trunk_aired.aired`);
- `hung`: each of the frame's prints on its bed (`trunk_clamped.printed`): its bed's face, and the area of its
  faces that hang past OVERHANG_DEG off the build's way - none may;
- `borne`: each piece's least margin over the trunk's load cases (`trunk_held.cased`), the case and the voxel it
  is read at; and the stress of the carbon bonded in the frame (`trunk_held.read`: the rings, the sides' webs).

The process books a core and MAIN_GB of the machine's commit in the ledger (`tools.dev.ledger`), waits its turn
among the relays, and holds itself to what it booked (`background.guarded`): the FE is the largest of it, the
rest clouds a part at a time. `faults` names each row past BOUNDS; the suite holds the files written to them.
"""
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

NOTICE = "A frame build's pelvis held to what is asked: written by host/tools/render/pelvis_held.py, not by hand."
#: The most the process may hold, GB: the frame's FE at 3 mm takes 4.5.
MAIN_GB = 10.0
#: The steepest a print's face may hang off its build's way, deg; a face no higher than this off the bed is the
#: bed's own, m.
OVERHANG_DEG, BED_M = 45.0, 0.0002
#: The lowest sweep's cell, m, and its box over the left hip, the pelvis's frame (x0, x1, z0, z1), m; the poses
#: the trunk is swept through for it, across its roll and its pitch; a cloud's points' spacing, m; the yaw's step
#: through its sweep, deg.
CELL_M, OVER, POSES, STEP_M, YAW_DEG = 0.002, (0.0, 0.22, -0.16, 0.08), (9, 18), 0.0015, 2.5
#: What a row must keep: the least air, mm; the most that may hang, cm2; the least margin.
BOUNDS = {'air_mm': 2.0, 'hanging_cm2': 0.0, 'margin': 1.0}


def path(robot=None):
    """Where the build's pelvis's readings are written."""
    from machine.body import mechatronics
    return os.path.join(mechatronics.HERE, 'body', 'held', (robot or mechatronics.ROBOT) + '.toml')


def outputs():
    """[path]: each build's file there is."""
    from machine.body import mechatronics
    return [path(robot) for robot in mechatronics.robots() if os.path.exists(path(robot))]


def crossed() -> dict[str, float]:
    """{'long_mm', 'least_bend_mm', 'own_bend_mm'}: the yaw's hose's length, the least radius it bends at through
    its travel, and its kind's own least."""
    from machine.body import mechatronics
    from tools.render import hip_clamped as hc, hung
    span = hc.hoses()['yaw'][0]
    own = float(mechatronics.materials()['hoses'][span['kind']][4])
    return {'long_mm': round(1e3 * hung.long(span), 1), 'least_bend_mm': round(1e3 * hung.least(span), 1),
            'own_bend_mm': round(1e3 * own, 1)}


def lowest() -> Any:
    """[x, z] m: the lowest the chest and what moves with it come over each cell of OVER through the trunk's
    travel (POSES), the pelvis's frame; infinite where nothing comes."""
    import numpy as np
    from tools.render import knee_mount as km, trunk_clamped as tc, trunk_laid as tl
    x0, x1, z0, z1 = OVER
    low = np.full((int(round((x1 - x0) / CELL_M)), int(round((z1 - z0) / CELL_M))), math.inf)
    j = np.asarray(tl.joint()[0], float)
    (r0, r1), (p0, p1) = tl.travel()
    for r in np.linspace(r0, r1, POSES[0]):
        for p in np.linspace(p0, p1, POSES[1]):
            for (_link, name), tris in tc.moved(float(r), float(p)).items():
                if name == 'pitch pin' or not tris:
                    continue
                pts = km.points(tris, STEP_M) + j
                for side in (1.0, -1.0):                 # the right side's sweep is the left's mirrored
                    q = pts * (side, 1.0, 1.0)
                    q = q[(q[:, 0] >= x0) & (q[:, 0] < x1) & (q[:, 2] >= z0) & (q[:, 2] < z1)]
                    np.minimum.at(low, (((q[:, 0] - x0) / CELL_M).astype(int), ((q[:, 2] - z0) / CELL_M).astype(int)),
                                  q[:, 1])
    return low


def aired() -> dict[str, float]:
    """{'<what moves> / <what it passes>': least air mm}: the yaw's hose and the yaw's link through the yaw's
    sweep off the chest's lowest sweep (a cell's neighbours a hose's width round taken with it), off each piece
    of the pelvis's frame and the legs' buses; the trunk's own least off what stands (`trunk_aired.aired`)."""
    import numpy as np
    from tools.render import hip_clamped as hc, hung, knee_mount as km, tees, trunk_clamped as tc, trunk_laid as tl
    from tools.render import trunk_aired, trunk_room as tm
    j, hip = (np.asarray(v, float) for v in tl.joint())
    low, reach = lowest(), int(math.ceil(tees.HOSE_R / CELL_M))

    def under(points):                                   # the least air of points (the pelvis's frame) under the chest
        i, k = (((points[:, n] - OVER[m]) / CELL_M).astype(int) for n, m in ((0, 0), (2, 2)))
        ok = (i >= reach) & (i < low.shape[0] - reach) & (k >= reach) & (k < low.shape[1] - reach)
        roof = np.min([low[i[ok] + a, k[ok] + b] for a in range(-reach, reach + 1) for b in range(-reach, reach + 1)], axis=0)
        return float((roof - points[ok, 1]).min()) if ok.any() else math.inf
    stood = {name: km.tree(km.points(tris, 0.001) + j - hip) for name, tris in tc.links()['pelvis'].items()
             if tris and name not in trunk_aired.MATED and 'right' not in name}
    span, lay = hc.hoses()['yaw']
    link = {name: km.points(tris, STEP_M) for name, tris in hc.links()['yaw'].items() if tris}
    out: dict[str, float] = {}

    def least(key, air):
        out[key] = min(out.get(key, math.inf), air)
    for w in np.arange(tm.YAWED[0], tm.YAWED[1] + 0.1, YAW_DEG):
        line = hung.path(span, -float(w)) @ np.asarray(lay).T
        turn = hc.turn(float(w), 0.0, 0.0)[0]
        turned = np.concatenate(list(link.values())) @ turn.T
        least('yaw hose / chest', under(line + hip) - tees.HOSE_R)
        least('yaw link / chest', under(turned + hip))
        for name, tree in stood.items():
            least('yaw hose / ' + name, float(tree.query(line)[0].min()) - tees.HOSE_R)
            least('yaw link / ' + name, float(tree.query(turned)[0].min()))
    bowed = min(row[0] for row in trunk_aired.aired().values())
    out['trunk / pelvis and hips'] = float(bowed[0])
    return {key: round(1e3 * air, 1) for key, air in sorted(out.items())}


def hung() -> dict[str, tuple[float, float]]:
    """{print: (its bed's face cm2, the area of its faces hanging past OVERHANG_DEG cm2)}: each of the pelvis's
    frame's prints grown its own way off its bed."""
    import numpy as np
    from tools.render import trunk_clamped as tc
    prints, pelvis, out = tc.printed()[0], tc.links()['pelvis'], {}
    for name, (_link, way) in sorted(prints.items()):
        if not name.startswith('frame '):
            continue
        t = np.array([tri for tri, _c in pelvis[name]], float)
        normal = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        area = 0.5 * np.linalg.norm(normal, axis=1)
        faces = area > 0.0
        t, normal, area = t[faces], normal[faces] / (2.0 * area[faces, None]), area[faces]
        up, lean = t.mean(axis=1) @ np.asarray(way, float), normal @ np.asarray(way, float)
        off = up > up.min() + BED_M
        hanging = off & (lean < -math.cos(math.radians(OVERHANG_DEG)) - 1e-6)
        out[name] = (round(1e4 * float(area[~off & (lean < 0.0)].sum()), 1), round(1e4 * float(area[hanging].sum()), 2))
    return out


def borne() -> dict[str, tuple[float, int, tuple[float, float, float]]]:
    """{piece: (its least margin over the frame's load cases, that case, the voxel it is read at mm)}
    (`trunk_held.cased`: along its print or up its layers, whichever is less)."""
    from tools.render import trunk_held
    out: dict[str, Any] = {}
    for n, row in enumerate(trunk_held.cased()):
        for piece, (along, at, across, over) in row.items():
            margin, where = min((along, at), (across, over))
            if piece not in out or margin < out[piece][0]:
                out[piece] = (margin, n, where)
    return out


def text() -> str:
    """The file's text: every reading of the build's pelvis."""
    lines = ['# ' + NOTICE,
             "# The hips' yaw's hose; the least airs, mm, through the yaw's sweep and the trunk's travel; each frame",
             "# print's bed face and what of it hangs past %.0f degrees off its build's way, cm2; each piece's least" % OVERHANG_DEG,
             "# margin over the trunk's load cases, the case and the voxel it is read at, mm in the pelvis's frame; the",
             "# stress of the carbon bonded in the frame, MPa.",
             '', '[crossing]'] + ['%s = %.1f' % row for row in crossed().items()]
    lines += ['', '[airs]'] + ['"%s" = %.1f' % row for row in aired().items()]
    for name, (bed, hanging) in hung().items():
        lines += ['', '[prints."%s"]' % name, 'bed_cm2 = %.1f' % bed, 'hanging_cm2 = %.2f' % hanging]
    for piece, (margin, case, at) in sorted(borne().items()):
        lines += ['', '[borne."%s"]' % piece, 'margin = %.2f' % margin, 'case = %d' % case,
                  'at_mm = [%s]' % ', '.join('%.1f' % q for q in at)]
    from tools.render import trunk_held
    for name, row in sorted(trunk_held.read().items()):  # the carbon bonded in the frame: the rings, the webs
        if isinstance(row, tuple):
            lines += ['', '[carbon."%s"]' % name, 'p99_mpa = %.1f' % row[0], 'most_mpa = %.1f' % row[1],
                      'allowed_mpa = %.1f' % row[2]]
    return '\n'.join(lines) + '\n'


def faults(rows: dict[str, Any]) -> list[str]:
    """What of a file's `rows` (as `tomllib` reads them) is past BOUNDS, each named."""
    cross = rows['crossing']
    out = ['the hose bends at %.1f mm, under its %.1f' % (cross['least_bend_mm'], cross['own_bend_mm'])
           ] if cross['least_bend_mm'] < cross['own_bend_mm'] else []
    out += ['%s: %.1f mm of air' % row for row in rows['airs'].items() if row[1] < BOUNDS['air_mm']]
    out += ['%s hangs %.2f cm2' % (name, row['hanging_cm2']) for name, row in rows['prints'].items()
            if row['hanging_cm2'] > BOUNDS['hanging_cm2']]
    out += ['%s carries %.2f of its load in case %d at %s' % (name, row['margin'], row['case'], row['at_mm'])
            for name, row in rows['borne'].items() if row['margin'] < BOUNDS['margin']]
    out += ["the %s's carbon at %.1f MPa, over its %.1f" % (name, row['most_mpa'], row['allowed_mpa'])
            for name, row in rows['carbon'].items() if row['most_mpa'] > row['allowed_mpa']]
    return out


def main(argv=None):
    """Write the build's file, or check every build's there is; 1 where a row is past BOUNDS."""
    import tomllib
    from tools.cores import written
    from tools.dev import background, ledger
    argv = sys.argv[1:] if argv is None else argv
    if '--write' in argv:
        with ledger.reserved(1, MAIN_GB, 'pelvis-held', say=print):     # its turn and its commit, the machine's
            background.guarded(MAIN_GB)
            page = text()
        os.makedirs(os.path.dirname(path()), exist_ok=True)
        written(path(), page)
        print('%s: %d lines' % (path(), page.count('\n')))
    elif '--check' not in argv:
        sys.exit(__doc__)
    found = 0
    for name in outputs():
        with open(name, 'rb') as f:
            wrong = faults(tomllib.load(f))
        found += len(wrong)
        print('%s: %s' % (os.path.basename(name), '; '.join(wrong) or 'held'))
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())
