#!/usr/bin/env python3
"""The build's printed frame weighed on its links: each piece's mass, centre and inertia there.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/weighed.py --write
                                                     # machine/body/prints/<build>.toml
    page = weighed.text()                            # what the file holds, laid anew
    rows = weighed.laid()                            # {piece: {'on', 'sides', 'kg', 'at', 'inertia', 'bonded'}}

A printed piece (`prints.PIECES`, `prints.trunk`, `upper_printed.rows`) is a drawing in its sketch's frame. `stood` lays it
where the whole stands it (`robot_built.whole`: the leg's and the hip's in the thigh's frame at the knee, the arm's in
the upper arm's at the elbow, the neck's and the pectoral's in the torso's, the trunk's at its joint in the pelvis's)
and turns it into the frame of the link it rides (`figure.SEGMENTS`; a stage's frame its segment's, the robot at
rest): what stays of a joint on the link above it, what turns on the one below - the hip's yaw's and roll's each on
its stage, the shoulder's gimbal on its roll's -, the pectoral's drive on the torso, the trunk's cranks on its chest
with their drives. `weighed` fills it as `solids` fills a piece on its bed (`solids.cells`) and
reads the solid: its mass in the print's material (`knee_topo.DENSITY`) as drawn - all solid, no shaper's cut -, a
face's cell counted half as `solids.told` counts it, its centre and its inertia about it, a cell a cube. The foot's
two halves are one piece, drawn whole; the shoulders' boards' two cups are laid where the neck's sketch lays them,
both. A piece a side is the left's (sides 2: the right's its mirror). `bonded` tells the pieces that sit on or in
carbon - a limb's tube, the foot's plate -, where the build bonds them (its `[frame]`): the bones are tubes, never
prints. `machine.body.build` lays the file into the robot's segments, `tools/sim/bom.py` counts it among what the
robot takes; a test holds its text to this tool's.
"""
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

NOTICE = "The build's printed frame weighed on its links: written by host/tools/render/weighed.py, not by hand."
#: The link each of the leg's sketches' pieces rides (`prints.PIECES`): the yaw drive's stator's on the pelvis, the
#: knee's still side on the thigh, its turning side, the calf's drives' levers and their rods on the shank.
LEG = {'pelvis': 'pelvis', 'yaw': 'left_hip_yaw', 'roll': 'left_hip_roll', 'thigh': 'left_thigh',
       'still': 'left_thigh', 'turning': 'left_shank', 'shank': 'left_shank', 'rods': 'left_shank'}
#: The foot's halves: the piece `prints` lays a half of, the part both are drawn as, the link they ride.
FOOT = ('foot half', 'foot', 'left_foot')
#: The upper body's pieces (`upper_printed.PIECES`): (the frame its sketch draws it in, the link it rides).
UPPER = {
    'elbow stator band': ('elbow', 'left_upper_arm'), 'elbow stator saddle': ('elbow', 'left_upper_arm'),
    'elbow cover': ('elbow', 'left_upper_arm'), 'elbow lid': ('elbow', 'left_upper_arm'),
    'elbow foot': ('elbow', 'left_upper_arm'), 'elbow shim': ('elbow', 'left_upper_arm'), 'elbow rotor clamp': ('elbow', 'left_forearm'),
    'forearm shim': ('elbow', 'left_forearm'), 'arm head': ('shoulder', 'left_upper_arm'), 'arm shim': ('shoulder', 'left_upper_arm'),
    'forearm head': ('elbow', 'left_forearm'), 'crossbar foot': ('shoulder', 'left_shoulder_roll'),
    'shoulder block': ('shoulder', 'torso'), 'clevis socket': ('shoulder', 'torso'),
    'gimbal bridge': ('shoulder', 'left_shoulder_roll'), 'shoulder housing': ('shoulder', 'left_upper_arm'),
    'arm saddle': ('shoulder', 'left_upper_arm'), 'shoulder guard': ('shoulder', 'left_upper_arm'),
    'shoulder lid': ('shoulder', 'left_upper_arm'), 'chest plate': ('torso', 'torso'), 'pectoral cover': ('pectoral', 'torso'),
    'pectoral crank': ('torso', 'torso'), 'torso block': ('torso', 'torso'), 'neck band': ('torso', 'torso'),
    'spine foot': ('torso', 'torso'), 'spine shim': ('torso', 'torso'), 'bay puck': ('torso', 'torso'), 'bay clamp': ('torso', 'torso'),
    'bay guard': ('torso', 'torso'), 'bay lid': ('torso', 'torso'), 'shoulder bay guard': ('bay', 'torso'),
    'shoulder bay lid': ('bay', 'torso'), 'chest bay guard': ('bay', 'torso'), 'chest bay lid': ('bay', 'torso'),
    'neck cheek': ('torso', 'neck'), 'neck crown': ('torso', 'neck'),
    'neck shoe': ('torso', 'neck')}
#: The trunk's links' (`trunk_clamped.PRINTS`) links of the figure: its cranks on the chest's drives.
TRUNK = {'pelvis': 'pelvis', 'chest': 'torso', 'left crank': 'torso'}
#: A piece's corners off the whole's drawing at the most, m: past it the piece is not where the whole stands it.
OFF_M = 1e-9
#: The memory a worker drawing pieces as CAD solids takes at the most, bytes: the pool is no wider than it leaves.
WORKER_B = 2.0e9
#: The most the weighing process itself holds, bytes: the whole stood in place, 1.88 GB at its peak measured.
MAIN_B = 4.0e9
#: The bytes of a GiB.
GIB = 2 ** 30
#: The carbon a print is bonded to, by its part's name in a sketch: the limbs' bones - tubes, and their ends as
#: the joints' sketches draw them again -, the foot's plate. The spine's tube is not told to be bonded on; a pin
#: turning in its bushings, a yoke cut from a sheet are carbon as well, and no bond.
BONES = ('thigh tube', 'shank tube', 'fork flange', 'upper arm tube', 'forearm tube', 'elbow', 'shoulder arm seat',
         'plate')
#: How far apart a bone's faces are marked, m: a piece with a corner within the bond's line (`knee_loads.BOND`)
#: and this of a mark sits on the bone.
STEP_M = 0.001


def path(robot=None):
    """Where the build's printed frame is written."""
    from machine.body import mechatronics
    return os.path.join(mechatronics.HERE, 'body', 'prints', (robot or mechatronics.ROBOT) + '.toml')


def frames():
    """{link: (its turn 3x3, its place)} in the pelvis's frame, the robot at rest: each segment's
    (`figure.SEGMENTS`: its offset in its parent's, its rest turn about z), a stage's its segment's."""
    import numpy as np
    from machine.body.figure import SEGMENTS
    out = {}
    for name, parent, joints, offset, rest, *_ in SEGMENTS:
        turn, at = out[parent] if parent else (np.eye(3), np.zeros(3))
        c, s = math.cos(math.radians(rest)), math.sin(math.radians(rest))
        out[name] = (turn @ np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]), at + turn @ np.asarray(offset, float))
        out.update({stage: out[name] for stage, _axis, _sign in joints[:-1]})
    return out


def _put(tris, at, segment, pivot):
    """(n, 3, 3): a sketch's `tris` in a segment's frame laid in the pelvis's (`frames`), as `robot_built._put`."""
    import numpy as np
    return np.array([tri for tri, _c in tris]) @ at[segment][0].T + at[pivot][1]


def _leg(at):
    """`stood`'s rows of the leg's pieces, the hip's frame the knee's, THIGH up it."""
    from machine.body.figure import THIGH
    from tools.render import leaves, prints
    out = []
    for name, sketch, parts, _way, _count in prints.PIECES:
        tris, rides = prints.piece(name)[0], LEG[sketch]
        if name == FOOT[0]:
            tris, rides = [(t, c) for t, c in prints.drawn_parts()[sketch][FOOT[1]] if tuple(c) in prints.PRINTED], FOOT[2]
        elif sketch in ('pelvis', 'yaw', 'roll', 'thigh'):
            tris = [(t + (0.0, THIGH, 0.0), c) for t, c in tris]
        elif sketch == 'rods':                             # a rod's own frame (`prints.drawn_parts`), undone
            spot, axes, _span = leaves.frame(parts[0].split(' ', 1)[1])
            tris = [(t @ axes + spot, c) for t, c in tris]
        out.append((FOOT[1] if name == FOOT[0] else name, rides, 2, _put(tris, at, 'left_thigh', 'left_shank')))
    return out


def _trunk(at):
    """`stood`'s rows of the trunk's pieces, its cranks' on their drives where their rods hold them (`tc.posed`)."""
    import numpy as np
    from machine.errors import MachineError
    from tools.render import clamped as cl, hip_frame as hf, prints, trunk_clamped as tc, trunk_laid as tl
    out, (joint, held) = [], (np.asarray(tl.joint()[0], float), tl.cranked(0.0, 0.0))
    if held is None:
        raise MachineError('the trunk upright: a rod does not reach its crank')
    for name, _sketch, parts, _way, count in prints.trunk():
        tris, link = prints.piece(name)[0], tc.printed()[0][parts[0]][0]
        if 'crank' in link:
            tris = hf.put(cl.tilted(tris, held[0][0] - math.radians(tl.CRANK[1]), tl.HUB[1:]), tl.turn(0.0, 0.0)[1])
        out.append((name, TRUNK[link], count, _put([(t + joint, c) for t, c in tris], at, 'pelvis', 'pelvis')))
    return out


def _upper(at):
    """`stood`'s rows of the upper body's pieces, each laid as its sketch's frame stands (UPPER): the elbow's on the page
    (`arm_worn.arm`), the shoulder's turned about the arm's line, the bay's both sides' cups as the neck's sketch lays
    them, the torso's, the pectoral's drive's at its axis."""
    from tools.render import arm_worn as aw, neck_mount as nm, prints, shoulder_rolled as sr, upper_printed
    turn, shift, _bend = aw.placing()
    shoulder, (cx, cy), out = aw.laid(False, ())[1], sr.pectoral()['xy'], []
    for name, _way, count in upper_printed.PIECES:
        tris, (frame, rides) = prints.piece('upper ' + name)[0], UPPER[name]
        if frame == 'elbow':
            laid_ = _put([((t + shift) @ turn, c) for t, c in tris], at, 'left_upper_arm', 'left_forearm')
        elif frame == 'shoulder':
            laid_ = _put([(t * (-1.0, 1.0, -1.0) + shoulder, c) for t, c in tris], at, 'left_upper_arm', 'left_forearm')
        elif frame == 'bay':
            cups = [(t, c) for t, c in nm.still()[name] if tuple(c) in prints.PRINTED]
            laid_, count = _put(cups, at, 'torso', 'torso'), 1
        else:
            off_ = (cx, cy, 0.0) if frame == 'pectoral' else 0.0
            laid_ = _put([(t + off_, c) for t, c in tris], at, 'torso', 'torso')
        out.append(('upper ' + name, rides, count, laid_))
    return out


def stood() -> list[Any]:
    """[(piece, the link it rides, its sides, (n, 3, 3) its triangles in the pelvis's frame)]: every printed piece
    where the whole stands it, the robot at rest."""
    at = frames()
    return _leg(at) + _trunk(at) + _upper(at)


def whole():
    """(n, 3): every corner the whole draws of the left leg, the left arm, the left pectoral, the chest's plate, the
    neck and the trunk, the pelvis's frame at rest - as `robot_built.whole` composes them, untrimmed."""
    import numpy as np
    from tools.render import arm_worn as aw, chest_plate as cp, leg_clamped as lc, leg_shaped as ls, neck_mount as nm
    from tools.render import shoulder_rolled as sr, trunk_clamped as tc, trunk_laid as tl
    at, joint = frames(), np.asarray(tl.joint()[0], float)

    def put(tris, segment, pivot):
        return np.concatenate([tri for tri, _c in tris]) @ at[segment][0].T + at[pivot][1]
    return np.concatenate([
        put(ls.posed(lc.stated(), 0.0), 'left_thigh', 'left_shank'),
        put([t for part in aw.arm().values() for t in part], 'left_upper_arm', 'left_forearm'),
        put(sr.chest(0.0, False)['pectoral'] + cp.whole(), 'torso', 'torso'),
        put([t for part in nm.posed(low=tc.seat()).values() for t in part], 'torso', 'torso'),
        put([(t + joint, c) for part in tc.posed().values() for t, c in part], 'pelvis', 'pelvis')])


def off(rows=None):
    """{piece: how far its corners lie off the whole's drawing at the most, m}: nothing where it stands as drawn."""
    from scipy.spatial import KDTree
    tree = KDTree(whole())
    return {name: float(tree.query(tris.reshape(-1, 3))[0].max()) for name, _on, _sides, tris in rows or stood()}


def bones():
    """(n, 3): marks STEP_M apart over the faces of the carbon the prints are bonded to (BONES: the limbs' bones'
    tubes, the foot's plate), the pelvis's frame at rest, as the whole stands them."""
    import numpy as np
    from machine.body.figure import THIGH
    from tools.render import arm_worn as aw, elbow_mount as em, knee_mount as km, neck_mount as nm, prints
    from tools.render import trunk_clamped as tc, trunk_laid as tl
    at, joint = frames(), np.asarray(tl.joint()[0], float)

    def put(parts, segment, pivot, lift: Any = 0.0):
        tris = [(tri + lift, c) for name, part in parts.items() for tri, c in part
                if (name[-1] if isinstance(name, tuple) else name) in BONES and tuple(c) == em.CARBON]
        return km.points(tris, STEP_M) @ at[segment][0].T + at[pivot][1] if tris else np.zeros((0, 3))
    drawn = prints.drawn_parts()
    return np.concatenate(
        [put(drawn[sketch], 'left_thigh', 'left_shank', (0.0, THIGH, 0.0) if sketch == 'thigh' else 0.0)
         for sketch in ('thigh', 'still', 'turning', 'shank')]
        + [put(aw.arm(), 'left_upper_arm', 'left_forearm'), put(nm.posed(low=tc.seat()), 'torso', 'torso'),
           put(tc.posed(), 'pelvis', 'pelvis', joint)])


def bonded(rows=None):
    """{piece: whether it sits on or in a bone (`bones`), where the build bonds it}: a corner of the piece within
    the bond's line and a step (STEP_M) of a mark on the bone's faces."""
    from scipy.spatial import KDTree
    from tools.render import knee_loads as kl
    tree, near = KDTree(bones()), 1e-3 * kl.BOND + STEP_M
    return {name: bool(tree.query(tris.reshape(-1, 3))[0].min() <= near) for name, _on, _sides, tris in rows or stood()}


def filling(name):
    """(how thick the print `name`'s walls are, m, the share of the room within them its gyroid core fills): its own row's
    (`filled.stated`), all solid where the build prints it so (its `[frame] solid`: a piece that bears) or states no core, else
    the build's."""
    from machine.body import mechatronics
    from tools.render import filled
    frame, own = mechatronics.robot().get('frame', {}), filled.stated().get(name)
    if own is not None:
        return (1e-3 * filled.LINE_MM * own['lines'], float(own['fill']))
    if name in frame.get('solid', ()) or 'infill' not in frame:
        return (0.0, 1.0)
    return (float(frame['wall_m']), float(frame['infill']))


def weighed(tris, walls=(0.0, 1.0)):
    """(kg, centre, (ixx, iyy, izz, ixy, ixz, iyz) about it) of a drawing (n, 3, 3) filled as it is printed, its own frame: each
    cell a cube of the print's material (`materials.toml`: its density), a face's counted half, and a cell deeper under
    every face than its `walls` (`filling`) the share its gyroid core fills."""
    import numpy as np
    from scipy import ndimage
    from machine.body import mechatronics
    from tools.render import knee_topo, solids
    frame, mat = mechatronics.robot().get('frame', {}), mechatronics.materials()
    solid, faces, corner = solids.cells([(tri, None) for tri in tris])
    share = np.where(faces[solid], 0.5, 1.0)
    if walls[1] < 1.0:
        deep: Any = ndimage.distance_transform_edt(solid)
        share = share * np.where((deep[solid] - 1.0) * solids.VOXEL_M > walls[0], walls[1], 1.0)
    where = corner + (np.argwhere(solid) + 0.5) * solids.VOXEL_M
    cell = float(mat.get(frame.get('print', '') + '_kg_m3', knee_topo.DENSITY)) * solids.VOXEL_M ** 3
    centre = share @ where / share.sum()
    d = where - centre
    spread = cell * np.einsum('n,nj,nk->jk', share, d, d)
    full = np.eye(3) * (float(np.trace(spread)) + cell * float(share.sum()) * solids.VOXEL_M ** 2 / 6.0) - spread
    return cell * float(share.sum()), centre, (full[0, 0], full[1, 1], full[2, 2], full[0, 1], full[0, 2], full[1, 2])


def _row(row):
    """A piece of `stood` weighed in the frame of the link it rides, filled as it is printed (`filling`), and a shell round a graded
    lattice the share of all solid the build states it fills (its `[frame] lattice`, evenly through the piece): a worker's
    share."""
    from machine.body import mechatronics
    name, rides, sides, tris = row
    turn, at = frames()[rides]
    frame = mechatronics.robot().get('frame', {})
    share = float(frame.get('lattice', {}).get(name, 1.0))
    kg, centre, inertia = weighed((tris - at) @ turn, filling(name) if share == 1.0 else (0.0, 1.0))
    kg, inertia = share * kg, [share * q for q in inertia]
    return name, {'on': rides, 'sides': int(sides), 'kg': round(kg, 4), 'at': [round(float(q), 4) + 0.0 for q in centre],
                  'inertia': [round(float(q), 8) + 0.0 for q in inertia]}


def laid(jobs=None) -> dict[str, dict[str, Any]]:
    """{piece: {'on': the link it rides, 'sides', 'kg', 'at': its centre m, 'inertia': (ixx, iyy, izz, ixy, ixz,
    iyz) about it kg m^2, that link's frame, 'bonded': whether it sits on carbon}}: the build's printed frame, each
    piece stood where the whole draws it (OFF_M) and weighed, a process a core the batch is left
    (`background.cores`) and no more than the free memory holds at WORKER_B each, unless `jobs` says."""
    from machine.errors import MachineError
    from tools.dev import background
    rows = stood()
    astray = {name: far for name, far in off(rows).items() if far > OFF_M}
    if astray:
        raise MachineError('pieces off the whole as drawn, m: %s' % astray)
    glued = bonded(rows)
    roomy = background.roomy(WORKER_B / GIB)             # a worker draws pieces as CAD solids: WORKER_B each
    at_once = min(len(rows), jobs or max(1, min(background.cores(), roomy)))
    with background.pooled(at_once, 2.0 * WORKER_B / GIB) as pool:          # each its own guard: one deep in a CAD call hears no parent
        out = dict(pool.map(_row, sorted(rows, key=lambda row: -len(row[3]))))
    return {name: dict(row, bonded=glued[name]) for name, row in out.items()}


def text(done=None):
    """The file's text."""
    def told(vector, places):
        return '[%s]' % ', '.join('%.*f' % (places, q) for q in vector)
    rows = laid() if done is None else done
    whole_kg = sum(row['sides'] * row['kg'] for row in rows.values())
    lines = ['# ' + NOTICE,
             '# Each printed piece as the build prints it (its `[frame]`): the link it rides, how many the robot takes (2: the right',
             "# side's the left's mirror), its mass kg, its centre m and its inertia about it (ixx, iyy, izz, ixy, ixz,",
             "# iyz) kg m^2 in that link's frame, the robot at rest, and whether it sits on carbon - a limb's tube, the",
             "# foot's plate -, where the build bonds it. %d pieces, %.3f kg the robot, %d of them bonded." % (
                 sum(row['sides'] for row in rows.values()), whole_kg,
                 sum(row['sides'] for row in rows.values() if row['bonded']))]
    for name, row in sorted(rows.items()):
        lines += ['', '["%s"]' % name, 'on = "%s"' % row['on'], 'sides = %d' % row['sides'], 'kg = %.4f' % row['kg'],
                  'at = ' + told(row['at'], 4), 'inertia = ' + told(row['inertia'], 8),
                  'bonded = ' + ('true' if row['bonded'] else 'false')]
    return '\n'.join(lines) + '\n'


def outputs():
    """[path]: each build's printed frame's file there is."""
    from machine.body import mechatronics
    return [path(robot) for robot in mechatronics.robots() if os.path.exists(path(robot))]


if __name__ == '__main__' and '--write' not in sys.argv[1:]:
    sys.exit(__doc__)
if __name__ == '__main__':
    from tools.cores import written
    from tools.dev import background
    background.guarded(MAIN_B / GIB, alone=True)
    page = text()
    os.makedirs(os.path.dirname(path()), exist_ok=True)
    written(path(), page)
    print('%s: %d lines' % (path(), page.count('\n')))
