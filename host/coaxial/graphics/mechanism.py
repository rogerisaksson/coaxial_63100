"""The robot's mechanism without its shell: carbon tubes, drums, rods on ball joints, quick-releases.

    parts = mechanism.parts()               # [(name, parent, joints, offset, rest, mesh)]
    parts = mechanism.parts(bare=True)      # motors, gearboxes, cranks, rods, balls: no body
    mechanism.posed(parts, placed, angles, frames)   # each crank's, pin's and rod's (turn, spot)
    layers = mechanism.wires(parts, frames)  # the kinematic stick figure: [(a, b, ink)], world

The robot's skeleton's parts (`machine.body.skeleton`), each drive's drum (`drums`) - its motor its maker's
model turned where one is found (`bells`) -, each belt over its two pulleys; cranks, pins and rods posed each
frame (`posed`), their parent '*'.
"""
import math

from coaxial.graphics import bells, drums
from coaxial.graphics.lit import paint
from coaxial.graphics.mechanism_bones import (CARBON as CARBON, POLYMER, ROD, STEEL, bone_meshes, emptied, gimbal_rings,
                                              held_parts, hung_tubes, tube as tube)
from coaxial.graphics.shapes import drum, ellipsoid, limb, rims
from machine.body import build, drives, figure, linkage
from machine.body.skeleton import BOOM, HUNG, gimbal
from machine.body.figure import ANKLE_H, BALL, HEEL

#: A spur pair's face width, m (`linkage.GEARS`): its pinion on its drive's output face, its wheel
#: on the joint's axis, their pitch circles meeting.
SPUR_T = 0.008
#: A board's laminate, green; a motor by its frame - one the table names not as its gearbox, a bought unit.
PCB = (40, 120, 70)
SIZED = {'U8': (72, 140, 224), 'U10': (48, 96, 196), 'U12': (36, 64, 160), 'MN6007': (60, 190, 170),
         'R80': (200, 110, 70), 'R60': (220, 150, 90)}

#: Bare, a drive's stack drawn as its parts (`drives.along`): its inverter in the laminate's green,
#: its motor in its frame's colour, its gearbox in the gearbox's steel grey.
GEARBOX = (150, 152, 160)
PARTED = {'board': 'inv_', 'motor': 'drive_', 'gear': 'gear_'}

#: The stick figure's inks: the skeleton's, the cranks' and rods', the ball joints'; a wire
#: cylinder's rims (`shapes.rims`), a ball joint a cross BALL_R across; a bone broken RELEASE_GAP
#: clear either side of its quick-release, the collar in its polymer.
BONE_INK, ROD_INK, BALL_INK = (200, 200, 206), (250, 150, 60), (255, 255, 255)
RELEASE_GAP = 0.006
#: On the robot's shell a quick-release's band stands RELEASE_PROUD_M proud of it (`bands`).
RELEASE_PROUD_M = 0.001

#: A ball joint BALL_R round (its rod `linkage.ROD_R`, its plane `linkage.ROD_AT`); a belt's
#: pulleys BELT_W wide.
#: The share of x in a line from which a ring about it is laid by z.
UPRIGHT = 0.9
#: A segment's stroke ends here in its frame, m: one that no other hangs from.
TIPS = (('head', (0.0, 0.19, 0.0)), ('left_fingers', (0.0, -0.07, 0.0)), ('right_fingers', (0.0, -0.07, 0.0)),
        ('left_toes', (0.0, 0.0, 0.06)), ('right_toes', (0.0, 0.0, 0.06)))
BALL_R, BELT_W = 0.009, 0.012


def _drive_parts(joint, parent, offset):
    """The drive of `joint` on `parent` at `offset`, its stack part by part (`drives.along`): its board, its motor, its
    gearbox - a bought unit's motor and gearbox one model."""
    kind, (axis, _half) = drives.of(joint)[0], drums.AXES[joint]
    letter = 'xyz'[[abs(a) for a in axis].index(1.0)]
    ink = {'board': paint(PCB), 'motor': paint(SIZED.get(kind, GEARBOX)), 'gear': paint(GEARBOX)}
    stack = drives.along(joint)
    if bells.whole(kind):
        (_m, r0, a0, l0), (_g, r1, a1, l1) = (p for p in stack if p[0] != 'board')
        stack = [p for p in stack if p[0] == 'board'] + [
            ('motor', max(r0, r1), 0.5 * (a0 - 0.5 * l0 + a1 + 0.5 * l1), l0 + l1)]
    return [(PARTED[part] + joint, parent, (), tuple(o + a * at for o, a in zip(offset, axis)), 0.0,
             (part == 'motor' and bells.turned(kind, radius, long, letter, sum(axis), ink[part]))
             or drum(radius, long, letter, ink[part]))
            for part, radius, at, long in stack]


def _gear_parts(steel):
    """Each spur pair's and each bevel pair's two wheels; a held joint (`drives.WAYS`) has no drum, no pair on it - the
    wrists' bevels, held, crashed the page."""
    out = []
    for joint in [j for kind in linkage.GEARS for j in linkage.joints(kind)
                  if not drives.passive(j)]:
        seg, pinion, r, wheel, big = _spurs(joint)
        out += [('pinion_' + joint, seg, (), pinion, 0.0, drum(r, SPUR_T, 'z', steel)),
                ('spur_' + joint, seg, (), wheel, 0.0, drum(big, SPUR_T, 'z', steel))]
    for joint in [j for kind in linkage.BEVELS for j in linkage.joints(kind)
                  if not drives.passive(j)]:
        seg, drive, letter, driven, r = _bevel(joint)
        out += [('bevel_' + joint, seg, (), drive, 0.0, drum(r, linkage.BEVEL_T, letter, steel)),
                ('bevelo_' + joint, seg, (), driven, 0.0, drum(r, linkage.BEVEL_T, 'x', steel))]
    return out


def _posed_part(name, mesh):
    """A part placed each frame, its parent '*'."""
    return name, '*', (), (0.0, 0.0, 0.0), 0.0, mesh


def _rod_parts(side, kind, ball, steel):
    """The rod linkage `kind` of `side` - the trunk's once, with the left's -: its ball joint on the segment it turns, its
    crank, its pin and its rod's two halves; none where the build has none."""
    joint = side + kind if side + kind in figure.JOINTS else (kind if side == 'left_' and kind in figure.JOINTS else None)
    if joint is None:
        return []
    r_side = joint[:-len(kind)]
    rides = r_side + linkage.ROD_AT[kind][0]
    turned = next(s[0] for s in figure.SEGMENTS if rides in [j for j, *_ in s[2]])
    rod = limb(1.0, linkage.ROD_R, linkage.ROD_R, linkage.ROD_R, paint(ROD))
    return [('end_' + joint, turned, (), _ball(kind, r_side), 0.0, ball),
            _posed_part('crank_' + joint, limb(1.0, 0.012, 0.012, 0.012, steel)),  # known(form: a crank's radius, m)
            _posed_part('pin_' + joint, ball), _posed_part('rod_' + joint, rod), _posed_part('rodb_' + joint, rod)]


def _barred_parts(joint, ball, steel):
    """A four-bar linkage's crank, horn, pin, ball joint and rod on `joint`."""
    plate = limb(1.0, linkage.PLATE_R, linkage.PLATE_R, linkage.PLATE_R, steel)
    rod = limb(1.0, linkage.ROD_R, linkage.ROD_R, linkage.ROD_R, paint(ROD))
    return [_posed_part('crank_' + joint, plate), _posed_part('horn_' + joint, plate), _posed_part('pin_' + joint, ball),
            _posed_part('end_' + joint, ball), _posed_part('rod_' + joint, rod)]


def _hung_parts(sides):
    """What hangs on the limbs' bones: each `sides`' bent tubes, and what holds its joints."""
    return [('hung%d_%s%s' % (k, side, seg), side + seg, (), (0.0, 0.0, 0.0), 0.0, mesh)
            for side in sides for seg in HUNG for k, mesh in enumerate(hung_tubes(side, seg))] + [
        (name, rides, (), at, 0.0, mesh) for side in sides for name, rides, at, mesh in held_parts(side)]


def _board_parts(sides):
    """Each joint's inverter board, and the rings of each of the `sides`' hip's two gimbals."""
    return [('board_' + joint, seg, (), at, 0.0, drum(radius, drives.tall(joint), faces, paint(PCB)))
            for joint, (seg, at, _kg, radius, faces) in drives.boards().items()] + [
        ('gimbal%d_%s' % (k, side + stage), side + stage, (), at, 0.0, mesh)
        for side in sides for stage in ('hip_yaw', 'hip_roll') for k, (at, mesh) in enumerate(gimbal_rings(side, stage))]


def parts(bare=False):
    """[(name, parent, joints, offset, rest, mesh)]: the segments as their bones, the drums, the
    quick-releases, each rod's ball joint on the segment it turns, and each crank, pin and rod
    posed each frame (parent '*'); `bare` nothing of the robot's body: each drive its motor and its
    gearbox, and the linkages."""
    bones = bone_meshes()
    if bare:
        bones = {name: emptied(mesh) for name, mesh in bones.items()}
    sides, poly, steel = ('left_', 'right_'), paint(POLYMER), paint(STEEL)
    out = [(s[0], s[1], s[2], s[3], s[4], bones[s[0]]) for s in figure.SEGMENTS]
    out += [(name, parent, joints, at, 0.0, mesh)
            for name, parent, joints, at, mesh in drums.stages()]
    for name, parent, offset, _mesh in drums.drums():
        out += _drive_parts(name[len('drive_'):], parent, offset)
    if not bare:
        out += _hung_parts(sides)
    out += _board_parts(sides) + _gear_parts(steel)
    ball = ellipsoid((0.0, 0.0, 0.0), (BALL_R,) * 3, steel, rows=6)
    for side in sides:
        out += [('release_' + side + seg, side + seg, (), (0.0, y, 0.0), 0.0,
                 drum(radius, length, 'y', poly)) for seg, (y, radius, length, _kg)
                in build.RELEASES.items()]
        for kind in linkage.RODS:
            out += _rod_parts(side, kind, ball, steel)
    for joint in [j for kind in linkage.PLANAR for j in linkage.joints(kind)]:
        out += _barred_parts(joint, ball, steel)
    return out


def bands(meshes):
    """[(name, parent, offset, mesh)]: on the robot's shell, `meshes` {segment: mesh}, each limb's
    quick-release (`build.RELEASES`) a polymer band RELEASE_PROUD_M proud where the limb comes off."""
    from coaxial.model.blocks import numpy as np
    out = []
    for side in ('left_', 'right_'):
        for seg, (y, _r, length, _kg) in build.RELEASES.items():
            c = meshes[side + seg][0]
            rings = np.unique(np.round(c[:, 1], 5))
            reach = float(np.interp(y, rings, [np.hypot(*c[np.round(c[:, 1], 5) == r][:, [0, 2]].T)
                                               .max() for r in rings])) + RELEASE_PROUD_M
            out.append(('release_' + side + seg, side + seg, (0.0, y, 0.0),
                        drum(reach, length, 'y', paint(POLYMER))))
    return out


def _spurs(joint):
    """(segment, pinion's centre, radius, wheel's centre, radius): a pair on a drive along z."""
    seg, (x, y, z) = drives.mount(joint) or ('', (0.0, 0.0, 0.0))
    pivot = drives.pivot(joint)
    face = z + drums.AXES[joint][1] + SPUR_T / 2.0
    apart = math.hypot(pivot[0] - x, pivot[1] - y)
    r = apart / (1.0 + linkage.GEARS[drives.kind(joint)])
    return seg, (x, y, face), r, (pivot[0], pivot[1], face), apart - r


def _bevel(joint):
    """(segment, the drive's gear's centre, its axis letter, the driven's centre, radius): a
    bevel pair at its gearbox's end, the driven's axis x out to its side (`drives.outlet`)."""
    letter, end = drives.output(joint) or ('y', 1.0)
    seg, at = drives.mount(joint) or ('', (0.0, 0.0, 0.0))
    r, i = linkage.BEVELS[drives.kind(joint)], 'xyz'.index(letter)
    reach = drums.AXES[joint][1] + linkage.BEVEL_T / 2.0
    drive = tuple(v + end * reach if k == i else v for k, v in enumerate(at))
    o = (drives.outlet(joint) or (seg, at))[1]
    return seg, drive, letter, (o[0] + (r if joint.startswith('left_') else -r),) + o[1:], r


def _ball(kind, side):
    """A rod's ball joint on the segment its joint turns, its frame (`linkage.RODS`)."""
    x, y, z = linkage.ball(kind)
    return (-x if side == 'right_' else x, y, z)


def _hub(kind, side):
    """(segment, point): a rod's crank's hub on its drive's segment, about the joint's place."""
    up, ahead = linkage.RODS[kind][0][:2]
    seg = next(s for s in figure.SEGMENTS if side + linkage.ROD_AT[kind][0]
               in [j for j, *_ in s[2]])
    return seg[1], (seg[3][0], seg[3][1] + up, seg[3][2] + ahead)


def belts(np, placed):
    """[(a, b)]: each belt as drawn, world - its two pulleys' rims and its two runs, out to the robot's
    side, the drive's pulley on its axis, the joint's on the joint's."""
    out = []
    for kind, (r1, r2, off) in linkage.BELTS.items():
        for joint in linkage.joints(kind):
            where = drives.mount(joint)
            if drives.passive(joint) or where is None:
                continue
            where = drives.outlet(joint) or where
            seat, (_x, y, z) = where
            turn, spot = placed[seat]
            out_x = -off if joint.startswith('right_') else off
            seg = next(s for s in figure.SEGMENTS if joint in [j for j, *_ in s[2]])
            c1, c2 = np.array([y, z]), np.array(seg[3][1:])
            d = c2 - c1
            u = d / np.linalg.norm(d)
            v = np.array([-u[1], u[0]])
            g = (r2 - r1) / np.linalg.norm(d)
            for s in (1.0, -1.0):
                n = -g * u + s * math.sqrt(1.0 - g * g) * v
                a, b = c1 + r1 * n, c2 + r2 * n
                out.append((spot + turn @ np.array([out_x, a[0], a[1]]),
                            spot + turn @ np.array([out_x, b[0], b[1]])))
            axis = turn @ np.array([1.0, 0.0, 0.0])
            for c, r in ((c1, r1), (c2, r2)):
                out += rims(np, spot + turn @ np.array([out_x, c[0], c[1]]), axis, r,
                             BELT_W / 2.0)
    return out


def _along(np, a, b):
    """(turn, spot) laying a part hung from its origin down -y a unit long from `a` to `b`."""
    d = b - a
    length = float(np.linalg.norm(d))
    u = d / length if length > 1e-9 else np.array([0.0, -1.0, 0.0])
    w = np.array([1.0, 0.0, 0.0]) if abs(u[0]) < UPRIGHT else np.array([0.0, 0.0, 1.0])
    x = np.cross(w, u)
    x /= np.linalg.norm(x)
    return np.column_stack([x, -u * length, np.cross(x, u)]), a


def posed(parts_, placed, angles, frames):
    """Each '*' part's (turn, spot) into `frames` (a part an entry, theirs None): a crank at its
    closure's angle (`linkage.crank`) in its plane (`linkage.ROD_AT`), its pin at its end, its
    rod to its ball joint - `placed` {segment: (turn, spot)}, world."""
    from coaxial.model.blocks import numpy as np
    at = {name: i for i, (name, *_rest) in enumerate(parts_)}
    for kind in linkage.RODS:
        for joint in linkage.joints(kind):
            side = joint[:-len(kind)]
            seat, centre = _hub(kind, side)
            turn, spot = placed[seat]
            r, t0 = linkage.RODS[kind][0][2:4]
            t = t0 + linkage.crank(joint, *linkage.turns(joint, angles))
            s = -1.0 if side == 'right_' else 1.0
            hub = spot + turn @ (np.asarray(centre, float)
                                 + np.array([s * linkage.ROD_AT[kind][1], 0.0, 0.0]))
            pin = hub + turn @ np.array([0.0, -r * math.cos(t), r * math.sin(t)])
            seg_turn, seg_spot = placed[parts_[at['end_' + joint]][1]]
            ball = seg_spot + seg_turn @ np.asarray(_ball(kind, side), float)
            bend = np.array(linkage.bent(kind, pin, ball, s * turn[:, 0], s))
            frames[at['crank_' + joint]] = _along(np, hub, pin)
            frames[at['pin_' + joint]] = (np.eye(3), pin)
            frames[at['rod_' + joint]] = _along(np, pin, bend)
            frames[at['rodb_' + joint]] = _along(np, bend, ball)
    for joint in [j for kind in linkage.PLANAR for j in linkage.joints(kind)]:
        crank, horn, pin, ball = (np.array(p) for p in linkage.four_bar(joint, angles))
        turn, spot = placed[(drives.mount(joint) or ('pelvis',))[0]]
        crank, horn, pin, ball = (spot + turn @ p for p in (crank, horn, pin, ball))
        frames[at['crank_' + joint]] = _along(np, crank, pin)
        frames[at['horn_' + joint]] = _along(np, horn, ball)
        frames[at['pin_' + joint]] = (np.eye(3), pin)
        frames[at['end_' + joint]] = (np.eye(3), ball)
        frames[at['rod_' + joint]] = _along(np, pin, ball)


def _gimbal_strokes(np, at):
    """[(a, b)]: the hips' gimbals' tubes and rings, `at` {a part: its (turn, spot)}."""
    out = []
    for side, s in (('left_', 1.0), ('right_', -1.0)):
        for stage in ('hip_yaw', 'hip_roll'):
            turn, spot = at[side + stage]
            tubes, rings = gimbal(stage)
            out += [(spot + turn @ np.array((s * a[0],) + a[1:]),
                     spot + turn @ np.array((s * b[0],) + b[1:])) for a, b, _r in tubes]
            for c, axis, r, half in rings:
                out += rims(np, spot + turn @ np.array((s * c[0],) + c[1:]),
                            turn @ np.eye(3)['xyz'.index(axis)], r, half)
    return out


def _bone_strokes(np, segments, at):
    """[(a, b)]: the pelvis's boom, each bone of `segments` from its parent's joint to its own - broken at its
    quick-release, the shoulders off the torso's top -, the TIPS and the soles."""
    turn, spot = at['pelvis']
    boom = [spot + turn @ np.array(p) for p in BOOM[1]]
    out = list(zip(boom, boom[1:]))
    for name, parent, *_rest in segments:
        if not parent or parent == 'pelvis' and name.endswith('_thigh'):
            continue
        turn, spot = at[parent]
        root = spot + turn @ np.array([0.0, 0.325, 0.0]) if name.endswith('upper_arm') else spot  # known(form: the shoulders up the torso, m)
        held = build.RELEASES.get(parent.split('_', 1)[-1])
        if held is None:
            out.append((root, at[name][1]))
            continue
        y, _r, length, _kg = held
        u = at[name][1] - root
        u = u / np.linalg.norm(u)
        out += [(root, root + u * (-y - length / 2.0 - RELEASE_GAP)),
                (root + u * (-y + length / 2.0 + RELEASE_GAP), at[name][1])]
    for name, tip in TIPS:
        turn, spot = at[name]
        out.append((spot, spot + turn @ np.array(tip)))
    for side in ('left_', 'right_'):
        turn, spot = at[side + 'foot']
        heel, ball = (spot + turn @ np.array(p) for p in ((0.0, -ANKLE_H, -HEEL),
                                                         (0.0, -ANKLE_H, BALL)))
        out += [(spot, heel), (heel, ball), (ball, spot)]
    return out


def _drive_strokes(np, name, turn, spot):
    """(its ink, [(a, b)]): a drive's motor, gearbox or board `name`, a wire cylinder on its axis."""
    prefix, joint = name.split('_', 1)
    axis, _half = drums.AXES[joint]
    part = {'drive': 'motor', 'gear': 'gear', 'inv': 'board'}[prefix]
    _p, radius, _at, long = next(r for r in drives.along(joint) if r[0] == part)
    ink = {'motor': SIZED.get(drives.of(joint)[0], GEARBOX), 'gear': GEARBOX, 'board': PCB}[part]
    return ink, rims(np, spot, turn @ np.asarray(axis, float), radius, long / 2.0)


def _link_strokes(np, name, turn, spot):
    """(its ink, [(a, b)]): a crank or a rod along itself, a ball joint a cross, a gear, a pulley or a quick-release `name` a
    wire cylinder; None where the part is none of them."""
    kind, _, joint = name.partition('_')
    if kind in ('crank', 'rod', 'rodb'):
        return ROD_INK, [(spot, spot + turn @ np.array([0.0, -1.0, 0.0]))]
    if kind in ('pin', 'end'):
        return BALL_INK, [(spot - d, spot + d) for d in np.eye(3) * BALL_R]
    if kind in ('bevel', 'bevelo'):
        _seg, _d, letter, _o, r = _bevel(joint)
        axis = np.eye(3)['xyz'.index(letter if kind == 'bevel' else 'x')]
        return ROD_INK, rims(np, spot, turn @ axis, r, linkage.BEVEL_T / 2.0)
    if kind in ('pinion', 'spur'):
        _seg, _p, r, _w, big = _spurs(joint)
        return ROD_INK, rims(np, spot, turn @ np.array([0.0, 0.0, 1.0]), r if kind == 'pinion' else big, SPUR_T / 2.0)
    if kind == 'release':
        _y, radius, length, _kg = build.RELEASES[joint.split('_', 1)[1]]
        return POLYMER, rims(np, spot, turn @ np.array([0.0, 1.0, 0.0]), radius, length / 2.0)
    return None


def wires(parts_, frames):
    """[(a (n, 3), b (n, 3), ink)]: the stick figure's segments, world, in layers drawn in order -
    each bone from its parent's joint to its own, the shoulders off the torso's top, the head, the
    fingers, the sole; each motor and gearbox a wire cylinder on its axis; each crank and rod; each
    ball joint a cross."""
    from coaxial.model.blocks import numpy as np
    segments = parts_[:len(figure.SEGMENTS)]
    at = {p[0]: f for p, f in zip(parts_, frames)}
    drives_, linked = {}, {ROD_INK: _gimbal_strokes(np, at), BALL_INK: [], POLYMER: []}
    for (name, *_rest), (turn, spot) in zip(parts_, frames):
        if name.startswith(('drive_', 'gear_', 'inv_')):
            ink, strokes = _drive_strokes(np, name, turn, spot)
            drives_.setdefault(ink, []).extend(strokes)
        else:
            told = _link_strokes(np, name, turn, spot)
            if told is not None:
                ink, strokes = told
                linked[ink].extend(strokes)
    linked[ROD_INK] += belts(np, {p[0]: f for p, f in zip(segments, frames)})
    layers = [(_bone_strokes(np, segments, at), BONE_INK)] + [
        (lines, ink) for laid in (drives_, linked) for ink, lines in laid.items()]
    return [(np.array([a for a, _ in lines]), np.array([b for _, b in lines]), ink)
            for lines, ink in layers if lines]

