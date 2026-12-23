"""The robot's skeleton as MuJoCo collides it, a welded massless body a part riding its segment.

Each drive's drum, each board apart from its drive, the femurs and tibias, the pelvis's boom, the
ankles' bent rods and cranks, the hip rolls' spur pairs and the belts; the robot's segments carry their
weight (`build.segments`).

    skeleton.bodies()           # [(body, segment it rides, [geom xml])], each geom in its frame
    skeleton.cans()             # [(joint, rides, centre, axis, radius, half)]: the drives' stacks
    skeleton.overlapping(model) # [(body, body)]: touching standing, so by design

A part a body of its own meets the segment its own hangs from - the folded femur the calf's rod -
which MuJoCo's parent and child never do; what touches standing is excluded (`machine.body.mjcf`).
"""
import math
from typing import Any

from machine import libm_bound
from machine.body import drives, linkage, mechatronics
from machine.body.figure import ANCHORS, FOREARM, JOINTS, SEGMENTS, SHANK, THIGH, UPPER_ARM

_SKEL = mechatronics.robot()['skeleton']
_LIMB_M = {'thigh': THIGH, 'shank': SHANK, 'upper_arm': UPPER_ARM, 'forearm': FOREARM}


def _pt(seg, p):
    return (float(p[0]), float(p[1]) - (_LIMB_M[seg] if len(p) > 3 and p[3] == 'end' else 0.0), float(p[2]))


def _collar_y(seg, y):
    return -_LIMB_M[seg] if y == 'end' else float(y)


#: Structural chassis tubes, hip gimbals, collars, struts and board posts read from `[skeleton]`
#: in the robot's build (`machine.body.mechatronics`), with `"end"` points anchored to limb joint lengths.
HUNG = {seg: (tuple(tuple(_pt(seg, p) for p in run) for run in h['tubes']),
              tuple(float(r) for r in h['radii']) if isinstance(h['radii'], list) else float(h['radii']),
              tuple((str(c[0]), str(c[1]), _collar_y(seg, c[2])) for c in h.get('collars', ())))
        for seg, h in _SKEL['hung'].items()}
CRANK_R = float(_SKEL['crank_r'])
BOOM = (float(_SKEL['boom']['r']), tuple(tuple(float(v) for v in p) for p in _SKEL['boom']['pts']))
TRUNK_R = {f: (tuple(float(r) for r in t['radii']) if isinstance(t['radii'], list)
               else (float(t['radii']),) * len(t['tubes']))
           for f, t in _SKEL['trunk'].items()}
#: The wall of a trunk frame's tubes where it states its own (`wall_m`), m: else the stock's for their width.
TRUNK_WALL = {f: float(t['wall_m']) for f, t in _SKEL['trunk'].items() if 'wall_m' in t}
TRUNK = {f: (tuple(tuple(tuple(float(v) for v in p) for p in run) for run in t['tubes']),
             tuple((tuple(float(v) for v in r[0]), str(r[1]), float(r[2]), float(r[3])) for r in t.get('rings', ())))
         for f, t in _SKEL['trunk'].items()}
_GIM = _SKEL['gimbal']
FORK_R, CROWN_R = float(_GIM['fork_r']), float(_GIM['crown_r'])
BEARING = tuple(float(v) for v in _GIM['bearing'])
BAND = tuple(float(v) for v in _GIM['band'])
STEERER_R, ARM_R = float(_GIM['steerer_r']), float(_GIM['arm_r'])
_CROWN_DROP, _LEG_X = float(_GIM['crown_drop']), float(_GIM['leg_x'])
COLLAR_M = float(_SKEL['collar_m'])
STRUT_R, POST_R = float(_SKEL['strut_r']), float(_SKEL['post_r'])
HELD = {k: (tuple((float(c[0]), float(c[1])) for c in h.get('collars', ())),
            tuple((tuple(float(v) for v in s[0]), tuple(float(v) for v in s[1]))
                  + ((float(s[2]),) if len(s) > 2 else ()) for s in h.get('struts', ())))
        for k, h in _SKEL['held'].items()}
POSTS = {seg: tuple((tuple(float(v) for v in p[0]), tuple(float(v) for v in p[1])) for p in rows)
         for seg, rows in _SKEL['posts'].items()}
CROSS = (str(_SKEL['cross'][0]), float(_SKEL['cross'][1]), float(_SKEL['cross'][2]))
CONTYPE, CONAFFINITY, FRICTION = 4, 4, float(_SKEL['friction'])

AXES = {'x': (1.0, 0.0, 0.0), 'y': (0.0, 1.0, 0.0), 'z': (0.0, 0.0, 1.0)}


def _geom(shape, radius, a, b):
    return ('<geom type="%s" size="%g" fromto="%g %g %g %g %g %g" contype="%d" conaffinity="%d" '
            'condim="3" friction="%g 0.005 0.0001"/>' % ((shape, radius) + tuple(a) + tuple(b)
                                                        + (CONTYPE, CONAFFINITY, FRICTION)))


def _along(at, axis, half):
    return (tuple(p - a * half for p, a in zip(at, axis)),
            tuple(p + a * half for p, a in zip(at, axis)))


def _drums():
    """[(joint, segment it rides, where, axis letter)]: each drive where `build.riders` puts it."""
    out = []
    for name, parent, joints, offset, *_ in SEGMENTS:
        for k, (joint, axis, _sign) in enumerate(joints):
            if drives.passive(joint):
                continue
            where = drives.mount(joint)
            if where is not None:
                rides, at = where[0], tuple(where[1])
                axis = (drives.output(joint) or (axis,))[0]
            elif k == 0 and parent is not None:
                rides, at = parent, tuple(offset)
            else:
                rides, at = name, (0.0, 0.0, 0.0)
            out.append((joint, rides, at, axis))
    return out


def gimbal(stage):
    """([(a, b, radius)], [(centre, axis, radius, half)]): the hip's gimbal on its `stage`, the robot's
    left's in its frame, the hip's centre the origin (the right's x mirrored) - 'hip_yaw' the
    fork, from its drive's output down a steerer to a crown over the pitch's L and its legs to the
    roll's bearings; 'hip_roll' the cradle, a band round the L, its trunnions in the bearings."""
    r, half, z = BEARING
    if stage == 'hip_roll':
        # known(form: the trunnions, a radius 2 mm under their bearings', m)
        return ([((0.0, 0.0, s * BAND[0]), (0.0, 0.0, s * (z + half)), r - 0.002)
                 for s in (1.0, -1.0)], [((0.0, 0.0, 0.0), 'x', BAND[0], BAND[1])])
    thigh = next(s for s in SEGMENTS if s[0] == 'left_thigh')
    top = (drives.mount('left_hip_yaw') or ('', (0.0, 0.0, 0.0)))[1][1] - thigh[3][1] - (
        drives.length('left_hip_yaw') / 2.0)
    crown = top - _CROWN_DROP
    legs = ((-_LEG_X, z), (_LEG_X, -z))
    tubes = [((0.0, top, 0.0), (0.0, crown, 0.0), STEERER_R)]
    for x, at in legs:
        tubes += [((0.0, crown, 0.0), (x, crown, at), CROWN_R), ((x, crown, at), (x, 0.0, at), FORK_R),
                  ((x, 0.0, at), (0.0, 0.0, at), ARM_R)]
    return tubes, [((0.0, 0.0, at), 'z', r, half) for _x, at in legs]


def _collared(kind, side, placed):
    """[(name, what it rides, shape)] of `side`'s collars and struts on the kind `kind`'s drum (`HELD`), the drums
    `placed` {joint: (rides, at, its axis)}; none for a trunk's on the right, or no drum."""
    joint = kind if kind in placed else 'left_' + kind
    if (joint == kind and side != 'left_') or joint not in placed:
        return []                                      # the right's of a trunk's; no drum held
    collars, struts = HELD[kind]
    rides, at, letter = placed[joint]
    end = (drives.output(joint) or (letter, 1.0))[1]
    axis = tuple(end * v for v in AXES[letter])
    r = drives.of(joint)[1].diameter / 2.0 + COLLAR_M
    shapes = [('ring', tuple(p + a * along for p, a in zip(at, axis)), axis, r, half)
              for along, half in collars] + [('tube', st[0], st[1], st[2] if len(st) > 2
                                               else STRUT_R) for st in struts]
    return [(kind if joint == kind else side + kind, rides.replace('left_', side), shape) for shape in shapes]


def held(side):
    """[(name, segment or stage it rides, shape)]: `side`'s collars, struts and posts (`HELD`,
    `POSTS`) and its ankle's cross, each ('ring', centre, axis, radius, half) or ('tube', a, b,
    radius) in the frame it rides."""
    s = 1.0 if side == 'left_' else -1.0
    placed = {j: (rides, at, letter) for j, rides, at, letter in _drums()}
    out = [row for kind in HELD for row in _collared(kind, side, placed)]
    for seg, posts in POSTS.items():
        out += [(side + seg + '_posts', side + seg, ('tube', a, b, POST_R)) for a, b in posts]
    stage, r, half = CROSS
    out += [(side + stage + '_cross', side + stage, ('ring', (0.0, 0.0, 0.0), AXES[a], r, half))
            for a in 'xz']
    return [(name, rides, _mirror(shape, s)) for name, rides, shape in out]


def trunk():
    """[(frame, shape)]: the robot's trunk's frame (`TRUNK`), each ('ring', centre, axis, radius, half)
    or ('tube', a, b, radius) in its frame."""
    out = []
    for frame, (tubes, rings) in TRUNK.items():
        out += [(frame, ('tube', a, b, r)) for points, r in zip(tubes, TRUNK_R[frame])
                for a, b in zip(points, points[1:])]
        out += [(frame, ('ring', c, AXES[axis], r, half)) for c, axis, r, half in rings]
    return out


def collars(side, seg):
    """[(centre, radius, half)]: the collars `seg`'s bones (`HUNG`) clamp round their drums' motors
    or gearboxes (`drives.along`), along x, its frame."""
    s, out = (1.0 if side == 'left_' else -1.0), []
    for joint, part, y in HUNG[seg][2]:
        _p, r, at, length = next(row for row in drives.along(side + joint) if row[0] == part)
        # A collar a millimetre short of the motor's and gearbox's seam: the knee's two turn;
        # a mounted drum where its mount puts it along the axis (the hip's 15 mm in).
        where = drives.mount(side + joint)
        # known(form: a collar half a millimetre off the seam and short at each end, m)
        at = s * (at + (0.0005 if part == 'gear' else -0.0005)) + (where[1][0] if where else 0.0)
        out.append(((at, y, 0.0), r + COLLAR_M, length / 2.0 - 0.0005))                # known(form: its half length, m)
    return out


def runs(seg, s=1.0):
    """[(a, b, radius)]: `seg`'s hung tubes (`HUNG`) segment by segment, a run's radius each (one
    for all, or one a run), its frame with x times `s`."""
    tubes, radius, _collars = HUNG[seg]
    radii = radius if isinstance(radius, tuple) else (radius,) * len(tubes)
    return [((s * a[0],) + tuple(a[1:]), (s * b[0],) + tuple(b[1:]), r)
            for points, r in zip(tubes, radii) for a, b in zip(points, points[1:])]


def _mirror(shape, s) -> Any:
    def m(p):
        return (s * p[0],) + tuple(p[1:])
    if shape[0] == 'ring':
        return ('ring', m(shape[1]), m(shape[2])) + shape[3:]
    return ('tube', m(shape[1]), m(shape[2]), shape[3])


def rod(side, kind):
    """A rod's crank's hub, pin, bend and ball at rest in its drive's segment's frame."""
    s = -1.0 if side == 'right_' else 1.0
    seg = next(g for g in SEGMENTS if side + linkage.ROD_AT[kind][0] in [j for j, *_ in g[2]])
    up, ahead, r, t0 = linkage.RODS[kind][0][:4]
    (ox, oy, oz), (x, by, bz) = seg[3], linkage.ball(kind)
    hub = (ox, oy + up, oz + ahead)
    pin = (ox + s * linkage.ROD_AT[kind][1], hub[1] - r * math.cos(t0), hub[2] + r * math.sin(t0))
    ball = (ox + s * x, oy + by, oz + bz)
    return seg, hub, pin, linkage.bent(kind, pin, ball, (s, 0.0, 0.0), s), ball


def cans():
    """[(joint, segment or stage it rides, centre, axis, radius, half)]: each drive's stack part by part
    (`drives.along`), a cylinder about its axis where `build.riders` puts the drive."""
    out = []
    for joint, rides, at, axis in _drums():
        end = drives.toward(joint, axis)
        out += [(joint, rides, tuple(p + end * a * c for p, a in zip(at, AXES[axis])), AXES[axis], r, long / 2.0)
                for _part, r, c, long in drives.along(joint)]
    return out


def _links():
    """[(body, what it rides, [geom xml])] of the four-bars' rods and horns, then the spur pairs."""
    out = []
    for joint in [j for kind in linkage.PLANAR for j in linkage.joints(kind)]:
        crank, horn, pin, ball = linkage.four_bar(joint, {})
        out.append((joint + '_rod', (drives.mount(joint) or ('pelvis',))[0], [
            _geom('capsule', linkage.PLATE_R, crank, pin),
            _geom('capsule', linkage.ROD_R, pin, ball)]))
        # the horn in its stage's frame: from the joint's axis - its anchor, the plane's height over the stage's
        # origin - to its ball, turned as the segment rests
        seg = next(s for s in SEGMENTS if joint in [j for j, *_ in s[2]])
        ax, ay, _az = ANCHORS.get(joint, (0.0, 0.0, 0.0))
        c, s = math.cos(math.radians(seg[4])), math.sin(math.radians(seg[4]))
        dx, dy, z = ball[0] - horn[0], ball[1] - horn[1], horn[2] - seg[3][2]
        out.append((joint + '_horn', joint, [
            _geom('capsule', linkage.PLATE_R, (ax, ay, z), (ax + c * dx + s * dy, ay - s * dx + c * dy, z))]))
    for joint in [j for kind in linkage.GEARS for j in linkage.joints(kind)]:
        rides, (x, y, z) = drives.mount(joint) or ('', (0.0, 0.0, 0.0))
        pivot = drives.pivot(joint)
        face = z + drives.length(joint) / 2.0
        apart = math.hypot(pivot[0] - x, pivot[1] - y)
        r = apart / (1.0 + linkage.GEARS[drives.kind(joint)])
        # known(form: a spur pair's wheels, 4 mm each way along their axes, m)
        wheels = ((r, (x, y, face), 0.004), (apart - r, (pivot[0], pivot[1], face), 0.004))
        out.append((joint + '_spurs', rides, [_geom('cylinder', wide, *_along(at, AXES['z'], half)) for wide, at, half in wheels]))
    return out


def _bones(side, s):
    """[(body, what it rides, [geom xml])] of `side`'s hip's gimbals, its limbs' tubes and what holds its drums, the
    trunk's frame with the left's; its x times `s`."""
    out = []
    for stage in ('hip_yaw', 'hip_roll'):
        tubes, rings = gimbal(stage)
        out.append((side + stage + '_gimbal', side + stage, [
            _geom('capsule', r, (s * a[0],) + a[1:], (s * b[0],) + b[1:])
            for a, b, r in tubes] + [
            _geom('cylinder', r, *_along((s * c[0],) + c[1:], AXES[axis], half))
            for c, axis, r, half in rings]))
    for seg in HUNG:
        out.append((side + seg + '_bone', side + seg, [_geom('capsule', r, a, b)
                                                        for a, b, r in runs(seg, s)]))
    geoms = {}
    for name, rides, shape in held(side) + ([(f + '_frame', f, sh) for f, sh in trunk()]
                                            if side == 'left_' else []):
        g = (_geom('cylinder', shape[3], *_along(shape[1], shape[2], shape[4]))
             if shape[0] == 'ring' else _geom('capsule', shape[3], shape[1], shape[2]))
        geoms.setdefault((name + '_held', rides), []).append(g)
    return out + [(name, rides, g) for (name, rides), g in geoms.items()]


def _rods(side):
    """[(body, what it rides, [geom xml])] of `side`'s bent rods, the trunk's with the left's."""
    out = []
    for kind in linkage.RODS:
        r_side = side if side + linkage.ROD_AT[kind][0] in JOINTS else ('' if side == 'left_' else None)
        if r_side is None:
            continue
        seg, hub, pin, bend, ball = rod(r_side, kind)
        out.append((r_side + kind + '_rod', seg[1], [
            _geom('capsule', CRANK_R, pin[:1] + hub[1:], pin),
            _geom('capsule', linkage.ROD_R, pin, bend),
            _geom('capsule', linkage.ROD_R, bend, ball)]))
    return out


def _on_side(kind, side):
    """`side`'s joint of a kind, the trunk's one with the left's, None where there is none."""
    return side + kind if side + kind in JOINTS else kind if side == 'left_' and kind in JOINTS else None


def _belts(side, s):
    """[(body, what it rides, [geom xml])] of `side`'s belts and bevels, the trunk's with the left's; its x times `s`."""
    out = []
    for kind, (drive_r, joint_r, out_m) in linkage.BELTS.items():
        joint = _on_side(kind, side)
        if joint is None:
            continue
        drum = next((d for d in _drums() if d[0] == joint), None)
        seg = next(g for g in SEGMENTS if joint in [j for j, *_ in g[2]])
        if drum is None or drum[1] != seg[1]:
            continue
        o, start = s * out_m, (drives.outlet(joint) or ('', drum[2]))[1]
        out.append((joint + '_belt', seg[1], [_geom(
            'capsule', max(drive_r, joint_r), (start[0] + o,) + tuple(start[1:]),
            (seg[3][0] + o,) + tuple(seg[3][1:]))]))
        if kind in linkage.BEVELS:
            r = linkage.BEVELS[kind]
            out.append((joint + '_bevel', seg[1], [
                _geom('capsule', r, start, (start[0] + s * r,) + tuple(start[1:])),
                _geom('capsule', r, start, (start[0],) + tuple(
                    v + (b - v) * r / max(1e-9, abs(b - v) + 1e-12) for v, b in
                    zip(start[1:], drum[2][1:])))]))
    return out


def bodies():
    """[(body, segment it rides, [geom xml])]: the robot's skeleton's parts, each its own welded body."""
    out, laid = [], cans()
    for joint, rides, _at, _axis in _drums():
        out.append((joint + '_drum', rides, [_geom('cylinder', r, *_along(centre, axis, half))
                                             for j, _r, centre, axis, r, half in laid if j == joint]))
    for joint, (seg, at, _kg, radius, faces) in drives.boards().items():
        out.append((joint + '_board', seg, [_geom('cylinder', radius,
                                                  *_along(at, AXES[faces],
                                                          drives.tall(joint) / 2.0))]))
    out.append(('pelvis_boom', 'pelvis', [_geom('capsule', BOOM[0], a, b)
                                          for a, b in zip(BOOM[1], BOOM[1][1:])]))
    out += _links()
    for side, s in (('left_', 1.0), ('right_', -1.0)):
        out += _bones(side, s) + _rods(side) + _belts(side, s)
    return out


def overlapping(model, angles):
    """[(body, body)]: the pairs touching with the robot's joints at {joint: deg}, at least one its
    skeleton's - by design, a drum and what hangs on it, a rod's ball and its heel."""
    from machine.body.figure import JOINTS
    mujoco = libm_bound.mujoco()
    d = mujoco.MjData(model)
    mujoco.mj_resetData(model, d)
    for joint in JOINTS:
        j = model.joint(joint)
        d.qpos[j.qposadr[0]] = math.radians(angles.get(joint, 0.0))
    d.qpos[1] = 2.0                                    # clear of the floor
    mujoco.mj_forward(model, d)
    ours = {model.body(b).id for b, _r, _g in bodies()}
    pairs = set()
    for i in range(d.ncon):
        a, b = (int(model.geom_bodyid[g]) for g in (d.contact[i].geom1, d.contact[i].geom2))
        if a in ours or b in ours:
            pairs.add(tuple(sorted((model.body(a).name, model.body(b).name))))
    return sorted(pairs)
