#!/usr/bin/env python3
"""The robot's mechanism checked by geometry, nothing drawn.

Each rod's transmission over its stroke, each drive's reach past the robot's skin standing, and the least
clearance between its drums, its boards, its ankles' rods and its bones
standing and in the squat - or over a recording's poses.

    python tools/sim/fit.py
    python tools/sim/fit.py --worst 20       # that many of the closest pairs

A drum is a drive's assembly as drawn (`coaxial.graphics.drums`), a cylinder, the hip's with the
yokes they ride; a bone its carbon tube from joint to joint; a rod its tube from its crank's pin
to its ball (`machine.body.linkage`). Parts in segments neither the same nor neighbours are not a
pair - their shells keep them apart - nor parts bolted together: a drum and its segment's bone,
neighbouring bones at their joint, a rod within a ball of its ends.
"""
import argparse
import math
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from coaxial.model.blocks import numpy as np
from tools.sim import ALONG

#: Each segment's carbon tube's radius, m (`mechanism_bones.bone_meshes`; a rod's `linkage.ROD_R`).
TUBE_R = {'pelvis': 0.015, 'torso': 0.02, 'neck': 0.013, 'upper_arm': 0.012, 'forearm': 0.01,
          'thigh': 0.016, 'shank': 0.014, 'foot': 0.006}
END_KEEP_M = 0.02
#: A drive this far under the skin or less is told, m.
TOLD_M = 0.03

#: The shoulders' girdle off the torso's top, m up it (`mechanism.wires`); the femur and the
#: tibia through `skeleton.HUNG`'s points.
GIRDLE_Y = 0.325


def poses(csv=None, every=10):
    """[(name, {joint: deg})]: where the robot is put - standing, the squat - or where a recording
    (`csv`, R's rows) had it, every `every`th row."""
    from machine.body import figure, squatted
    if csv:
        from tools.sim.look import recorded
        rows = recorded(csv)[::every]
        return [('%s %.2f s' % (r['stage'], float(r['t'])), {j: float(r[j]) for j in figure.JOINTS})
                for r in rows]
    return [('stand', figure.stand()), ('squat', dict(squatted.SQUAT))]


def rods():
    """[(joint kind, stroke, worst transmission in and out deg, lever least and most)]."""
    from machine.body import linkage
    out = []
    for kind, (rod, (lo, hi)) in linkage.RODS.items():
        up, ahead, r, _t0, b, _beta = rod
        length, branch = linkage.laid(kind)
        worst_in = worst_out = 90.0
        levers = []
        for d in np.arange(lo, hi + 0.5, 1.0):
            q = math.radians(d)
            t = linkage.root(kind, length, q, 0.0, branch)
            py, pz = up - r * math.cos(t), ahead + r * math.sin(t)
            _x, by, bz = linkage.ball(kind, q)
            wy, wz = by - py, bz - pz
            wl = math.hypot(wy, wz)
            worst_in = min(worst_in, math.degrees(math.asin(min(1.0, abs(
                (py - up) * wz - (pz - ahead) * wy) / (r * wl)))))
            worst_out = min(worst_out, math.degrees(math.asin(min(1.0, abs(by * wz - bz * wy)
                                                                   / (b * wl)))))
            levers.append(linkage.lever(linkage.joints(linkage.ROD_AT[kind][0])[0], float(d)))
        out.append((kind, (lo, hi), worst_in, worst_out, min(levers), max(levers)))
    return out


def _on_joint(joint, parent, at, seg, k, end):
    """(the axis, what is wrong) of a drive on its joint's own axis: the pivot on the drum's line, and, the drum along the
    segment it turns, its gearbox's end toward that."""
    want, wrong = next(ax for j, ax, _s in seg[2] if j == joint), []
    pivot = seg[3] if parent == seg[1] else (0.0, 0.0, 0.0)
    off = math.hypot(*[p - a for i, (p, a) in enumerate(zip(pivot, at)) if i != k])
    if off > 1e-6:
        wrong.append('%.0f mm off its joint, nothing between' % (1e3 * off))
    elif k == 1 and parent == seg[1] and seg[6][1] * end < 0.0:
        wrong.append("its gearbox's end away from the segment it turns")
    return want, wrong


def _turned(joint, parent, at, seg, k, end):
    """(the axis a drive's output is to lie along, what it turns, how far along x that sits or None, [what is wrong]) of
    the drum on `parent` at `at`, its axis the `k`th, its gearbox's end toward `end`; `seg` the segment it turns."""
    from machine.body import drives, linkage
    kind, letter = drives.kind(joint), 'xyz'[k]
    if kind in linkage.RODS:
        return 'x', 'crank', linkage.ROD_AT[kind][1], []
    if kind in linkage.BELTS and kind in linkage.BEVELS:
        return ('y' if letter == 'x' else letter), 'bevel', None, []
    if kind in linkage.BELTS:
        return 'x', 'belt', linkage.BELTS[kind][2], []
    if kind in linkage.GEARS or kind in linkage.PLANAR:
        return 'z', 'pinion' if kind in linkage.GEARS else 'crank', None, []
    want, wrong = _on_joint(joint, parent, at, seg, k, end)
    return want, 'joint', None, wrong


def outputs():
    """[(joint, what its output turns, [what is wrong])], the robot's left's and its trunk's: each
    drum's axis that of its joint, its rod's crank or its belt's pulley (x) - else across it a bevel pair's
    (`linkage.BEVELS`) -, its spur pair's pinion (z); a crank or a belt past its gearbox's end; on its joint's
    axis, the pivot on the drum's line and, the drum along the segment it turns, its gearbox's end toward
    that."""
    from coaxial.graphics import drums
    from machine.body import drives, figure
    placed = {name[len('drive_'):]: (parent, at) for name, parent, at, _m in drums.drums()}
    segs = {j: seg for seg in figure.SEGMENTS for j, _ax, _s in seg[2]}
    out = []
    for joint, (parent, at) in placed.items():
        if joint.startswith('right_'):
            continue
        axis, half = drums.AXES[joint]
        k = [abs(a) for a in axis].index(1.0)
        letter, end = 'xyz'[k], axis[k]
        want, what, place, wrong = _turned(joint, parent, at, segs[joint], k, end)
        if letter != want:
            wrong.append('along %s, its %s about %s' % (letter, what, want))
        gear = next((c - long / 2.0 for part, _r, c, long in drives.along(joint) if part == 'gear'), half)
        if place is not None and letter == 'x' and (place - at[0]) * end < gear:
            wrong.append("its %s at x %+.3f, behind its gearbox at %+.3f" % (
                what, place, at[0] + end * gear))
        out.append((joint, what, wrong))
    return out


def _frames(angles):
    from machine.body import figure
    return {k: (np.array(R), np.array(p)) for k, (p, R) in figure.frames(
        angles, (0.0, 0.0, 0.0), ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))).items()}


def _shaped(shape, R, p):
    """A holder's `shape` in its frame's turn `R` at `p`: a ring a drum, any other a tube."""
    from machine import blas
    if shape[0] == 'ring':
        return ('drum', p + blas.mm(R, np.array(shape[1])), blas.mm(R, np.array(shape[2])), shape[3], shape[4])
    return ('tube', p + blas.mm(R, np.array(shape[1])), p + blas.mm(R, np.array(shape[2])), shape[3])


def _drummed(put, fr):
    """The drives' stacks, each part its own drum (`drives.along`): the motor the drive's name."""
    from machine import blas
    from coaxial.graphics import drums
    from machine.body import drives
    for name, parent, at, *_mesh in drums.drums():
        joint = name[len('drive_'):]
        axis, _half = drums.AXES[joint]
        R, p = fr[parent]
        c, a = p + blas.mm(R, np.array(at, float)), blas.mm(R, np.array(axis, float))
        for part, radius, along, long in drives.along(joint):
            put({'board': 'inv_', 'motor': 'drive_', 'gear': 'gear_'}[part] + joint,
                ('drum', c + a * along, a, radius, long / 2.0), parent)


def _gimbals(put, fr):
    """The pelvis's boom and the hips' gimbals."""
    from machine import blas
    from machine.body import skeleton
    rot, p = fr['pelvis']
    boom = [p + blas.mm(rot, np.array(q, float)) for q in skeleton.BOOM[1]]
    for k, (a, b) in enumerate(zip(boom, boom[1:])):
        put('bone_pelvis>pelvis' + '+' * k, ('tube', a, b, skeleton.BOOM[0]), 'pelvis')
    for side in ('left_', 'right_'):
        s = 1.0 if side == 'left_' else -1.0
        for stage in ('hip_yaw', 'hip_roll'):
            rot, p = fr[side + stage]
            tubes, rings = skeleton.gimbal(stage)
            on = [('tube', p + blas.mm(rot, np.array((s * a[0],) + a[1:])), p + blas.mm(rot, np.array(
                (s * b[0],) + b[1:])), r) for a, b, r in tubes] + [
                ('drum', p + blas.mm(rot, np.array((s * c[0],) + c[1:])), blas.mm(rot, np.eye(3)['xyz'.index(axis)]),
                 r, half) for c, axis, r, half in rings]
            for k, part in enumerate(on):
                put('gimbal_' + side + stage + '+' * k, part, side + stage)


def _bones(put, fr):
    """The segments' carbon tubes, a hung one by its runs."""
    from machine import blas
    from machine.body import figure, skeleton
    for seg in figure.SEGMENTS:
        if seg[1] is None or seg[1] in skeleton.TRUNK:
            continue
        bare = seg[1].split('_', 1)[-1] if seg[1].startswith(('left_', 'right_')) else seg[1]
        if bare not in TUBE_R:
            continue
        Rp, pp = fr[seg[1]]
        if seg[0].endswith('upper_arm'):
            pp = pp + blas.mm(Rp, np.array([0.0, GIRDLE_Y, 0.0]))
        name = 'bone_%s>%s' % (seg[1], seg[0])
        if bare in skeleton.HUNG:
            s = 1.0 if seg[1].startswith('left_') else -1.0
            for k, (a, b, r) in enumerate(skeleton.runs(bare, s)):
                put(name + '+' * k, ('tube', pp + blas.mm(Rp, np.array(a)), pp + blas.mm(Rp, np.array(b)), r), seg[1])
        else:
            put(name, ('tube', pp, fr[seg[0]][1], TUBE_R[bare]), seg[1])


def _rod(put, fr, kind, joint, angles):
    """One joint's bent rod, from its crank's pin to its ball."""
    from machine import blas
    from machine.body import drives, figure, linkage
    rod, side = linkage.RODS[kind][0], joint[:-len(kind)]
    seg = next(s for s in figure.SEGMENTS
               if side + linkage.ROD_AT[kind][0] in [j for j, *_ in s[2]])
    up, ahead, r, t0 = rod[:4]
    s, (x, by, bz) = (-1.0 if side == 'right_' else 1.0), linkage.ball(kind)
    on = (drives.mount(joint) or (seg[1],))[0]
    if on == seg[0]:
        Rp, pp = fr[seg[0]]
        hub = pp + blas.mm(Rp, np.array([s * linkage.ROD_AT[kind][1], up, ahead]))
        Rj, pj = fr[seg[1]]
        ball = pj + blas.mm(Rj, np.array(seg[3], float) + np.array([s * x, by, bz]))
    else:
        Rp, pp = fr[seg[1]]
        hub = pp + blas.mm(Rp, np.array(seg[3], float)
                         + np.array([s * linkage.ROD_AT[kind][1], up, ahead]))
        Rj, pj = fr[seg[0]]
        ball = pj + blas.mm(Rj, np.array([s * x, by, bz]))
    t = t0 + linkage.crank(joint, *linkage.turns(joint, angles))
    pin = hub + blas.mm(Rp, np.array([0.0, -r * math.cos(t), r * math.sin(t)]))
    bend = np.array(linkage.bent(kind, pin, ball, s * Rp[:, 0], s))
    put('rod_' + joint, ('tube', pin, bend, linkage.ROD_R), on)
    put('rod_' + joint + '+', ('tube', bend, ball, linkage.ROD_R), on)


def _planar(put, fr, joint, angles):
    """One joint's four-bar: its rod, its crank and its horn."""
    from machine import blas
    from machine.body import drives, linkage
    on = (drives.mount(joint) or ('pelvis',))[0]
    R, p = fr[on]
    crank, horn, pin, ball = (p + blas.mm(R, np.array(q)) for q in linkage.four_bar(joint, angles))
    put('rod_' + joint, ('tube', pin, ball, linkage.ROD_R), on)
    put('crank_' + joint, ('tube', crank, pin, linkage.PLATE_R), on)
    put('horn_' + joint, ('tube', horn, ball, linkage.PLATE_R), joint)


def _holders(put, fr):
    """The trunk's frame, each side's holders and the collars on its hung bones."""
    from machine import blas
    from machine.body import skeleton
    for k, (frame, shape) in enumerate(skeleton.trunk()):
        put('frame_%s%s' % (frame, '+' * k), _shaped(shape, *fr[frame]), frame)
    for side in ('left_', 'right_'):
        for k, (name, on, shape) in enumerate(skeleton.held(side)):
            put('held_%s%s' % (name, '+' * k), _shaped(shape, *fr[on]), on)
        for seg in skeleton.HUNG:
            R, p = fr[side + seg]
            for k, (at, r, half) in enumerate(skeleton.collars(side, seg)):
                put('collar_%s%s%s' % (side, skeleton.HUNG[seg][2][k][0], '+' * k),
                    ('drum', p + blas.mm(R, np.array(at)), R[:, 0], r, half), side + seg)


def parts(angles):
    """{name: ('drum', centre, axis, radius, half) | ('tube', a, b, radius)}, world, and the
    segment each rides."""
    from machine import blas
    from machine.body import drives, linkage
    fr, out, rides = _frames(angles), {}, {}

    def put(name, part, on):
        out[name], rides[name] = part, on
    _drummed(put, fr)
    _gimbals(put, fr)
    _bones(put, fr)
    for kind in linkage.RODS:
        for joint in linkage.joints(kind):
            _rod(put, fr, kind, joint, angles)
    for joint, (seg, at, _kg, radius, faces) in drives.boards().items():
        R, p = fr[seg]
        put('board_' + joint, ('drum', p + blas.mm(R, np.array(at, float)), blas.mm(R, np.eye(3)['xyz'.index(faces)]), radius,
                               drives.tall(joint) / 2.0), seg)
    for joint in [j for kind in linkage.PLANAR for j in linkage.joints(kind)]:
        _planar(put, fr, joint, angles)
    _holders(put, fr)
    return out, rides


def part_points(part, n=12):
    """Points over a part's surface or axis, and the radius they stand for."""
    from machine import blas
    if part[0] == 'tube':
        _k, a, b, r = part
        return a + np.linspace(0.0, 1.0, n)[:, None] * (b - a), r
    _k, c, ax, r, half = part
    w = np.array([1.0, 0.0, 0.0]) if abs(ax[0]) < ALONG else np.array([0.0, 1.0, 0.0])
    u = np.cross(ax, w)
    u /= blas.norm(u)
    v = np.cross(ax, u)
    t = np.linspace(0.0, 2.0 * np.pi, 16, endpoint=False)
    ring = np.cos(t)[:, None] * u + np.sin(t)[:, None] * v
    return np.concatenate([c + s * half * ax + f * r * ring for s in (-1.0, 0.0, 1.0)
                           for f in (1.0, 0.5)]), 0.0


def gap(points, part):
    """The least distance of `points` outside `part`, m: under 0 inside."""
    from machine import blas
    if part[0] == 'tube':
        _k, a, b, r = part
        ab = b - a
        t = np.clip(blas.mm(points - a, ab) / max(blas.mm(ab, ab), 1e-12), 0.0, 1.0)
        return float((np.linalg.norm(points - (a + t[:, None] * ab), axis=1) - r).min())
    _k, c, ax, r, half = part
    d = points - c
    along = blas.mm(d, ax)
    radial = np.linalg.norm(d - along[:, None] * ax, axis=1)
    out_a, out_r = np.abs(along) - half, radial - r
    return float(np.where((out_a > 0) & (out_r > 0), np.hypot(out_a, out_r),
                          np.maximum(out_a, out_r)).min())


def _one_linkage(a, b):
    """Whether two parts are one rod's halves, or a crank, a horn and a rod of one joint's."""
    if a.startswith('rod_') and a.rstrip('+') == b.rstrip('+'):
        return True
    return {a.split('_', 1)[0], b.split('_', 1)[0]} <= {'crank', 'horn', 'rod'} and (
        a.split('_', 1)[1].rstrip('+') == b.split('_', 1)[1].rstrip('+'))


def _mates(a, b, rides):
    """Whether one part is a crank, a horn or a holder and the other its own drive, or on its segment."""
    for starts, halves in ((('crank_', 'horn_'), ''), (('held_', 'collar_', 'frame_'), '+')):
        own = [x for x in (a, b) if x.startswith(starts)]
        name = own[0].split('_', 1)[1] if own else ''
        if own and (rides[a] == rides[b] or (b if own[0] == a else a) == 'drive_' + (name.rstrip(halves) if halves else name)):
            return True
    return False


def _clamped(bone, drum, rides):
    """Whether a bone holds a drum: one on its segment or on a joint at either of its ends."""
    from machine.body import figure, skeleton
    joints = {s[0]: [j for j, *_ in s[2]] for s in figure.SEGMENTS}
    root, tip = bone[len('bone_'):].rstrip('+').split('>')
    bare = root.split('_', 1)[-1] if root.startswith(('left_', 'right_')) else root
    if bare in skeleton.HUNG:
        # Hung, a bone holds only the drums it clamps and those on its own segment.
        side = root[:root.index('_') + 1]
        return (rides[drum] == root or drum[len('drive_'):] in
                [side + j for j, _part, _y in skeleton.HUNG[bare][2]])
    return (rides[drum] == root or drum[len('drive_'):] in joints[root] + joints[tip])


def _neighbours(a, b, rides):
    """(whether two parts ride one segment, whether they ride neighbours): a stage is its segment's here."""
    from machine.body import figure
    parent: dict[Any, Any] = {s[0]: s[1] for s in figure.SEGMENTS}
    stage = {j: s[0] for s in figure.SEGMENTS for j, *_ in s[2][:-1]}
    sa, sb = stage.get(rides[a], rides[a]), stage.get(rides[b], rides[b])
    return sa == sb, parent.get(sa) == sb or parent.get(sb) == sa


def _gimballed(a, b):
    """Whether two parts of one segment are a gimbal's members, or one and its hip's drum, bolted together."""
    gimbals = [x.startswith('gimbal_') for x in (a, b)]
    return all(gimbals) or any(gimbals) and any(drives_hip(x) for x in (a, b))


def _bone_held(a, b, rides):
    """Whether a bone is bolted to the other part: a drum it clamps, the ankle's cross (its pins in the tibia's clevis and
    the foot's cheeks), a bone it meets at a joint."""
    kinds = (a.split('_', 1)[0], b.split('_', 1)[0])
    if 'bone' not in kinds:
        return False
    if 'drive' in kinds:
        return _clamped(*((a, b) if kinds[0] == 'bone' else (b, a)), rides)
    if any(x.startswith('held_') and x.rstrip('+').endswith('_cross') for x in (a, b)):
        return True
    if kinds != ('bone', 'bone'):
        return False
    ends_a, ends_b = (set(x[len('bone_'):].rstrip('+').split('>')) for x in (a, b))
    return bool(ends_a & ends_b)


def _bolted(a, b, rides, parts_):
    """Whether two parts are not a pair: in segments neither the same nor neighbours - their
    shells keep them apart, and the physics collides those - unless one is a rod, which no shell
    holds; a bone and a drum on its segment or on a joint at either of its ends, two bones meeting
    at a joint."""
    a, b = _stack(a), _stack(b)
    if a == b or _one_linkage(a, b) or _mates(a, b, rides):
        return True
    same, beside = _neighbours(a, b, rides)
    if same and _gimballed(a, b):
        return True
    if not same and not beside and not a.startswith('rod_') and not b.startswith('rod_'):
        return True
    return _bone_held(a, b, rides)


def _stack(name):
    """A stack's part (`drives.along`) by its drive's name: its gearbox and its inverter its
    motor's."""
    return 'drive_' + name.split('_', 1)[1] if name.startswith(('gear_', 'inv_')) else name


def drives_hip(name):
    """Whether a part is a hip's drive's drum, its gimbal's to carry."""
    return name.startswith(('drive_left_hip', 'drive_right_hip'))


def clearances(worst=10, csv=None):
    """[(gap m, a, b, pose)]: each pair's least gap over the poses, closest first."""
    best = {}
    for name, angles in poses(csv):
        parts_, rides = parts(angles)
        names = sorted(parts_)
        for i, a in enumerate(names):
            pa, ra = part_points(parts_[a])
            if a.startswith('rod_'):
                pa = pa[np.linalg.norm(pa - pa[-1 if a.endswith('+') else 0], axis=1)
                        > END_KEEP_M]
            for b in names[i + 1:]:
                if _bolted(a, b, rides, parts_):
                    continue
                pb = pa
                if b.startswith('rod_'):
                    end = parts_[b][2 if b.endswith('+') else 1]
                    pb = pa[np.linalg.norm(pa - end, axis=1) > END_KEEP_M]
                g = gap(pb, parts_[b]) - ra if len(pb) else 1.0
                if (a, b) not in best or g < best[(a, b)][0]:
                    best[(a, b)] = (g, name)
    return sorted((g, a, b, pose) for (a, b), (g, pose) in best.items())[:worst]


def drawn(dressed):
    """{joint: m}: each drum's, board's and rod's worst reach past the robot's drawn shell (`dressed`
    False) or past its clothes and its skin where they leave it bare, standing - its drives' covers
    (`drums.covers`) of both."""
    from machine import blas
    from coaxial.graphics import gynoid
    from coaxial.graphics.shapes import excess, ringed
    from machine.body import figure
    stand = figure.stand()
    body = gynoid.body(dressed=dressed)
    frames = body.frames_at(stand)
    worn = [(rings, turn, spot) for part, frame in zip(body.parts, frames) if frame is not None
            for rings in [ringed(part[5])] if rings is not None for turn, spot in [frame]]
    parts_, _rides = parts(stand)
    out = {}
    for name, part in parts_.items():
        if not name.startswith(('drive_', 'gear_', 'inv_', 'board_', 'rod_', 'gimbal_', 'frame_')):
            continue
        name = _stack(name)
        points, radius = part_points(part)
        best = np.full(len(points), np.inf)
        for rings, turn, spot in worn:
            best = np.minimum(best, excess(blas.mm(points - spot, turn), rings))
        key = name.split('_', 1)[1] if name.startswith('drive_') else name
        out[key] = max(out.get(key, -1.0), float(best.max() + radius))
    return out


def _past():
    """The drives past the robot's skin, its shell and its clothes, standing, mm, the furthest first."""
    from machine.body import drives, figure
    from tools.sim.strides import out_mm
    stand = figure.stand()
    row = dict({j: stand.get(j, 0.0) for j in figure.JOINTS},
               **{'%s_%s' % (s[0], a): 0.0 for s in figure.SEGMENTS for a in 'xyz'})
    reach = sorted(((out_mm(row, [j]), drives.kind(j), drives.of(j)[0]) for j in figure.JOINTS
                    if j.startswith(('left_', 'spine', 'waist', 'neck', 'head'))
                    and not drives.passive(j)), reverse=True)
    print('drives past the robot\'s skin standing, mm: ' + ', '.join(
        '%s %s %+.0f' % (k, s, r) for r, k, s in reach if r > -1e9))
    for dressed, what in ((False, 'its shell'), (True, 'its clothes')):
        got = drawn(dressed)
        print('drives past %s standing, mm: ' % what + ', '.join(
            '%s %+.0f' % (j, v * 1e3) for j, v in sorted(got.items(), key=lambda kv: -kv[1])
            if j.startswith(('left_', 'board_left', 'rod_left', 'spine', 'waist', 'neck', 'head'))
            and v > -TOLD_M))


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--worst', type=int, default=12, help='the closest pairs shown')
    parser.add_argument('--csv', help='poses from a recording (R, recordings/*.csv)')
    args = parser.parse_args(argv)
    wrong = [(j, w) for j, _what, w in outputs() if w]
    print('drives turning what they drive from their gearbox: %d wrong' % len(wrong))
    for joint, w in wrong:
        print('  %-16s %s' % (joint, '; '.join(w)))
    print('rods: stroke, transmission at worst in / out, lever')
    for kind, (lo, hi), mi, mo, l0, l1 in rods():
        print('  %-10s %+4.0f..%+3.0f deg  %4.1f / %4.1f deg  %.2f-%.2f' % (kind, lo, hi, mi, mo,
                                                                         l0, l1))
    _past()
    from tools.sim import seams
    seams.main()
    print('closest pairs over %d poses, mm:' % len(poses(args.csv)))
    for g, a, b, pose in clearances(args.worst, args.csv):
        print('  %+6.0f  %-26s %-26s %s' % (g * 1e3, a, b, pose))
    return 0


if __name__ == '__main__':
    sys.exit(main())
