#!/usr/bin/env python3
"""The robot's moves and a human's takes drawn alike: a strip of stick figures, a film, a pose a row.

    python tools/sim/strip.py --take "Stand To Sit.fbx" --png human.png            # a human's take, a frame each --every s
    python tools/sim/strip.py --errand sit_chair --at -0.7 2.6 4.712 --rise --since 19 --png sit.png --gif sit.gif
    python tools/sim/strip.py --stunt chair_behind sit_chair --beside "Stand To Sit.fbx" --png both.png
    python tools/sim/strip.py --errand lie_bed --at -0.1 1.4 4.712 --fbx lie.fbx   # the robot's own as a take (`fbx.wrote`)
    times, joints = fbx.take(path)                 # or fbx.joints(rows) of strip.errand / strip.stunt
    poses = strip.posed(times, joints)             # a frame a dict: trunk, arms off plumb, elbows, knees, deg
    strip.sheet(strip.drawn(times, joints, picks)).save('strip.png')

A take and the robot's look's rows are joints' places by HumanIK's names (`tools.sim.fbx`), so one pen draws both: a
frame the figure from its side and its front as it heads then - its trunk white, its left arm orange and its right
blue, its legs their pale - over the floor's line, the furniture's boxes where the robot runs among them, the second
and what the robot is doing over it. The poses a row are what the eye judges a move by, a human's the reference: the
trunk's pitch, each upper arm and forearm off plumb along the body's way (ahead +) and out from it, the elbows and
the knees. A human sitting down keeps the upper arms within 20 deg of plumb while the trunk leans 45, the hands
coming onto the thighs, left and right 10-20 deg and 0.4 s apart.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from coaxial.model.blocks import numpy as np  # behind the OpenBLAS cap
from tools.sim.house import PROPPED

#: A frame's panel, px, and its scale, px a metre; the film's frames a second.
PANEL, SCALE, FILM_HZ = (230, 300), 150.0, 10.0
#: A thing is drawn within this of the robot, m; the head's middle over its joint, m.
DRAWN_M, HEAD_UP_M = 1.3, 0.09
#: The robot has risen at this share of its height; a figure's toes this far behind its way are its heels, m; a stunt's
#: most, s.
RISEN, BEHIND_M, STUNT_S = 0.85, 0.05, 30.0
#: The figure's chains by HumanIK's names and their colours; the ground, the floor's line, the label, a box.
CHAINS = ((('Hips', 'Spine', 'Neck', 'Head'), (232, 232, 232)),
          (('LeftArm', 'LeftForeArm', 'LeftHand'), (255, 120, 60)), (('RightArm', 'RightForeArm', 'RightHand'), (80, 200, 255)),
          (('LeftUpLeg', 'LeftLeg', 'LeftFoot', 'LeftToeBase'), (255, 190, 150)),
          (('RightUpLeg', 'RightLeg', 'RightFoot', 'RightToeBase'), (150, 220, 255)))
GROUND, FLOOR, LABEL, BOX = (12, 12, 16), (70, 70, 70), (255, 255, 0), (90, 110, 90)
#: The rises a seat or a bed is left by, and what the robot is doing once an errand has it there.
RISES = {'sit_chair': ('rise_chair', 'seated'), 'lie_bed': ('rise_bed', 'bed_rest')}
#: A pose's columns, a row's order.
POSE = ('trunk', 'arm_l', 'arm_r', 'out_l', 'out_r', 'fore_l', 'fore_r', 'elbow_l', 'elbow_r', 'knee_l', 'knee_r')


def _row(g, stage):
    """The robot's look's row now (`humanoid_keys.row`), `stage` what it is doing: its joints' angles and places."""
    from machine.body.figure import JOINTS
    from terminal.views.humanoid_keys import HEADER, row
    world, d = g['world'], g['world'].data
    angles = {j: math.degrees(float(d.qpos[world.qadr[i]])) for i, j in enumerate(JOINTS)}
    now = {'t': g['t'], 'stage': stage, 'speed': float(d.qvel[2]), 'phase': 0.0, 'loads': tuple(float(v) for v in g['loads']),
           'where': tuple(d.qpos[0:3].tolist()), 'turn': tuple(d.qpos[3:7].tolist()), 'angles': angles, 'set': angles,
           'watts': world.drawn()}
    return dict(zip(HEADER, row(now, 60.0)))


def _boxes(g):
    """The furniture's boxes now, [(8, 3) corners]: every box of the world's that is the robot's furniture's."""
    from machine import blas
    from tools.sim.house_watch import FURNITURE, named
    m, d, box = g['world'].model, g['world'].data, g['world']._mj.mjtGeom.mjGEOM_BOX
    signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
    return [d.geom_xpos[i] + blas.mm(signs * m.geom_size[i], d.geom_xmat[i].reshape(3, 3).T)
            for i in range(m.ngeom) if m.geom_type[i] == box and named(m, i, FURNITURE)]


def followed(s, seconds, ended=None, then=None):
    """(rows, boxes a row) of session `s` followed `seconds` at the film's rate, a row's stage its errand's phase and
    what the robot is doing: to its fall, or `ended(g)`; `then(g)` called a pass, what it returns true ends it too."""
    from machine.process import sprung, worker
    g, rows, boxes = s['g'], [], []
    t0, told = g['t'], -1.0
    while g['t'] - t0 < seconds and s['fallen_at'] is None and not (ended and ended(s['g'])):
        worker.stepped(s)
        g = s['g']
        if then and then(g):
            break
        if g['t'] - told >= 1.0 / FILM_HZ:
            told, er = g['t'], g.get('_errand')
            rows.append(dict(_row(g, '%s/%s' % (er['phase'] if er else '-', sprung.doing(g))), t=g['t'] - t0))
            boxes.append(_boxes(g))
    return rows, boxes


def errand(verb, at, rise=False, seconds=60.0):
    """(rows, boxes) of the robot's errand `verb` from the lodge's spot `at` (x, z, heading rad): to its seat or bed
    and 3 s on, its rise said then and followed till it stands where `rise`."""
    from machine.law import modal
    from machine.process import sprung, worker
    from tools.sim.house_watch import Watch
    w, state = Watch(*at), {'there': None, 'risen': None}
    said, there = RISES.get(verb, (None, None))
    worker.apply(w.s, {'say': verb})
    t0 = w.g['t']

    def then(g):
        t, doing = g['t'] - t0, sprung.doing(g)
        if state['there'] is None and doing == there and float(g['y'][modal.PROP]) > PROPPED:
            state['there'] = t
        if state['there'] is None or state['risen'] is not None or not t > state['there'] + 3.0:
            return (state['risen'] is not None and doing == 'rest' and t > state['risen'] + 2.0
                    and float(g['world'].data.qpos[1]) > RISEN * float(g['fr'][modal.H0]))
        if not rise:
            return True
        worker.apply(w.s, {'say': said})
        state['risen'] = t
        return (state['risen'] is not None and doing == 'rest' and t > state['risen'] + 2.0
                and float(g['world'].data.qpos[1]) > RISEN * float(g['fr'][modal.H0]))
    return followed(w.s, seconds, then=then)


def stunt(scene, verb, seconds=10.0):
    """(rows, boxes) of the robot's `verb` said in `scene` laid here (`scenarios`), `seconds` followed."""
    from machine.world import physics
    from machine.process import worker
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    worker.apply(s, {'scenario': scene})
    for _ in range(int(round(0.5 / worker.DT))):
        worker.stepped(s)
    worker.apply(s, {'say': verb})
    return followed(s, seconds)


def _ways(joints):
    """(the body's way, its left) a frame, (n, 3) each, level: across its shoulders, ahead where its toes lie."""
    across = (joints['LeftArm'] - joints['RightArm']) * np.array([1.0, 0.0, 1.0])
    across = across / np.maximum(np.linalg.norm(across, axis=1), 1e-9)[:, None]
    way = np.stack([across[:, 2], 0.0 * across[:, 0], -across[:, 0]], axis=1)
    toes = 0.5 * (joints['LeftToeBase'] + joints['RightToeBase']) - joints['Hips']
    turned = np.where((way * toes).sum(axis=1) < -BEHIND_M, -1.0, 1.0)[:, None]
    return way * turned, across * turned


def posed(times, joints):
    """A frame a dict of POSE, deg: the trunk's pitch (ahead +); each upper arm and forearm off plumb along the body's
    way (ahead +), each upper arm out from the body; the elbows' and the knees' bend."""
    way, _left = _ways(joints)

    def off(a, b):
        v = joints[b] - joints[a]
        return np.degrees(np.arctan2((v * way).sum(axis=1), -v[:, 1]))

    def out(a, b):
        v = joints[b] - joints[a]
        return np.degrees(np.arctan2(np.abs((v * _left).sum(axis=1)), -v[:, 1]))

    def bend(a, b, c):
        u, v = joints[a] - joints[b], joints[c] - joints[b]
        cos = (u * v).sum(axis=1) / np.maximum(np.linalg.norm(u, axis=1) * np.linalg.norm(v, axis=1), 1e-9)
        return 180.0 - np.degrees(np.arccos(np.clip(cos, -1.0, 1.0)))
    trunk = joints['Neck'] - joints['Hips']
    cols = [np.degrees(np.arctan2((trunk * way).sum(axis=1), trunk[:, 1]))]
    cols += [off(s + 'Arm', s + 'ForeArm') for s in ('Left', 'Right')] + [out(s + 'Arm', s + 'ForeArm') for s in ('Left', 'Right')]
    cols += [off(s + 'ForeArm', s + 'Hand') for s in ('Left', 'Right')]
    cols += [bend(s + 'Arm', s + 'ForeArm', s + 'Hand') for s in ('Left', 'Right')]
    cols += [bend(s + 'UpLeg', s + 'Leg', s + 'Foot') for s in ('Left', 'Right')]
    return [dict(zip(POSE, (float(c[i]) for c in cols))) for i in range(len(times))]


def table(times, poses, picks, labels=None):
    """Lines: a picked frame a row of its POSE, deg, what the robot was doing where `labels` has it."""
    lines = ['    s ' + ' '.join('%7s' % name for name in POSE)]
    return lines + ['%5.2f ' % times[i] + ' '.join('%+7.0f' % poses[i][name] for name in POSE)
                    + ('  ' + labels[i] if labels else '') for i in picks]


def picked(times, since=0.0, until=math.inf, every=0.5):
    """The frames' indices `every` s from `since` to `until`."""
    picks, due = [], since
    for i, t in enumerate(times):
        if since <= t <= until and t >= due - 1e-9:
            picks.append(i)
            due = t + every
    return picks


def _viewed(pen, at, joints, i, boxes):
    """The figure of frame `i` drawn by `pen`, `at` a place's pixel in its view: the furniture's `boxes`, its chains, its head."""
    for pts in ([at(c) for c in corners] for corners in boxes):
        pen.rectangle([min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts)],
                      outline=BOX)
    for chain, colour in CHAINS:
        pen.line([at(joints[j][i]) for j in chain if j in joints], fill=colour, width=3)
    x, y = at(joints['Head'][i] + np.array([0.0, HEAD_UP_M, 0.0]))
    pen.ellipse([x - 9, y - 9, x + 9, y + 9], outline=CHAINS[0][1])


def drawn(times, joints, picks, labels=None, boxes=None):
    """A picture a picked frame: the figure from its side and its front as it heads, `boxes` its furniture's then. The panel is
    known(form: the ground line over its foot, the head, the words, px)."""
    from machine import blas
    from PIL import Image, ImageDraw
    way, left = _ways(joints)
    w, h = PANEL
    floor = float(min(joints[s + 'ToeBase'][:, 1].min() for s in ('Left', 'Right')))
    pictures = []
    for i in picks:
        image = Image.new('RGB', (2 * w, h), GROUND)
        pen = ImageDraw.Draw(image)
        origin = joints['Hips'][i] * np.array([1.0, 0.0, 1.0]) + np.array([0.0, floor, 0.0])
        near = [corners for corners in (boxes[i] if boxes else ())
                if blas.norm((corners.mean(axis=0) - origin)[[0, 2]]) < DRAWN_M]
        for view, (axis, name) in enumerate(((way[i], 'side'), (-left[i], 'front'))):
            def at(p, view=view, axis=axis, origin=origin):
                return (view * w + 0.5 * w + SCALE * float(blas.mm(p - origin, axis)), h - 22.0 - SCALE * float(p[1] - floor))
            pen.line([(view * w, h - 22), (view * w + w, h - 22)], fill=FLOOR)
            _viewed(pen, at, joints, i, near)
            pen.text((view * w + 4, h - 14), name, fill=FLOOR)
        pen.text((4, 3), '%.1f s  %s' % (times[i], labels[i] if labels else ''), fill=LABEL)
        pictures.append(image)
    return pictures


def sheet(pictures, columns=4):
    """The pictures laid `columns` a row, one image."""
    from PIL import Image
    w, h = pictures[0].size
    columns = min(columns, len(pictures))
    out = Image.new('RGB', (columns * w, -(-len(pictures) // columns) * h))
    for k, picture in enumerate(pictures):
        out.paste(picture, ((k % columns) * w, (k // columns) * h))
    return out


def _followed(args):
    """(the times, the joints, the robot's rows, its furniture's boxes, each frame's stage) of the take, or of the robot's own
    errand or stunt; the last three None of a take."""
    from tools.sim import fbx
    if args.take:
        times, joints = fbx.take(args.take)
        return times - times[0], joints, None, None, None
    rows, boxes = (errand(args.errand, tuple(args.at), args.rise, args.seconds) if args.errand
                   else stunt(args.stunt[0], args.stunt[1], min(args.seconds, STUNT_S)))
    times, joints = fbx.joints(rows)
    return times, joints, rows, boxes, [r['stage'] for r in rows]


def _beside(args, count):
    """A human's take as `count` frames over its length: its poses' table told, its strip where one is written."""
    from tools.sim import fbx
    t2, j2 = fbx.take(args.beside)
    t2 = t2 - t2[0]
    p2 = picked(t2, 0.0, math.inf, max(float(t2[-1]) / max(count, 1), 1e-3))[:count]
    print('\n'.join(table(t2, posed(t2, j2), p2)))
    return [sheet(drawn(t2, j2, p2, [os.path.basename(args.beside)] * len(t2)), args.columns)] if args.png else []


def _stacked(sheets, path):
    """The strips `sheets` one under the other, written at `path`."""
    from PIL import Image
    whole = Image.new('RGB', (max(s.size[0] for s in sheets), sum(s.size[1] for s in sheets)))
    for k, part in enumerate(sheets):
        whole.paste(part, (0, sum(s.size[1] for s in sheets[:k])))
    whole.save(path)


def main(argv=None):
    from tools.sim import fbx
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--take', help='a human\'s take, an FBX')
    p.add_argument('--errand', help='the robot\'s errand from a lodge spot: sit_chair, lie_bed, exit_door')
    p.add_argument('--at', nargs=3, type=float, default=(-0.7, 2.6, 4.712), metavar=('X', 'Z', 'YAW'), help='the spot')
    p.add_argument('--rise', action='store_true', help='its rise said 3 s after it sits or lies, followed till it stands')
    p.add_argument('--stunt', nargs=2, metavar=('SCENE', 'VERB'), help='a verb said in a scene laid here')
    p.add_argument('--seconds', type=float, default=60.0, help='followed this long at most')
    p.add_argument('--since', type=float, default=0.0, help='the strip from this second')
    p.add_argument('--until', type=float, default=math.inf, help='and to this')
    p.add_argument('--every', type=float, default=0.5, help='a frame of the strip each this many s')
    p.add_argument('--beside', help='a human\'s take drawn under it, as many frames over its length')
    p.add_argument('--columns', type=int, default=4, help='the strip\'s frames a row')
    p.add_argument('--png', help='the strip written here')
    p.add_argument('--gif', help='the film written here, every frame in the window')
    p.add_argument('--fbx', help='the robot\'s own written a take here (`fbx.wrote`)')
    args = p.parse_args(argv)
    times, joints, rows, boxes, labels = _followed(args)
    picks = picked(times, args.since, args.until, args.every)
    print('\n'.join(table(times, posed(times, joints), picks, labels)))
    sheets = [sheet(drawn(times, joints, picks, labels, boxes), args.columns)] if args.png else []
    if args.beside:
        sheets += _beside(args, len(picks))
    if args.png:
        _stacked(sheets, args.png)
    if args.gif:
        film = drawn(times, joints, picked(times, args.since, args.until, 1.0 / FILM_HZ), labels, boxes)
        film[0].save(args.gif, save_all=True, append_images=film[1:], duration=int(1e3 / FILM_HZ), loop=0)
    if args.fbx and rows:
        fbx.wrote(args.fbx, rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
