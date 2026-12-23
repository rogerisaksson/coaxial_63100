#!/usr/bin/env python3
"""The robot's floor scoot's lean: pelvis, feet and fists each side at its sit, held, each back stroke.

    python tools/sim/scoot_lean.py              # four starts side by side on the relay
    python tools/sim/scoot_lean.py 0.7          # one start, its JSON line

Said scoot_floor `at` s after the robot stands, then S held 8 s. At the robot's sit's end (floor_rest's first
pass), held (12 s after the say) and each back stroke's set (both feet down, the stroke's first pass): the robot's
pelvis's tilt and its trunk's (its left side up, deg), the robot's centre of mass out from the robot's
pelvis's middle line (m, left +), each side's leg joints sensed and commanded (deg), feet's and fists' places in
the robot's pelvis's frame (ahead, out from its middle line, m) and their loads (shares of the robot's
weight), the seat's.
"""
import json
import math
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The robot's leg's joints, each side.
LEG = ('hip', 'hip_roll', 'hip_yaw', 'knee', 'ankle_roll')
#: The starts compared, s after the robot stands.
STARTS = ('0.5', '0.7', '0.9', '1.0')
#: The robot's sit's span after the say, then S held, s.
SIT_S, BACK_S = 12.0, 8.0


class _Snaps:

    """The robot's snapshots as it sits and scoots: its pelvis's and its trunk's tilt, its mass aside, each side's leg, foot,
    fist and loads, off its pelvis along and across the way it faces."""

    def __init__(self, g):
        from machine.senses import edge
        self.g, self.d = g, g['world'].data
        m = g['world'].model
        self.ids = {n: m.body(n).id for n in ('pelvis', 'torso', 'left_hand', 'right_hand', 'left_foot', 'right_foot')}
        self.skin, self.taken = {n: i for i, n in enumerate(edge.SKIN)}, []

    def body_tilt(self, body):
        """How far a body's side leans off level, deg."""
        side = float(self.d.xmat[self.ids[body]].reshape(3, 3)[1, 0])
        return round(math.degrees(math.asin(max(-1.0, min(1.0, side)))), 1)

    def off_pelvis(self, body):
        """A body's place off the pelvis, m."""
        return self.d.xpos[self.ids[body]] - self.d.xpos[self.ids['pelvis']]

    def take_snap(self, tag):
        """The robot now, kept as `tag`."""
        from machine import blas
        from coaxial.model.blocks import numpy as np
        from machine.body.figure import JOINTS
        from machine.law import modal
        from machine.senses import edge
        g, d, skin = self.g, self.d, self.skin
        ahead = d.xmat[self.ids['pelvis']].reshape(3, 3)[:, 2] * np.array([1.0, 0.0, 1.0])
        ahead /= blas.norm(ahead)
        left = np.cross(np.array([0.0, 1.0, 0.0]), ahead)
        q = np.degrees(g['sense'][edge.Q])
        cmd = (g.get('played') or {}).get('cmd')
        touch = np.linalg.norm(g['sense'][edge.TOUCH].reshape(-1, 3), axis=1) / float(g['fr'][modal.WEIGHT])
        out: dict[str, Any] = {'tag': tag, 't': round(g['t'], 2), 'pelvis': self.body_tilt('pelvis'), 'torso': self.body_tilt('torso'),
               'com': round(float(blas.mm(d.subtree_com[0] - d.xpos[self.ids['pelvis']], left)), 3),
               'seat': round(float(touch[skin['pelvis']]), 2)}
        for side, sign in (('left', 1.0), ('right', -1.0)):
            foot, fist = self.off_pelvis(side + '_foot'), self.off_pelvis(side + '_hand')
            out[side] = {j: [round(float(q[JOINTS.index(side + '_' + j)]), 1),
                             None if cmd is None else round(float(cmd[JOINTS.index(side + '_' + j)]), 1)] for j in LEG}
            out[side]['foot'] = [round(float(blas.mm(foot, ahead)), 2), round(sign * float(blas.mm(foot, left)), 2)]
            out[side]['fist'] = [round(float(blas.mm(fist, ahead)), 2), round(sign * float(blas.mm(fist, left)), 2)]
            out[side]['loads'] = [round(float(touch[skin[side + '_foot']] + touch[skin[side + '_toes']]), 2),
                                  round(float(touch[skin[side + '_hand']] + touch[skin[side + '_fingers']]), 2)]
        self.taken.append(out)


def run(at):
    """One start: the robot's snapshots as a dict."""
    from machine.law.se2 import doing
    from machine.moves import scoot
    from machine.process import worker
    from machine.world import physics
    from terminal.views import humanoid_keys as hk
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    g = s['g']
    snaps = _Snaps(g)
    worker.apply(s, {'scenario': 'flat'})
    for _ in range(int(round(at / worker.DT))):
        worker.stepped(s)
    worker.apply(s, {'say': 'scoot_floor'})
    t0 = g['t']
    while g['t'] < t0 + SIT_S and s['fallen_at'] is None:
        worker.stepped(s)
        if not snaps.taken and doing(g) == 'floor_rest':
            snaps.take_snap('sit_end')
    snaps.take_snap('held')
    keys = dict.fromkeys(('w', 's', 'a', 'd', 'q', 'e', 'shift'), False)
    keys['s'] = True
    worker.apply(s, {'twist': hk.twist(keys)})
    last, t1 = None, g['t']
    while g['t'] < t1 + BACK_S and s['fallen_at'] is None:
        worker.stepped(s)
        state = (g.get('played') or {}).get('state')
        phase = scoot.NAMED[int(state[0])] if state is not None else None
        if phase == 'stroke' and last == 'set':
            snaps.take_snap('set_%d' % (len(snaps.taken) - 1))
        last = phase
    return {'at': at, 'fallen': s['fallen_at'], 'snaps': snaps.taken}


def line(sn):
    """A snapshot a line, left beside right."""
    L, R = sn['left'], sn['right']
    pair = lambda j: '%s %+.0f/%+.0f' % (j, L[j][0], R[j][0])
    return ('  %-7s %5.2f pelvis %+5.1f torso %+5.1f com %+.3f | %s | foot L %s R %s fist L %s R %s | feet %.2f/%.2f '
            'fists %.2f/%.2f seat %.2f' % (sn['tag'], sn['t'], sn['pelvis'], sn['torso'], sn['com'],
                                           ' '.join(pair(j) for j in LEG), L['foot'], R['foot'], L['fist'], R['fist'],
                                           L['loads'][0], R['loads'][0], L['loads'][1], R['loads'][1], sn['seat']))


def relayed(starts):
    """Each start its own process on the relay's batons (`focus.relay`), its snapshots a line each."""
    from tools.dev import focus
    jobs = [focus.Job('at_%s' % a, [sys.executable, '-X', 'utf8', os.path.abspath(__file__), a], timeout=900.0)
            for a in starts]
    for job, text, _code, _s in focus.relay(jobs):
        got = next((ln for ln in reversed((text or '').splitlines()) if ln.startswith('{')), None)
        if not got:
            print(job.name, (text or '')[-300:], flush=True)
            continue
        r = json.loads(got)
        print('== %s fallen %s' % (job.name, r['fallen']), flush=True)
        for sn in r['snaps']:
            print(line(sn), flush=True)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) == 1:
        print(json.dumps(run(float(argv[0]))), flush=True)
    else:
        relayed(argv or STARTS)
    return 0


if __name__ == '__main__':
    sys.exit(main())
