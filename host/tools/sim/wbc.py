#!/usr/bin/env python3
"""The robot's stand on the whole-body stack (`machine.stack.wbc`) in a bus-free world: still, shoved.

    python tools/sim/wbc.py                      # 10 s still: drift, pressure, effort, its cost
    python tools/sim/wbc.py --polar 60 80 100    # a shove from each of 8 ways a force, the relay
    python tools/sim/wbc.py --one 80 90 -v       # one: N and way (0 the robot's left, 90 ahead), traced
    ... --no-wep                                 # no war emergency power
    ... --core | --wrench                        # the loop in C | the step within the bounds
    ... --core --wrench                          # that step in C (wbc_wrench.c)

A shove is `sprung.SHOVE_S` on the trunk at AT_S; the robot has stood if to the end its pelvis keeps
within HELD_DEG of upright and nothing but its soles touches the floor. The robot's ask is the capture
point's law (`law`) or a caller's; its steps are its latent loop's (`machine.process.sprung`).
"""
import argparse
import json
import math
import os
import sys
import time
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: Shoved at AT_S, judged TO_S later; fallen past HELD_DEG of the pelvis's tilt; a polar's
#: spread of shoves SPREAD_S apart.
AT_S, TO_S, HELD_DEG, SPREAD_S = 1.0, 3.0, 25.0, 0.035

#: The stand's law: the ZMP asked XI_K/omega past the capture point, away from
#: the soles' middle.
XI_K = 2.0

#: The drives' disturbance observers' bandwidth, rad/s (`--inner eso`, `--eso-wo`).
eso_wo = 100.0

#: The centre of mass's creep along the floor, mm/s, over a stand's last CREEP_S.
CREEP_S = 2.0

#: A trace's row once in this many passes; a polar's run's commit, GB.
TRACED, RUN_GB = 25, 0.6

#: The ways a polar shoves from, deg: 0 the robot's left, 90 ahead.
WAYS = tuple(range(0, 360, 45))

#: The drives' PD round the stack's reference and war emergency power, as the loop has them.
from machine.body.compile import G_M_S2 as G
from machine.process.sprung import LEAK_S, SERVO_SHARE, SHOVE_S, STANDING_KP, WEP_HOLD_S, WEP_S
from machine.law.impedance import LOW_M
from tools.sim import RUN_S

driven_names = ()


def law(s, st, mid):
    """The stack's ask standing: the capture point brought to `mid` (x, z)."""
    import numpy as np
    from machine.stack import wbc
    c, v = s['com'], s['vcom']
    omega = math.sqrt(G / max(LOW_M, c[1]))
    xi = c[[0, 2]] + v[[0, 2]] / omega
    p = xi + XI_K / omega * (xi - mid)
    acc = omega ** 2 * (c[[0, 2]] - p)
    return {'stance': (True, True), 'posture': st['posture'], 'turns': st['turns'],
            'com_acc': np.array([acc[0], wbc.HEIGHT_KD[0] * (st['height'] - c[1])
                                 - wbc.HEIGHT_KD[1] * v[1], acc[1]])}


def state(s):
    """Standing where the robot stands: its height, its posture and its turns kept."""
    return {'height': float(s['com'][1]), 'posture': s['q'].copy(),
            'turns': tuple(t['quat'].copy() for t in s['turns'])}


def loads(world, force):
    """Each sole's load now, N: the floor's contacts on its foot and toes, unfiltered."""
    m, d, out = world.model, world.data, [0.0, 0.0]
    if d.ncon:
        on = world.soles[m.geom_bodyid[d.contact.geom]].any(axis=1)
        for side in (0, 1):
            for i in on[:, side].nonzero()[0].tolist():
                world._mj.mj_contactForce(m, d, i, force)
                out[side] += float(force[0])
    return out


def touched(world, ours, robot_own):
    """The first of the robot's bodies but its soles (`ours`) that the floor or a thing on it
    touches - anything not the robot's own (`robot_own`) -, or None; its parts on each other are not
    counted."""
    d, m = world.data, world.model
    for a, b in d.contact.geom[:d.ncon].tolist():
        one, two = int(m.geom_bodyid[a]), int(m.geom_bodyid[b])
        for mine, other in ((one, two), (two, one)):
            if mine in ours and other not in robot_own:
                return m.body(mine).name
    return None


def _under(m, body, root):
    while body:
        if body == root:
            return True
        body = int(m.body_parentid[body])
    return False


class _Servos:

    """The drives under the stack: each leg's gain by its stance, war emergency power while a torque asks it, and a
    reference integrated from the stack's accelerations."""

    def __init__(self, world, body, wep):
        import numpy as np
        from machine.body.drives import kind
        from machine.body.figure import JOINTS
        from tools.sim.look import LEG_KINDS
        self.world, self.body = world, body
        self.free_kp, self.clamp = world.gains[:, 0].copy(), world.limit.copy()
        self.legs = [[i for i, j in enumerate(JOINTS) if j.startswith(side) and kind(j) in LEG_KINDS]
                     for side in ('left_', 'right_')]
        self.joints = np.flatnonzero(body.driven)
        self.hold, self.left = np.zeros(len(body.clamp)), WEP_S if wep else 0.0
        self.ref_q = world.data.qpos[body.qact].copy()
        self.ref_v = np.zeros(len(self.ref_q))

    def lay_servos(self, s, ask, out):
        """The pass's gains, limits and targets, off the robot sensed `s`, its `ask` and the step's `out`."""
        import numpy as np
        world, body = self.world, self.body
        for k, leg in enumerate(self.legs):
            world.gains[leg, 0] = self.free_kp[leg] * (STANDING_KP if ask['stance'][k] else 1.0)
        self.hold = np.where(out['over'], WEP_HOLD_S, np.maximum(0.0, self.hold - 0.001))
        self.left -= 0.001 * bool(self.hold.any())
        world.limit[self.joints] = np.where(self.hold > 0.0, body.wep, self.clamp[self.joints])
        leak = 0.001 / LEAK_S
        self.ref_v += out['qacc'][body.act] * 0.001 + leak * (s['v'][body.act] - self.ref_v)
        self.ref_q += self.ref_v * 0.001 + leak * (s['q'] - self.ref_q)
        world.target[body.driven] = self.ref_q


class _Stood:

    """What a stand comes to: its tilt, its drift, its torques' share of their top, its slack, whether it went down."""

    def __init__(self, world, body, s, seconds):
        import numpy as np
        from machine.body.figure import SEGMENTS
        m = world.model
        self.world, self.body, self.seconds, self.home = world, body, seconds, s['com'].copy()
        self.own = {i for i in range(m.nbody) if _under(m, i, m.body('pelvis').id)}
        self.ours = self.own - {m.body(seg[0]).id for seg in SEGMENTS if seg[0].endswith(('_foot', '_toes'))}
        self.tilt = self.drift = self.top = self.worst = 0.0
        self.down, self.settled, self.guarded, self.force = None, None, [0, 0, 0, 0, 0], np.zeros(6)

    def note_step(self, out):
        """The step's torques and slack."""
        import numpy as np
        self.guarded = [a + b for a, b in zip(self.guarded, out.get('guarded', self.guarded))]
        self.top = max(self.top, float(np.abs(out['tau'] / self.body.top).max()))
        self.worst = max([self.worst] + [float(sl.max()) for sl in out['slack'] if len(sl)])

    def note_pass(self, s, now):
        """The pass the world took to `now` s: True where the stand is over."""
        import numpy as np
        q = self.world.data.qpos[3:7]
        self.tilt = max(self.tilt, math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q[1] ** 2
                                                                                        + q[3] ** 2))))))
        self.drift = max(self.drift, float(np.linalg.norm((s['com'] - self.home)[[0, 2]])))
        if self.settled is None and now >= self.seconds - CREEP_S:
            self.settled = s['com'][[0, 2]].copy()
        self.down = self.down or touched(self.world, self.ours, self.own)
        return bool(self.tilt > HELD_DEG or s['com'][1] < 0.5 * self.home[1] or self.down)

    def stood_up(self, failed):
        """Whether the robot stood to the end: no step `failed`, none of it but its soles down, its pelvis upright."""
        return not failed and not self.down and self.tilt <= HELD_DEG

    def creep_mm_s(self, s):
        """The centre of mass's creep over the stand's last CREEP_S, mm/s, None where it never came to them."""
        import numpy as np
        if self.settled is None:
            return None
        return round(1e3 * (float(np.linalg.norm(s['com'][[0, 2]] - self.settled)) / CREEP_S), 2)


def _upright(inner):
    """(the world, the body) with the robot stood on its soles, its drives' own loop `inner`."""
    from machine.body import figure
    from machine.stack import wbc
    from machine.world import physics
    world, body = physics.World(), wbc.Body()
    pose = figure.stand()
    world.reset(pose)
    s = wbc.sense(body, world.data.qpos, world.data.qvel)
    low = min(float(f['pts'][:, 1].min()) for f in s['feet'])
    world.reset(pose, where=(0.0, 1.0 - low, 0.0))
    world.gains[:] *= SERVO_SHARE if inner == 'pd' else 0.0
    world.gains[~body.driven] = 0.0
    return world, body


def _stepper(core, wrench):
    """The stack's step: python's or the C core's, within the bounds where `wrench`."""
    from machine.stack import wbc, wrench as bare
    from tools.cores.wbc import shared, stack_step, wrench_step
    if core:
        shared().reset()
        return wrench_step if wrench else stack_step
    return bare.step if wrench else wbc.step


def _observers(s, body):
    """Each drive's disturbance observer, on its joint's own inertia."""
    from machine.rig import parts
    return [parts.Eso(float(s['M'][d, d]), eso_wo) for d in body.act]


def _disturbed(esos):
    """The mean disturbance the observers `esos` read, N m, None of none."""
    import numpy as np
    return round(float(np.mean([abs(e.j * e.d) for e in esos])), 2) if esos else None


def stand(push=0.0, way=0.0, seconds=None, trace=False, wep=True, at=AT_S,
          core=False, *, inner='pd', asked=None, wrench=False):
    """{stood, tilt deg, drift m, top share, us a step, wep s, ..} standing `seconds` (TO_S
    past the shove), shoved `push` N from `way` deg at `at`; `wep` war emergency power granted;
    `core` the
    loop in C, `wrench` the step within the bounds (`machine.stack.wrench`), in the python
    stack's place; `inner` the drives' own loop: 'pd' round a reference integrated from the
    stack's accelerations, 'eso' each drive's disturbance observed (`parts.Eso` at `eso_wo`) and
    taken off its torque, 'none' the torque as asked; `asked` a law of the caller's in the
    capture point's place: (st, s, loads, now, bears, body) -> the stack's ask."""
    from machine.stack import wbc
    from machine.errors import MachineError
    from machine.body.figure import JOINTS
    global driven_names
    step = _stepper(core, wrench)
    world, body = _upright(inner)
    driven_names = [j for j, d in zip(JOINTS, body.driven) if d]
    servos, now = _Servos(world, body, wep), [world.data.time]
    world.clock = lambda: now[0]
    s = wbc.sense(body, world.data.qpos, world.data.qvel)
    esos = _observers(s, body) if inner == 'eso' else []
    mid = (s['feet'][0]['sole'][[0, 2]] + s['feet'][1]['sole'][[0, 2]]) / 2.0
    st, a = state(s), math.radians(way)
    seconds = at + TO_S if seconds is None else seconds
    run = _Stood(world, body, s, seconds)
    pushed, cost, cold, passes, failed, bears = not push, 0.0, 0.0, 0, None, (0.0, 0.0)
    while now[0] < seconds:
        t0 = time.perf_counter()
        s = wbc.sense(body, world.data.qpos, world.data.qvel)
        ask = asked(st, s, loads(world, run.force), now[0], bears, body) if asked else law(s, st, mid)
        try:
            out = step(body, s, dict(ask, wep=servos.left > 0.0))
        except MachineError as exc:
            failed = '%s at %.3f s' % (exc, now[0])
            break
        # the robot's first pass cold, its own (`cold_us`); the rest hot, a pass's mean (`us`)
        cold, cost = (time.perf_counter() - t0, cost) if not passes else (cold, cost + time.perf_counter() - t0)
        passes += 1
        world.feed[body.driven] = _torques(esos, world, body, out)
        bears = out['bears']
        servos.lay_servos(s, ask, out)
        run.note_step(out)
        if not pushed and now[0] >= at:
            world.push((push * math.cos(a), 0.0, push * math.sin(a)), SHOVE_S)
            pushed = True
        now[0] += 0.001
        world.advance()
        over = run.note_pass(s, now[0])
        if trace and passes % TRACED == 0:
            _trace(now[0], '-', s, run.home, run.tilt, out, body, worst=run.worst)
        if over:
            break
    return {'push': push, 'way': way, 'stood': run.stood_up(failed),
            'failed': failed, 'tilt': round(run.tilt, 1), 'drift_mm': round(1e3 * run.drift, 1),
            'creep_mm_s': run.creep_mm_s(s),
            'disturbance_nm': _disturbed(esos), 'guarded': run.guarded,
            'top': round(run.top, 2), 'us': round(1e6 * cost / max(1, passes - 1)), 'cold_us': round(1e6 * cold),
            'slack': run.worst,
            't': round(now[0], 3), 'wep_s': round(WEP_S - servos.left, 3) if wep else 0.0, 'down': run.down}


def _trace(now, phase, s, home, tilt, out, body, *, worst):
    """A row of the stand's trace: where the robot is, the soles' centres of pressure, the drive
    nearest its clamp, the stack's worst slack, and the loop's bounds at their edge."""
    import numpy as np
    share = np.abs(out['tau'] / body.top)
    edge = ('  edge %s over %.2g changes %d stuck %d levels %s ids %s' % (
        out['guarded'], out['residual'], out['passes'], out['stuck'],
        ['%.2g' % a for a in out['alpha']], out['ids'][:14])
            if 'guarded' in out else '')
    print('%5.3f %-6s com %+6.1f %+6.1f mm  tilt %4.1f  cop %s  tau %.2f %s  slack %.2g%s'
          % (now, phase, 1e3 * (s['com'][0] - home[0]), 1e3 * (s['com'][2] - home[2]), tilt,
             ' '.join('(%+.0f %+.0f)' % tuple(1e3 * c) if c is not None else '-'
                      for c in out['cop']),
             float(share.max()), driven_names[int(share.argmax())], worst, edge))


def _torques(esos, world, body, out):
    """The drives' torques this pass: the stack's, less what each observer sees of its drive's
    own disturbance; the inertia each observer scales by the loop's own, where it gives it. An
    observer reads its board's encoder (`physics.WOUND`): on the joint it took the gearbox's
    play for 84 N m of disturbance and the robot fell standing."""
    import numpy as np
    from machine.world import physics
    if not esos:
        return out['tau']
    seen = world.data.qpos[body.qact] + physics.WOUND * world.boxes.delta[body.driven]
    planned, jeff = out['qacc'][body.act], out.get('jeff')
    taken = []
    for k, e in enumerate(esos):
        if jeff is not None:
            e.j = float(jeff[k])
        taken.append(e.step(0.001, measured=float(seen[k]), command=float(planned[k]))['estimate'])
    return out['tau'] - np.array(taken)


def _told_force(force, mine):
    """A force's line: how many of its shoves `mine` the robot stood, the war emergency power spent, each way's outcomes."""
    crashed = sum(bool(r.get('crashed')) for r in mine)
    print('%4g N  %d of %d stood%s, WEP %.1f s   %s' % (
        force, sum(bool(r.get('stood')) for r in mine), len(mine), ', %d crashed' % crashed if crashed else '',
        sum(r.get('wep_s', 0.0) for r in mine), '  '.join(
            '%d:%s' % (w, ''.join('X' if r.get('crashed') else 'u' if r['stood'] else 'F' if r['failed'] else '.'
                                  for r in mine if r['way'] == w)) for w in WAYS)))


def polar(forces, wep=True, spread=1, core=False, inner='pd', wrench=False):
    """A shove from each of WAYS at each of `forces`, `spread` moments apart, a relay job each:
    {N: [stood way ..]}."""
    from tools.dev import focus
    flags = (([] if wep else ['--no-wep'])
             + (['--core'] if core else []) + (['--wrench'] if wrench else []) + ['--inner', inner])
    jobs = [focus.Job('%g@%d.%d' % (n, w, i), [sys.executable, '-X', 'utf8',
                                               os.path.abspath(__file__), '--one', str(n), str(w),
                                               '--at', str(AT_S + SPREAD_S * i)] + flags,
                      RUN_GB, RUN_S, None)
            for n in forces for w in WAYS for i in range(spread)]
    rows = []
    for _job, text, _code, _s in focus.relay(jobs):
        line = next((ln for ln in reversed(text.splitlines()) if ln.startswith('{')), None)
        push, way = _job.name.split('@')
        # a shove whose run crashed is counted, told X: none dropped from its force's tally
        rows.append(json.loads(line) if line else {'push': float(push), 'way': int(way.split('.')[0]), 'crashed': True})
    for n in forces:
        _told_force(n, sorted((r for r in rows if r['push'] == n), key=lambda r: r['way']))
    return rows


def main(argv=None):
    global eso_wo
    from machine.process import placed
    # the cost timed where the robot's loop is (`placed`): a cache group of its own, this thread on one core
    placed.placed(True)
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--polar', nargs='*', type=float, metavar='N')
    parser.add_argument('--one', nargs=2, type=float, metavar=('N', 'WAY'))
    parser.add_argument('--still', type=float, default=10.0, metavar='S')
    parser.add_argument('--at', type=float, default=AT_S, metavar='S', help='when the shove comes')
    parser.add_argument('--spread', type=int, default=1, help="a polar's shoves at each way")
    parser.add_argument('-v', action='store_true', help='a row every 25 ms')
    parser.add_argument('--no-wep', action='store_true', help='no war emergency power')
    parser.add_argument('--core', action='store_true', help='the loop in C, not the python stack')
    parser.add_argument('--wrench', action='store_true',
                        help='the step within the bounds (machine.stack.wrench), not the stack')
    parser.add_argument('--rigid', action='store_true', help='the gearboxes rigid (`physics.BOXED`)')
    parser.add_argument('--inner', default='pd', choices=('pd', 'eso', 'none'),
                        help="the drives' own loop")
    parser.add_argument('--eso-wo', type=float, default=eso_wo, help="the observers' rad/s")
    args = parser.parse_args(argv)
    eso_wo = args.eso_wo
    from machine.world import physics
    physics.BOXED = 0.0 if args.rigid else 1.0
    flags: dict[str, Any] = {'wep': not args.no_wep, 'core': args.core, 'inner': args.inner, 'wrench': args.wrench}
    if args.polar:
        polar(args.polar, spread=args.spread, **flags)
    elif args.one:
        print(json.dumps(stand(args.one[0], args.one[1], trace=args.v, at=args.at, **flags)))
    else:
        print(json.dumps(stand(seconds=args.still, trace=args.v, **flags)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
