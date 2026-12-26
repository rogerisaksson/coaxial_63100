"""Test 1's doorway (docs/todo/protocol.md): the robot through the lodge's door held ajar, its sill.

    python tools/sim/doorway.py [--gap 0.8] [--seconds 20]

The lodge's door locked open as far as leaves `gap` of the robot's shoulders (`wayfinder.NOMINAL`) between its
free edge and the far post, the robot's exit said from inside; each 10 ms: how far from the doorway's line,
its trunk's twist off its heading (its waist), its forearms' and upper arms'
least clearance to the door; its fall.
"""
import argparse
import json
import math
import os
import statistics
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The points along a capsule's axis its clearance is read at.
STEPS = 50
#: How far behind the doorway's line the robot starts, and how far past it the robot is through, m.
START_M, THROUGH_M = 2.2, 0.6
#: Doorway post and adjacent pane geoms, arm body substrings, sill line bound (m), and 36-exit batching.
POST_GEOMS = ('mullion_3', 'mullion_4', 'pane_2', 'pane_4')
ARM_BODIES = ('upper_arm', 'forearm', 'hand', 'wrist', 'finger')
LINE_M, EXIT_LIMIT_S, EXIT_STRIDE, EXIT_BATCHES = 0.03, 40.0, 3, 9


def ajar(world, gap, nominal):
    """The door's hinge locked at the angle leaving `gap` x `nominal` m between its free edge and the far
    post: rad."""
    from machine.world import room
    width = room.DOOR_X[1] - room.DOOR_X[0]
    angle = math.acos(max(-1.0, min(1.0, 1.0 - (gap * nominal - (width - 2.0 * room.DOOR[0])) / (2.0 * room.DOOR[0]))))
    m, d = world.model, world.data
    j = m.joint('door').id
    m.jnt_range[j] = (angle, angle)
    d.qpos[m.jnt_qposadr[j]] = angle
    world._mj.mj_forward(m, d)
    return angle


def clearance(caps, k, box):
    """m capsule `k` of `caps` (`capsules.laid`) clears `box` (centre, half sizes, rotation): its axis
    sampled STEPS times, each point's distance to the box less the radius there, the least."""
    import numpy as np
    from machine import blas
    centre, half, R = (np.asarray(v, float) for v in box)
    s = np.linspace(0.0, 1.0, STEPS)[:, None]
    p = caps['p0'][k] + s * (caps['p1'][k] - caps['p0'][k])
    local = blas.mm(p - centre, R)
    out = local - np.clip(local, -half, half)
    return float((np.sqrt((out * out).sum(1)) - (caps['r0'][k] + s[:, 0] * (caps['r1'][k] - caps['r0'][k]))).min())


def run(gap, seconds, x=0.75, z=START_M) -> dict[str, Any]:
    from machine.body import bemf, capsules
    from machine.world import room
    from machine.way import wayfinder
    from tools.sim.house import Watch
    w = Watch(x, z, 0.0)
    angle = ajar(w.world, gap, wayfinder.NOMINAL)
    from machine.process import worker
    worker.apply(w.s, {'say': 'exit_door'})
    rows, g = [], w.g
    t0 = g['t']
    door = next(p[1:4] for p in w.world.props() if p[0] == 'door')

    def read(_w):
        own = g['schema_body']
        caps = capsules.laid(capsules.posed(own, own.d, g['s']), g['schema_at'])
        arms = [clearance(caps, k, door) for k, n in enumerate(capsules.NAMES) if n.startswith(('forearm', 'upper-arm'))]
        q = w.world.data.qpos
        rows.append((round(g['t'] - t0, 2), round(room.TO - float(q[2]), 3),
                     round(math.degrees(float(g['s']['q'][bemf.DRIVEN.index('waist')])), 1),
                     round(min(arms, default=math.inf), 4)))
        return float(q[2]) > room.TO + THROUGH_M
    passed = w.go(seconds, read)
    fell = w.s['fallen_at']
    return {'angle_deg': math.degrees(angle), 'passed': passed, 'fell': fell, 'rows': rows, 'bumps': w.bumps}


def _arm_post_force(world, arms, posts, force) -> float:
    """Peak contact force (N) this pass between any robot `arms` geom and doorway `posts` geom."""
    m, d, mj, peak = world.model, world.data, world._mj, 0.0
    for k in range(d.ncon):
        a, b = int(d.contact[k].geom1), int(d.contact[k].geom2)
        if (a in arms and b in posts) or (b in arms and a in posts):
            mj.mj_contactForce(m, d, k, force)
            peak = max(peak, math.hypot(float(force[0]), float(force[1]), float(force[2])))
    return peak


def _sill_step(w, st, arms, posts, force) -> bool:
    """Track `x_dock`, interpolated sill crossing at `room.TO`, and peak arm-on-post load; True once exited."""
    from machine.world import room
    g, d = w.g, w.world.data
    er = g.get('_errand')
    st['xd'] = float(er['x_dock']) if er and 'x_dock' in er else st['xd']
    cx, cz = float(d.qpos[0]), float(d.qpos[2])
    if st['xs'] is None and st['pz'] <= room.TO < cz:
        st['xs'] = st['px'] + (room.TO - st['pz']) / max(cz - st['pz'], 1e-12) * (cx - st['px'])
    st['px'], st['pz'] = cx, cz
    st['pf'] = max(st['pf'], _arm_post_force(w.world, arms, posts, force))
    return cz > room.TO and not er


def sill_exit(x0: float, z0: float, yaw0: float) -> dict[str, Any]:
    """`{'ok', 'sill_m', 'post_n'}` of `exit_door` from `(x0, z0, yaw0)`: pelvis offset off `x_dock` at `room.TO`
    and peak arm-on-post contact force through the exit and `house.REST_S` hold."""
    import numpy as np
    from machine.process import worker
    from machine.world import room
    from tools.sim import house
    w = house.Watch(x0, z0, yaw0)
    m, d = w.world.model, w.world.data
    posts = {m.geom(n).id for n in POST_GEOMS}
    arms = {i for i in range(m.ngeom) if any(s in m.body(int(m.geom_bodyid[i])).name for s in ARM_BODIES)}
    worker.apply(w.s, {'say': 'exit_door'})
    st: dict[str, Any] = {'xd': 0.5 * (room.DOOR_X[0] + room.DOOR_X[1]),
                          'px': float(d.qpos[0]), 'pz': float(d.qpos[2]), 'xs': None, 'pf': 0.0}
    force = np.zeros(6)
    ok = w.go(EXIT_LIMIT_S, lambda q: _sill_step(q, st, arms, posts, force))
    if ok:
        w.go(house.REST_S, lambda q: (_sill_step(q, st, arms, posts, force), False)[1])
    sill_m = abs(float(st['xs']) - float(st['xd'])) if st['xs'] is not None else None
    return {'ok': bool(ok and w.s['fallen_at'] is None and sill_m is not None),
            'sill_m': sill_m, 'post_n': round(float(st['pf']), 2)}


def exits(stride: int = EXIT_STRIDE, batches: int = EXIT_BATCHES) -> list[dict[str, Any]]:
    """`sill_exit` over every `stride`-th start of `house.spots() x house.HEADINGS`, batched on `focus.relay`."""
    from tools.dev import focus
    from tools.sim import RUN_S, house
    starts = [(x, z, h) for x, z in house.spots() for h in house.HEADINGS][::stride]
    chunks = [starts[i::batches] for i in range(batches)]
    jobs = [focus.Job('door_sill_%d' % i, [sys.executable, '-X', 'utf8', os.path.abspath(__file__),
                                           '--sill', json.dumps(ch)], house.RUN_GB, len(ch) * RUN_S, None)
            for i, ch in enumerate(chunks) if ch]
    by_name = {job.name: json.loads(next(ln[5:] for ln in (text or '').splitlines() if ln.startswith('SILL ')))
               for job, text, _code, _s in focus.relay(jobs)}
    return [row for i, ch in enumerate(chunks) if ch for row in by_name['door_sill_%d' % i]]


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').partition('.')[0])
    parser.add_argument('--gap', type=float, default=0.8)
    parser.add_argument('--seconds', type=float, default=20.0)
    parser.add_argument('--sill', help=argparse.SUPPRESS)
    parser.add_argument('--exits', action='store_true', help="36 lodge exits judged on the sill's line")
    args = parser.parse_args(argv)
    if args.sill:
        print('SILL ' + json.dumps([sill_exit(*sp) for sp in json.loads(args.sill)]), flush=True)
        return 0
    if args.exits:
        rows = exits()
        ok = [r for r in rows if r['ok']]
        offs = [100.0 * r['sill_m'] for r in ok]
        print('exits %d/%d, under 3 cm %d/%d, med %.2f cm, max %.2f cm, posts %d' % (
            len(ok), len(rows), sum(x < 3.0 for x in offs), len(rows),
            statistics.median(offs) if offs else math.nan, max(offs, default=math.nan),
            sum(r['post_n'] > 0.0 for r in rows)))
        return 0
    got = run(args.gap, args.seconds)
    print('door at %.1f deg, passed %s, fell %s, bumps %s' % (got['angle_deg'], got['passed'], got['fell'], got['bumps']))
    rows, last = [], -1.0
    for r in got['rows']:
        if r[0] - last >= 0.5:
            rows.append(r)
            last = r[0]
    for r in rows:
        print('  t %5.2f  to the door %+.3f m  waist %+6.1f deg  arms %.4f m' % r)
    return 0


if __name__ == '__main__':
    sys.exit(main())
