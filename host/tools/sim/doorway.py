"""Test 1's doorway (docs/todo/protocol.md): the robot through the lodge's door held ajar, its sill.

    python tools/sim/doorway.py [--gap 0.8] [--seconds 25]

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
#: Test 1 doorway sill bar height (m), bar half-extents (x, z, m), proximity window (m), pre-door lead (s), table (x, z, m), and sample period (s).
SILL_BAR_H, TABLE_TEST1_AT, SAMPLE_S = 0.040, (1.68, 2.92), 0.01
_SILL_HALF_X, _SILL_HALF_Z, _BAR_WIN_M, _PRE_DOOR_S = 0.45, 0.020, 0.04, 0.60
#: Doorway post and adjacent pane geoms, arm body substrings, sill line bound (m), and 36-exit batching.
POST_GEOMS = ('mullion_3', 'mullion_4', 'pane_2', 'pane_4')
ARM_BODIES = ('upper_arm', 'forearm', 'hand', 'wrist', 'finger')
ROBOT_PREFIXES = ('pelvis', 'spine', 'torso', 'neck', 'head', 'left_', 'right_')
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


def _setup_test1(w, gap, sill_m, table_at):
    """Configure Test 1's ajar door, 40 mm doorway bar, and interior table corner before fresh t = 0 looks."""
    from machine.process import sprung
    from machine.way import wayfinder
    from machine.world import loose, room
    m, d = w.world.model, w.world.data
    angle = ajar(w.world, gap, wayfinder.NOMINAL)
    sill_bid = m.body('sill').id
    sill_mid, sill_gid = int(m.body_mocapid[sill_bid]), int(m.body_geomadr[sill_bid])
    if sill_m > 0.0:
        half = (_SILL_HALF_X, 0.5 * sill_m, _SILL_HALF_Z)
        d.mocap_pos[sill_mid] = (room.STAIR_X, 0.5 * sill_m, room.TO)
        m.geom_pos[sill_gid] = (0.0, 0.0, 0.0)
        m.geom_size[sill_gid][:3], m.geom_aabb[sill_gid][3:], m.bvh_aabb[m.body_bvhadr[sill_bid]][3:] = half, half, half
        m.geom_rbound[sill_gid] = math.hypot(half[0], half[1], half[2])
    if table_at is not None:
        m.body_pos[m.body('table').id] = (float(table_at[0]), 0.0, float(table_at[1]))
        loose.home(m, d, w.world.furnished)
    w.world._mj.mj_forward(m, d)
    sprung.relaid_here(w.g, 0.0)
    w.go(0.5)
    w.phases.clear()
    w.bumps.clear()
    w.g['schema'] = {}
    return angle, sill_gid, m.geom('table').id


def _record_hits(m, d, st):
    """Accumulate robot contact counts against sill, table, door, and posts for the current MuJoCo step."""
    robot_g, groups, hits = st['robot_g'], st['groups'], st['hits']
    for k in range(d.ncon):
        a, b = int(d.contact[k].geom1), int(d.contact[k].geom2)
        if (a in robot_g) == (b in robot_g):
            continue
        other = b if a in robot_g else a
        for key, grp in groups:
            if other in grp:
                hits[key] += 1


def _sample_test1(w, st):
    """Record 10 ms capsule clearances to door and table, chest yaw, waist, elbows, and shoulder rolls."""
    from machine import libm
    from machine.body import capsules
    from machine.world import room
    g, m, d = w.g, w.world.model, w.world.data
    own = g['schema_body']
    caps = capsules.laid(capsules.posed(own, own.d, g['s']), g['schema_at'])
    arms = [clearance(caps, k, st['door']) for k in st['arm_caps']]
    tgid = st['tgid']
    tab_box = (d.geom_xpos[tgid].copy(), m.geom_size[tgid].copy(), d.geom_xmat[tgid].reshape(3, 3).copy())
    for k in st['trail_caps']:
        st['trail_clr'] = min(st['trail_clr'], clearance(caps, k, tab_box))
    R_c = d.xmat[st['chest_bid']].reshape(3, 3)
    chest_deg = math.degrees(libm.arctan2(float(R_c[0, 2]), float(R_c[2, 2])))
    q_drv, q = g['s']['q'], d.qpos
    waist_deg = math.degrees(float(q_drv[st['idx_w']]))
    t_rel = float(g['t']) - st['t0']
    st['rows'].append((round(t_rel, 2), round(room.TO - float(q[2]), 3), round(waist_deg, 1), round(min(arms, default=math.inf), 4)))
    st['hist'].append((t_rel, float(q[2]), chest_deg, waist_deg,
                       (math.degrees(float(q_drv[st['idx_le']])), math.degrees(float(q_drv[st['idx_re']]))),
                       (math.degrees(float(q_drv[st['idx_lsr']])), math.degrees(float(q_drv[st['idx_rsr']])))))


def _test1_step(w, st) -> bool:
    """Per-step Test 1 observer returning True once the robot clears `room.TO + THROUGH_M`."""
    from machine.world import room
    g, m, d = w.g, w.world.model, w.world.data
    _record_hits(m, d, st)
    dtau = (g.get('schema') or {}).get('dtau')
    if dtau is not None:
        st['max_ank'] = max(st['max_ank'], max(abs(float(dtau[ai])) for ai in st['ank_idx']))
    for foot in g['s']['feet']:
        if abs(float(foot['sole'][2]) - room.TO) <= _BAR_WIN_M:
            st['bar_sole'] = max(st['bar_sole'], float(foot['sole'][1]))
    if float(g['t']) - st['last_t'] >= SAMPLE_S:
        st['last_t'] = float(g['t'])
        _sample_test1(w, st)
    return float(d.qpos[2]) > room.TO + THROUGH_M


def _test1_state(w, sill_gid: int, tgid: int, sill_m: float) -> dict[str, Any]:
    """Assemble per-run Test 1 observer state for contact counts, clearances, and ankle torque."""
    from machine.body import bemf, capsules
    from machine.law import room as law_room
    m, g = w.world.model, w.g
    robot_bids = {b for b in range(1, m.nbody) if m.body(b).name.startswith(ROBOT_PREFIXES)}
    groups = (('sill', {sill_gid} if sill_m > 0.0 else set()),
              ('table', {i for i in range(m.ngeom) if m.body(int(m.geom_bodyid[i])).name == 'table'}),
              ('door', {m.geom('door').id}), ('post', {m.geom(n).id for n in POST_GEOMS}))
    return {
        't0': float(g['t']), 'last_t': -1.0, 'rows': [], 'hist': [], 'tgid': tgid,
        'door': next(p[1:4] for p in w.world.props() if p[0] == 'door'),
        'robot_g': {i for i in range(m.ngeom) if int(m.geom_bodyid[i]) in robot_bids},
        'groups': groups, 'hits': {'sill': 0, 'table': 0, 'door': 0, 'post': 0},
        'arm_caps': tuple(k for k, n in enumerate(capsules.NAMES) if n.startswith(('forearm', 'upper-arm'))),
        'trail_caps': tuple(k for k, n in enumerate(capsules.NAMES) if n in ('upper-arm-humeral-l', 'forearm-ulnar-l')),
        'chest_bid': m.body('torso').id, 'ank_idx': tuple(law_room.ANKLES),
        'idx_w': bemf.DRIVEN.index('waist'), 'idx_le': bemf.DRIVEN.index('left_elbow'),
        'idx_re': bemf.DRIVEN.index('right_elbow'), 'idx_lsr': bemf.DRIVEN.index('left_shoulder_roll'),
        'idx_rsr': bemf.DRIVEN.index('right_shoulder_roll'),
        'max_ank': 0.0, 'bar_sole': 0.0, 'trail_clr': math.inf,
    }


def _test1_report(angle: float, passed: bool, w, st: dict[str, Any]) -> dict[str, Any]:
    """Summarize Test 1 metrics including pre-doorway posture `_PRE_DOOR_S` before `room.TO`."""
    from machine.world import room
    t_cross = next((r[0] for r in st['hist'] if r[1] >= room.TO), None)
    pre = min(st['hist'], key=lambda r: abs(r[0] - (t_cross - _PRE_DOOR_S))) if t_cross is not None else None
    return {'angle_deg': math.degrees(angle), 'passed': passed, 'fell': w.s['fallen_at'],
            'rows': st['rows'], 'bumps': w.bumps, 'hits': st['hits'], 't_cross': t_cross,
            'chest_yaw_600_deg': pre[2] if pre else 0.0, 'waist_600_deg': pre[3] if pre else 0.0,
            'elbows_600_deg': pre[4] if pre else (0.0, 0.0), 'rolls_600_deg': pre[5] if pre else (0.0, 0.0),
            'bar_sole_m': st['bar_sole'], 'trailing_table_m': st['trail_clr'], 'max_ankle_nm': st['max_ank']}


def run(gap, seconds, x=0.75, z=START_M, *, sill_m=SILL_BAR_H, table_at=TABLE_TEST1_AT) -> dict[str, Any]:
    """Run Test 1 (ajar door at `gap * NOMINAL`, `sill_m` doorway bar, interior `table_at` corner)."""
    from machine.process import worker
    from tools.sim.house import Watch
    w = Watch(x, z, 0.0)
    angle, sill_gid, tgid = _setup_test1(w, gap, sill_m, table_at)
    st = _test1_state(w, sill_gid, tgid, sill_m)
    worker.apply(w.s, {'say': 'exit_door'})
    passed = w.go(seconds, lambda q: _test1_step(q, st))
    return _test1_report(angle, passed, w, st)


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
    parser.add_argument('--seconds', type=float, default=25.0)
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
    print('door at %.1f deg, passed %s, fell %s, hits %s, bar sole %.1f mm, trail table %.1f mm, ankles %.3f N m' % (
        got['angle_deg'], got['passed'], got['fell'], got['hits'], 1e3 * got['bar_sole_m'],
        1e3 * got['trailing_table_m'], got['max_ankle_nm']))
    print('  600 ms before door: chest %+.1f deg, waist %+.1f deg, elbows (%.1f, %.1f) deg, rolls (%.1f, %.1f) deg' % (
        got['chest_yaw_600_deg'], got['waist_600_deg'], got['elbows_600_deg'][0], got['elbows_600_deg'][1],
        got['rolls_600_deg'][0], got['rolls_600_deg'][1]))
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
