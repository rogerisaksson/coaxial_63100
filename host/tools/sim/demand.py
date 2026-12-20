#!/usr/bin/env python3
"""The robot's drives against its loop's asks: each one's amps, speed, heat beside its parts' limits.

The robot's walk, its hop and a shove on its loop as the page runs it, and every scenario of
the bench (`tools/sim/scenarios.py`) as it runs it, a relay job each.

    python tools/sim/demand.py                 # every scene, a relay job each: a row a drive
    python tools/sim/demand.py --scene walk    # one, here: its row as JSON
    python tools/sim/demand.py --scenarios     # the bench's, those the robot stands through

A drive's amps are its joint's torque over its N m an amp (`World.motor`, `drives.kt`); a
parallel pair's two give the first joint's share plus and less its roll's (`physics.paired`),
and turn at its speed plus and less its roll's the same way. A drive's heat is `machine.body.heat`'s
nodes on those amps, HASTE times the clock. A drive's parts' limits: its board's amps (`Size.amps`),
the amps it holds for ever (`heat.held`), its gearbox's momentary torque (`Size.shock`), its motor's
speed with no load at the pack's volts (`drives.speed`), a node's span to its ceiling. A share
past PAST of any is over. A shove the robot falls of is not a scene: a fall's demand is the fall's.
Each bus's chain too (`chains`: a limb's drives in the order its bus runs them, `routines.TYPES`):
the amps each of its segments carries - every drive past it at once, their work, their copper
and their boards' own at the packs' least volts (`dclink`'s power) -, its rms and its most.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: What a part may be asked of its limit.
PAST = 2.0 / 3.0
#: The most a scene's or a scenario's own run may take, s.
RUN_S = 1800.0
#: A scene: (the gym's entries, each at its second - 'walk' the robot's walk from rest -, a shove's N,
#: its seconds); a shove comes at SHOVE_AT s from each of WAYS, deg round the robot.
SCENES = {'walk': ('walk', 0.0, 51.0), 'hop': ((('hop', 1.0),), 0.0, 6.0),
          'nudge': ((), 38.0, 6.0), 'push': ((), 80.0, 6.0)}
SHOVE_AT, WAYS = 1.0, tuple(range(0, 360, 45))
#: The shares a row holds, as printed: of its board's amps at its peak, of what it holds by its
#: rms, of its gearbox's momentary torque, of its no-load speed, of a node's span.
SHARES = ('peak', 'rms', 'box', 'speed', 'heat')


def laid(world):
    """The drives of `world`: (names, first, second, sign) - a joint's own drive, or a parallel
    pair's two: the first joint's share plus (sign 1) and less (-1) its roll's."""
    import numpy as np
    from machine.body.figure import JOINTS
    paired = {int(i) for pair in world.pairs for i in pair}
    rows = [(JOINTS[i], i, i, 0.0) for i in np.flatnonzero(world.driven) if int(i) not in paired]
    for p, r in world.pairs:
        rows += [(JOINTS[p] + ' +', int(p), int(r), 1.0), (JOINTS[p] + ' -', int(p), int(r), -1.0)]
    names, first, second, sign = zip(*rows)
    return names, np.array(first), np.array(second), np.array(sign)


def chains(world):
    """{bus: [joint index]}: each bus's driven joints in the order it runs them, its source's end first."""
    from machine.body.figure import JOINTS
    from machine.rig.routines import TYPES
    at = {j: i for i, j in enumerate(JOINTS)}
    return {limb.name: [at[j] for j in limb.actuators if j in at and world.driven[at[j]]]
            for limb in TYPES['gynoid'].body}


def meter(world):
    """`world`'s drives laid to be metered a pass at a time (`ticked`): their parts' limits and
    what they have been asked so far."""
    import numpy as np
    from machine.body import dclink, drives, heat, mechatronics, thermals
    from machine.body.figure import JOINTS
    link, runs = dclink.laid(), chains(world)
    gearboxes = mechatronics.library()['gearboxes']
    names, first, second, sign = laid(world)
    joints = [JOINTS[i] for i in first]
    sizes = [drives.of(j)[1] for j in joints]
    warm = heat.Heat([thermals.heat(j) for j in joints])
    warm.envelope = False
    return {'names': names, 'first': first, 'second': second, 'sign': sign, 'warm': warm, 'n': 0,
            'free': np.radians([drives.speed(j) if world.driven[i] else 1.0 for i, j in enumerate(JOINTS)]),
            'board': np.array([s.amps for s in sizes]),
            'holds': np.array([heat.held(j)[0] / drives.kt(j) for j in joints]),
            'box': np.array([s.kt_motor * float(gearboxes[drives.STACKS[drives.kind(j)][1]]['ratio'])
                             * s.efficiency / s.shock for j, s in zip(joints, sizes)]),
            **{k: np.zeros(len(names)) for k in ('peak', 'square', 'fast', 'spent', 'often')},
            'ohm': link['ohm'], 'eta': link['eta'], 'inv_eta': link['inv_eta'],
            'house_j': link['house_j'], 'sw_a': link['sw_a'], 'sw_i': link['sw_i'],
            'runs': runs, 'most': {bus: np.zeros(len(run)) for bus, run in runs.items()},
            'squares': {bus: np.zeros(len(run)) for bus, run in runs.items()}}


def ticked(m, world):
    """`m` (`meter`) on by `world`'s pass."""
    import numpy as np
    from machine.body import drives
    share, turns = world.motor / world.kt * world.driven, world.data.qvel[world.vadr] / m['free']
    amps = share[m['first']] + m['sign'] * share[m['second']]
    m['peak'], m['square'] = np.maximum(m['peak'], np.abs(amps)), m['square'] + amps * amps
    m['often'] += np.abs(amps) > PAST * m['board']
    m['fast'] = np.maximum(m['fast'], np.abs(turns[m['first']] + m['sign'] * turns[m['second']]))
    tau = world.motor * world.driven
    speed = np.where(world.boxes.sprung, world.boxes.w, world.data.qvel[world.vadr]) if world.sprung else world.data.qvel[world.vadr]
    v_b = world.link['v_board']
    p_mech = tau * speed
    q_base = tau / world.kt
    q_cur = np.where(p_mech >= 0.0, q_base, q_base * (m['eta'] * m['eta']))
    p_air = np.where(p_mech >= 0.0, p_mech * m['inv_eta'], p_mech * m['eta'])
    p_sw = (m['sw_a'] + m['sw_i'] * np.abs(q_cur)) * v_b
    drawn = (((p_air + m['ohm'] * q_cur * q_cur) + (m['house_j'] + p_sw)) + world.link['aux_w']) / v_b
    for bus, run in m['runs'].items():                   # a segment carries its drive's and all past it
        carried = np.cumsum(drawn[run][::-1])[::-1]
        m['most'][bus] = np.maximum(m['most'][bus], np.abs(carried))
        m['squares'][bus] += carried * carried
    for k, a in enumerate(amps):
        m['warm'].load(k, a * m['warm'].kt[k])
    m['n'] += 1
    if m['n'] % 10 == 0:
        m['warm'].step(0.01, [1.0] * len(amps), [1.0] * len(amps))
        m['spent'] = np.maximum(m['spent'], m['warm'].spent)


def row(m, **head):
    """`head` and `m`'s shares: {names, amps (peak), peak, rms, box, speed, heat - a share of its
    part's limit a drive -, often (the share of the passes its amps are past PAST of its
    board's), celsius, chains {bus: {joints, rms, most - A a segment, its source's end first}}}."""
    import numpy as np
    from machine.body.figure import JOINTS
    n = max(m['n'], 1)
    told = {bus: {'joints': [JOINTS[i] for i in run], 'rms': np.round(np.sqrt(m['squares'][bus] / n), 2).tolist(),
                  'most': np.round(m['most'][bus], 1).tolist()} for bus, run in m['runs'].items()}
    return dict(head, names=m['names'], amps=np.round(m['peak'], 1).tolist(), peak=(m['peak'] / m['board']).tolist(),
                rms=(np.sqrt(m['square'] / n) / m['holds']).tolist(), box=(m['peak'] * m['box']).tolist(),
                speed=m['fast'].tolist(), heat=m['spent'].tolist(), often=(m['often'] / n).tolist(),
                celsius=[round(max(t), 1) for t in m['warm'].t], chains=told)


def ran(scene, way=0):
    """`row` of `scene` on the robot's loop as the page runs it, a shove from `way` deg."""
    from machine.process import sprung
    asked, shove, seconds = SCENES[scene]
    g = sprung.laid(sprung.STACK_EVERY)
    by = {entry[0]: entry for entry in sprung.entries()}
    for label, at in (sprung.WALK if asked == 'walk' else asked):
        sprung.said(g, *by[label], at=at)
    world = g['world']
    m, shoved = meter(world), shove == 0.0
    while g['t'] < seconds and sprung.tilt(g) < sprung.DOWN_DEG and world.data.qpos[1] > sprung.DOWN_M:
        if not shoved and g['t'] >= SHOVE_AT:
            world.push((shove * math.cos(math.radians(way)), 0.0, shove * math.sin(math.radians(way))),
                       sprung.SHOVE_S)
            shoved = True
        sprung.passed(g)
        ticked(m, world)
    return row(m, scene=scene, way=way, stood=bool(g['t'] >= seconds - 1e-6), t=round(g['t'], 3))


def scenario(name):
    """`row` of the bench's scenario `name` as `scenarios.ran` runs it, standing if the robot stood."""
    from machine.process import worker
    from tools.sim import scenarios
    was, held = worker.stepped, {}

    def stepped(s):
        was(s)
        world = s['g']['world']
        ticked(held.setdefault('m', meter(world)), world)
    worker.stepped = stepped
    try:
        got = scenarios.ran(name)
    finally:
        worker.stepped = was
    return row(held['m'], scene=name, way=0, stood=got['stood'], t=round(held['m']['n'] * 0.001, 3))


def kinds(rows):
    """{kind: {share: its worst over `rows` and the sides}}, the kinds by their worst share."""
    worst = {}
    for row in rows:
        for k, name in enumerate(row['names']):
            kind = name.split('_', 1)[1] if name.startswith(('left_', 'right_')) else name
            mine = worst.setdefault(kind, dict.fromkeys(SHARES + ('amps', 'often', 'celsius'), 0.0))
            for share in mine:
                mine[share] = max(mine[share], row[share][k])
    return dict(sorted(worst.items(), key=lambda item: -max(item[1][s] for s in SHARES)))


def said(scene, rows):
    """A scene's table over the runs the robot stood, and its shares past PAST: [(kind, share,
    value)]."""
    stood = [row for row in rows if row['stood']]
    print('%s: stood %d of %d, %.0f s' % (scene, len(stood), len(rows), max(row['t'] for row in rows)))
    print('  %-12s %6s %9s %8s %9s %8s %6s %5s %6s' % (
        'drive', 'A', 'of board', 'past, %', 'rms/held', 'gearbox', 'speed', 'heat', 'C'))
    over = []
    for kind, mine in kinds(stood).items():
        print('  %-12s %6.1f %9.2f %8.2f %9.2f %8.2f %6.2f %5.2f %6.1f' % (
            kind, mine['amps'], mine['peak'], 100.0 * mine['often'], mine['rms'], mine['box'],
            mine['speed'], mine['heat'], mine['celsius']))
        over += [(kind, share, mine[share]) for share in SHARES if mine[share] > PAST]
    for bus in (stood[0]['chains'] if stood else ()):       # each segment's worst over the runs: rms / most, A
        runs = [row['chains'][bus] for row in stood]
        print('  %-10s %s' % (bus, '  '.join('%s %.1f/%.0f' % (
            joint, max(run['rms'][k] for run in runs), max(run['most'][k] for run in runs))
            for k, joint in enumerate(runs[0]['joints']))))
    return over


def _jobs(bench):
    """A relay's job a scene and way, or a scenario of the bench's."""
    from tools.dev import focus
    here = [sys.executable, '-X', 'utf8', os.path.abspath(__file__)]
    if bench:
        from tools.sim import scenarios
        return [focus.Job(n, here + ['--scenario', n], 1.5, RUN_S) for n in scenarios.SCENARIOS]
    return [focus.Job('%s@%d' % (scene, way), here + ['--scene', scene, '--way', str(way)], 1.5, RUN_S)
            for scene, (_asked, shove, _s) in SCENES.items() for way in (WAYS if shove else (0,))]


def _rows(jobs):
    """{scene: its rows} of `jobs` run on the relay, None where one failed, said."""
    from tools.dev import focus
    rows = {}
    for job, text, code, _seconds in focus.relay(jobs):
        line = next((ln for ln in reversed(text.splitlines()) if ln.startswith('{')), None)
        if code != 0 or line is None:
            print('%s failed: %s' % (job.name, text.strip().splitlines()[-1:] or code))
            return None
        row = json.loads(line)
        rows.setdefault(row['scene'], []).append(row)
    return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--scene', choices=sorted(SCENES), help='one scene, here: its row as JSON')
    parser.add_argument('--way', type=int, default=0, help="a shove's way, deg")
    parser.add_argument('--scenario', help="one of the bench's scenarios, here: its row as JSON")
    parser.add_argument('--scenarios', action='store_true', help="the bench's scenarios, not the scenes")
    args = parser.parse_args(argv)
    if args.scene or args.scenario:
        print(json.dumps(ran(args.scene, args.way) if args.scene else scenario(args.scenario)))
        return 0
    rows = _rows(_jobs(args.scenarios))
    if rows is None:
        return 1
    over = [(scene,) + item for scene in rows for item in said(scene, rows[scene])]
    print("past %.2f of a part's limit:" % PAST)
    for scene in rows:
        mine = ['%s %s %.2f' % item[1:] for item in over if item[0] == scene]
        print('  %s: %s' % (scene, ', '.join(mine) or 'none'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
