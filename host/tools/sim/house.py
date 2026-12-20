#!/usr/bin/env python3
"""The robot's errands from every lodge spot: sat or lain, held, its joints against its own walk's.

    python tools/sim/house.py                      # sit_chair from every spot and heading, as F says it
    python tools/sim/house.py lie_bed --said       # said as the prompt says it, seen or not
    python tools/sim/house.py --one 0.32 1.01 1.37 sit_chair [--said] [--rise] [--trace]   # one spot, here
    python tools/sim/house.py --one 0.5 0.2 4.712 exit_door --said --record NAME           # and the robot's loop recorded
    python tools/sim/house.py --docks              # the chair's sit and rise laid at its dock, off by a grid
    python tools/sim/house.py lie_bed --docked --said --rise   # at the robot's dock on each face, its back to it
    python tools/sim/house.py sit_chair lie_bed --said --parts --against ../main_tree   # paired with another tree

A spot is a cell of a GRID_M grid on the lodge's free floor, CLEAR_M clear of every furniture box, at
each of four headings, or with --docked the robot's dock at each face a verb docks it at, of each thing it
goes to that the robot's walk reaches (`dock.docked`), its back to it; what F offers there (`gym.offered`) is
said as F says it (`gym.chose`), or
with --said as a prompt says it, whatever the robot sees. A run: seconds to the goal borne, held REST_S and
the robot's joints' program over (its rise's to up with --rise), the robot's fall, what it bumped in which phase, the
dock (along its normal, along its edge, the robot's heading off it, s), and each joint group's fastest swing, widest sweep,
when the fastest came and the seconds the robot's master bus's passivity controller held it (`machine.law.supervisor`) - a
spasm is a group swung faster than the robot's own walk swings it (`walked`), a held one caught by that tank. A
run's `parts`: the seconds its errand spent in each `phase/doing` to its stunt's begin (`stunt`, s); with --parts
their means by verb, and with --against TREE each run on that tree's own bench too, the pair read run by run
(`paired`).
"""
import argparse
import json
import math
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.sim import RUN_S
from tools.sim.house_watch import FURNITURE, Watch, named
from tools.sim.told import WALK

#: Each verb's goal, the rise said after it held REST_S, the seconds it may take and its rise may (from the bed's
#: end the robot stands 18-22 s after it is said; F's errand test gives it 30); the door's out past its line
#: (`out`).
GOALS = {'sit_chair': ('seated', 'rise_chair', 35.0, 12.0), 'lie_bed': ('bed_rest', 'rise_bed', 45.0, 30.0),
         'exit_door': ('out', None, 40.0, 0.0)}
#: Two trees' times are apart past this, s, a part's of them past this; this tool's own name in another tree.
APART_S, PART_S, HERE = 0.3, 0.05, 'house.py'
#: The robot's walk's seconds its joint groups' swings are judged against (`house_watch.GROUPS`).
WALK_S = 8.0
#: A run's commit on the relay, GB.
RUN_GB = 0.4
#: The groups a spasm is judged on: the robot's trunk's motion is the maneuver's own lean.
SPASM = ('arms', 'neck')
#: The robot's spots: a grid this fine, this clear of the furniture, four headings; a goal held this long, s.
GRID_M, CLEAR_M, REST_S = 0.6, 0.45, 3.0
#: A thing bears the robot past this share of its weight on it (`modal.PROP`), and no more under this one.
PROPPED, UNPROPPED = 0.45, 0.05
HEADINGS = tuple(0.5 * math.pi * k for k in range(4))
#: The chair's dock sweep: off along its edge, the robot's root off it, the robot's heading off it.
DOCK_GRID = ((-0.06, -0.03, 0.0, 0.03, 0.06), (0.14, 0.19), (-0.1, -0.05, 0.0, 0.05, 0.1))


def walked():
    """Each joint group's fastest swing and widest sweep over WALK_S of the robot's walk: a spasm's bound."""
    from machine.process import worker
    w = Watch(0.0, -1.0, 0.0)
    worker.apply(w.s, {'twist': WALK})
    w.go(WALK_S)
    return w.spasm()


def _lain(w):
    """Where the robot lies on the bed nearest it as it stands: the robot's pelvis off its middle along it
    toward the robot's feet (m, + short of it), across it to the robot's left (m), its body's turn off
    its length (deg, left +); None with none."""
    from machine.way import furniture
    d, box = w.world.data, furniture.nearest(w.g, 'lie_bed')[6]
    if box is None:
        return None
    _kind, (px, _py, pz), half, turn = box[:4]
    j = 0 if half[0] > half[2] else 2
    ux, uz = turn[0][j], turn[2][j]
    head = d.xpos[w.world.model.body('head').id]
    bx, bz, ox, oz = float(head[0] - d.qpos[0]), float(head[2] - d.qpos[2]), float(d.qpos[0]) - px, float(d.qpos[2]) - pz
    s = math.copysign(1.0, bx * ux + bz * uz)
    return [round(-s * (ox * ux + oz * uz), 3), round(s * (ox * uz - oz * ux), 3),
            round(math.degrees(math.atan2(bx * uz - bz * ux, s * (bx * ux + bz * uz))), 1)]


def _on(w):
    """Whether the bed bears all of the robot as the world has it: the robot's pelvis, head and feet over its
    mattress (the room's `bed` box, its top's footprint) and the lodge's scenery - its floor - bearing none of the
    robot. Judged by the robot's prop alone, a lie from the long side was held with its pelvis 0.18 m past the edge
    and its feet on the floor."""
    import numpy as np
    m, d = w.world.model, w.world.data
    bed = m.geom('bed').id
    turn, half = d.geom_xmat[bed].reshape(3, 3), m.geom_size[bed]
    ends = [d.qpos[0:3]] + [d.xpos[m.body(n).id] for n in ('head', 'left_foot', 'right_foot')]
    over = all(abs(float(a)) <= float(h) for p in ends
               for a, h in zip((turn.T @ (np.asarray(p, float) - d.geom_xpos[bed]))[0::2], half[0::2]))
    # the robot's own by its body's root (a rug under the bed on its own body, on the floor, read as the
    # floor bearing the robot)
    mine, force, floor = m.body_rootid[m.geom_bodyid] == m.body_rootid[w.world.pelvis], np.zeros(6), 0.0
    for k in range(d.ncon):
        a, b = int(d.contact[k].geom1), int(d.contact[k].geom2)
        if mine[a] != mine[b] and a not in w.furn and b not in w.furn:
            w.world._mj.mj_contactForce(m, d, k, force)
            floor += abs(float(force[0]))
    return bool(over and floor == 0.0)


def _goal(w, goal, rise, limit, rise_s, t0, judged=None):
    """(seconds to `goal` borne, held REST_S and the robot's joints' program over - and where `judged`, where the
    robot ended as it judges the robot (`_on`) -, seconds to up within `rise_s` once `rise` is said - up held REST_S
    -, None unsaid) from `t0`. Counted up the moment the robot stood, 7 chair rises of 58 that fell within 3 s were
    risen; said as its pull up the bed still played, it was cut and the robot rose from 0.49 m in, not 1.11,
    the robot's knees past its end (F's errand test waits for it too)."""
    from machine.law import modal
    from machine.process import sprung, worker
    g = w.g
    def borne(q):
        return sprung.doing(g) == goal and float(g['y'][modal.PROP]) > PROPPED
    reached = round(g['t'] - t0, 2) if w.go(limit - (g['t'] - t0), borne) else None
    if reached is not None:
        w.go(REST_S)
        w.go(limit, lambda q: g.get('played') is None)
        w.lain, w.on = _lain(w), (judged(w) if judged is not None else True)
    held = reached is not None and w.s['fallen_at'] is None and sprung.doing(g) == goal and getattr(w, 'on', True)
    up = None
    if held and rise:
        worker.apply(w.s, {'say': rise})
        t2 = g['t']
        if w.go(rise_s, lambda q: sprung.doing(g) in ('stand', 'rest') and float(g['y'][modal.PROP]) < UNPROPPED):
            up = round(g['t'] - t2, 2)
            w.go(REST_S)
    return reached, held, up


def _out(w, limit, t0):
    """(seconds to the robot's pelvis out past the door's line `room.TO` and its errand ended, whether it is out and
    up REST_S on, None: no rise) from `t0` - the door's goal."""
    from machine.world import room
    g = w.g
    out = w.go(limit - (g['t'] - t0), lambda q: float(q.world.data.qpos[2]) > room.TO and not g.get('_errand'))
    reached = round(g['t'] - t0, 2) if out else None
    if out:
        w.go(REST_S)
    return reached, out and w.s['fallen_at'] is None, None


def _parts(phases, t0):
    """({`phase/doing`: s}, s): the seconds an errand begun at `t0` spent in each of `Watch.phases`' tags till its
    stunt began - its errand over, a `None/` tag -, and that begin's second (None while it never did)."""
    parts, end = {}, None
    for (t, tag, _x, _z), after in zip(phases, phases[1:] + [None]):
        if t < t0 - 1e-9 or end is not None:
            continue
        if tag.startswith('None/'):
            end = round(t - t0, 2)
        elif after is not None:
            parts[tag] = round(parts.get(tag, 0.0) + after[0] - t, 2)
    return {tag: s for tag, s in parts.items() if s > 0.0}, end


def one(x, z, yaw, verb, said=False, rise=False, trace=False, *, record=None):
    """The robot's errand `verb` from (x, z, `yaw`), as F says it or `said` as a prompt does: a line's fields, the robot's
    rise's rows (`house_watch._row`) with them where `trace`; its loop recorded from its say to the run's end
    where `record` names it (`watch.recorded`: recordings/NAME.jsonl)."""
    from types import SimpleNamespace as SN
    from machine.senses import edge
    from machine.process import worker
    from terminal.views import gym, scanner, viewpoint
    w = Watch(x, z, yaw)
    g, w.trace = w.g, [] if trace else None
    st = {'body': SN(send=lambda **cmd: worker.apply(w.s, cmd)), 'scanner': scanner.VisionScanner(),
          'now': worker.told(w.s), 'yaw': 180.0, 'tour': None, **viewpoint.HOME}
    offers = gym.offered(st)
    out = {'x': x, 'z': z, 'yaw': round(yaw, 3), 'verb': verb, 'said': said}
    pick = [k for k, o in enumerate(offers) if o[1] == verb]
    if not said and not pick:
        return dict(out, result='not offered')
    if record:
        worker.apply(w.s, {'record': record})
    if said:
        worker.apply(w.s, {'say': verb})
    else:
        out['key'] = offers[pick[0]][0]
        gym.chose(st, gym.DIGITS.index(offers[pick[0]][0][1:]))
    t0, dock = g['t'], []
    goal, rise_verb, limit, rise_s = GOALS[verb]

    def docked(q):
        er = g.get('_errand') or {}
        if er.get('phase') == 'done' and not dock:
            p = w.world.data.qpos
            dx, dz = float(p[0]) - er['x_dock'], float(p[2]) - er['z_dock']
            dock.extend((round(dx * er['nx'] + dz * er['nz'], 3), round(dx * er['tx'] + dz * er['tz'], 3),
                         round(math.remainder(float(edge.yaw(g['sense'])) - er['hdd'], 2.0 * math.pi), 3),
                         round(g['t'] - t0, 2)))
        return not g.get('_errand')
    w.go(limit, docked)
    lies = verb.startswith('lie')
    reached, held, up = (_out(w, limit, t0) if goal == 'out' else
                         _goal(w, goal, rise_verb if rise else None, limit, rise_s, t0, _on if lies else None))
    fell = None if w.s['fallen_at'] is None else round(w.s['fallen_at'] - t0, 2)
    ok = held and fell is None and (up is not None or not rise)
    if record:
        from tools.sim import scenarios
        scenarios.ended(w.s)
    parts, stunt = _parts(w.phases, t0)
    return dict(out, dock=dock or None, reached=reached, held=held, up=up, fell=fell, spasm=w.spasm(), bumps=w.bumps,
                phases=w.phases[-12:], stops=w.stops, parts=parts, stunt=stunt, lain=getattr(w, 'lain', None) if lies else None, on=getattr(w, 'on', None) if lies else None,
                result='ok' if ok else ('fell' if fell is not None else 'short'), **({'trace': w.trace} if trace else {}))


def dock(dx, spar, dyaw):
    """The chair's sit laid at its dock `dx` along its edge, the robot's root `spar` off it, `dyaw` turned off
    it; held, risen: a line's fields."""
    from machine.world import room
    from machine.process import worker
    w = Watch(room.CHAIR_AT[0] + dx, room.CHAIR_AT[1] - room.SEAT[2] - spar, math.pi + dyaw)
    worker.apply(w.s, {'say': 'sit_chair'})
    reached, held, up = _goal(w, 'seated', 'rise_chair', 15.0, GOALS['sit_chair'][3], w.g['t'])
    fell = None if w.s['fallen_at'] is None else round(w.s['fallen_at'], 2)
    return {'dx': dx, 'spar': spar, 'dyaw': dyaw, 'reached': reached, 'held': held, 'up': up, 'fell': fell,
            'spasm': w.spasm(), 'result': 'ok' if up is not None and fell is None else ('fell' if fell is not None else 'short')}


def spots():
    """(x, z) on the lodge's free floor: a GRID_M grid CLEAR_M clear of every furniture box."""
    from machine.world import physics, room
    from machine.process import worker
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    world = worker.session()['g']['world']
    m, d = world.model, world.data
    boxes = [(float(d.geom_xpos[i][0]), float(d.geom_xpos[i][2]), float(m.geom_size[i][0]), float(m.geom_size[i][2]))
             for i in range(m.ngeom) if named(m, i, FURNITURE) and float(d.geom_xpos[i][1]) > -0.5]
    xs = [round(-room.WIDE + 0.5 + GRID_M * k, 2) for k in range(int((2.0 * room.WIDE - 1.0) / GRID_M) + 1)]
    zs = [round(room.FROM + 0.5 + GRID_M * k, 2) for k in range(int((room.TO - room.FROM - 1.0) / GRID_M) + 1)]
    return [(x, z) for x in xs for z in zs
            if all(abs(x - bx) > hx + CLEAR_M or abs(z - bz) > hz + CLEAR_M for bx, bz, hx, hz in boxes)]


def docked(verb):
    """(x, z, heading) of the robot's dock on each face `verb` docks it at (`furniture.GOES`), of each thing
    of the lodge it goes to, that the robot's walk reaches (`dock.docked`'s reach): its heels its stunt's
    standoff off the face's edge - the robot's soles' middle `poise.HALF_M` and the standoff out of it as the robot
    stands on them, the sit's own reading (`furniture.seen`), not where it is laid 3 cm behind them: so
    laid, the bed's sit rocked it off its heels and it perched on its end -, the robot's back
    to it: a bed's end and its sides, a seat's front."""
    from machine.law import modal, poise
    from machine.texts import maneuver
    from machine.process import sprung
    from machine.way import dock, furniture
    at = (0.0, -1.0)
    w = Watch(at[0], at[1], 0.0)
    sprung.looked(w.g)
    things, standoff = list(w.g['things']), maneuver.standoff(verb, w.g['suite'])
    floor = min(float(f['sole'][1]) for f in w.g['s']['feet'])
    laid: list[Any] = [dock.docked(at, things, floor, verb, box, standoff) for box in things
            if len(box) >= 4 and furniture.GOES[verb][0](box, things)]
    # the robot's soles' middle as the sit reads it ahead of where the robot was laid, facing +z
    ahead = float(w.g['y'][modal.SOLE].reshape(2, 3)[:, 2].mean() + w.world.data.qpos[2] - w.g['est']['pos'][2]) - at[1]
    out = poise.HALF_M + standoff - ahead
    return [(round(x + out * math.sin(h), 3), round(z + out * math.cos(h), 3), round(h % math.tau, 3))
            for d in laid if d is not None for h, (x, z) in d['reach']]


def _relayed(argvs, bench=None) -> list[dict]:
    """Each run its own process on the relay's batons (`focus.relay`), on `bench` (another tree's house.py) or this
    one: their lines' fields."""
    from tools.dev import focus
    jobs = [focus.Job('house_%d' % k, [sys.executable, '-X', 'utf8', bench or os.path.abspath(__file__)] + a, RUN_GB, RUN_S, None)
            for k, a in enumerate(argvs)]
    lines = [[ln for ln in (text or '').splitlines() if ln.startswith('{')] for _job, text, _code, _s in focus.relay(jobs)]
    return [dict(json.loads(ln[-1])) if ln else dict(result='crashed', spasm={}) for ln in lines]


def paired(runs, rows, others):
    """Lines, a verb each, of `rows` (this tree's runs, `one`'s fields) beside `others` (the same `runs` on another
    tree): ok, fell and short on each, the paired runs ok on both - their seconds to the goal (`reached`) apart, by
    median and mean, and how many each way past 0.3 s -, their mean part apart where both tell `parts`, and the runs
    whose result differs."""
    import statistics
    lines = []
    for verb in sorted({a[4] for a in runs}):
        ks = [k for k, a in enumerate(runs) if a[4] == verb]
        tally = lambda rs: ' '.join('%s %d' % (c, sum(1 for k in ks if rs[k].get('result') == c)) for c in ('ok', 'fell', 'short'))
        both = [k for k in ks if rows[k].get('result') == others[k].get('result') == 'ok' and rows[k].get('reached') is not None
                and others[k].get('reached') is not None]
        apart = [rows[k]['reached'] - others[k]['reached'] for k in both]
        lines.append('%s: here %s | there %s | paired %d: %+.2f s median, %+.2f mean (here faster %d, slower %d)' % (
            verb, tally(rows), tally(others), len(apart), statistics.median(apart) if apart else 0.0,
            statistics.mean(apart) if apart else 0.0, sum(d < -APART_S for d in apart), sum(d > APART_S for d in apart)))
        told = [k for k in both if rows[k].get('parts') is not None and others[k].get('parts') is not None]
        tags = sorted({t for k in told for t in list(rows[k]['parts']) + list(others[k]['parts'])})
        moved = [(t, sum(rows[k]['parts'].get(t, 0.0) - others[k]['parts'].get(t, 0.0) for k in told) / len(told)) for t in tags]
        lines += ['   parts apart: ' + ', '.join('%s %+.2f' % m for m in moved if abs(m[1]) >= PART_S)] if told else []
        lines += ['   flipped: ' + ' '.join('(%s %s %s) %s->%s' % (*runs[k][1:4], others[k].get('result'), rows[k].get('result'))
                                           for k in ks if rows[k].get('result') != others[k].get('result'))]
    return lines


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('verbs', nargs='*', help='errands: %s' % ', '.join(GOALS))
    p.add_argument('--one', nargs=4, metavar=('X', 'Z', 'YAW', 'VERB'), help='one spot, here')
    p.add_argument('--dock', nargs=3, type=float, metavar=('DX', 'SPAR', 'DYAW'), help='one dock, here')
    p.add_argument('--docks', action='store_true', help='the chair at its dock, off by DOCK_GRID, on the relay')
    p.add_argument('--docked', action='store_true', help='from the robot\'s dock at each face each verb docks its at')
    p.add_argument('--said', action='store_true', help='said as a prompt says it, seen or not')
    p.add_argument('--rise', action='store_true', help='its rise said once it held')
    p.add_argument('--walked', action='store_true', help='its walk\'s fastest swings, here')
    p.add_argument('--every', action='store_true', help='every run\'s line, not only the short, fallen or spasmed')
    p.add_argument('--trace', action='store_true', help='its rise traced (house_watch.TRACED, each TRACE_S)')
    p.add_argument('--record', help='with --one: the robot\'s loop recorded from its say, recordings/NAME.jsonl (`watch.recorded`)')
    p.add_argument('--parts', action='store_true', help='each verb\'s mean seconds in each phase/doing to its stunt')
    p.add_argument('--against', help='another tree (its root): each run on its own bench too, read in pairs')
    args = p.parse_args(argv)
    flags = ['--said'] * args.said + ['--rise'] * args.rise + ['--trace'] * args.trace
    if args.walked:
        print(json.dumps(walked()), flush=True)
        return 0
    if args.one:
        print(json.dumps(one(float(args.one[0]), float(args.one[1]), float(args.one[2]), args.one[3], args.said, args.rise,
                             args.trace, record=args.record)), flush=True)
        return 0
    if args.dock:
        print(json.dumps(dock(*args.dock)), flush=True)
        return 0
    runs = ([['--dock', str(a), str(b), str(c)] for a in DOCK_GRID[0] for b in DOCK_GRID[1] for c in DOCK_GRID[2]]
            if args.docks else [['--one', str(x), str(z), str(h), v] + flags for x, z, h, v in (
                [(x, z, h, v) for v in args.verbs or ['sit_chair'] for x, z, h in docked(v)] if args.docked
                else [(x, z, h, v) for x, z in spots() for h in HEADINGS for v in args.verbs or ['sit_chair']])])
    bound = _relayed([['--walked']])[0]
    rows = _relayed(runs)
    counts = {}
    spasms = {}
    for k, r in enumerate(rows):
        got = r.get('spasm')
        spasms[k] = [n for n, (fast, *_more) in (got if isinstance(got, dict) else {}).items() if n in SPASM and fast > bound.get(n, (math.inf,))[0]]
        spasm = spasms[k]
        key = '%s%s' % (r.get('result'), ' spasm' if spasm and r.get('result') == 'ok' else '')
        counts[key] = counts.get(key, 0) + 1
    print('walk %s | %s' % (bound, '  '.join('%s %d' % kv for kv in sorted(counts.items()))), flush=True)
    for k, r in enumerate(rows):
        if r.get('result') not in ('ok', 'not offered') or spasms[k] or (args.every and r.get('result') == 'ok'):
            print(json.dumps(dict(r, spasms=spasms[k])), flush=True)
    for verb in sorted({a[4] for a in runs}) if args.parts and not args.docks else ():
        told = [r['parts'] for a, r in zip(runs, rows) if a[4] == verb and r.get('result') == 'ok' and r.get('parts')]
        mean = {t: sum(pt.get(t, 0.0) for pt in told) / len(told) for t in {t for pt in told for t in pt}} if told else {}
        print('%s parts: %s' % (verb, ', '.join('%s %.2f' % kv for kv in sorted(mean.items(), key=lambda kv: -kv[1]) if kv[1] >= PART_S)), flush=True)
    if args.against and not args.docks:
        others = _relayed(runs, os.path.join(os.path.abspath(args.against), 'host', 'tools', 'sim', HERE))
        print('\n'.join(paired(runs, rows, others)), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
