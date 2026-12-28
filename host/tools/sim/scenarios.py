#!/usr/bin/env python3
"""The robot's scenarios in MuJoCo: a scene placed, commanded as a player would, judged by the world.

    python tools/sim/scenarios.py                    # every scenario on the relay, a table
    python tools/sim/scenarios.py wall chair         # those named; --shoves the shoves' polar
    python tools/sim/scenarios.py --one wall         # one, its line as JSON (the relay's)
    python tools/sim/stunts.py                       # the takes' scenarios (STUNTS) against them

A scenario is a scene (`floor.scenario`: a floor event, a chair, a bed) and its commands at their
seconds through the robot's worker's session as the page gives them. The referee reads the
world's truth the robot's law never sees: whether it fell, what bore it off its soles -
the floor, a chair, a mattress, a wall -, its soles' loads, where its pelvis went, each
segment's jerk (`JERKED`) through a 20 ms window, its 99th percentile and peak; a stunt's rows as the page
records the robot, measured as its take is (`stunts.measured`).
"""
import argparse
import json
import math
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine import blas
from machine.world import floor as fl
from machine.texts import takes
from tools.sim import WOBBLE_RAD, stunts
from tools.sim.player import KEYS, PLAYS, SHOVE_S, SHOVES, STOP, WALK, played
from tools.sim.staged import PLAYED_S, STUNTS

#: What bears the robot, by the body it is: the props a scene places.
BEARS = {'chair': 'chair', 'chair_low': 'chair', 'prop_bed': 'bed', 'wall': 'wall', 'tree': 'tree'}
#: A goal held, s; jerk window, s; an obstacle met past, N; standing on after the last command, s.
HELD_S, JERK_S, MET_N, STILL_S = 1.0, 0.02, 20.0, 6.0
#: The segments whose jerk is judged.
JERKED = ('pelvis', 'torso', 'head', 'left_hand', 'right_hand', 'left_foot', 'right_foot')


def _walk(seconds, then=STILL_S):
    """Walk from 1 s for `seconds`, then stop and stand `then` s: (commands, seconds)."""
    return [(1.0, {'twist': WALK}), (1.0 + seconds, {'twist': STOP})], 1.0 + seconds + then


#: name: (scene, commands, seconds, goal, its number). A goal: 'met' (the obstacle touched and
#: the robot stopped at it), 'past' m (the robot's pelvis that far on), 'rose'/'sank' m (its pelvis
#: that much higher or lower at the end), 'lay' (a bed bearing more of it than its soles do for
#: HELD_S, by the world's contacts, and at the end more than the floor and its soles: a flat fall off
#: it or a stand passed), 'sat' (so, and the robot's soles bearing it at the end: risen), 'stands' (on
#: the robot's soles, a chair's seat or not), 'refused' (the say refused, naming its aim, the robot's
#: standing). The bed and the chair by their texts (stunts.md).


SCENARIOS: dict[str, Any] = {
    'wall': ('wall', *_walk(4.0), 'met', 'wall'),
    'tree': ('tree', *_walk(4.0), 'met', 'tree'),
    'sill': ('sill', *_walk(5.0), 'past', 1.0),
    'rug': ('rug', *_walk(5.0), 'past', 1.5),
    'hole': ('hole', *_walk(5.0), 'past', 1.3),
    'slip': ('slip', *_walk(5.0), 'past', 1.2),
    'ice': ('ice', *_walk(6.0), 'past', 1.7),
    'ice_told': ('ice', [(0.5, {'grip': 0.1})] + _walk(13.0)[0], _walk(13.0)[1], 'past', 2.8),
    # the player's jog (W) onto the ice untold: across it gliding on both soles, crouched
    'ice_jog': ('ice', [(1.0, {'twist': KEYS['W']}), (4.0, {'twist': STOP})], 4.0 + STILL_S, 'past', 2.5),
    'snow': ('snow', *_walk(6.0), 'past', 2.0),
    'asphalt': ('asphalt', *_walk(6.0), 'past', 2.0),
    # walked 8 s: the flight is up by 5 s and its landing is 6 m - at the told walk's own pace 10 s run 9.5 m, off its end
    'stairs': ('stairs', [(0.0, {'floor': fl.told_stairs()})] + _walk(8.0)[0], _walk(8.0)[1], 'rose', 0.70),
    'stairs_down': ('stairs_down', *_walk(10.0), 'sank', 0.70),
    'lodge_down': ('lodge', *_walk(14.0), 'sank', 0.70),
    'slope': ('slope', *_walk(7.0), 'rose', 0.45),
    'slope_down': ('slope_down', *_walk(7.0), 'sank', 0.45),
    'cross_slope': ('cross_slope', *_walk(6.0), 'past', 2.0),
    'chair': ('chair_behind', [(1.0, {'say': 'sit_chair'}), (8.0, {'say': 'rise_chair'})], 14.0, 'sat', 'chair'),
    'chair_low': ('chair_low_behind', [(1.0, {'say': 'sit_chair'}), (8.0, {'say': 'rise_chair'})], 14.0, 'sat', 'chair'),
    'bed': ('bed_behind', [(1.0, {'say': 'lie_bed'})], 16.0, 'lay', 'bed'),
    'bed_foot': ('bed_foot_behind', [(1.0, {'say': 'lie_bed'})], 20.0, 'lay', 'bed'),
    'bed_leg': ('bed_foot_behind', [(1.0, {'say': 'leg_bed'})], 12.0, 'lay', 'bed'),
    'bed_rise': ('bed_behind', [(1.0, {'say': 'lie_bed'}), (16.0, {'say': 'rise_bed'})], 26.4, 'sat', 'bed'),
    'mattress': ('mattress_under', [(1.0, {'say': 'lie_floor'})], 16.0, 'sank', 0.5),
    'hop_down': ('on_chair', [(1.0, {'say': 'hop_down_chair'})], 6.0, 'sank', 0.40),
    'hop_up': ('chair_ahead', [(1.0, {'say': 'hop_up_chair'})], 6.0, 'rose', 0.40),
}
SCENARIOS.update({'play_' + n: ('flat', *played(k), 'stands', None) for n, k in PLAYS.items()})

#: A shove's fall that is no failure: the robot's head onto the floor slower than this, m/s (`player.SHOVES`).
FALL_M_S = 1.0
#: A shove's run, s; a shove past this may fell the robot, N; the span its last speed is read over, s.
SHOVED_S, FELLING_N, LAST_S = 9.0, 150, 0.05
#: The percentile a run's jerk is told by; the share of its weight its soles bear once it has risen; how often a
#: recording's writer is asked whether it is done.
JERK_PERCENTILE, RISEN, ASKED = 99, 0.8, 200

SCENARIOS.update({key: (scene, plan, (PLAYED_S if start is None else start) + ref['seconds'] + STILL_S, 'stunt', key)
                  for key, (_take, scene, plan, start, _signature) in STUNTS.items()
                  for ref in [stunts.reference().get(key, {'seconds': 0.0})]})


def placed(s, scene):
    """`scene` laid round the robot in its session `s`: a floor event, or a chair or a bed set at it."""
    from machine.process import worker
    worker.apply(s, {'scenario': scene})


def row(g, world):
    """The robot's look's row now, as the page records it (`humanoid_keys.row`)."""
    from machine.body.figure import JOINTS
    from terminal.views.humanoid_keys import HEADER, row
    d = world.data
    angles = {j: math.degrees(float(d.qpos[world.qadr[i]])) for i, j in enumerate(JOINTS)}
    now = {'t': g['t'], 'stage': '', 'speed': float(d.qvel[2]), 'phase': 0.0,
           'loads': tuple(float(v) for v in g['loads']), 'where': tuple(d.qpos[0:3].tolist()),
           'turn': tuple(d.qpos[3:7].tolist()), 'angles': angles, 'set': angles, 'watts': 0.0}
    return dict(zip(HEADER, row(now, 0.0)))


def stunt_window(key, played=None):
    """(from, to) s of a stunt's measured rows: from its telling and the take's entering
    (`takes.ENTER_S`) - told None, from the s `played` its joint program began -, for its take's seconds at the
    robot's size (`stunts.similar`)."""
    ref, told = stunts.reference()[key], STUNTS[key][3]
    start = float(played or 0.0) if told is None else told + takes.ENTER_S
    return start, start + max(ref['seconds'] * stunts.similar(ref['leg'], 'time'), 0.1)


def borne(world, robot_own, kinds, force):
    """({kind: N up}, {kind: N}) of what the robot touches now (`robot_own` 2 a sole's body, 1 another of
    its own): its soles ('soles'), and the rest by the body its contact is with
    (`kinds`, else 'floor') - what holds it up, the normal forces' upward parts (its shins on a
    chair's edge pushed it 1.8 kN sideways), and the normal forces whole (a wall's push)."""
    m, d, up, whole = world.model, world.data, {}, {}
    for i in range(d.ncon):
        c = d.contact[i]
        a, b = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if (robot_own[a] > 0) == (robot_own[b] > 0):
            continue
        mine, other = (a, b) if robot_own[a] else (b, a)
        world._mj.mj_contactForce(m, d, i, force)
        kind = 'soles' if robot_own[mine] > 1 else kinds.get(m.body_rootid[other], 'floor')
        up[kind] = up.get(kind, 0.0) + abs(float(force[0]) * float(c.frame[1]))
        whole[kind] = whole.get(kind, 0.0) + abs(float(force[0]))
    return up, whole


def _asked(name):
    """(the scene, the commands, the seconds, the goal, its number) of a scenario, or of a shove."""
    shove = SHOVES.get(name)
    if not shove:
        return SCENARIOS[name]
    n, way, gait, at = shove
    yaw = math.radians(way)
    plan = ([(0.5, {'twist': WALK})] if gait == 'walk' else []) + [
        (at, {'push': (n * math.sin(yaw), 0.0, n * math.cos(yaw)), 'seconds': SHOVE_S})]
    return 'flat', plan, SHOVED_S, 'held', n


class _Run:

    """A scenario's passes as they are judged: the robot's way, its fall and its head's hit, what bore it and what it
    touched, its law's conditioning, the look's rows."""

    def __init__(self, s):
        import numpy as np
        from machine.senses import edge
        from machine.law import modal
        from machine.stack import rounds
        self.s, self.world = s, s['g']['world']
        m = self.world.model
        self.robot_own = np.array([edge.rooted(m, b, self.world.pelvis) for b in range(m.nbody)], int)
        self.robot_own[[m.body(n).id for n in edge.INSOLES]] = 2
        self.kinds = {m.body(n).id: k for n, k in BEARS.items()}
        self.weight = float(s['g']['fr'][modal.WEIGHT])
        self.head, self.force = m.body('head').id, np.zeros(6)
        self.jerked = [m.body(n).id for n in JERKED]
        self.leg_cols = [s['g']['body'].act[leg] for leg in rounds.LEGS]
        self.track, self.fell, self.hit, self.bore, self.most = [], None, None, {}, {}
        self.rows, self.told_at, self.began = [], -math.inf, None
        self.sigma_min, self.scale_min, self.shrunk, self.qacc_max = math.inf, 1.0, 0, 0.0

    def _solved(self, g):
        """A law pass's solve: its torques' least scale, its accelerations' most, its legs' least singular value."""
        import numpy as np
        got, gs = g['got'], g['s']
        sc = float(got['scale'])
        self.scale_min = min(self.scale_min, sc)
        self.shrunk += int(sc < 1.0 - 1e-6)
        self.qacc_max = max(self.qacc_max, float(np.abs(got['qacc'][g['body'].act]).max()))
        for side in (0, 1):
            leg = gs['feet'][side]['J6'][:, self.leg_cols[side]]
            sv = math.sqrt(max(float(blas.eigh(blas.mm(leg.T, leg))[0][0]), 0.0))
            self.sigma_min = min(self.sigma_min, sv)

    def _touched(self, g):
        """What bears the robot now, by the world's contacts: the most of each kind, and how long each bore more than its
        soles."""
        now, whole = borne(self.world, self.robot_own, self.kinds, self.force)
        for kind, n in whole.items():
            self.most[kind] = max(self.most.get(kind, 0.0), n)
        for kind, n in now.items():
            if kind != 'soles' and n > now.get('soles', 0.0):
                self.bore[kind] = self.bore.get(kind, 0.0) + 0.01
        g['_borne'] = now

    def note_pass(self):
        """The pass just stepped."""
        from tools.sim import look
        s, d = self.s, self.world.data
        g = s['g']
        self.began = (g.get('played') or {}).get('at') if self.began is None else self.began
        if g['n'] % g['every'] == 1 and 'got' in g and 's' in g:
            self._solved(g)
        if s['fallen_at'] is not None and self.fell is None:
            self.fell = round(g['t'], 3)
        if self.fell is not None and self.hit is None and float(d.xpos[self.head][1]) < 0.25:
            self.hit = float(blas.norm(d.cvel[self.head][3:]))
        self.track.append((g['t'], *d.qpos[0:3].tolist(), *d.xpos[self.jerked].ravel().tolist()))
        if g['t'] - self.told_at >= 1.0 / look.RATE_HZ:
            self.told_at = g['t']
            self.rows.append(row(g, self.world))
        if g['n'] % 10 == 0:
            self._touched(g)

    def jerk_by(self, worst):
        """{segment: `worst` of its jerk, through a window of JERK_S, m/s^3}."""
        import numpy as np
        t, w = np.array(self.track), max(1, int(JERK_S / 0.001))
        smooth = lambda p: np.cumsum(p, axis=0)[w:] / w - np.cumsum(p, axis=0)[:-w] / w
        jerks = lambda p: np.linalg.norm(np.diff(smooth(p), n=3, axis=0), axis=1) / 0.001 ** 3
        return {seg: round(float(worst(jerks(t[:, 4 + 3 * k:7 + 3 * k]))), 1) if len(t) > 4 * w else math.nan
                for k, seg in enumerate(JERKED)}

    def run_fields(self):
        """The run's fields, its goal's aside."""
        import numpy as np
        s, t, end = self.s, np.array(self.track), self.s['g'].get('_borne', {})
        qw, qx, qy, qz = (float(v) for v in self.world.data.qpos[3:7])
        return {'went': round(float(t[-1, 3] - t[0, 3]), 3), 'rose': round(float(t[-1, 2] - t[0, 2]), 3),
                'rolled': round(abs(math.degrees(math.atan2(2.0 * (qw * qz + qx * qy),
                                                            math.hypot(1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qz - qw * qy))))), 1),
                'speed': round(float(blas.norm(t[-1, 1:4] - t[-51, 1:4]) / LAST_S), 3),
                'bore': {kd: round(v, 2) for kd, v in self.bore.items()}, 'ended': {kd: round(v) for kd, v in end.items()},
                'touched': {kd: round(v) for kd, v in self.most.items() if kd not in ('floor', 'soles')},
                'on_soles': round(sum(s['g']['loads']) / self.weight, 2), 'head_hit': self.hit,
                'sigma_min': round(self.sigma_min, 4), 'scale_min': round(self.scale_min, 3),
                'shrunk': self.shrunk, 'qacc_max': round(self.qacc_max, 1),
                'jerk': self.jerk_by(lambda j: np.percentile(j, JERK_PERCENTILE)), 'jerk_peak': self.jerk_by(np.max),
                'refused': s.get('refused')}

    def stunt_moved(self, aim):
        """A told stunt's measures, judged to where a program of the robot's joints began after its window opened (`began`,
        kept past the program's end), the next move's: the bed's sit, then its pull from the landed stage; the scoot's,
        its own."""
        cut = self.began or 0.0
        whole = STUNTS[str(aim)][3] is None or cut < float(stunt_window(aim)[0] or 0.0)
        return stunts.moved(self.rows if whole else [r for r in self.rows if float(r['t']) <= cut],
                            *stunt_window(aim, self.began or math.inf))


def ran(name, wobble=0.0, laid=None, texts=None, record=None):
    """{name, stood, fell_at, goal, met, went m, rose m, rolled deg (the robot's pelvis about its way at
    the end), speed m/s, bore {kind: share held}, ended {kind: N up at the end}, jerk}: laid turned
    `wobble` rad about up, of its texts `texts` where given (`worker.session`); `laid(s)` each pass after;
    `record` (NAME, from s, to s), its loop recorded the while (`watch.recorded`: recordings/NAME.jsonl)."""
    from machine.world import physics
    from machine.process import worker
    scene, plan, seconds, goal, aim = _asked(name)
    if record:
        marks: list = [(record[1], {'record': record[0]}), (record[2], {'record': None})]
        plan = list(plan) + marks
    # the lodge round the robot for its own scenes alone: its walls would end the longer walks
    physics.ROOM, physics.SIGHT = float(scene == 'lodge'), 0.0
    s = worker.session(texts=texts)
    refused = sorted({c['say'] for _at, c in plan if 'say' in c} - {e[0] for e in s['gym']})
    if refused:
        return {'name': name, 'stood': False, 'fell_at': None, 'goal': goal, 'aim': aim, 'refused': refused[0],
                'went': math.nan, 'rose': math.nan, 'speed': math.nan, 'bore': {}, 'on_soles': math.nan,
                'jerk': {seg: math.nan for seg in JERKED}, 'met': False}
    placed(s, scene)
    world = s['g']['world']
    q, cw, sw = world.data.qpos[3:7].copy(), math.cos(wobble / 2.0), math.sin(wobble / 2.0)
    world.data.qpos[3:7] = (q[0] * cw - q[2] * sw, q[1] * cw + q[3] * sw, q[2] * cw + q[0] * sw, q[3] * cw - q[1] * sw)
    world._mj.mj_forward(world.model, world.data)
    run, k = _Run(s), 0
    plan = sorted(((at, stunts.told(c)) for at, c in plan), key=lambda c: c[0])
    while s['g']['t'] < seconds and s['epoch'] == 0:
        while k < len(plan) and s['g']['t'] >= plan[k][0]:
            worker.apply(s, plan[k][1])
            k += 1
        worker.stepped(s)
        if laid is not None:
            laid(s)
        run.note_pass()
    if record:
        ended(s)
    out = {'name': name, 'stood': run.fell is None, 'fell_at': run.fell, 'goal': goal, 'aim': aim, **run.run_fields()}
    if goal == 'stunt':
        out['moved'] = run.stunt_moved(aim)
    out['met'] = judged(out)
    return out


def _lain(out, aim):
    """Whether the robot lay on `aim`: borne by it for HELD_S, its pelvis level, and at the end by it more than by the floor
    and its soles."""
    from machine.law import modal
    last = out['ended']
    return (out['bore'].get(aim, 0.0) >= HELD_S and out['rolled'] <= math.degrees(modal.LIST_RAD)
            and last.get(aim, 0) > max(last.get('floor', 0), last.get('soles', 0)))


#: A goal met by a robot that stood, by its name: (a run's line, its number) -> whether.
MET = {'met': lambda out, aim: out['touched'].get(aim, 0.0) > MET_N and out['speed'] < 0.1,
       'past': lambda out, aim: out['went'] >= aim,
       'rose': lambda out, aim: out['rose'] >= aim,
       'sank': lambda out, aim: out['rose'] <= -aim,
       'lay': _lain,
       'refused': lambda out, aim: aim in (out['refused'] or ''),
       'sat': lambda out, aim: out['bore'].get(aim, 0.0) >= HELD_S and out['on_soles'] >= RISEN}


def judged(out):
    """Whether a run met its goal, by the world's truth."""
    goal, aim = out['goal'], out['aim']
    if goal == 'stunt':
        return (not out.get('refused') and stunts.met(out['moved'], stunts.reference()[aim], STUNTS[aim][4])
                and (out['head_hit'] is None or out['head_hit'] < FALL_M_S))
    if goal == 'held':
        return out['stood'] or (aim > FELLING_N and out['head_hit'] is not None and out['head_hit'] < FALL_M_S)
    if not out['stood']:
        return False
    return MET[goal](out, aim) if goal in MET else True


def ended(s):
    """The recording on the robot's session `s` ended (`watch.recorded`) where the run ended first - a fall
    before the window's end -, its windows written before the run is summed."""
    import time
    from machine.process import watch
    scope = (s.get('recording') or {}).get('scope')
    watch.recorded(s, None)
    for _ in range(ASKED):
        if scope is None or not scope.pending:
            break
        time.sleep(0.1)


def _told(name, r):
    """A run's row as a line of the bench's table."""
    if 'error' in r:
        return '%-22s ERROR %s' % (name, r['error'][-120:])
    if 'rolled' not in r:
        return '%-22s refused %r: no text' % (name, r['refused'])
    return '%-22s %-5s %-7s %-6s %-6s %6.2f %6.2f %6.2f %-22s %5.2f %8.0f %8.0f' % (
        name, r['stood'], r['fell_at'] or '-', r['goal'], r['met'], r['went'], r['rose'], r['speed'],
        ' '.join('%s %.1f' % kv for kv in r['bore'].items()), r['on_soles'], r['jerk']['pelvis'], r['jerk']['head'])


def _named(args):
    """The runs asked: the scenarios named, or all and the shoves of `--shoves` N, each as it is and laid turned."""
    names = args.names or (list(SCENARIOS) + [n for n in SHOVES if args.shoves and n.split('_')[1] == args.shoves])
    wobbles = (0.0, WOBBLE_RAD, -WOBBLE_RAD) if args.wobbles else (0.0,)
    return [n if w == 0.0 else '%s@%+g' % (n, w) for n in names for w in wobbles]


def _alone(args):
    """`--one`: that scenario run here, of the texts' literals set, recorded where asked."""
    from machine.texts import tune
    lo, hi = (float(x) for x in args.window.split(','))
    return ran(args.one, args.wobble, texts=tune.given(dict(tune.setting(s) for s in args.set)) if args.set else None,
               record=(args.record, lo, hi) if args.record else None)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='*', help='scenarios (all where none)')
    parser.add_argument('--one', help="one scenario, its line as JSON")
    parser.add_argument('--wobble', type=float, default=0.0, help='with --one: laid turned this rad')
    parser.add_argument('--set', action='append', default=[], help='with --one: PATH:START:END=VALUE, a literal of the robot\'s texts')
    parser.add_argument('--wobbles', action='store_true', help='each laid turned 0 and 2e-4 rad either way too')
    parser.add_argument('--shoves', help="the shoves' polar too, of these N (80, 200)")
    parser.add_argument('--record', default=None, help='with --one: the robot\'s loop recorded over --window, '
                                                       'recordings/NAME.jsonl (`watch.recorded`)')
    parser.add_argument('--window', default='0,30', help='with --record: the seconds recorded, from,to')
    args = parser.parse_args(argv)
    if args.one:
        print(json.dumps(_alone(args)))
        return 0
    from tools.dev import focus
    names = _named(args)
    jobs = [focus.Job(n, [sys.executable, '-X', 'utf8', os.path.abspath(__file__), '--one', n.split('@')[0],
                          '--wobble', n.split('@')[1] if '@' in n else '0'], timeout=900.0) for n in names]
    rows = {}
    for job, text, _code, _seconds in focus.relay(jobs):
        line = next((ln for ln in reversed((text or '').splitlines()) if ln.startswith('{')), None)
        rows[job.name] = json.loads(line) if line else {'name': job.name, 'error': (text or '').strip()[-300:]}
    print('%-22s %-5s %-7s %-6s %-6s %6s %6s %6s %-22s %5s %8s %8s' % (
        'scenario', 'stood', 'fell at', 'goal', 'met', 'went', 'rose', 'speed', 'bore (s)', 'soles',
        'jerk pel', 'jerk hd'))
    for n in names:
        print(_told(n, rows[n]))
    print('%d of %d met' % (sum(bool(r.get('met')) for r in rows.values()), len(rows)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
