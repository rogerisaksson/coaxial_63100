#!/usr/bin/env python3
"""The robot's keys taking its errand over, handing it back as it moves, judged as its analyzers do.

    python tools/sim/takeover.py                          # every case from every spot on the relay: a sum, the bad rows
    python tools/sim/takeover.py --one X Z YAW CASE AT    # one run here, its row as JSON

A case from a cell of the lodge's free floor at a heading (`house.spots`, `house.HEADINGS`), the robot's chair
errand as F offers it there (`gym.offered`, `gym.chose`): `taken` - AT s into the errand's walk the robot's keys' WA
held TAKE_S, let go, STAND_S on; `handed` - its keys' W held WALK_S, let go, and AT s on its chair
errand chosen as F does while it still moves, run to its end or LIMIT_S. A row: the robot's fall, the robot's
stumbles from the first key on (`support.stumble`), its spasms counted (`motion.spasm`), the robot's
errand's last phase and whether it docked; no chair offered, 'not offered'.
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The keys held, s: WA taking the robot over, W before it hands back; the stand after a takeover, s; an errand at
#: most, s.
TAKE_S, WALK_S, STAND_S, LIMIT_S = 1.0, 1.5, 4.0, 40.0
#: Each case's moments, s: into the errand's walk (`taken`), after the robot's keys are let go (`handed`).
ATS = {'taken': (0.5, 1.5), 'handed': (0.0, 0.4)}


class _Hands:

    """A hand on the robot's errand in the lodge: its offers taken, its keys held, its stumbles and spasms watched."""

    def __init__(self, x, z, yaw):
        from types import SimpleNamespace as SN
        from machine.process import introspect, watch, worker
        from terminal.views import scanner, viewpoint
        from tools.sim import house
        w = self.w = house.Watch(x, z, yaw)
        self.g, self.tap, self.judge, self.told, self.keyed = w.g, introspect.Tap(), watch.Watch(), [], []
        self.st = {'body': SN(send=lambda **cmd: worker.apply(w.s, cmd)), 'scanner': scanner.VisionScanner(),
                   'now': worker.told(w.s), 'yaw': 180.0, 'tour': None, **viewpoint.HOME}

    def take_offer(self):
        """F's offer of the chair taken, where there is one: whether there was."""
        from terminal.views import gym
        offers = gym.offered(self.st)
        k = [i for i, o in enumerate(offers) if o[1] == 'sit_chair']
        if k:
            gym.chose(self.st, gym.DIGITS.index(offers[k[0]][0][1:]))
        return bool(k)

    def go_on(self, seconds, until=lambda _w: False):
        """`seconds` of passes watched, or till `until`."""
        def judged(_w):
            snap = self.tap.passed(self.w.s)
            if snap is not None:
                self.told.extend(self.judge.step(snap))
            return until(_w)
        return self.w.go(seconds, judged)

    def press_key(self, name):
        """The key `name` held from now."""
        from machine.process import worker
        from tools.sim import player
        self.keyed.append(self.g['t'])
        worker.apply(self.w.s, {'twist': player.KEYS[name]})

    def errand_phase(self):
        """The robot's errand's phase, None without one."""
        return (self.g.get('_errand') or {}).get('phase')

    def take_over(self, at):
        """The errand begun, and its walk taken over by W and A `at` s into it: what stopped it short, {} where nothing."""
        if not self.take_offer():
            return {'result': 'not offered'}
        if not self.go_on(LIMIT_S, lambda _w: self.errand_phase() == 'walk'):
            return {'result': 'no walk', 'phase': self.errand_phase()}
        self.go_on(at)
        self.press_key('wa')
        self.go_on(TAKE_S)
        self.press_key('-')
        self.go_on(STAND_S)
        return {}

    def hand_back(self, at):
        """W held, let go, and `at` s on the errand begun: what stopped it short, {} where nothing."""
        self.press_key('w')
        self.go_on(WALK_S)
        self.press_key('-')
        self.go_on(at)
        if not self.take_offer():
            self.go_on(STAND_S)
            fell = self.w.s['fallen_at']
            return {'result': 'not offered' if fell is None else 'bad', 'fell': self.since_key(fell)}
        self.go_on(LIMIT_S, lambda _w: not self.g.get('_errand'))
        return {}

    def since_key(self, t):
        """`t` s off the first key, None for None."""
        return None if t is None else round(t - self.keyed[0], 2)


def one(x, z, yaw, case, at):
    """A row of `case` from (x, z, `yaw`) at its moment `at`."""
    hands = _Hands(x, z, yaw)
    out = {'x': x, 'z': z, 'yaw': yaw, 'case': case, 'at': at}
    short = hands.take_over(at) if case == 'taken' else hands.hand_back(at)
    if short:
        return dict(out, **short)
    fell, after = hands.w.s['fallen_at'], [e for e in hands.told if e['t'] >= hands.keyed[0]]
    stumbles = [hands.since_key(e['t']) for e in after if e['event'] == 'stumble']
    docked = any(tag.startswith('done/') for _t, tag, _x, _z in hands.w.phases)
    bad = fell is not None or bool(stumbles)
    return dict(out, fell=hands.since_key(fell), stumbles=stumbles[:4],
                spasms=sum(e['event'] == 'spasm' for e in after), docked=docked,
                phase=hands.errand_phase(), result='bad' if bad else 'ok')


def _relayed(argvs):
    """Each run its own process on the relay's batons (`focus.relay`): their rows."""
    from tools.dev import focus
    from tools.sim import RUN_S
    from tools.sim.house import RUN_GB
    jobs = [focus.Job('takeover_%d' % k, [sys.executable, '-X', 'utf8', os.path.abspath(__file__)] + a, RUN_GB, RUN_S, None)
            for k, a in enumerate(argvs)]
    lines = [[ln for ln in (text or '').splitlines() if ln.startswith('{')] for _job, text, _code, _s in focus.relay(jobs)]
    return [dict(json.loads(ln[-1])) if ln else dict(result='crashed') for ln in lines]


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--one', nargs=5, metavar=('X', 'Z', 'YAW', 'CASE', 'AT'), help='one run, here')
    args = p.parse_args(argv)
    if args.one:
        x, z, yaw, case, at = args.one
        print(json.dumps(one(float(x), float(z), float(yaw), case, float(at))), flush=True)
        return 0
    from tools.sim import house
    rows = _relayed([['--one', str(x), str(z), str(h), case, str(at)]
                     for x, z in house.spots() for h in house.HEADINGS for case, ats in ATS.items() for at in ats])
    sums = {}
    for r in rows:
        key = '%s %s' % (r.get('case', '?'), r.get('result'))
        sums[key] = sums.get(key, 0) + 1
    print('  '.join('%s %d' % kv for kv in sorted(sums.items())), flush=True)
    for r in rows:
        if r.get('result') not in ('ok', 'not offered'):
            print(json.dumps(r), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
