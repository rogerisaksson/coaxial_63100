#!/usr/bin/env python3
"""The autotuner at runtime: the robot's walk tuned while it walks, its loop in a process of its own.

    python tools/sim/runtime.py                      # the robot's walk: windows, a Jacobian, a step judged
    python tools/sim/runtime.py --steps 3 --write    # converged and held elsewhere: written

The robot's loop (`loop`) walks linked (`tap.attached`), never waiting on this core: it drains the robot's raw
passes and looks and publishes tables (`tap.table`) of its walk's row compiled from its texts
with a state's literals spliced (`row`), laid at its barrier. A run (`window`) is WINDOW_S of the
robot's passes from SETTLE_S past a table's laying: its six residuals and the robot's form as offline
(`telemetry.scored`); the Jacobian, the step, its verdicts and the write offline's (`tools.sim.tune.tuned`),
its runs these windows one after another.
"""
import argparse
import math
import os
import sys
import time
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.sim import suite, telemetry, tune as tuner

#: The robot's walk's root; a window's settling past a table's laying and its length, s - whole strides
#: of the robot's walk and its blend's transient past (`gait.BLEND_S`); the robot's rings' seconds.
ROOT, SETTLE_S, WINDOW_S, RING_S = 'walk', 2.0, 6.0, 8.0
#: How long this core sleeps between drains, s; how long a window may take on the wall, s.
NAP_S, WALL_S = 0.005, 600.0


def loop(name):
    """The robot's loop, linked to `name`: its walk told, each new epoch's too, till the tuner says halt."""
    from machine.process import worker
    from tools.sim import scenarios
    s = worker.session()
    try:
        worker.apply(s, {'link': name})
        link, epoch = s['links'][0], None
        while not link.word('halt'):
            if s['epoch'] != epoch:
                worker.apply(s, {'twist': scenarios.WALK})
                epoch = s['epoch']
            worker.stepped(s)
    finally:
        for found in s.get('links', ()):
            found.closed()
        keep = s['g'].get('keep')
        if keep is not None:
            keep.close()


def row(c, state):
    """The robot's walk's row in its reached slots (`c['slots']`) compiled from the robot's texts with
    `state`'s literals ({span: value}) spliced: its gym re-read, its walk voiced
    (`voicing.walk`)."""
    from machine.texts import tune, voicing
    walked = voicing.walk(c['fr'], tune.evaluated(tune.given(state, c['texts']))[1])
    return {k: float(walked[k]) for k in c['slots']}


def _drained(c, seq, began):
    """The robot's link drained till its run of the table `seq` has its window or the robot fell: (its passes, its looks, when
    the window starts, the moments it fell at), None where its loop is gone or silent for WALL_S."""
    from machine.law import gait
    from machine.process import tap
    raws, looks, link = [], [], c['link']
    while c['robot'].is_alive() and time.time() - began <= WALL_S:
        got, seen = link.drained(0), link.drained(1)
        raws += [x for x in got if x[tap.HE['laid']] == seq]
        looks += list(seen)
        if raws:
            fell = [x[tap.HE['fell']] for x in raws if math.isfinite(x[tap.HE['fell']])]
            start = raws[0][tap.HE['t']] + gait.BLEND_S + SETTLE_S
        if raws and (fell or raws[-1][tap.HE['t']] >= start + WINDOW_S):
            return raws, looks, start, fell
        time.sleep(NAP_S)
    return None


def window(c, seq):
    """The robot's run of the table `seq` (`telemetry.scored`'s dict): its passes from SETTLE_S past
    its laying for WINDOW_S, or where the robot fell first, its fall."""
    from machine.process import tap
    began = time.time()
    ran = _drained(c, seq, began)
    if ran is None:
        return {'error': 'its loop %s' % ('gone' if not c['robot'].is_alive() else 'silent')}
    raws, looks, start, fell = ran
    kept = [x for x in raws if start <= x[tap.HE['t']] < start + WINDOW_S]
    look = [x for x in looks if start <= x[0] < start + WINDOW_S]
    if fell or not kept:
        return {'r': [math.inf] * len(c['gr']), 'fell': fell[0] if fell else raws[-1][tap.HE['t']], 'formed': True,
                'form': {}, 'wall': round(time.time() - began, 1)}
    out = telemetry.scored(c['got'], tap.measured(tap.cooked(kept), c['weight']), telemetry.rows(look), {'formed': True})
    return dict(out, fell=None, kind='behaviour', scene='flat', wall=round(time.time() - began, 1))


def walking(c):
    """Drained till the robot walks: its epoch past the suite's settling (`suite.SETTLE_S`), standing - a
    table laid at rest turns its rhythm on under its stand."""
    from machine.process import tap
    began = time.time()
    while time.time() - began < WALL_S and c['robot'].is_alive():
        got = c['link'].drained(0)
        c['link'].drained(1)
        if len(got) and got[-1][tap.HE['t']] >= suite.SETTLE_S and not math.isfinite(got[-1][tap.HE['fell']]):
            return
        time.sleep(NAP_S)


def runs(c):
    """The offline tuner's runs (`tools.sim.tune.runs`) as windows on the robot's loop, one after another:
    each state's table published once it walks (`walking`), laid, its window measured."""
    from machine.law import gait
    from machine.process import tap

    def ran(items):
        out = []
        for _root, state in items:
            walking(c)
            c['seq'] += 1
            began = time.time()
            payload = tap.table(row(c, state), gait.BLEND_S, gait.ROW_ID)
            while c['robot'].is_alive() and time.time() - began < WALL_S and not c['link'].published(payload):
                time.sleep(NAP_S)
            out.append(window(c, c['seq']))
        return out
    return ran


def _waited_out(robot):
    """The robot's process waited for, ended where it does not end by itself."""
    robot.join(10.0)
    if robot.is_alive():
        robot.terminate()
        robot.join(2.0)


def _robot_ended(c, robot):
    """The robot told to halt, its process done with."""
    try:
        c['link'].said('halt', 1)
    except Exception:
        pass
    if robot.pid is not None:
        _waited_out(robot)
    try:
        robot.close()
    except ValueError:
        pass


def main(argv=None):
    """The robot's loop started linked, its walk tuned on it, the kept state written where asked."""
    import multiprocessing
    from machine.law import modal
    from machine.process import tap
    from machine.texts import tune
    p = argparse.ArgumentParser(description='The autotuner at runtime, on the robot\'s walk.')
    p.add_argument('--steps', type=int, default=1)
    p.add_argument('--write', action='store_true', help='the kept texts written, converged and held elsewhere')
    args = p.parse_args(argv)
    gr, tx, fr = tune.grammar(), tune.texts(), suite.robot()
    table = tune.walked(ROOT, gr, tx)
    cols, _refused = tune.reach(ROOT, table, tx, fr)
    got = tune.evaluated(tx)[0]
    c: dict[str, Any] = {
        'gr': gr, 'texts': tx, 'fr': fr, 'got': got, 'weight': float(fr[modal.WEIGHT]), 'seq': 0,
        'slots': sorted({key[1] for col in cols.values() for key in col if key[0] == 'slot'}),
        'link': tap.made(RING_S)}
    robot = None
    try:
        robot = multiprocessing.get_context('spawn').Process(target=loop, args=(c['link'].name,), daemon=True)
        c['robot'] = robot
        robot.start()
        state, converged = tuner.tuned(ROOT, args.steps, runs(c))
    finally:
        if robot is not None:
            _robot_ended(c, robot)
        c['link'].closed()
    tuner.kept(ROOT, state, converged, args.write)
    return 0


if __name__ == '__main__':
    sys.exit(main())
