#!/usr/bin/env python3
"""The robot given a thing in its own world: its hand closes on it, and it walks off with it.

    python tools/sim/given.py mug bar                      # kept? how far it moved in the hand, how the robot walked
    python tools/sim/given.py bottle --say carry           # as its text's carry: its elbows bent, a long thing clear of its legs
    python tools/sim/given.py mug --friction 0.5 --json    # on something smooth; a line of numbers a thing

On the build with hands (HANDED; `machine.world.hands`), whatever this process's own is. The robot stands, its left hand
held out, someone holds the thing into it, the hand closes, the giver lets go, and the robot walks at WALK_M_S.
"""
import argparse
import json
import math
import os
import sys
from typing import Any

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

from tools.cores import HANDED, ROBOT_VAR  # noqa: E402

os.environ[ROBOT_VAR] = HANDED
#: The walk's speed, m/s; how long the robot stands before it is given the thing and till the hand has closed on it, s; lost once
#: moved so far, m; how long it takes to bend its elbows, s, and how far, deg.
WALK_M_S, STOOD_S, CLOSED_S, LOST_M, BENDS_S, BENT_DEG = 0.69, 0.5, 2.7, 0.05, 1.5, 90.0


def _passes(s, seconds):
    """The loop `s` on for `seconds`, a pass at a time."""
    from machine.process import worker
    till = s['g']['t'] + seconds
    while s['g']['t'] < till:
        worker.stepped(s)
        yield s


def _handed_over(s, thing, side, bent, seconds):
    """`thing` held into the open hand of `side` till it has closed on it, the robot standing, its elbows `bent` where told."""
    from collections import deque

    from machine.process import joints, worker
    run: deque = deque(maxlen=0)
    programs: Any = joints.PROGRAMS
    s['g']['world'].hands.offered(side)
    run.extend(_passes(s, STOOD_S))
    if bent:
        programs['given'] = (('bent', BENDS_S, joints.both(elbow=BENT_DEG)), ('held', STOOD_S + CLOSED_S + STOOD_S, {}))
        worker.apply(s, {'joints': 'given', 'keep': 'legs trunk'})
        run.extend(_passes(s, BENDS_S + STOOD_S))
    s['g']['world'].hands.given(side, thing)
    run.extend(_passes(s, seconds))


def _leg_met(world, thing):
    """Whether `thing` touches a leg of the robot now."""
    m, d, own = world.model, world.data, world.model.geom(thing).id
    pairs = [[int(i) for i in d.contact.geom[c]] for c in range(d.ncon)]
    return any(m.body(int(m.geom_bodyid[sum(pair) - own])).name.endswith(('_thigh', '_shank')) for pair in pairs if own in pair)


def carried(thing, seconds, friction=None, say='', side='left'):
    """{thing, kept, moved_mm, walked_m, m_s, lowest_m, on_leg_ms}: `thing` given and carried `seconds` at the walk, or as the text's
    behaviour `say`, given then with its elbows bent; `on_leg_ms` how long it touched a leg."""
    from machine.process import worker
    from machine.world import hands
    s = worker.session()
    try:
        world = s['g']['world']
        m, d, most, low, on_leg = world.model, world.data, 0.0, math.inf, 0
        pads = [i for i in range(m.ngeom) if m.geom(i).name in hands.THINGS or m.geom_contype[i] == hands.MEETS]
        m.geom_friction[pads, 0] = m.geom_friction[pads, 0] if friction is None else friction
        _handed_over(s, thing, side, bool(say), CLOSED_S)
        z, since = float(d.qpos[2]), s['g']['t']
        worker.apply(s, {'say': say} if say else {'twist': (WALK_M_S, 0.0, 0.0)})
        for _ in _passes(s, seconds):
            most, low, on_leg = max(most, world.hands.moved(side) or 0.0), min(low, float(d.qpos[1])), on_leg + _leg_met(world, thing)
            if most >= LOST_M:
                break
        walked = float(d.qpos[2]) - z
        return {'thing': thing, 'kept': most < LOST_M, 'moved_mm': round(1e3 * most, 2), 'walked_m': round(walked, 3),
                'm_s': round(walked / (s['g']['t'] - since), 3), 'lowest_m': round(low, 4), 'on_leg_ms': round(1e3 * worker.DT * on_leg)}
    finally:
        worker.close_session(s)


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('things', nargs='*', default=['mug'], help='bar, mug or bottle')
    p.add_argument('--seconds', type=float, default=5.0, help='how long it walks (%(default)g)')
    p.add_argument('--friction', type=float, default=None, help="the pads' on the thing (the pads' own)")
    p.add_argument('--say', default='', help='a behaviour of its text in place of the walk: carry')
    p.add_argument('--json', action='store_true', help='a line of numbers a thing')
    args = p.parse_args(argv)
    for thing in args.things:
        got = carried(thing, args.seconds, args.friction, args.say)
        print(json.dumps(got) if args.json else
              '%s: %s, moved %.1f mm in the hand; walked %.2f m at %.2f m/s, its pelvis no lower than %.2f m; on a leg %d ms' % (
                  thing, 'kept' if got['kept'] else 'LOST', *(got[k] for k in ('moved_mm', 'walked_m', 'm_s', 'lowest_m', 'on_leg_ms'))), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
