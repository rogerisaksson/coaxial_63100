#!/usr/bin/env python3
"""A sole lands on what bears it: each change of the stance the robot's law asks, by the world's truth.

    python tools/sim/landed.py stairs                         # a scenario's changes counted, a line
    python tools/sim/landed.py stairs asphalt --wobble 1e-4   # those named, laid turned as the bench's wobbles
    python tools/sim/landed.py stairs --rows                  # and a line each landing no floor bore

A scenario (`scenarios.SCENARIOS`) run on the robot's loop and read each pass by the hook the loop calls
(`scenarios.ran`'s `laid`) - read only. The stance is the law's own word (`modal.STANCE`); what bears a sole is
MuJoCo's last step's: its contacts' pushes along their normals, from below where the normal stands within 45 deg of up
- a floor - and from the side else - a face: a riser, a sill's edge, a wall. Counted to STOP_S before a fall:

    landings      a sole's stance asked, 0 to 1 - by what bore it that pass: a floor (TOUCH_N and more from below), a
                  face (no floor, TOUCH_N and more from the side: a push taken for a landing), or neither (the law's
                  landing by its height alone)
    off level     of them, those whose floor - the world's under the sole's middle (`walkable.surface_at`) - lies
                  CLEAR_M and more off the level of the place the law aimed the sole at the pass before (`modal.MEET`,
                  a placed step's `modal.LANDS`)
    let and back  a sole let go that stands again within FLICKER_S where it stood (NEAR_M): no step
    touch and go  a sole landed that is let go again within FLICKER_S
    pushed aloft  a sole not standing that a face pushes TOUCH_N and more through PUSHED_S and more: toes on a riser

Where a sole is in its step is one value of the law's (`machine.law.soled`), walked whole on its own words; what is counted
here is where it and the world part (docs/findings/stride_states.md).
"""
import argparse
import json
import math
import os
import sys

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

#: A change of stance undone within this is no step, s; a sole stands where it stood within this, m; a face's push
#: on a sole in the air counts from this long, s; the count stops this long before a fall, s.
FLICKER_S, NEAR_M, PUSHED_S, STOP_S = 0.15, 0.02, 0.02, 0.3
#: A contact's normal this near up is a floor's: within 45 deg of it. The law's stance is a number: past this a sole stands.
FLOOR_UP, STANDS = math.cos(math.radians(45.0)), 0.5
#: What a run counts, in the order told.
COUNTS = ('landings', 'floor', 'face', 'neither', 'off level', 'let and back', 'touch and go', 'pushed aloft')


def pushes(world, feet):
    """Each sole's (push from below N, push from the side N) as `world`'s last step solved its contacts: `feet` each
    side's bodies, a contact a floor's where its normal stands within 45 deg of up (FLOOR_UP), a face's else; what
    the robot's own parts push on a sole is no floor's and no face's."""
    import numpy as np
    d, m = world.data, world.model
    n, out = d.ncon, np.zeros((2, 2))
    if not n:
        return out
    con = d.contact
    on = con.efc_address[:n] >= 0
    load, floor = d.efc_force[con.efc_address[:n][on]], np.abs(con.frame[:n][on][:, 1]) > FLOOR_UP
    pairs = m.geom_bodyid[con.geom[:n][on]]
    own = m.body_rootid[pairs] == m.body_rootid[feet[0][0]]
    for k, sole in enumerate(feet):
        mine = (np.isin(pairs[:, 0], sole) & ~own[:, 1]) | (np.isin(pairs[:, 1], sole) & ~own[:, 0])
        out[k] = load[mine & floor].sum(), load[mine & ~floor].sum()
    return out


class Read:

    """A run read a pass: the law's stance, each sole's pushes, its floor's level and its aim's, where it is."""

    def __init__(self):
        self.rows, self.feet, self.props, self.ended = [], None, None, False

    def __call__(self, s):
        import numpy as np
        from coaxial.graphics import walkable
        from machine.law import modal
        g = s['g']
        world, now = g['world'], float(g['t'])
        if self.ended or (self.rows and now < self.rows[-1][0]):
            self.ended = True                               # the loop laid anew past its run: none of this run's
            return
        if self.feet is None:
            m = world.model
            self.feet = [[m.body(side + part).id for part in ('_foot', '_toes')] for side in ('left', 'right')]
            self.props = walkable.compile_surfaces(world.props())
        y, a, fr = g['y'], g['a'], g['fr']
        rot = fr[modal.ROT].reshape(3, 3)
        soles, meet = y[modal.SOLE].reshape(2, 3), a[modal.MEET].reshape(2, 2)
        aims = meet[:, :1] * rot[0] + meet[:, 1:] * rot[1]
        if a[modal.PLACING] > 0.0:                          # a step placed aims its sole along the floor told
            aims[int(a[modal.CARRIED]), [0, 2]] = fr[modal.MAP_AT] + fr[modal.MAP_WAY] * a[modal.LANDS]
        level = [walkable.surface_at(float(p[0]), float(p[2]), self.props)[0] for p in soles]
        aimed = [walkable.surface_at(float(p[0]), float(p[2]), self.props)[0] for p in aims]
        self.rows.append((now, np.array(a[modal.STANCE]) > STANDS, pushes(world, self.feet), np.array(level),
                          np.array(aimed), soles[:, [0, 2]].copy()))

    def arrays(self, end):
        """The run's passes before `end` s as arrays (t, stance, pushes, level, aimed, place), a row a pass."""
        import numpy as np
        rows = [row for row in self.rows if row[0] < end]
        return tuple(np.array([row[i] for row in rows]) for i in range(6))


def _spans(t, mask, least):
    """[(start s, length s)] of each run of `mask` that lasts `least` s and more."""
    import numpy as np
    edges = np.flatnonzero(np.diff(np.concatenate(([0], mask.astype(np.int8), [0]))))
    return [(float(t[i]), float(t[j - 1] - t[i])) for i, j in zip(edges[::2], edges[1::2]) if t[j - 1] - t[i] >= least]


def _sole(side, t, stance, push, level, aimed, place):
    """One sole's counts and its rows: `stance` as asked a pass, `push` (from below, from the side) N, the world's
    `level` under it and under its aim m, its `place` (x, z)."""
    import numpy as np
    from machine.law import modal
    from machine.moves.leap import TOUCH_N
    got, rows = dict.fromkeys(COUNTS, 0), []
    downs, ups = (np.flatnonzero(edge) + 1 for edge in (~stance[:-1] & stance[1:], stance[:-1] & ~stance[1:]))
    for i in downs:
        below, aside = push[i]
        by = 'floor' if below >= TOUCH_N else 'face' if aside >= TOUCH_N else 'neither'
        off = abs(level[i] - aimed[i - 1]) >= modal.CLEAR_M
        got['landings'] += 1
        got[by] += 1
        got['off level'] += off
        after = ups[ups > i]
        got['touch and go'] += bool(len(after) and t[after[0]] - t[i] < FLICKER_S)
        if by != 'floor' or off:
            rows.append('%s %7.3f s on %-7s %4.0f N below %4.0f N aside, its floor %+.3f m off its aim\'s' % (
                side, t[i], by, below, aside, level[i] - aimed[i - 1]))
    for i in ups:
        back = downs[downs > i]
        got['let and back'] += bool(len(back) and t[back[0]] - t[i] < FLICKER_S
                                    and math.hypot(*(place[back[0]] - place[i])) < NEAR_M)
    got['pushed aloft'] = len(_spans(t, ~stance & (push[:, 1] >= TOUCH_N), PUSHED_S))
    return got, rows


def counted(t, stance, push, level, aimed, place):
    """({what: how many} over both soles (COUNTS), a row each landing no floor bore or off its level): the run's
    passes as `Read.arrays` gives them."""
    got, rows = dict.fromkeys(COUNTS, 0), []
    for k, side in enumerate('LR'):
        one, told = _sole(side, t, stance[:, k], push[:, k], level[:, k], aimed[:, k], place[:, k])
        rows += told
        for what in COUNTS:
            got[what] += int(one[what])
    return got, sorted(rows, key=lambda row: float(row.split()[1]))


def run(name, wobble):
    """A scenario's reading: {met, fell_at, the counts, rows}."""
    from tools.sim import scenarios
    read = Read()
    got = scenarios.ran(name, wobble, laid=read)
    fell = got.get('fell_at')
    counts, rows = counted(*read.arrays(fell - STOP_S if isinstance(fell, float) else math.inf))
    return {'met': bool(got.get('met')), 'fell_at': fell, 'counts': counts, 'rows': rows}


def line(name, got):
    """A run's line."""
    how = 'met' if got['met'] else 'not met' if got['fell_at'] is None else 'fell %.3f s' % got['fell_at']
    return ('%-22s %-13s landings %3d: floor %3d, face %2d, neither %2d; off level %2d; let and back %3d, touch and go '
            '%3d; pushed aloft %2d' % (name, how, *(got['counts'][what] for what in COUNTS)))


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('scenarios', nargs='*', help='the scenarios read (`scenarios.SCENARIOS`)')
    p.add_argument('--wobble', type=float, default=0.0, help='laid turned this rad about up')
    p.add_argument('--rows', action='store_true', help='a line each landing no floor bore or off its level')
    p.add_argument('--jobs', type=int, default=6, help='runs side by side (`tools.dev.focus.relay`)')
    p.add_argument('--one', help=argparse.SUPPRESS)
    args = p.parse_args(argv)
    if args.one:
        print('LANDED ' + json.dumps(run(args.one, args.wobble)))
        return 0
    if not args.scenarios:
        p.error('no scenario named')
    from tools.dev import focus
    work = [focus.Job('%s %+g' % (name, args.wobble),
                      [sys.executable, '-X', 'utf8', os.path.abspath(__file__), '--wobble', repr(args.wobble), '--one', name],
                      timeout=1500.0) for name in args.scenarios]
    for job, text, _code, _s in focus.relay(work, batons=args.jobs):
        got = next((ln[7:] for ln in (text or '').splitlines() if ln.startswith('LANDED ')), None)
        print(line(job.name, json.loads(got)) if got else '%-22s no run: %s' % (
            job.name, (text or 'out of time')[-300:].replace('\n', ' | ')), flush=True)
        for row in (json.loads(got)['rows'] if got and args.rows else []):
            print('    ' + row, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
