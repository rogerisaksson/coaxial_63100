#!/usr/bin/env python3
"""A HUMANOID recording replayed headless: every command it heard at the pass it came at.

    python tools/sim/replay.py --last                 # the newest recording (R on the page)
    python tools/sim/replay.py recordings/x.csv
    python tools/sim/replay.py --last --keep tests/replays/name.csv    # kept as a regression

The page's worker logs each command with its epoch (a world laid anew each: a restart, a fall
recovered) and the pass of that epoch it came at (`worker.apply`); a recording's `commands`
column carries them from the epoch's first pass on. Replayed the same, the robot's world is the same
pass for pass: the line is how far its pelvis came from where the recording has it, and whether
the robot fell. `--keep` writes the recording's commands and the robot's pelvis's track alone.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.process.introspect import RECORDINGS

#: What a kept replay holds of a recording, column by column.
KEPT = ('t', 'epoch', 'stage', 'x', 'y', 'z', 'keys', 'commands')
#: A kept replay stands laid these m to the robot's left too: one that stood on this host fell at 10.6 s
#: on CI's - another platform's floating point, a fall in the margin.
WOBBLES = (0.0, 2e-4, -2e-4)


def entries(rows):
    """[(epoch, pass, t, command)] of a recording's rows, in the order heard."""
    out = []
    for r in rows:
        out += [tuple(e) for e in json.loads(r.get('commands') or '[]')]
    return sorted(out, key=lambda e: (e[0], e[1]))


def replayed(heard, rows=(), to=None, wobble=0.0, record=None):
    """{fell: (epoch, t) or None, off: m the robot's pelvis furthest from the rows' (x, y, z) at their
    (epoch, t), t: where it ended, epochs}: `heard` (`entries`) replayed from its first epoch's
    lay to its last command, or `to` s into its last epoch; laid `wobble` m to the robot's left; `record`,
    its loop recorded the while (`watch.recorded`: recordings/`record`.jsonl,
    `tools/sim/recording.py`)."""
    from machine.world import physics
    from machine.process import worker
    laid = next(c['laid'] for _e, _p, _t, c in heard if 'laid' in c)
    first = heard[0][0]
    was_room, was_sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = laid.get('room', 1.0), laid.get('sight', 0.0)
    s = worker.session(laid['every'], laid['walks'])
    try:
        world = s['g']['world']
        world.data.qpos[0] += wobble
        world._mj.mj_forward(world.model, world.data)
        if laid.get('gym', s['gym_name']) != s['gym_name']:
            worker.apply(s, {'gym': laid['gym']})
        if record:
            worker.apply(s, {'record': record})
        want = {(int(r['epoch']) - first, round(float(r['t']), 3)): (float(r['x']), float(r['y']), float(r['z']))
                for r in rows if r.get('epoch') not in (None, '')}
        out = {'fell': None, 'off': 0.0}

        def judged():
            g = s['g']
            if s['fallen_at'] is not None and out['fell'] is None:
                out['fell'] = (s['epoch'], s['fallen_at'])
            at = want.get((s['epoch'], round(g['t'], 3)))
            if at is not None:
                here = g['world'].data.qpos[0:3]
                out['off'] = max(out['off'], math.dist(at, (float(here[0]), float(here[1]), float(here[2]))))

        # replayed apart from the recording - wobbled, or by other code - the robot falls where it did not, or
        # does not where it did: the epoch the recording went on into never comes, so the replay ends
        # as the robot falls, or once it has run the passes the recording ran
        timed = [(int(r['epoch']) - first, float(r['t'])) for r in rows if r.get('epoch') not in (None, '')]
        last = max(timed) if timed else (0, 0.0)
        spans = {}
        for epoch, t in timed:
            spans[epoch] = max(spans.get(epoch, 0.0), t)
        budget = round(1e3 * sum(spans.values())) if spans else None
        ran = 0
        for epoch, n, _t, command in heard:
            if 'laid' in command:
                continue
            while (s['epoch'], s['passes']) < (epoch - first, n) and out['fell'] is None:
                worker.stepped(s)
                judged()
                ran += 1
            if out['fell'] is not None:
                break
            worker.apply(s, command)
        end = (last[0], to if to is not None else last[1])
        while ((s['epoch'], s['g']['t']) < (end[0], end[1] - 1e-9) and out['fell'] is None
               and (budget is None or ran < budget)):
            worker.stepped(s)
            judged()
            ran += 1
        return dict(out, t=round(s['g']['t'], 3), epochs=s['epoch'] + 1)
    finally:
        if record:
            from tools.sim.scenarios import ended
            ended(s)
        keep = s['g'].get('keep')
        if keep is not None:
            keep.close()
            s['g']['keep'] = None
        physics.ROOM, physics.SIGHT = was_room, was_sight


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('csv', nargs='?', help='a HUMANOID recording')
    parser.add_argument('--last', action='store_true', help='the newest recording')
    parser.add_argument('--all', action='store_true', help='analyze all kept replays across WOBBLES')
    parser.add_argument('--keep', help='its commands and the robot\'s pelvis track written here')
    parser.add_argument('--record', help="the robot's loop recorded the while, recordings/NAME.jsonl (`watch.recorded`)")
    args = parser.parse_args(argv)
    from tools.sim import tabular
    if args.all:
        root = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'tests', 'replays')
        for path in sorted(glob.glob(os.path.join(root, '*.csv'))):
            rows = tabular.read_rows(path)
            heard = entries(rows)
            runs = [replayed(heard, rows, wobble=w) for w in WOBBLES]
            print('%-24s %2d cmds  %5.1f s  stood %d/%d  off %.1f mm' % (
                os.path.basename(path), len(heard), runs[0]['t'], sum(r['fell'] is None for r in runs),
                len(runs), 1e3 * max(r['off'] for r in runs)))
        return 0
    found = glob.glob(os.path.join(RECORDINGS, '*.csv')) if args.last else []
    path = args.csv or (max(found, key=os.path.getmtime) if found else None)
    if path is None:
        parser.error('a recording, --last, or --all')
    rows = tabular.read_rows(path)
    heard = entries(rows)
    if not heard:
        print('%s: no commands recorded - a recording from before they were' % path)
        return 1
    got = replayed(heard, rows, record=args.record)
    print('%s: %d commands over %d epochs, to %.3f s; the robot\'s pelvis within %.1f mm of the recording; %s'
          % (path, len(heard), got['epochs'], got['t'], 1e3 * got['off'],
             'fell at %.3f s of epoch %d' % (got['fell'][1], got['fell'][0]) if got['fell'] else 'stood'))
    if args.keep:
        with open(args.keep, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(KEPT)
            writer.writerows([r.get(k, '') for k in KEPT] for r in rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
