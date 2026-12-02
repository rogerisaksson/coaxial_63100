#!/usr/bin/env python3
"""The robot's footing step by step: each sole's touchdown and lift against its mass and capture point.

Where it landed, where its law aimed it, and the robot's speed - to read a stop or a rise by its steps.

    python tools/sim/footing.py play_walk_leap --from 5 --to 9      # a scenario's steps in a window
    COAXIAL_ROBOT=gynoid_mesomorph_medium python tools/sim/footing.py play_walk_leap   # the other build's
    python tools/sim/footing.py --say scoot_floor --secs 13         # a word said at SAID_S on the flat floor
    python tools/sim/footing.py --scene chair_behind --say sit_chair rise_chair@15 --secs 20 --wobble -0.0002

A scenario (`scenarios.SCENARIOS`) run on the robot's loop, read by the hook it calls each pass (`laid`,
`introspect.Tap`) - read only, its code never wrapped. A line a touchdown (a sole's load past TOUCH_N from
under it) or a lift (under it from past it): its time, the sole, its place along and across the robot's
way from the robot's mass (`kinematics.soles`), the capture point's (`kinematics.capture_way_m`), the law's
landing for that sole from the mass (`impedance.ask.MEET`), the speed along, the other sole's place, and
how long the sole before it stood alone, and the largest torque its law asked of the sole's ankle pitch and roll
through the phase the event ends (`drives.cmd`; in the air before a touchdown, bearing before a lift); between
them the robot's analyzers' spasms, stumbles and falls (`watch.Watch`).
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import arithmetic

arithmetic.hold()

#: A sole bears past this, N: touched down; under it, lifted.
TOUCH_N = 20.0
#: A said word's moment on the flat floor, s (`test_floor`'s: the robot stood half a second first).
SAID_S = 0.5
#: The analyzers' events shown between the steps.
SHOWN = ('spasm', 'stumble', 'fall', 'past_rated')


def stepped(name, start, stop, wobble=0.0):
    """[(t, event, side, place along/across, capture along/across, meet along, going, other along, doing,
    (ankle pitch, roll) N m most asked through the phase it ends)] and when the robot fell, of scenario `name`
    within [start, stop] s."""
    from machine.process import introspect, watch
    from tools.sim import scenarios
    tap, judge, rows, was, most = introspect.Tap(), watch.Watch(), [], {}, {}

    def laid(s):
        snap = tap.passed(s)
        if snap is None:
            return
        told = [e for e in judge.step(snap) if e['event'] in SHOWN]
        if not start <= snap['t'] <= stop:
            return
        rows.extend((e['t'], e['event'], {k: v for k, v in e.items() if k not in ('t', 'analyzer', 'event', 'capture')})
                    for e in told)
        k = snap['kinematics']
        h = k['heading_rad']
        along = math.sin(h) * k['com_m'][0] + math.cos(h) * k['com_m'][2]
        meet = snap['impedance']['ask']['MEET']
        feed = snap['drives']['cmd'].get('feed', {})
        for i, side in enumerate(('left', 'right')):
            sole = k['soles'][side]
            on = sole['load_n'] > TOUCH_N
            asked = [abs(feed.get('%s_%s' % (side, j), 0.0)) for j in ('ankle', 'ankle_roll')]
            most[side] = [max(a, b) for a, b in zip(most.get(side, (0.0, 0.0)), asked)]
            if side in was and on != was[side]:
                other = k['soles'][('right', 'left')[i]]['place_way_m'][0]
                rows.append((snap['t'], 'down' if on else 'lift', side, sole['place_way_m'][:2],
                             k['capture_way_m'], meet[2 * i] - along, k['going_m_s'], other, snap['doing'], most[side]))
                most[side] = (0.0, 0.0)
            was[side] = on

    return rows, scenarios.ran(name, wobble=wobble, laid=laid)['fell_at']


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('scenario', nargs='?', default='said', help='a named scenario (`scenarios.SCENARIOS`)')
    p.add_argument('--say', nargs='*', default=None, help='words said instead, each WORD@S (at SAID_S where none)')
    p.add_argument('--scene', default='flat', help='the scene the words are said in (`scenarios`)')
    p.add_argument('--wobble', type=float, default=0.0, help='the robot laid turned this rad about up')
    p.add_argument('--secs', type=float, default=12.0, help="the said word's run, s")
    p.add_argument('--from', dest='start', type=float, default=0.0, help='s the window opens')
    p.add_argument('--to', dest='stop', type=float, default=math.inf, help='s it closes')
    args = p.parse_args(argv)
    if args.say:
        from tools.sim import scenarios
        said = [(float(w.split('@')[1]) if '@' in w else SAID_S, {'say': w.split('@')[0]}) for w in args.say]
        scenarios.SCENARIOS[args.scenario] = (args.scene, said, args.secs, 'stands', None)
    rows, fell = stepped(args.scenario, args.start, args.stop, args.wobble)
    alone = {}
    print('     t  event side   at along/across  capture along/across  meet  going  other  alone  pitch  roll  doing')
    for row in rows:
        if len(row) == 3:
            print('%6.3f  %s %s' % row)
            continue
        t, ev, side, at, cap, meet, going, other, doing, asked = row
        other_side = 'right' if side == 'left' else 'left'
        lone = t - alone[other_side] if ev == 'down' and other_side in alone else math.nan
        if ev == 'lift':
            alone[other_side] = t
        print('%6.3f  %-4s  %-5s  %+.3f %+.3f     %+.3f %+.3f      %+.3f  %+.2f  %+.3f  %5.2f  %5.1f %5.1f  %s' % (
            t, ev, side, at[0], at[1], cap[0], cap[1], meet, going, other, lone, asked[0], asked[1], doing))
    print('fell %s' % fell)
    return 0


if __name__ == '__main__':
    sys.exit(main())
