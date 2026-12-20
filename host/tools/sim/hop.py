#!/usr/bin/env python3
"""The robot's hop on the whole-body stack: thrown, landed, its soles released by `machine.moves.leap`.

    python tools/sim/hop.py                  # one hop standing: leap, apex, landing, stood
    python tools/sim/hop.py --push 18 -v     # the throw's ask, m/s^2; traced 10 ms a row
    python tools/sim/hop.py --core           # on the loop in C (`tools.cores.wbc.stack_step`)
    python tools/sim/hop.py --wrench         # on the step without an active set (`machine.stack.wrench`)
    python tools/sim/hop.py --hops 3         # that many, one after another
    ... --load 0.12 0.6 --push-s 0.2         # the load's depth m and time s, the throw's s
    ... --held                               # the robot's soles never released: the stack as it was
    ... --timed                              # the robot's throw asked to its time's end, no spring
    ... --upright                            # the robot's trunk asked upright through the throw

The ask is the stack's own (`wbc.step`): the robot's stand's law (`tools.sim.wbc.law`) about its soles' middle;
its height let down `load_m` over `load_s`, its posture crouched with it and leant until its centre of mass is over
its soles (`crouched`); then thrown `push_s` - its centre of mass on a spring to RELEASE_M under its standing
height, no stronger than `--push` m/s^2 -, its posture back the way it came, its trunk's turn unasked; then its
stand's law again. Nothing of it names the leap: the robot's soles leave the floor bearing nothing, `leap.step`
asks each to its landing and stands it again as it bears. The robot is airborne while neither bears
`leap.TOUCH_N`.
`tools.sim.wbc.stand`'s world, no buses.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The hop's phases: stood AT_S, the robot's height let down `load_m` over `load_s`, thrown `push_s`, and
#: SETTLE_S to land and stand before the next; its throw asked PUSH m/s^2 up.
AT_S, load_m, load_s, push_s, SETTLE_S, PUSH = 0.5, 0.10, 0.5, 0.15, 1.5, 14.0

#: The robot's throw is a spring to RELEASE_M under its standing height, RELEASE_K 1/s^2: its legs
#: follow it to knees of 22-31 deg (9-12 rad/s there). The throw asked to its time's end, the robot
#: left with 4.3-5.0 kg m^2/s about itself - the loop in C 13.6 deg over, down at 56 mm; the spring 4.6.
RELEASE_M, RELEASE_K = 0.0175, 700.0

#: A leap is one that lasts LEAPT passes: the robot's soles' loads cross `leap.TOUCH_N` twice
#: in the 3 ms they leave the floor in.
LEAPT = 20
#: The trace begins this long before the throw, s.
BEFORE_S = 0.05


def _eased(u):
    u = max(0.0, min(1.0, u))
    return u * u * (3.0 - 2.0 * u)


def _ahead(posture, names):
    """The robot's centre of mass ahead of its ankles along its soles, m, in a posture (rad, `names`)."""
    from machine.body import figure
    degrees = {n: math.degrees(float(q)) for n, q in zip(names, posture)}
    placed = figure.frames(degrees, (0.0, 0.0, 0.0), figure.IDENT)
    com = figure.com(degrees, (0.0, 0.0, 0.0), figure.IDENT)
    feet = [placed[seg[0]] for seg in figure.SEGMENTS if seg[0].endswith('_foot')]
    return sum(figure.apply(figure.t(turn), figure.sub(com, at))[2] for at, turn in feet) / len(feet)


def crouched(posture, names, deg):
    """`posture` with each knee flexed `deg`, its hip and its ankle half that - the robot's pelvis let
    down over its ankles -, then leant at the ankles until its centre of mass is over the
    robot's soles where it was: straight down it lay 26 mm behind their middle at a 46 deg crouch. The
    movements by their terms (`machine.body.terms`)."""
    from machine.body import terms

    def bent(lean):
        out = posture.copy()
        for limb in (0, 1):
            for part, term, by in (('hip', 'flexion', 0.5 * deg), ('knee', 'flexion', deg),
                                   ('ankle', 'dorsiflexion', 0.5 * deg + lean)):
                kind, sign, _low, _high = terms.TERMS[(part, term)]
                out[names.index(terms.joint(limb, kind))] += sign * math.radians(by)
        return out

    stood = _ahead(posture, names)
    lean, step = 0.0, 1.0
    off = _ahead(bent(lean), names) - stood
    for _ in range(6):
        other = _ahead(bent(lean + step), names) - stood
        if abs(other - off) < 1e-9:
            break
        lean, step, off = lean + step, -other * step / (other - off), other
    return bent(lean)


class _Hops:

    """The hops asked of the stand's loop, `stand`'s `asked`: the crouch, the throw and the landing, what they came to."""

    def __init__(self, push, hops, *, release, free, spring, trace):
        from machine.body.figure import SHANK, THIGH
        self.push, self.release, self.free, self.spring, self.trace = push, release, free, spring, trace
        self.period = load_s + push_s + SETTLE_S
        self.seconds = AT_S + hops * self.period
        self.knee = 2.0 * math.degrees(math.acos(1.0 - load_m / (THIGH + SHANK)))
        self.thighs, self.stances, self.rows = [], [], []
        self.air, self.leaps, self.run = 0, 0, 0
        self.home, self.apex, self.clear, self.landed = 0.0, 0.0, 0.0, 0.0

    def with_hop(self, ask, st, s, now):
        """The stand's `ask` with the hop's height and posture at `now` s in it."""
        from machine.moves import leap
        from machine.stack import wbc
        from tools.sim import wbc as sim
        t = (now - AT_S) % self.period if AT_S <= now < self.seconds else -1.0
        acc = ask['com_acc'].copy()
        if 0.0 <= t < load_s:
            u = _eased(t / load_s)
            acc[1] = (wbc.HEIGHT_KD[0] * (st['height'] - load_m * u - s['com'][1])
                      - wbc.HEIGHT_KD[1] * s['vcom'][1])
            ask['posture'] = crouched(st['posture'], sim.driven_names, self.knee * u)
        elif load_s <= t < load_s + push_s:
            # the robot's posture back up the way it came down; the robot's trunk's turn unasked: asked
            # upright the stack put its weight on its heels' edges to turn its legs
            # under it, and the robot left the floor with 4.7 kg m^2/s about it, 14 deg over as the
            # robot landed
            let = RELEASE_K * (st['height'] - RELEASE_M - s['com'][1])
            acc[1] = max(-leap.G, min(self.push, let)) if self.spring else self.push
            ask['posture'] = crouched(st['posture'], sim.driven_names,
                                      self.knee * (1.0 - _eased((t - load_s) / push_s)))
            if self.free:
                ask['turns'] = ()
        ask['com_acc'] = acc
        return ask

    def note_flight(self, s, loads, now, low):
        """A pass's flight: its passes aloft, how high, how clear, what the landing laid."""
        from machine.moves import leap
        if now >= AT_S and max(loads) < leap.TOUCH_N:
            self.air += 1
            self.run += 1
            self.apex = max(self.apex, float(s['com'][1]) - self.home)
            self.clear = max(self.clear, low)
            return
        self.leaps += self.run >= LEAPT
        self.run = 0
        if self.air:
            self.landed = max(self.landed, loads[0] + loads[1])

    def hop_ask(self, st, s, loads, now, bears, body):
        """The stand's ask at `now` s: its law's, the hop's height and posture in it, its soles let go as they leave."""
        from machine.moves import leap
        from tools.sim import wbc as sim
        if not self.thighs:
            self.thighs.extend(body.m.body(side + '_thigh').id for side in ('left', 'right'))
            self.home = float(s['com'][1])
        soles = [f['sole'] for f in s['feet']]
        ask = self.with_hop(sim.law(s, st, (soles[0][[0, 2]] + soles[1][[0, 2]]) / 2.0), st, s, now)
        acc = ask['com_acc']
        if self.release:
            ask = leap.step(ask, loads, s, [body.d.xpos[i] for i in self.thighs])
        low = min(float(f['pts'][:, 1].min()) for f in s['feet'])
        self.note_flight(s, loads, now, low)
        stance = ''.join('S' if k else '-' for k in ask['stance'])
        if not self.stances or self.stances[-1] != stance:
            self.stances.append(stance)
        if self.trace and int(round(now * 1000)) % 10 == 0 and now >= AT_S + load_s - BEFORE_S:
            w, x, _y, z = (float(v) for v in s['turns'][0]['quat'])
            self.rows.append(
                '%6.3f  com %+6.1f mm %+5.2f m/s  ask %+6.1f  loads %5.0f %5.0f  laid %5.0f %5.0f  %s  '
                'low %5.1f mm  pitch %+5.1f roll %+5.1f  knees %3.0f %3.0f  k %+5.2f' % (
                    now, 1e3 * (float(s['com'][1]) - self.home), float(s['vcom'][1]), float(acc[1]),
                    loads[0], loads[1], bears[0], bears[1], stance, 1e3 * low,
                    math.degrees(2.0 * x * w), math.degrees(2.0 * z * w),
                    math.degrees(float(s['q'][body.knees[0]])),
                    math.degrees(float(s['q'][body.knees[1]])), float(s['k'][0])))
        return ask


def hop(push=PUSH, hops=1, core=False, trace=False, release=True, inner='pd', free=True, *, stack=False,
        spring=True, wrench=False):
    """{stood, leaps, air_s, apex_mm, clear_mm, landed_n, tilt, stances, ..}: `hops` hops
    standing, the robot's throw `push` m/s^2. `release` False, the robot's soles are never released - the
    stack as it was; `free` False, the robot's trunk is asked upright through the throw; `spring` False, the
    robot's throw is asked to its time's end; `wrench`, on `machine.stack.wrench`'s step; `trace` a row every
    10 ms, `stack` the stand's own rows."""
    from tools.sim import wbc as sim
    rec = _Hops(push, hops, release=release, free=free, spring=spring, trace=trace)
    out = sim.stand(seconds=rec.seconds, core=core, asked=rec.hop_ask, inner=inner,
                    trace=stack, wrench=wrench)
    for row in rec.rows:
        print(row)
    return {'stood': out['stood'], 'leaps': rec.leaps, 'air_s': round(rec.air * 0.001, 3),
            'apex_mm': round(1e3 * rec.apex, 1), 'clear_mm': round(1e3 * rec.clear, 1),
            'landed_n': round(rec.landed), 'tilt': out['tilt'], 'drift_mm': out['drift_mm'],
            'stances': ' '.join(rec.stances), 'top': out['top'], 'failed': out['failed'],
            'down': out['down'], 't': out['t'], 'us': out['us']}


def main(argv=None):
    global load_m, load_s, push_s
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--push', type=float, default=PUSH, metavar='M_S2')
    parser.add_argument('--hops', type=int, default=1)
    parser.add_argument('--load', nargs=2, type=float, metavar=('M', 'S'),
                        help='the load: how far the robot\'s height is let down, over how long')
    parser.add_argument('--push-s', type=float, metavar='S')
    parser.add_argument('--core', action='store_true', help='the loop in C')
    parser.add_argument('--wrench', action='store_true', help='the step without an active set')
    parser.add_argument('--held', action='store_true', help='its soles never released: the stack as it was')
    parser.add_argument('--timed', action='store_true', help="the robot's throw asked to its time's end")
    parser.add_argument('--upright', action='store_true',
                        help='its trunk asked upright through the throw, as the stand has it')
    parser.add_argument('--inner', default='pd', choices=('pd', 'eso', 'none'),
                        help="the drives' own loop under the stack (tools/sim/wbc.py)")
    parser.add_argument('-v', '--verbose', action='store_true')
    parser.add_argument('--stack', action='store_true', help="the stand's own trace, 25 ms a row")
    args = parser.parse_args(argv)
    if args.load:
        load_m, load_s = args.load
    if args.push_s:
        push_s = args.push_s
    print(json.dumps(hop(args.push, args.hops, args.core, args.verbose, not args.held, args.inner,
                         not args.upright, stack=args.stack, spring=not args.timed, wrench=args.wrench)))


if __name__ == '__main__':
    main()
