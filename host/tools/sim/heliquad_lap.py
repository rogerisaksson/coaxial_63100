#!/usr/bin/env python3
"""The heliquad's course solved as the quad's is: its kept one mended for this plant, or laid anew.

    python -X utf8 tools/sim/heliquad_lap.py                  # how it goes: its seconds, its pull, how near a gate's frame its tips come, what is wrong
    python -X utf8 tools/sim/heliquad_lap.py --write          # the kept course mended for this plant, and kept (`heliquad.lap_rows`): a minute
    python -X utf8 tools/sim/heliquad_lap.py --write --anew   # ... laid from the quad's own lap: a quarter of an hour
    python -X utf8 tools/sim/heliquad_lap.py --fly gusty 12   # flown by its law in that air from so many seeds

The quad's least-time lines (`leasttime`, `quad_lap`) are laid for what a craft's rotors give and for how far its tips reach; this one's are told its own. The blades pull either way, so
none of its rotors has a least pull; how it stands on the line and where its nose looks is laid of it as it is flown (`heliquad.laps`).
"""
import argparse
import math
import os
import pprint
import sys
from typing import Any, NamedTuple

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402

from machine import blas  # noqa: E402
from machine.aircraft import grounds, line_rows, raced  # noqa: E402
from machine.aircraft.heliquad import lap_rows, laps, line  # noqa: E402
from machine.aircraft.heliquad.airframe import DISC_M, GOV_RAD_S, GRAVITY, INERTIA, K_PITCH, REACH_M, ROTOR_AT, ROTOR_R, SHAFTS, TILT  # noqa: E402
from tools.sim import heliquad_lines, leasttime_bounds as bd, quad_figures, quad_lap, quad_lines, quad_tries  # noqa: E402

PATH = os.path.join(os.path.dirname(os.path.abspath(laps.__file__)), 'lap_rows.py')


class Asked(NamedTuple):

    """What a line may ask: the most and the least of the craft's pull, g; the share of its blades' whole pitch that the pull and the climb take; how fast its axis turns, rad/s, and what that
    changes by, rad/s^2."""

    most_g: float
    least_g: float
    share: float
    turn: float
    more: float


#: What the lap asks and what the ways at its ends do. Let lean by no more than 8 rad/s and 60 rad/s^2 the craft took 10.7 s a lap, its drives with more to give; what a turn takes of the blades is
#: reckoned with the pull (`limits`), so 12 and 150 cost it only what they take there, and a lap takes 9.9. The lap asks 1.08 of the blades' whole pitch where the figures ask 1.12 (`line.STICK`):
#: the drives sink to 659 rad/s of 703 on it. The least pull is what a miss is steered back by: on 0.5 g over the crests the craft was 0.26 m off its line in still air, 0.46 in rough, and struck
#: a gate in one air of 16.
LAP, ENDS = Asked(4.9, 0.9, 1.08, 12.0, 150.0), Asked(4.9, 0.8, 1.0, 12.0, 150.0)
#: The room its tips have in a gate's frame, and past what stands, m: with a quarter of a metre in the frame it struck a post in rough air, 0.14 m off its line. What is left of a gate's
#: opening beside it as it goes through aslant: told by where its middle goes alone, a way into the lap took gate 2 at 65 deg and struck it in 41 airs of 41.
GATE_M, ROOM_M, ASLANT_M = 0.35, 0.20, 0.15
#: The lap laid anew: begun from the quad's at so many seconds on so many nodes, and the steps its nodes are closed to in turn, s: closed at once to the last it came out at 15 s where 10.6
#: holds. How often what is found is shaken, on the first nodes and on the last; the seeds of it. That is a least about its guess: as the craft grew 6 cm wider it came out at 12.9 s, where
#: the kept lap mended, one gate of it gone through too much aslant, holds at 10.7.
BEGUN_S, NODES, STEPS_S, SHAKES, SEEDS = 11.5, 180, (0.045, 0.034, 0.024), (4, 1), 2
#: What share of the flight its rims may take to come up off the pad, one in so many.
RISEN = 50
#: How near a gate's frame a tip may come, of half its opening; the fastest a line turns the craft, rad/s, whatever its axis is asked: its nose turns with it.
NEAR, TURNS = 0.85, 15.0
#: The nearest a rim may come to any gate's bar, m: the craft is 0.22 m off its line in the worst air. A line is looked along every LOOKED ticks, RIM points a disc, from OFF_S on.
SPARES_M, LOOKED, RIM, OFF_S = 0.08, 5, 24, 0.6


def limits(asked):
    """`leasttime_bounds.Limits` of the heliquad for what is `asked`."""
    whole = K_PITCH * GOV_RAD_S * GOV_RAD_S / INERTIA[0]                      # what a whole pitch turns it by, rad/s^2
    return bd.Limits(GRAVITY, line.DRAG, asked.most_g * GRAVITY, asked.least_g * GRAVITY, asked.turn, asked.more, asked.share * line.PULL, asked.share * line.CLIMB, -math.inf,
                     line.PULL * TILT / whole)


def by():
    """What the course is laid by (`quad_lap.By`)."""
    return quad_lap.By(quad_figures.Craft(line.STANDS_M, DISC_M, REACH_M), limits(LAP), limits(ENDS), GATE_M, ROOM_M, line.STANDS_M, ASLANT_M)


def _begun(laid_by):
    """(the lap's line at BEGUN_S, a guess of it): the quad's kept lap on NODES nodes."""
    row = line_rows.LINES['lap']
    at = quad_lines.UNIT_M * np.array(row['at'], float)
    n, on = len(at), np.arange(NODES) * len(at) / NODES
    points = np.stack([np.interp(on, np.arange(n + 1), np.append(at[:, k], at[0, k])) for k in range(3)], 1)
    return quad_lap.lap_on(BEGUN_S, [round(g * NODES / n) % NODES for g in row['gates']], NODES, laid_by), points


def _mended(laid_by):
    """(the lap's line, its points): the kept lap on its own nodes, what it breaks put right, its seconds shrunk again till something holds them."""
    row = lap_rows.LINES['lap']
    at = quad_lines.UNIT_M * np.array(row['at'], float)
    line = quad_lap.lap_on(sum(piece[2] for piece in row['pieces']), list(row['gates']), len(at), laid_by)
    points = line.least_seconds(at)
    if points is None:
        raise SystemExit('the kept lap is mended no more: lay it anew')
    return line, points


def _kept(name):
    """The way `name` as it is kept, to begin from (`quad_lap.Kept`)."""
    row, lap = lap_rows.LINES[name], lap_rows.LINES['lap']
    (_names, spans, seconds), n, first = zip(*row['pieces']), len(lap['at']), lap['gates'][0]
    passed = (lap['join'] - first if name == 'off' else first - lap['leave']) % n
    return quad_lap.Kept(seconds, spans, quad_lines.UNIT_M * np.array(row['at'], float), passed * sum(piece[2] for piece in lap['pieces']) / n)


def _shortest(ways, spans):
    """The way of `ways` ((its line, its points, the lap's node it joins or leaves at)) that is soonest done, less the lap's own seconds it goes in place of (`spans` of that node)."""
    return min(ways, key=lambda way: way[0].line_seconds() - spans(way[2]))


def solved(anew=False):
    """{'off', 'lap', 'out': what is kept of each} of the course on this plant: the kept one mended, or laid `anew`."""
    laid_by = by()
    lap, points = quad_tries.shortest([(*_begun(laid_by), 0.0)], SHAKES, steps=STEPS_S, seeds=SEEDS)[:2] if anew else _mended(laid_by)
    first, step = lap.windows[0].near, lap.line_seconds() / lap.n
    off, off_at, join = _shortest(quad_lap.off_the_pad(lap, points, laid_by, None if anew else _kept('off')), lambda node: ((node - first) % lap.n) * step)
    out, out_at, leave = _shortest(quad_lap.onto_the_stand(lap, points, laid_by, None if anew else _kept('out')), lambda node: ((first - node) % lap.n) * step)
    return {'off': quad_lines.kept_row(['off', 'join'], off, off_at),
            'lap': dict(quad_lines.kept_row(['lap'], lap, points), gates=tuple(int(w.near) for w in lap.windows), join=int(join), leave=int(leave)),
            'out': quad_lines.kept_row(['leave', 'out'], out, out_at)}


def written(lines):
    """`lap_rows` with `lines` in it."""
    text = '\n'.join('LINES[%r] = %s' % (name, pprint.pformat(row, width=150, compact=True, sort_dicts=False)) for name, row in lines.items())
    with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
        f.write('"""The heliquad\'s course as it is kept: written by host/tools/sim/heliquad_lap.py, not by hand."""\nfrom typing import Any\n\n'
                "#: The lap and the ways at its ends, as the quad's are (`aircraft.line_rows`).\nLINES: dict[str, Any] = {}\n" + text + '\n')


def gated(plan):
    """[(a gate, the seconds it is gone through at, how far off its middle the craft's tips come, of half its opening)] of the flight `plan` (`laps.whole`), in the order it is flown."""
    laid, out = plan['table'], []
    for k, seconds in enumerate(plan['crossed'], 1):
        x, y, z, heading, size = grounds.GATES[k % len(grounds.GATES)]
        tick, turned = int(round(seconds / line.TICK_S)), math.radians(heading)
        turn = laid['turn'][tick]
        hubs = laid['at'][tick] - np.array([x, y, z]) + blas.mm(np.array(ROTOR_AT), turn.T)
        shafts = blas.mm(np.array(SHAFTS), turn.T)
        far = max(float((np.abs(blas.mm(hubs, way)) + ROTOR_R * np.sqrt(np.maximum(0.0, 1.0 - blas.mm(shafts, way) ** 2))).max())
                  for way in (np.array([math.cos(turned), 0.0, -math.sin(turned)]), np.array([0.0, 1.0, 0.0])))
        out.append((k % len(grounds.GATES), seconds, far / (0.5 * size)))
    return out


def spared(laid):
    """[(a gate, how near its bars the rims of the craft's four discs come at the least, m, at how many seconds)] all along the line `laid`, whichever gate it goes through there: from its
    lift-off on, the pad standing in the first."""
    ticks = np.arange(int(round(OFF_S / line.TICK_S)), len(laid['lift']), LOOKED)
    at, turn, angles = laid['at'][ticks], laid['turn'][ticks], np.linspace(0.0, math.tau, RIM, endpoint=False)
    rims = []
    for hub, shaft in zip(np.array(ROTOR_AT), np.array(SHAFTS)):
        one = np.cross(shaft, (0.0, 0.0, 1.0))
        one /= math.sqrt(blas.dot(one, one))
        rims.append(hub + ROTOR_R * (np.cos(angles)[:, None] * one + np.sin(angles)[:, None] * np.cross(shaft, one)))
    points = at[:, None] + np.stack([blas.mm(t, np.concatenate(rims).T).T for t in turn])
    out = []
    for k, place in enumerate(grounds.GATES):
        nearest = []
        for a, b in (np.array(bar, float) for bar in grounds.gate(*place) if math.dist(*bar) > 0.0):
            along = np.clip(((points - a) * (b - a)).sum(2) / ((b - a) ** 2).sum(), 0.0, 1.0)
            off = np.sqrt(((points - a - along[..., None] * (b - a)) ** 2).sum(2)).min(1)
            nearest.append((float(off.min()) - grounds.BAR_M, float(ticks[int(off.argmin())]) * line.TICK_S))
        out.append((k, *min(nearest)))
    return out


def faults(plan=None):
    """[a line]: what the kept course breaks."""
    plan = plan or laps.whole(raced.LAPS)
    laid: Any = plan['table']
    out = ['gate %d at %.1f s has a tip at %.2f of its half' % row for row in gated(plan) if row[2] > NEAR]
    out += ["a rim is %.2f m from gate %d's frame at %.1f s" % (off, k, seconds) for k, off, seconds in spared(laid) if off < SPARES_M]
    turning = float(np.sqrt((laid['spin'] ** 2).sum(1)).max())
    out += ['it turns at %.0f rad/s, %.0f at the most' % (turning, TURNS)] if turning > TURNS else []
    low = float(heliquad_lines.rimmed(laid)[len(laid['lift']) // RISEN:].min())
    return out + (['a rim %.2f m over the floor' % low] if low < heliquad_lines.CLEARS_M else [])


def flown(air=None, seed=1):
    """(how far off its line it is at the most, m, what it struck) of the course flown by its law among its gates in `air` (`heliquad_lines.flown`)."""
    off, hit = heliquad_lines.flown(laps.whole(raced.LAPS)['table'], air, seed, grounds.solids())
    return off[0][1], hit


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--write', action='store_true', help='mend the kept course for this plant and keep it')
    parser.add_argument('--anew', action='store_true', help="... lay it from the quad's own lap instead")
    parser.add_argument('--fly', nargs=2, metavar=('AIR', 'SEEDS'), help='fly it in that air (still, turbulent, gusty) from so many seeds')
    args = parser.parse_args(argv)
    if args.write:
        written(solved(args.anew))
        print('written: %s' % PATH)
        return 0
    if args.fly:
        for seed in range(1, int(args.fly[1]) + 1):
            most, hit = flown(None if args.fly[0] == 'still' else args.fly[0], seed)
            print('%s %d: struck %s, %.2f m off its line at the most' % (args.fly[0], seed, hit, most))
        return 0
    plan = laps.whole(raced.LAPS)
    (_name, _begins, seconds, pull, _turning, fast, _low), = heliquad_lines.told(plan['table'])
    print('%.1f s, a lap of %d nodes in %.2f; %.1f g and %.0f m/s at the most; its tips at %.2f of a gate\'s half, %.2f m from any frame' % (
        seconds, len(lap_rows.LINES['lap']['at']), plan['round'], pull, fast, max(row[2] for row in gated(plan)), min(row[1] for row in spared(plan['table']))))
    wrong = faults(plan)
    print('\n'.join(wrong) or 'nothing found wrong')
    return int(bool(wrong))


if __name__ == '__main__':
    sys.exit(main())
