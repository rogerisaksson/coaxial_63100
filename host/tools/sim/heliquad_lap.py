#!/usr/bin/env python3
"""The heliquad's course solved: its kept one mended for this plant, or laid anew.

    python -X utf8 tools/sim/heliquad_lap.py                  # how it goes: its seconds, its pull, how near a gate's frame its tips come, what is wrong
    python -X utf8 tools/sim/heliquad_lap.py --write          # the kept course mended for this plant, and kept (`heliquad.lap_rows`): ten minutes
    python -X utf8 tools/sim/heliquad_lap.py --write --anew   # ... laid from guesses of its own besides: twenty
    python -X utf8 tools/sim/heliquad_lap.py --fly gusty 12   # flown by its law in that air from so many seeds

What it is sought by is `heliquad_race`'s: least time on what each rotor gives. Here it is kept, looked over as it is flown (`heliquad.laps`) and flown by its law.
"""
import argparse
import math
import os
import pprint
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402

from machine import blas  # noqa: E402
from machine.aircraft import grounds, raced  # noqa: E402
from machine.aircraft.heliquad import lap_rows, laps, line  # noqa: E402
from machine.aircraft.heliquad.airframe import ROTOR_AT, ROTOR_R, SHAFTS  # noqa: E402
from tools.sim import heliquad_lines, heliquad_race  # noqa: E402

PATH = os.path.join(os.path.dirname(os.path.abspath(laps.__file__)), 'lap_rows.py')


#: The rounds a lap is sought in.
ROUNDS = 3
#: What share of the flight its rims may take to come up off the pad, one in so many.
RISEN = 50
#: How near a gate's frame a tip may come, of half its opening; the fastest a line turns the craft, rad/s, whatever its axis is asked: its nose turns with it.
NEAR, TURNS = 0.85, 17.0
#: The nearest a rim may come to any gate's bar, m: the craft is 0.22 m off its line in the worst air. A line is looked along every LOOKED ticks, RIM points a disc, from OFF_S on.
SPARES_M, LOOKED, RIM, OFF_S = 0.08, 5, 24, 0.6


def solved(anew=False):
    """{'off', 'lap', 'out': what is kept of each} of the course on this plant: the kept one mended, or laid `anew`."""
    return heliquad_race.raced(lap_rows.LINES, ROUNDS, heliquad_race.SEEDS if anew else 0)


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
    off, hit = heliquad_lines.flown(laps.whole(raced.LAPS)['table'], air, seed, grounds.solids(), laps.clocked)
    return off[0][1], hit


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--write', action='store_true', help='mend the kept course for this plant and keep it')
    parser.add_argument('--anew', action='store_true', help='... from guesses of its own besides')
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
