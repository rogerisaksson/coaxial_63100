#!/usr/bin/env python3
"""The quad's lines laid, kept, held to their bounds and flown: its figures, its course.

    python tools/sim/quad_lines.py                       # what of its bounds each kept line breaks
    python tools/sim/quad_lines.py --write figures       # one laid anew (figures, course), and kept
    python tools/sim/quad_lines.py --write figures --onward "knife turn"     # its figures from that one on alone
    python tools/sim/quad_lines.py --write figures --home    # the kept one's beginning and end moved to where its table has them
    python tools/sim/quad_lines.py --write told          # each figure the quad can be told by itself (`quad_figures.TOLD`)
    python tools/sim/quad_lines.py --fly gusty 5         # both flown on ideal rotors and instruments in that air

`leasttime` solves them, `machine/aircraft/line_rows.py` keeps their places, `machine.aircraft.planned` and
`raced` fly them. The figures are `quad_figures`' table, the course `quad_lap`'s lap and its ways at both ends. Of several
that hold the one kept is the one flown best (`_soonest`): the shortest finale put the quad in the floor once in thirty
airs, and the shortest way out of the lap came to its stand 0.8 m/s off it and rocked there 0.6 s.
"""
import argparse
import math
import os
import pprint
import sys
from typing import Any

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft import aerobatics, airfield, grounds
from tools.sim import leasttime as lt, leasttime_bounds as bd, quad_figures, quad_lap, quad_tries
from tools.sim.quad_tries import limits

#: A line's slowest pace is found to this (`slowest`).
PACE_STEP = 0.01
#: Figures from one on laid by themselves (`onward`) by so many seeds, each shaking what it found so often. The figures stay
#: on their first nodes (`quad_figures.SPAN_S`): closed to 22 ms in twelve ways they came out at 23.6 to 27.4 s, came to the
#: double flip at 19 m/s, and were flown 0.98 m off their line where 0.59.
ONWARD_SEEDS, ONWARD_SHAKES = 8, 24
#: The figures' kept line moved to where their table begins and ends it (`homed`): the figures its own beginning goes to and
#: its own end is from; so many seeds of each, shaken so often; the share of what the line may break of its bounds that the
#: end is given; how much of the end's way the move is made over.
HOMED, HOME_SEEDS, HOME_SHAKES, END_BREAKS, MOVED = ('loop', 'full tilt'), 12, 12, 0.022, 0.75
#: The end, the climb out of the double flip and the fall braked at the pad, is laid on this pull, g, of the 6.5 the rest has:
#: what is left is there to put a miss right on. On all of it the fall was braked at 5.7 g from 24 m/s, the rotors at their
#: idle just before: 3 rough flights of 120 struck the floor, on 4.5 to 5.5 g 1 of 540. Half a g less is 0.06 s longer.
END_G = 5.25
#: A line is flown in every air from so many seeds before it is kept.
JUDGED = 4
#: The lines of the quad's own flights, the rest the figures it is told by themselves; those are solved from their guess so often.
OWN, ALONE_SEEDS = ('figures', 'off', 'lap', 'out'), 1
#: A kept place's unit, m; a bound told broken from this on, its own unit.
UNIT_M, TOLD = 1e-6, 5e-3
PATH = os.path.join(os.path.dirname(os.path.abspath(airfield.__file__)), 'line_rows.py')


def _kept_figures():
    """(the figures' line on the spans and at the seconds it is kept, its places there)."""
    from machine.aircraft import line_rows
    row = line_rows.LINES['figures']
    line, _guess = quad_figures.laid_out(limits())
    line.pieces = [p._replace(seconds=seconds) for p, (_part, _spans, seconds) in zip(line.pieces, row['pieces'])]
    line = line.renoded(np.zeros((line.n, 3)), [spans for _part, spans, _seconds in row['pieces']])[0]
    return line, UNIT_M * np.array(row['at'], float)


def kept_row(names, line, points):
    """A line as it is kept: its pieces by `names`, its places in UNIT_M."""
    return {'pieces': tuple((n, p.spans, round(float(p.seconds), 6)) for n, p in zip(names, line.pieces)),
            'at': tuple(tuple(int(round(float(c) / UNIT_M)) for c in p) for p in points)}


def slowest(row):
    """The least pace the kept line `row` is flown at: under it its pull, the pace squared of its own and gravity's, comes so
    near to none somewhere that the rotors' axis is asked a faster turn than at the line's own pace. The figures' is 0.72:
    whole there, on 0.67 they ended in the floor. The course's pull is never near none: any pace."""
    from machine.aircraft import planned
    plan: Any = planned.laid([tuple(UNIT_M * c for c in at) for at in row['at']], planned.times(row['pieces']))

    def most(pace):
        """The fastest turn of the axis at `pace`, squared."""
        return max(sum(w * w for w in planned.turning(plan, k, pace)) for k in range(len(plan['at'])))
    own, pace = most(1.0), 1.0
    while pace - PACE_STEP >= planned.LEAST_PACE and most(pace - PACE_STEP) <= own:
        pace -= PACE_STEP
    return round(pace, 2)


def onward(name):
    """The figures' kept line with those from `name` on laid anew, from their table's guess: a line of their own, on from its
    nodes before them, the one of ONWARD_SEEDS that is flown best (`_soonest`). Four figures
    are solved in 20 s where the whole takes 90 and are not the rest's to move: laid as one, a climb to 20 m was drawn on
    3 g and put the split-S 1.5 m off its line in the air."""
    from machine.aircraft import line_rows
    row, names = line_rows.LINES['figures'], [f.name for f in quad_figures.FIGURES]
    whole, guess = quad_figures.laid_out(limits())
    cut = names.index(name)
    before, began = row['pieces'][:cut], int(whole.first[cut])
    node, shift = sum(spans for _part, spans, _seconds in before), began - quad_lap.JOINED
    kept = UNIT_M * np.array(row['at'][:node + 1], float)
    told = bd.Piece(quad_lap.JOINED, quad_lap.JOINED * before[-1][2] / before[-1][1], told=True)
    line = lt.Line(limits(), [told, *whole.pieces[cut:]], [w._replace(near=w.near - shift) for w in whole.windows if w.near > began],
                   (bd.Way(kept[-quad_lap.JOINED - 1:], kept[-quad_lap.JOINED - 2]), whole.ends[1]), whole.low[shift:], whole.solids, whole.tip.T[shift:])
    points = np.vstack([kept[-quad_lap.JOINED - 1:-1], guess[began:]])
    rows = []
    for line, points, _which in quad_tries.holding([(line, points, 0.0)], (ONWARD_SHAKES, 0), lt.HOPE, (), ONWARD_SEEDS):
        rest = kept_row([None, *names[cut:]], line, points)
        rows.append(_paced({'pieces': (*before, *rest['pieces'][1:]), 'at': (*row['at'][:node], *rest['at'][quad_lap.JOINED:])}))
    return _soonest('figures', [{'figures': row} for row in rows])


def alone(word):
    """The line of the figure `word` tells by itself (`quad_figures.by_itself`), kept, on the pull the show's own end is laid on: the
    shortest of ALONE_SEEDS that holds; None where none does."""
    bounds, figures = limits(), quad_figures.by_itself(word)
    line, guess = quad_figures.laid_out(bounds._replace(most=END_G * bounds.gravity), figures, quad_figures.STOOD_M)
    done = [quad_tries.laid((line, guess, seed, (0, 0), lt.HOPE, ())) for seed in range(ALONE_SEEDS)]
    done = [got for got in done if got[1] is not None]
    if not done:
        return None
    line, points = min(done, key=lambda got: got[0].line_seconds())
    return _paced(kept_row([f.name for f in figures], line, points))


def _breaks(line, points):
    """What the line through `points` breaks of its bounds, weighed and squared, a node each."""
    out = np.zeros(line.n)
    for miss, nodes, *_said in line.bound_rows(line.pin_ends(points))[0]:
        np.add.at(out, np.clip(nodes if nodes.ndim == 1 else nodes.min(1), 0, line.n - 1), miss * miss)
    return out


def _part(whole, at, a, told, pieces, bounds):
    """The part of the kept line `whole` through `at` from its node `a` on, `pieces` long, as a line of its own on `bounds`:
    its first `told`[0] spans and its last `told`[1] as they are kept, joined there to the rest as that goes on."""
    b = a + sum(p.spans for p in pieces)
    first, last = a + told[0], b - told[1]
    ends = (bd.Way(at[a:first + 1], at[a - 1]) if told[0] else whole.ends[0],
            bd.Way(at[last:b + 1][::-1], at[b + 1]) if told[1] else whole.ends[1])
    return lt.Line(bounds, pieces, [w._replace(near=w.near - a) for w in whole.windows if first - 2 < w.near < last + 2 * (not told[1])],
                   ends, whole.low[a:b + 1], whole.solids, whole.tip.T[a:b + 1])


def _joined(whole, k, spans):
    """So many `spans` of the kept line's piece `k`, told."""
    piece = whole.pieces[k]
    return bd.Piece(spans, spans * piece.seconds / piece.spans, piece.figure, told=True)


def _ending(whole, at, last):
    """(the seconds, the places, what they break) of the kept line's figures from its `last` on, moved to its end: from a few
    nodes of the free piece before the figure it leaves, that figure told whole; the shortest of the tries on END_G."""
    j, before = quad_lap.JOINED, whole.pieces[last - 1].spans
    n = int(whole.first[last])
    a, k = n - before - j, np.arange(whole.n - n)
    guess = at[a:].copy()
    guess[n - a:] += (whole.ends[1].at - at[-1]) * np.array([[aerobatics.ease(x / (MOVED * len(k)))] for x in k])
    bounds = limits()
    line = _part(whole, at, a, (n - a, 0), [_joined(whole, last - 2, j), _joined(whole, last - 1, before), *whole.pieces[last:]],
                 bounds._replace(most=END_G * bounds.gravity))
    stays = float(_breaks(line, guess)[:n - a - 1].sum())
    line.kept = stays + END_BREAKS * whole.kept
    line, points, _which = min(quad_tries.holding([(line, guess, 0.0)], (HOME_SHAKES, 0), lt.HOPE, (), quad_tries.SEEDS),
                               key=lambda got: got[0].line_seconds())
    return [p.seconds for p in line.pieces[2:]], points[n - a:], float(_breaks(line, points).sum()) - stays


def homed():
    """The figures' kept line begun and ended where their table has it now (`quad_figures`), the rest of it as it was: its own
    punch, and its own climb and burn, moved there smoothly and each laid again from there on what the rest leaves of what a
    line may break. Laid anew from the table's guess, whole or a part, the line came out 1.9 s longer, or its parts together
    broke 1.4 times what a line may. Of HOME_SEEDS beginnings the one flown nearest its line is kept (`_nearest`)."""
    from machine.aircraft import line_rows
    names = [f.name for f in quad_figures.FIGURES]
    whole, _points = _kept_figures()
    at, j = UNIT_M * np.array(line_rows.LINES['figures']['at'], float), quad_lap.JOINED
    begins, last = (names.index(name) for name in HOMED)
    n, m, punch, here = int(whole.first[begins]), int(whole.first[last]), int(whole.first[1]), whole.ends
    whole.ends = bd.State(at[0]), bd.State(at[-1])
    left = float(_breaks(whole, at)[n:m].sum())
    whole.ends = here
    seconds, places, broke = _ending(whole, at, last)
    guess = at[:n + j + 1].copy()
    guess[:punch + 1] += (here[0].at - at[0]) * np.array([[1.0 - aerobatics.ease(x / punch)] for x in range(punch + 1)])
    line = _part(whole, at, 0, (0, j), [*whole.pieces[:begins], _joined(whole, begins, j)], limits())
    line.kept = whole.kept - left - broke
    rows, pieces = [], whole.pieces
    for begun, points, _which in quad_tries.holding([(line, guess, 0.0)], (HOME_SHAKES, 0), lt.HOPE, (), HOME_SEEDS):
        whole.pieces = [p._replace(seconds=t) for p, t in zip(pieces, [
            *(p.seconds for p in begun.pieces[:begins]), *(p.seconds for p in pieces[begins:last]), *seconds])]
        through = np.vstack([points[:n], at[n:m], places])
        if whole.bounds_hold(through):
            rows.append(_paced(kept_row(names, whole, through)))
    return _nearest(rows)


def _off(row):
    """How far the quad is off the figures' line `row` at the most, m, the mean of every air from JUDGED seeds; without end
    where it struck once."""
    from machine.aircraft import line_rows, planned, weather
    line_rows.LINES['figures'] = row
    planned.kept.cache_clear()
    got = [_flown('figures', kind, seed) for kind in weather.AIR for seed in range(1, JUDGED + 1)]
    return math.inf if any(hit for hit, *_rest in got) else sum(most for _hit, _rms, most, _seconds in got) / len(got)


def _nearest(rows):
    """{'figures': the one of `rows` the quad is flown nearest by (`_off`)}."""
    off = quad_tries.side_by_side(_off, rows) if rows else [math.inf]
    if not min(off) < math.inf:
        raise SystemExit('none of %d is flown whole' % len(rows))
    return {'figures': rows[off.index(min(off))]}


def _judged(job):
    """How soon the quad is down off `job`'s lines, (which of the kept, 'figures' or 'course', {a line's name: its row}), s, the
    mean of every air from JUDGED seeds; never where it struck once."""
    from machine.aircraft import line_rows, planned, raced, weather
    which, lines = job
    line_rows.LINES.update(lines)
    planned.kept.cache_clear()
    raced.whole.cache_clear()
    got = [_flown(which, kind, seed) for kind in weather.AIR for seed in range(1, JUDGED + 1)]
    return math.inf if any(hit for hit, *_off in got) else sum(seconds for *_off, seconds in got) / len(got)


def _soonest(which, lines):
    """The one of `lines` ({a line's name: its row} each) the quad is soonest down off by flight (`_judged`)."""
    down = quad_tries.side_by_side(_judged, [(which, got) for got in lines])
    if not min(down) < math.inf:
        raise SystemExit('none of %d is flown whole' % len(lines))
    return lines[down.index(min(down))]


def _paced(row):
    """The figures' `row` with its 'slowest'."""
    return {'pieces': row['pieces'], 'slowest': slowest(row), 'at': row['at']}


def _course():
    """The course's rows: its lap the shortest, each of its ways the one flown best with the other's shortest."""
    lap, points, _which = quad_tries.shortest([(*quad_lap.lapped(seconds), 0.0) for seconds in quad_lap.LAP_S], quad_lap.LAP_SHAKES)
    row = dict(kept_row(['lap'], lap, points), gates=tuple(int(w.near) for w in lap.windows))
    offs = [(kept_row(['off', 'join'], line, at), int(k)) for line, at, k in quad_lap.off_the_pad(lap, points)]
    outs = [(kept_row(['leave', 'out'], line, at), int(k)) for line, at, k in quad_lap.onto_the_stand(lap, points)]

    def whole(off, out):
        """The course with those two ways."""
        return {'off': off[0], 'out': out[0], 'lap': dict(row, join=off[1], leave=out[1])}
    first = min(outs, key=lambda out: sum(seconds for _part, _spans, seconds in out[0]['pieces']))
    got = _soonest('course', [whole(off, first) for off in offs])
    return _soonest('course', [whole((got['off'], got['lap']['join']), out) for out in outs])


def laid(name, begin=None, home=False):
    """{a line's name: what is kept of it} of `name`, 'figures', 'course' or 'told', laid anew - the figures from the one named `begin`
    on alone (`onward`), or their beginning and their end alone, moved `home` (`homed`) -: the figures from the line that is kept and from their table's own guess, the shorter of the two -
    a line's bounds changed, the kept one mended is 22.7 s where the guess's is 25.6."""
    if name == 'course':
        return _course()
    if name == 'told':
        words = list(quad_figures.TOLD)
        return {word: row for word, row in zip(words, quad_tries.side_by_side(alone, words)) if row is not None}
    if begin or home:
        return onward(begin) if begin else homed()
    done = [quad_tries.laid((line, points, 0, (0, 0), lt.HOPE, ()))
            for line, points in (_kept_figures(), quad_figures.laid_out(limits()))]
    line, points = min((got for got in done if got[1] is not None), key=lambda got: got[0].line_seconds())
    return {'figures': _paced(kept_row([f.name for f in quad_figures.FIGURES], line, points))}


def write(lines):
    """`line_rows.py` with `lines` in it, the others as they were."""
    from machine.aircraft import line_rows
    kept = dict(line_rows.LINES, **lines)
    text = '\n'.join('LINES[%r] = %s' % (name, pprint.pformat(kept[name], width=118, compact=True, sort_dicts=False))
                     for name in (*OWN, *quad_figures.TOLD) if name in kept)
    with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
        f.write('"""The quad\'s lines as they are kept: written by host/tools/sim/quad_lines.py, not by hand."""\n'
                'from typing import Any\n\n'
                '#: A line by its name: its pieces (a figure\'s name, its spans, its seconds); \'at\', its places by its knots, the\n'
                '#: frame\'s middle over where it stands, micrometres (x, y up, z); the lap\'s gates, each the knot it is crossed after,\n'
                '#: the knot the pad\'s way joins it at and the one the stand\'s leaves it at; the least pace the figures are flown at.\n'
                'LINES: dict[str, Any] = {}\n' + text + '\n'
                '#: The most of its pull a line asks of the quad and what its rotors are taken to give standing, g.\n'
                'PULL_G = (%r, %r)\n' % (quad_tries.MOST_G, quad_tries.STANDING_G))


def held():
    """{a kept line's name: (its seconds, whether its bounds hold, what of them it breaks past TOLD)}: each line laid out as
    it was solved, on the spans, at the seconds and the places kept of it."""
    from machine.aircraft import line_rows
    kept, out = line_rows.LINES, {}
    points = {name: UNIT_M * np.array(row['at'], float) for name, row in kept.items()}
    (_part, nodes, lap_s), first = kept['lap']['pieces'][0], kept['lap']['gates'][0]
    lap, step = quad_lap.lap_on(lap_s, kept['lap']['gates'], nodes), lap_s / nodes
    join, leave = first + (kept['lap']['join'] - first) % nodes, first - (first - kept['lap']['leave']) % nodes
    off_s, out_s = kept['off']['pieces'][0][2], kept['out']['pieces'][-1][2]
    lines = {
        'figures': _kept_figures()[0], 'lap': lap,
        'off': quad_lap.way_at(lap, points['lap'], (first, join), seconds=off_s, off=True,
                               near=quad_lap.off_near(step, (join - first) * step)),
        'out': quad_lap.way_at(lap, points['lap'], (leave, first), seconds=out_s, off=False, near=quad_lap.out_near(step, out_s))}
    for name, line in lines.items():
        line.pieces = [p._replace(seconds=seconds) for p, (_part, _spans, seconds) in zip(line.pieces, kept[name]['pieces'])]
        line = line.renoded(np.zeros((line.n, 3)), [spans for _part, spans, _seconds in kept[name]['pieces']])[0]
        broken = {k: round(v, 3) for k, v in line.broken_bounds(points[name]).items() if v >= TOLD}
        out[name] = line.line_seconds(), line.bounds_hold(points[name]), broken
    return out


def _flown(which, kind, seed):
    """One of the kept lines flown on ideal rotors and instruments in the air `kind` from `seed`: (what it struck, how far off
    its line it was, m rms and at the most, its seconds from the pad to the pad)."""
    from machine.aircraft import aerobatics, course, planned, raced, senses, weather
    from tools.sim import streams
    card, plan, field = {'figures': lambda: (aerobatics.CARD, planned.kept('figures'), airfield),
                         'course': lambda: (course.CARD, raced.whole(raced.LAPS), grounds)}[which]()
    flight = streams.Flight(weather.air(seed, kind), things=grounds.solids(field), eyes=senses.eyes(seed))
    rows = streams.routine(flight, card)
    off = streams.off_its_line(rows, plan)
    return flight.sky.hit, math.sqrt(sum(m * m for m in off) / len(off)), max(off), rows[-1]['passes'][-1][0]


def flown(kind, seed):
    """The figures and the course flown (`_flown`): [(which, what it struck, how far off its line it was, m rms and at the
    most, its seconds)]."""
    return [(which, *_flown(which, kind, seed)) for which in ('figures', 'course')]


def main(argv=None):
    """Lay, keep, check or fly the lines, by the command line."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--write', nargs='*', choices=('figures', 'course', 'told'), metavar='LINE')
    parser.add_argument('--onward', metavar='FIGURE')
    parser.add_argument('--home', action='store_true')
    parser.add_argument('--fly', nargs=2, metavar=('AIR', 'SEED'))
    args = parser.parse_args(argv)
    if args.fly:
        for which, hit, rms, most, seconds in flown(args.fly[0], int(args.fly[1])):
            print('%-8s %s, off its line %.3f m rms, %.2f at the most, down after %.1f s' % (
                which, 'STRUCK %s' % hit if hit else 'whole', rms, most, seconds))
        return 0
    for name in () if args.write is None else args.write or ('figures', 'course'):
        write(laid(name, args.onward, args.home))
    if args.write is None:
        for name, (seconds, holds, broken) in held().items():
            print('%-8s %6.2f s  %s  %s' % (name, seconds, 'holds' if holds else 'BROKEN', broken))
    return 0


if __name__ == '__main__':
    sys.exit(main())
