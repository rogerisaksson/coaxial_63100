"""The quad's course flight as one line: off its pad into the lap, round it, out of it onto a stand.

    plan = raced.whole(raced.LAPS)                 # its table (`planned.laid`) and when it crosses each gate
    row = raced.line(route, now)                   # its row for now, by its own clock: `course.CARD`'s lap

The lap is a closed line through every gate, solved for the least time the quad's pull flies it in, and the two ways
at its ends join it at its own place, speed and pull (`line_rows`, `tools/sim/quad_lines.py`): a flight of any
count of laps is those three laid end to end, and a pack spent on the way leaves out a lap by its clock alone.
"""
import bisect
import functools
import math
from typing import NamedTuple

from machine import libm
from machine.aircraft import grounds, line_rows, planned, quad
from machine.carried import carrying

#: The laps of a flight.
LAPS = 2
#: The kept lap as a closed line's points (`kept_lap`): so many a knot, of its splines laid with so many knots more past
#: both its ends.
FINE, OVER = 5, 6


def _metres(row, size):
    """The places of the kept line's `row`, m, the frame `size` times as large."""
    by = 1e-6 * size
    return [(by * x, by * y, by * z) for x, y, z in row['at']]


def _knots(lines, scales):
    """(the places of the lap of `lines` from its first gate on, m; each gate's knot among them; the seconds from each knot to the
    next), the frame and its clock sized by `scales`."""
    row = lines['lap']
    at, first = _metres(row, scales[0]), row['gates'][0]
    n, each = len(at), [scales[1] * seconds / spans for _name, spans, seconds in row['pieces'] for _ in range(spans)]
    return at[first:] + at[:first], [(k - first) % n for k in row['gates']], each[first:] + each[:first]


def own():
    """The quad's kept lines and its scales, as `kept_lap` takes them."""
    return line_rows.LINES, quad.scales()


def kept_lap(lines, scales=(1.0, 1.0)):
    """The lap of a craft's kept `lines` as `course.laid` takes it: its places by its splines, and where along them it crosses
    each gate, the frame and its clock sized by `scales`."""
    at, gates, each = _knots(lines, scales)
    t = [0.0]
    for seconds in each[-OVER:] + each + each[:OVER]:
        t.append(t[-1] + seconds)
    table = planned.laid(at[-OVER:] + at + at[:OVER + 1], t)['at']
    return [planned.on(table, (t[OVER + k] + part * each[k] / FINE) / planned.STEP_S) for k in range(len(at)) for part in range(FINE)], [FINE * k for k in gates]


def crossed(at, laps):
    """The seconds a flight of `laps` whose places are `at`, a row every `planned.STEP_S`, goes through each gate at, in the
    order it is flown from the second on."""
    out, j, near = [], 0, quad.scales()[0] * grounds.GATE_M
    for k in range(1, laps * len(grounds.GATES)):
        x, _y, z, heading, _size = grounds.GATES[k % len(grounds.GATES)]
        nx, nz = libm.sincos(math.radians(heading))
        past = [(p[0] - x) * nx + (p[2] - z) * nz for p in at]
        j = next(i for i in range(j + 1, len(past))
                 if past[i - 1] < 0.0 <= past[i] and math.dist(at[i][:3:2], (x, z)) < near)
        out.append(j * planned.STEP_S)
    return out


class Strung(NamedTuple):

    """A flight of some laps end to end: its places, m, at their seconds; when its first lap is joined and its last is left; a
    lap's seconds; and the line and the node of that each place is."""

    at: list
    t: list
    joins: float
    leaves: float
    round: float
    nodes: list


def strung(lines, laps, scales=(1.0, 1.0)):
    """The flight of `laps` of the kept `lines`: off the pad, round the lap, out onto the stand (`Strung`)."""
    at, _gates, each = _knots(lines, scales)
    n, row = len(at), lines['lap']
    first = row['gates'][0]
    t, out_t = ([scales[1] * q for q in planned.times(lines[name]['pieces'])] for name in ('off', 'out'))
    points, joins, left = _metres(lines['off'], scales[0]), t[-1], laps * n - (first - row['leave']) % n
    nodes, ends = [('off', k) for k in range(len(points))], _metres(lines['out'], scales[0])
    for k in range((row['join'] - first) % n + 1, left + 1):
        points.append(at[k % n])
        nodes.append(('lap', k % n))
        t.append(t[-1] + each[(k - 1) % n])
    leaves = t[-1]
    return Strung(points + ends[1:], t + [leaves + q for q in out_t[1:]], joins, leaves,
                  sum(spans * (scales[1] * seconds / spans) for _name, spans, seconds in row['pieces']), nodes + [('out', k) for k in range(1, len(ends))])


@functools.lru_cache(maxsize=4)
def whole(laps):
    """The flight of `laps` as one line (`planned.laid`) with 'crossed', the seconds it goes through each gate at, 'round',
    a lap's seconds, and 'skips', (from, to): where a lap yet to come is left out by its clock put a lap on."""
    lines, scales = own()
    flight = strung(lines, laps, scales)
    plan = planned.laid(flight.at, flight.t)
    return dict(plan, crossed=crossed(plan['at'], laps), round=flight.round, skips=(flight.joins, flight.leaves - flight.round))


def left_out(route, plan, run):
    """The laps of the flight on `plan` at its clock `run`: spent, a lap yet to begin is left out, the clock put past it."""
    lap, (low, high) = route.get('lap'), plan['skips']
    was = (lap, {})[int(lap is None)]
    skip = int(bool(route['seen'].get('spent'))) * int(low <= run['t']) * int(run['t'] <= high)
    run['t'] += skip * plan['round']
    return (was.get('of', LAPS), LAPS)[int(was.get('began') != route['at'])] - skip


def counted(route, plan, run, of):
    """The route told where on `plan` its flight of so many laps is: the lap it is on, `of` how many, the gate it flies to; `lapped`
    held once the clock is at its end."""
    passed, gates = bisect.bisect_right(plan['crossed'], run['t']), len(grounds.GATES)
    route['lap'] = {'began': route['at'], 'of': of, 'gate': (passed + 1) % gates,
                    'laps': max(0, min(of - 1, passed // gates - (LAPS - of)))}
    route['holds'] = ((), ('lapped',))[int(run['t'] >= plan['seconds'])]


def _line(route, _now):
    """The flight's row for now (`aerobatics.fly`'s giver)."""
    plan, seen = whole(LAPS), route['seen']
    run = planned.began(route, 0.0, seen)
    of = left_out(route, plan, run)
    out = planned.row(plan, run, seen)
    counted(route, plan, run, of)
    return out


#: `_line`, flying no crossings of its own.
line = carrying(_line, ways=None)


def sized():
    """The flight for the frame as `quad.sized` has it, `planned` sized first: laid again."""
    whole.cache_clear()
