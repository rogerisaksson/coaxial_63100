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

from machine import libm
from machine.aircraft import grounds, line_rows, planned, quad
from machine.carried import carrying

#: The laps of a flight.
LAPS = 2
#: The kept lap as a closed line's points (`kept_lap`): so many a knot, of its splines laid with so many knots more past
#: both its ends.
FINE, OVER = 5, 6


def _metres(name):
    """The places of the kept line `name`, m, the frame as it is sized."""
    size = 1e-6 * quad.scales()[0]
    return [(size * x, size * y, size * z) for x, y, z in line_rows.LINES[name]['at']]


def _knots():
    """(the kept lap's places from its first gate on, m; each gate's knot among them; its knots' seconds)."""
    row, at = line_rows.LINES['lap'], _metres('lap')
    first, n = row['gates'][0], len(at)
    return at[first:] + at[:first], [(k - first) % n for k in row['gates']], quad.scales()[1] * row['pieces'][0][2] / n


def kept_lap():
    """The lap as `course.laid` takes it: its places by its splines, and where along them it crosses each gate."""
    at, gates, step = _knots()
    n = len(at)
    table = planned.laid(at[-OVER:] + at + at[:OVER + 1], [k * step for k in range(n + 2 * OVER + 1)])['at']
    by = step / planned.STEP_S
    return [planned.on(table, (OVER + k / FINE) * by) for k in range(FINE * n)], [FINE * k for k in gates]


def _crossed(plan, laps):
    """The seconds the flight goes through each gate at, in the order it is flown from the second on."""
    out, at, j, near = [], plan['at'], 0, quad.scales()[0] * grounds.GATE_M
    for k in range(1, laps * len(grounds.GATES)):
        x, _y, z, heading, _size = grounds.GATES[k % len(grounds.GATES)]
        nx, nz = libm.sincos(math.radians(heading))
        past = [(p[0] - x) * nx + (p[2] - z) * nz for p in at]
        j = next(i for i in range(j + 1, len(past))
                 if past[i - 1] < 0.0 <= past[i] and math.dist(at[i][:3:2], (x, z)) < near)
        out.append(j * planned.STEP_S)
    return out


@functools.lru_cache(maxsize=4)
def whole(laps):
    """The flight of `laps` as one line (`planned.laid`) with 'crossed', the seconds it goes through each gate at, 'round',
    a lap's seconds, and 'skips', (from, to): where a lap yet to come is left out by its clock put a lap on."""
    at, _gates, step = _knots()
    n, row, clock = len(at), line_rows.LINES['lap'], quad.scales()[1]
    first = row['gates'][0]
    t, out_t = ([clock * q for q in planned.times(line_rows.LINES[name]['pieces'])] for name in ('off', 'out'))
    points, joined, left = _metres('off'), t[-1], laps * n - (first - row['leave']) % n
    for k in range((row['join'] - first) % n + 1, left + 1):
        points.append(at[k % n])
        t.append(t[-1] + step)
    leaves = t[-1]
    plan = planned.laid(points + _metres('out')[1:], t + [leaves + q for q in out_t[1:]])
    return dict(plan, crossed=_crossed(plan, laps), round=n * step, skips=(joined, leaves - n * step))


def _line(route, _now):
    """The flight's row for now (`aerobatics.fly`'s giver): `lapped` once its clock is at its end; spent, a lap yet to begin
    is left out. The route's lap is the one it is on, of how many, and the gate it flies to."""
    plan, seen, lap = whole(LAPS), route['seen'], route.get('lap')
    was = (lap, {})[int(lap is None)]
    run, (low, high) = planned.began(route, 0.0, seen), plan['skips']
    skip = int(bool(seen.get('spent'))) * int(low <= run['t']) * int(run['t'] <= high)
    of = (was.get('of', LAPS), LAPS)[int(was.get('began') != route['at'])] - skip
    run['t'] += skip * plan['round']
    out = planned.row(plan, run, seen)
    passed, gates = bisect.bisect_right(plan['crossed'], run['t']), len(grounds.GATES)
    route['lap'] = {'began': route['at'], 'of': of, 'gate': (passed + 1) % gates,
                    'laps': max(0, min(of - 1, passed // gates - (LAPS - of)))}
    route['holds'] = ((), ('lapped',))[int(run['t'] >= plan['seconds'])]
    return out


#: `_line`, flying no crossings of its own.
line = carrying(_line, ways=None)


def sized():
    """The flight for the frame as `quad.sized` has it, `planned` sized first: laid again."""
    whole.cache_clear()
