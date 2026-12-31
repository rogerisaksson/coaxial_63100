"""The heliquad's course flight as one line: off its pad into the lap, round it, out onto a stand.

    plan = laps.whole(raced.LAPS)            # its law's rows (`line.told`), when it goes through each gate, its seconds
    row = laps.line(route, now)              # its row for now: `COURSE_CARD`'s lap

The lap and the ways at its ends are solved for what this craft's rotors give (`lap_rows`, `tools/sim/heliquad_lap.py`) and strung end to end as the quad's are
(`raced.strung`). A line's places by time are the way of the point that a pitch's moment does not push (`airframe.PUSHED_M`): what that takes against gravity and the
air's drag is the thrust and the way the rotors' axis stands. About that axis the nose is free, and lies as it is kept, a node each: where the lap goes the quickest.
"""
import functools
import math
from typing import Any

from machine import libm
from machine.aircraft import aerobatics, course, planned, raced
from machine.aircraft.heliquad import line as hline
from machine.aircraft.heliquad.airframe import GRAVITY, PUSHED_M
from machine.aircraft.heliquad.lap_rows import LINES
from machine.body.figure import cross
from machine.carried import carrying

#: The line's clock comes to its own pace over SOFT_S from the stand and off it again before the last: a line of the least time leaves its pad on all it has at
#: once, and its rotors and its frame take a tenth of a second to be there.
SOFT_S = 0.36
#: How long its rotors are given to come from their idle to their one speed on the pad, s: let go before that, the craft was on the floor under its line.
WOUND_S = 1.4
#: In how long the clock comes to where the craft is along its line, s; how slow the line goes where that tells it little, m/s.
CLOCK_S, PLACED_M_S = 0.12, 3.0
#: What a line's places and noses are kept in, of a metre and of a unit.
UNIT = 1e-6
dot, unit = planned.dot, hline.unit


def _paced(seconds):
    """[(the line's own time, its pace, what that changes by a second)] a tick of the law's, over a line of `seconds`: soft at both its ends."""
    n = int(math.ceil((seconds + SOFT_S) / hline.TICK_S)) + 1
    ends = (n - 1) * hline.TICK_S
    rates = [_soft(k * hline.TICK_S / SOFT_S) * _soft((ends - k * hline.TICK_S) / SOFT_S) for k in range(n)]
    runs, t = [0.0], 0.0
    for a, b in zip(rates, rates[1:]):
        t += 0.5 * (a + b) * hline.TICK_S
        runs.append(t)
    by = seconds / t
    more = [(b - a) / (2.0 * hline.TICK_S) for a, b in zip(rates[:1] + rates[:-1], rates[1:] + rates[-1:])]
    return [(by * q, by * rate, by * change) for q, rate, change in zip(runs, rates, more)]


def _soft(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def dragged(vel):
    """What the air's drag slows the craft by at `vel`, m/s^2."""
    slow = hline.DRAG * math.sqrt(dot(vel, vel))
    return slow * vel[0], slow * vel[1], slow * vel[2]


#: What holds the craft up standing, m/s^2, in the world's axes.
_WEIGHT = (0.0, GRAVITY, 0.0)


def _held(vel):
    """What the pull has to give for a craft that goes on at `vel`, m/s^2: its drag and its weight."""
    x, y, z = dragged(vel)
    return x, y + GRAVITY, z


def eased(t, rows):
    """`rows` of numbers at the times `t` run between them: (the span a time lies in, the time) -> the row there. What changes them is even from the middle of a span to the next one's, and
    what a knot has beside it bounds it: a cubic through an axis that goes over in three spans asked twice the moment the knots did. known(shape: a quadratic B-spline on the knots' rows)"""
    first, last = t[1] - t[0], t[-1] - t[-2]
    edges = [t[0] - 1.5 * first, t[0] - 0.5 * first, *(0.5 * (p + q) for p, q in zip(t, t[1:])), t[-1] + 0.5 * last, t[-1] + 1.5 * last]
    held = [rows[0], *rows, rows[-1]]

    def at(k, q):
        j = k + int(q > edges[k + 2])
        low, near, far, high = edges[j:j + 4]
        before, after = (far - q) * (far - q) / ((far - low) * (far - near)), (q - near) * (q - near) / ((high - near) * (far - near))
        return tuple(before * u + (1.0 - before - after) * v + after * w for u, v, w in zip(*held[j:j + 3]))
    return at


def pulled(at, t):
    """[(the place, m, the speed, m/s, the thrust's pull, m/s^2, the span it is in, the line's own time, s)] a tick of the law's along the line through `at` at the times `t`, its middle's
    height over its stand. The pull's way and its size are each run between the knots by their own (`eased`): as one arrow it went from 6 g one way to 1 another past nothing."""
    where, pulls = planned.splined(t, at), []
    for k, q in enumerate(t):
        _at, vel, acc = where(min(k, len(t) - 2), q)
        pulls.append(tuple(a + d for a, d in zip(acc, _held(vel))))
    sizes = [math.sqrt(dot(pull, pull)) for pull in pulls]
    ways, size = eased(t, [planned.scaled(pull, 1.0 / one) for pull, one in zip(pulls, sizes)]), eased(t, [(one,) for one in sizes])
    out, k = [], 0
    for q, rate, gain in _paced(t[-1]):
        q = min(q, t[-1])
        while k < len(t) - 2 and t[k + 1] < q:
            k += 1
        place, vel, _acc = where(k, q)
        going = planned.scaled(vel, rate)
        force = planned.scaled(unit(ways(k, q)), size(k, q)[0])
        # the line's own pull at its own pace, less its drag there, by the clock's pace; what the clock's change asks; the drag at the pace it has
        out.append((place, going, tuple((f - d) * rate * rate + v * gain + slow + up for f, d, v, slow, up in zip(
            force, _held(vel), vel, dragged(going), _WEIGHT)), k, q))
    return out


def _carried(nose, was, axis):
    """The unit `nose` across the axis `was` carried with it to `axis` the shortest way."""
    share = dot(nose, axis) / (1.0 + dot(was, axis))
    return unit(tuple(n - share * (a + b) for n, a, b in zip(nose, was, axis)))


def framed(axes, when, t, noses):
    """The craft's frame, (right, up, ahead), a tick on its `axes`, each tick `when` it is, (its span, its time): its nose along `noses` at the knots' times `t`. Between them the axis carries the
    nose along, and what it is turned besides is turned evenly (`eased`): run from one to the next as an arrow while the axis went over by a quarter of a turn, it jerked with thrice the
    moment the knots asked."""
    ahead = [_carried(noses[0], axes[0], axes[0])]
    for was, axis in zip(axes, axes[1:]):
        ahead.append(_carried(ahead[-1], was, axis))
    turned, j = [0.0], 0
    for nose, at in zip(noses, t):
        while j < len(axes) - 1 and when[j][1] < at:
            j += 1
        turned.append(turned[-1] + math.remainder(libm.arctan2(dot(cross(axes[j], ahead[j]), nose), dot(ahead[j], nose)) - turned[-1], math.tau))
    turns, out = eased(t, [(turn,) for turn in turned[1:]]), []
    for axis, nose, (k, at) in zip(axes, ahead, when):
        (turn,), beside = turns(k, at), cross(axis, nose)
        look = tuple(libm.cos(turn) * n + libm.sin(turn) * b for n, b in zip(nose, beside))
        out.append((cross(axis, look), axis, look))
    return out


def table(at, t, noses):
    """The line through the places `at`, m over its stand, at the times `t`, its nose along `noses` there, as arrays, the world's axes (`line.tabled`'s): where the craft's middle is, not the
    point that is held to it."""
    rows = pulled(at, t)
    lifts = [math.sqrt(dot(row[2], row[2])) for row in rows]
    axes = [planned.scaled(row[2], 1.0 / lift) for row, lift in zip(rows, lifts)]
    middles = [(x + PUSHED_M * u, y + hline.STANDS_M + PUSHED_M * (v - 1.0), z + PUSHED_M * w) for ((x, y, z), *_rest), (u, v, w) in zip(rows, axes)]
    vels = [tuple((b - a) / (2.0 * hline.TICK_S) for a, b in zip(p, q)) for p, q in zip(middles[:1] + middles[:-1], middles[1:] + middles[-1:])]
    return hline.arrayed(middles, vels, framed(axes, [row[3:] for row in rows], t, noses), lifts, [('lap', (len(rows) - 1) * hline.TICK_S)])


@functools.lru_cache(maxsize=4)
def whole(laps) -> dict[str, Any]:
    """The flight of `laps`: its 'rows' as its law is told them (`line.told`), the seconds it goes through each gate at ('crossed'), its 'seconds', a lap's ('round') and 'skips', from where to
    where a lap yet to come is left out by its clock put a lap on. The clock runs SOFT_S longer than the line, half of that before its first gate."""
    flight = raced.strung(LINES, laps)
    laid: Any = table(flight.at, flight.t, [planned.scaled(LINES[name]['nose'][k], UNIT) for name, k in flight.nodes])
    every = int(round(planned.STEP_S / hline.TICK_S))
    late = 0.5 * SOFT_S
    return {'rows': hline.told(laid), 'crossed': raced.crossed([tuple(p) for p in laid['at'][::every].tolist()], laps), 'seconds': (len(laid['lift']) - 1) * hline.TICK_S,
            'round': flight.round, 'skips': (flight.joins + late, flight.leaves - flight.round + late), 'table': laid}


def clocked(laid, t, seen):
    """The clock `t`, s, of the line's table `laid` put toward where the craft is along it (`seen`: its place, a pass's seconds), over CLOCK_S: a line of the least time asks all there is of the
    drives, and what a craft falls behind on that is never made up. Held to the time alone it was 0.4 m behind after two seconds, 1.7 after four, and in a gate's frame."""
    tick = min(len(laid['at']) - 1, max(0, int(round(t / hline.TICK_S))))
    here, vel = laid['at'][tick], laid['vel'][tick]
    ahead = sum((float(a) - float(b)) * float(v) for a, b, v in zip(seen['at'], here, vel)) / (sum(float(v) * float(v) for v in vel) + PLACED_M_S * PLACED_M_S)
    return t + ahead * min(1.0, seen['dt'] / CLOCK_S)


def _line(route, now):
    """The flight's row for now (`aerobatics.fly`'s giver): a stand's at the line's own height, and the line as its law is told it from the tick its clock has come to."""
    plan = whole(raced.LAPS)
    was = route.get('run', {})
    late = was.get('late', 0.0) * float(was.get('at') == route['at'])
    run = route['run'] = {'at': route['at'], 't': now - route['at'] + late}
    of = raced.left_out(route, plan, run)
    run['t'] = clocked(plan['table'], run['t'], route['seen'])
    run['late'] = run['t'] - (now - route['at'])
    raced.counted(route, plan, run, of)
    rows = plan['rows']
    tick = min(len(rows) - 1, max(0, int(round(run['t'] / hline.TICK_S))))
    return dict(aerobatics.HOVER, height=float(rows[tick, 1]) - hline.STANDS_M, x=0.0, z=0.0, told={'rows': rows, 'k': tick})


#: `_line`, its own lap drawn where the course is (`course.track`).
line = carrying(_line, ways=course.Solved(*map(tuple, raced.kept_lap(LINES))), lays=functools.partial(whole, raced.LAPS))
#: The heliquad's course flight.
COURSE_CARD = course.carded(line, course.SPOOL_S + WOUND_S)
