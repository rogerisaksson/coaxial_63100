"""The heliquad's course flight as one line: off its pad into the lap, round it, out onto a stand.

    plan = laps.whole(raced.LAPS)            # its law's rows (`line.told`), when it goes through each gate, its seconds
    row = laps.line(route, now)              # its row for now: `COURSE_CARD`'s lap

The lap and the ways at its ends are solved for what this craft's rotors give (`lap_rows`, `tools/sim/heliquad_lap.py`) and strung end to end as the quad's are
(`raced.strung`). A line's places by time are the way of the point that a pitch's moment does not push (`airframe.PUSHED_M`): what that takes against gravity and the
air's drag is the thrust and the way the rotors' axis stands. About that axis the nose is free, and it looks where the craft goes with the least turning (`nosed`).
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
#: The nose is found a knot every KNOT_S; it comes round to where the craft goes in about ROUND_S: on 0.16 it asked for all the turn there is through the chicane,
#: on 0.3 for a third. Slower than SLOW_M_S the way it goes tells it nothing.
KNOT_S, ROUND_S, SLOW_M_S = 0.02, 0.3, 3.0
#: How long its rotors are given to come from their idle to their one speed on the pad, s: let go before that, the craft was on the floor under its line.
WOUND_S = 1.4
#: So often the nose is laid nearer the way, each time from where it was; what holds it to its stand at both ends, for the 1 of what holds it to the way.
LAID, HELD = 6, 1e9
_UP = (0.0, 1.0, 0.0)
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


def pulled(at, t):
    """[(the place, m, the speed, m/s, the thrust's pull, m/s^2)] a tick of the law's along the line through `at` at the times `t`, its middle's height over its stand."""
    where, pulls = planned.splined(t, at), []
    for k, q in enumerate(t):
        _at, vel, acc = where(min(k, len(t) - 2), q)
        pulls.append(tuple(a + d for a, d in zip(acc, dragged(vel))))
    force, out, k = planned.splined(t, pulls), [], 0
    for q, rate, gain in _paced(t[-1]):
        q = min(q, t[-1])
        while k < len(t) - 2 and t[k + 1] < q:
            k += 1
        place, vel, _acc = where(k, q)
        going = planned.scaled(vel, rate)
        # the line's own pull at its own pace, less its drag there, by the clock's pace; what the clock's change asks; the drag at the pace it has
        out.append((place, going, tuple((f - d) * rate * rate + v * gain + slow + up for f, d, v, slow, up in zip(
            force(k, q)[0], dragged(vel), vel, dragged(going), (0.0, GRAVITY, 0.0)))))
    return out


def nearest(weights, wants, stiff):
    """The numbers nearest `wants`, each by its weight, whose second differences are the least, `stiff` times as dear: a system of five bands, by its LDL^T.
    known(form: what those differences, squared and summed, make of a number by itself and by the two beside it)"""
    n = len(weights)
    own = [1.0, 5.0] + [6.0] * (n - 4) + [5.0, 1.0]
    beside, past = [-2.0] + [-4.0] * (n - 3) + [-2.0, 0.0], [1.0] * (n - 2) + [0.0, 0.0]
    rows, (d1, e1, f1, y1), (d2, _e2, f2, y2) = [], (1.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)
    for w, want, a, b, c in zip(weights, wants, own, beside, past):
        d = w + stiff * a - d1 * e1 * e1 - d2 * f2 * f2
        now = (d, (stiff * b - d1 * e1 * f1) / d, stiff * c / d, w * want - e1 * y1 - f2 * y2)
        rows.append(now)
        (d2, _e2, f2, y2), (d1, e1, f1, y1) = (d1, e1, f1, y1), now
    out, after, last = [], 0.0, 0.0
    for d, e, f, y in reversed(rows):
        after, last = y / d - e * after - f * last, after
        out.append(after)
    return out[::-1]


def _carried(right, was, axis):
    """The unit `right` of a frame whose axis goes from `was` to `axis` the shortest way."""
    n = cross(was, axis)
    size = math.sqrt(dot(n, n))
    turned = right if size < 1e-12 else hline.about(planned.scaled(n, 1.0 / size), libm.arctan2(size, dot(was, axis)), right)
    off = dot(turned, axis)
    return unit(tuple(r - off * u for r, u in zip(turned, axis)))


def nosed(axes, vels):
    """The craft's right a knot of KNOT_S, about its `axes` as it goes at `vels`, m/s: its nose along its way and its right level across it as near as both can be, turned about the axis as
    little as that lets it; at both ends as it stands on its pad, its nose along z. The right is carried with the axis, and what the nose is turned besides, one angle a knot, is found whole
    (`nearest`): followed knot by knot it came late into every bend, and turned twice as hard to make that good."""
    rights = [(1.0, 0.0, 0.0)]
    for was, axis in zip(axes, axes[1:]):
        rights.append(_carried(rights[-1], was, axis))
    wants, weights = [], []
    for axis, right, vel in zip(axes, rights, vels):
        speed = math.sqrt(dot(vel, vel))
        way = planned.scaled(vel, 1.0 / max(speed, 1e-9))
        ahead, level = cross(right, axis), cross(_UP, way)
        x, y = dot(ahead, way) + dot(right, level), dot(right, way) - dot(ahead, level)
        wants.append(libm.arctan2(y, x))
        weights.append(math.hypot(x, y) * min(1.0, speed / SLOW_M_S))
    last = libm.arctan2(-dot(cross(rights[-1], axes[-1]), rights[0]), dot(rights[-1], rights[0]))
    wants[:2], wants[-2:] = [0.0, 0.0], [last, last]
    weights[:2], weights[-2:] = [HELD, HELD], [HELD, HELD]
    turned = [0.0] * len(wants)
    for _ in range(LAID):
        turned = nearest(weights, [at + math.remainder(want - at, math.tau) for at, want in zip(turned, wants)], libm.sq(libm.sq(ROUND_S / KNOT_S)))
    return [tuple(libm.cos(a) * r - libm.sin(a) * h for r, h in zip(right, cross(right, axis))) for a, axis, right in zip(turned, axes, rights)]


def framed(axes, vels):
    """The craft's frame a tick of the law's, (right, up, ahead): its nose as it is found a knot (`nosed`), run between them."""
    each = int(round(KNOT_S / hline.TICK_S))
    knots = [*range(0, len(axes) - 1, each), len(axes) - 1]
    t = [k * hline.TICK_S for k in knots]
    rights, out, k = planned.splined(t, nosed([axes[j] for j in knots], [vels[j] for j in knots])), [], 0
    for j, axis in enumerate(axes):
        while k < len(t) - 2 and knots[k + 1] < j:
            k += 1
        right = rights(k, j * hline.TICK_S)[0]
        off = dot(right, axis)
        right = unit(tuple(r - off * u for r, u in zip(right, axis)))
        out.append((right, axis, cross(right, axis)))
    return out


def table(at, t):
    """The line through the places `at`, m over its stand, at the times `t` as arrays, the world's axes (`line.tabled`'s): where the craft's middle is, not the point that is held to it."""
    rows = pulled(at, t)
    lifts = [math.sqrt(dot(pull, pull)) for _at, _vel, pull in rows]
    axes = [planned.scaled(pull, 1.0 / lift) for (_at, _vel, pull), lift in zip(rows, lifts)]
    middles = [(x + PUSHED_M * u, y + hline.STANDS_M + PUSHED_M * (v - 1.0), z + PUSHED_M * w) for ((x, y, z), _vel, _pull), (u, v, w) in zip(rows, axes)]
    vels = [tuple((b - a) / (2.0 * hline.TICK_S) for a, b in zip(p, q)) for p, q in zip(middles[:1] + middles[:-1], middles[1:] + middles[-1:])]
    return hline.arrayed(middles, vels, framed(axes, [vel for _at, vel, _pull in rows]), lifts, [('lap', (len(rows) - 1) * hline.TICK_S)])


@functools.lru_cache(maxsize=4)
def whole(laps) -> dict[str, Any]:
    """The flight of `laps`: its 'rows' as its law is told them (`line.told`), the seconds it goes through each gate at ('crossed'), its 'seconds', a lap's ('round') and 'skips', from where to
    where a lap yet to come is left out by its clock put a lap on. The clock runs SOFT_S longer than the line, half of that before its first gate."""
    flight = raced.strung(LINES, laps)
    laid: Any = table(flight.at, flight.t)
    every = int(round(planned.STEP_S / hline.TICK_S))
    late = 0.5 * SOFT_S
    return {'rows': hline.told(laid), 'crossed': raced.crossed([tuple(p) for p in laid['at'][::every].tolist()], laps), 'seconds': (len(laid['lift']) - 1) * hline.TICK_S,
            'round': flight.round, 'skips': (flight.joins + late, flight.leaves - flight.round + late), 'table': laid}


def _line(route, now):
    """The flight's row for now (`aerobatics.fly`'s giver): a stand's at the line's own height, and the line as its law is told it from the tick its clock has come to."""
    plan = whole(raced.LAPS)
    was = route.get('run', {})
    late = was.get('late', 0.0) * float(was.get('at') == route['at'])
    run = route['run'] = {'at': route['at'], 't': now - route['at'] + late}
    of = raced.left_out(route, plan, run)
    run['late'] = run['t'] - (now - route['at'])
    raced.counted(route, plan, run, of)
    rows = plan['rows']
    tick = min(len(rows) - 1, max(0, int(round(run['t'] / hline.TICK_S))))
    return dict(aerobatics.HOVER, height=float(rows[tick, 1]) - hline.STANDS_M, x=0.0, z=0.0, told={'rows': rows, 'k': tick})


#: `_line`, its own lap drawn where the course is (`course.track`).
line = carrying(_line, ways=course.Solved(*map(tuple, raced.kept_lap(LINES))), lays=functools.partial(whole, raced.LAPS))
#: The heliquad's course flight.
COURSE_CARD = course.carded(line, course.SPOOL_S + WOUND_S)
