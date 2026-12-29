"""A whole flight laid ahead: a line by its own time, and the row that flies the quad on it.

    plan = planned.laid(at, times)                # a line's places and times, made its table
    row = planned.row(plan, run, seen)            # the row for now, told whole (`aerokin.step`)
    way, pull, besides = planned.asked(row['told'], frame, axis)      # what it asks of the rotors
    card = planned.stages('figures')              # a kept line's figures as a card's rows

A line is where the frame's middle is, by time, from a stand to a stand (`line_rows`, solved by
`tools/sim/quad_lines.py`): its splines give the speed there and the pull it takes against gravity and the
air's drag - a size, and the way the rotors' axis points, that way's turn and that turn's change. A figure
is a stretch of it whose axis goes over; nothing is waited for between two, and no loop finds a place it was
never told. The frame is flown by the line's clock, put right by where it is on it; rotors that have less
than the line was laid for fly it at a slower pace, the same way through the same places.
"""
import functools
import math

from machine import libm
from machine.aircraft import compile as aircraft_compile, line_rows, quad
from machine.body.figure import cross

#: A line's row beside what it is told: at any pace, the quad's nose free - a turn of the frame is the discs' drag's,
#: held on its way the rotors stood at their clamp an eighth of a lap.
FLOWN = dict(quad.STUNTS['hover'], pace=100.0, nose=0.0)

#: A plan's table, a row every STEP_S.
STEP_S = 0.01
#: The pull, and the change of the axis's turn, are read this much ahead: the rotors' lag and HELD of the pass they are held
#: over - at 0.04 s whatever the pass, passes of 10 ms went 0.88 m off the line where 20 ms went 0.37. The clock goes to where the
#: frame is on the line over CLOCK_S - put right at once, its jitter turned a flip's axis 60 degrees off -, at a stand by
#: itself: a place says when the frame is there as far as the line moves, past PLACED_M_S.
LEAD_S, HELD, CLOCK_S, PLACED_M_S = 0.03, 0.5, 0.12, 2.0
#: The pull is the frame's own pace's, its speed over the line's inside BENT, as far as the line goes faster than
#: BENT_M_S: at a loop's top the pull is what turns it back, whatever its speed.
BENT, BENT_M_S = (0.6, 1.3), 5.0
#: The line's pace, of its own time: what the pull the rotors have leaves of it, LEAST_PACE at the least, come to at
#: EASED, 1/s.
LEAST_PACE, EASED = 0.3, 0.5
#: The heading comes round to the line's way at AIM_K, 1/s, no faster than TURN_RAD_S: the chase's camera's.
AIM_K, TURN_RAD_S = 5.0, math.tau
#: The frame's miss of its place and of its speed, answered by the axis's way at LINE_KP, 1/s^2, and LINE_KD, 1/s, and by
#: the collective along the axis at the height's own loop (KD, 1/s, both poles at half of it); both as far as the axis
#: stands for an answer - half at LINE_HOLD, rad/s of its planned turn, next to none in a figure. Answered whole there,
#: the collective was asked 53 N down on the frame's back and a flip ended 1 m off.
_CORE = aircraft_compile.part('aerokin')
LINE_KP, LINE_KD, LINE_HOLD, KD = _CORE['line_kp'], _CORE['line_kd'], _CORE['line_hold'], quad.KINEMATICS['vertical']['settle_kd']

_UNITS = {'STEP_S': (0, 1), 'LEAD_S': (0, 1), 'CLOCK_S': (0, 1), 'PLACED_M_S': (1, -1), 'BENT_M_S': (1, -1),
          'EASED': (0, -1), 'AIM_K': (0, -1), 'TURN_RAD_S': (0, -1),
          'LINE_KP': (0, -2), 'LINE_KD': (0, -1), 'LINE_HOLD': (0, -1), 'KD': (0, -1)}
_BUILT = {}


def sized():
    """The lines for the frame as `quad.sized` has it: as much larger, by its clock."""
    quad.rescaled(globals(), _UNITS, _BUILT)
    kept.cache_clear()


def times(pieces):
    """The seconds of each knot from the first, of `pieces` [(a name, its spans, its seconds)]."""
    out = [0.0]
    for _name, spans, seconds in pieces:
        out += [out[-1] + (k + 1) * seconds / spans for k in range(spans)]
    return out


def _bows(t, y):
    """The second derivatives at the knots of the cubic spline through (t, y), an end's as the knot's beside it."""
    n, h = len(t), [b - a for a, b in zip(t, t[1:])]
    over, right = [0.0] * n, [0.0] * n
    for i in range(1, n - 1):
        a, b = h[i - 1], h[i]
        diag = 2.0 * (a + b) + (a if i == 1 else 0.0) + (b if i == n - 2 else 0.0) - (a * over[i - 1] if i > 1 else 0.0)
        over[i] = b / diag
        right[i] = (6.0 * ((y[i + 1] - y[i]) / b - (y[i] - y[i - 1]) / a) - (a * right[i - 1] if i > 1 else 0.0)) / diag
    out = [0.0] * n
    out[n - 2] = right[n - 2]
    for i in range(n - 3, 0, -1):
        out[i] = right[i] - over[i] * out[i + 1]
    out[0], out[n - 1] = out[1], out[n - 2]
    return out


def splined(t, rows):
    """`rows`, a (x, y, z) a knot, as a function of (the span, the time): their value, its rate and what that changes by."""
    bows = list(zip(*(_bows(t, y) for y in zip(*rows))))

    def read(k, q):
        """The three at `q`, s, in the span `k`."""
        h = t[k + 1] - t[k]
        a, b, sixth = (t[k + 1] - q) / h, (q - t[k]) / h, h / 6.0
        c, d = (a * a * a - a) * h * sixth, (b * b * b - b) * h * sixth
        e, f = (3.0 * b * b - 1.0) * sixth, (3.0 * a * a - 1.0) * sixth
        knots = list(zip(rows[k], rows[k + 1], bows[k], bows[k + 1]))
        return (tuple(a * y + b * z + c * m + d * n for y, z, m, n in knots),
                tuple((z - y) / h + e * n - f * m for y, z, m, n in knots),
                tuple(a * m + b * n for _y, _z, m, n in knots))
    return read


def dragged(vel):
    """What the air's drag on the frame at `vel` slows it by, m/s^2, the pull against it."""
    k = 0.5 * quad.RHO * quad.BODY_CDA / quad.MASS_KG * math.sqrt(dot(vel, vel))
    return k * vel[0], k * vel[1], k * vel[2]


def laid(at, t):
    """The line through the places `at`, m from where the frame stands, at the times `t` as its table, a row every
    STEP_S: {'at', 'vel': the place and its speed, 'pull', 'by', 'bow': the pull it takes besides gravity's, m/s^2, its
    rate and what that changes by, 'seconds': the line's}; its ends at rest, and its seconds whole steps: read between its
    last two rows at its end, the frame was told 0.1 m/s down where it stands, and stood 3.5 cm off for 8 s."""
    where, pulls = splined(t, at), []
    for k, q in enumerate(t):
        _at, vel, acc = where(min(k, len(t) - 2), q)
        pulls.append(tuple(a + d for a, d in zip(acc, dragged(vel))))
    force, k = splined(t, pulls), 0
    out = {name: [] for name in ('at', 'vel', 'pull', 'by', 'bow')}
    for j in range(int(math.ceil(t[-1] / STEP_S)) + 1):
        q = min(j * STEP_S, t[-1])
        while k < len(t) - 2 and t[k + 1] < q:
            k += 1
        for name, value in zip(out, (*where(k, q)[:2], *force(k, q))):
            out[name].append(value)
    for name in ('vel', 'pull', 'by', 'bow'):
        out[name][-1] = (0.0, 0.0, 0.0)
    return dict(out, seconds=(len(out['at']) - 1) * STEP_S)


@functools.lru_cache(maxsize=None)
def kept(name):
    """The kept line `name` (`line_rows`) for the frame as it is sized: its table, 'stages' [(a figure's name, the seconds
    it ends at)] and 'slowest', the least pace it is flown at."""
    size, clock = quad.scales()
    row = line_rows.LINES[name]
    t = [clock * q for q in times(row['pieces'])]
    ends, spans = [], 0
    for part, count, _seconds in row['pieces']:
        spans += count
        ends.append((part, t[spans]))
    return dict(laid([tuple(1e-6 * size * c for c in at) for at in row['at']], t), stages=ends,
                slowest=row.get('slowest', LEAST_PACE))


def begins(name):
    """Where the kept line `name` begins, (x, z), m."""
    x, _y, z = line_rows.LINES[name]['at'][0]
    return 1e-6 * x, 1e-6 * z


def on(rows, s):
    """`rows` read `s` steps along, between two; an end's at it and past it."""
    s = max(0.0, min(len(rows) - 1.0, s))
    k = min(int(s), len(rows) - 2)
    share, a, b = s - k, rows[k], rows[k + 1]
    return a[0] + (b[0] - a[0]) * share, a[1] + (b[1] - a[1]) * share, a[2] + (b[2] - a[2]) * share


def dot(a, b):
    """`a` along `b`."""
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def scaled(a, by):
    """`a`, `by` times as large."""
    return by * a[0], by * a[1], by * a[2]


def paced(seen):
    """The line's pace, of its own time, on the pull the rotors have (`seen`): whole on what it was laid for, and past
    gravity's as the square of it."""
    size, clock = quad.scales()
    g = quad.GRAVITY * size / (clock * clock)
    most, stands = line_rows.PULL_G[0] * g, line_rows.PULL_G[1] * g
    share = min(1.0, seen['pull'] / stands)
    return math.sqrt(max(LEAST_PACE * LEAST_PACE, (share * most - quad.GRAVITY) / (most - quad.GRAVITY)))


def _nearer(plan, q, at):
    """`q`, s into the line, put to where the frame at `at` is along it there, as far as the line moves."""
    here, vel = on(plan['at'], q / STEP_S), on(plan['vel'], q / STEP_S)
    return q + dot((at[0] - here[0], at[1] - here[1], at[2] - here[2]), vel) / (dot(vel, vel) + PLACED_M_S * PLACED_M_S)


def clocked(plan, t, pace, seen):
    """The line's clock a pass on from `t`, s, at `pace`: and toward where the frame is on the line; never back."""
    x, y, z = seen['at']
    at, by = (x, y - quad.SKID_M - quad.FOOT_M, z), t + pace * seen['dt']
    q = _nearer(plan, _nearer(plan, by, at), at)
    return max(t, min(plan['seconds'], by + (q - by) * min(1.0, seen['dt'] / CLOCK_S)))


def turning(plan, s, pace):
    """(the turn of the rotors' axis, rad/s, what that changes by, rad/s^2), world, `s` steps into the line at `pace`: of
    its pull f = pace^2 F + g, whose way turns at f x f' / f.f."""
    p2 = pace * pace
    fx, fy, fz = scaled(on(plan['pull'], s), p2)
    f = (fx, fy + quad.GRAVITY, fz)
    by, size = scaled(on(plan['by'], s), p2 * pace), max(dot(f, f), 1e-9)
    turn, more = cross(f, by), cross(f, scaled(on(plan['bow'], s), p2 * p2))
    swell = 2.0 * dot(f, by) / size
    return scaled(turn, 1.0 / size), ((more[0] - swell * turn[0]) / size, (more[1] - swell * turn[1]) / size,
                                      (more[2] - swell * turn[2]) / size)


def row(plan, run, seen):
    """The row of `plan` for a pass of `seen` (`aerokin.seen`), `run`'s clock 't' a pass on at its 'pace': the hover's, and
    `told` the frame's middle, its speed, the pull it takes past gravity's and the air's as far ahead as it lags (LEAD_S),
    by the frame's own pace, the axis's turn half a pass on and that turn's change as far ahead (`aerokin.step`)."""
    dt = seen['dt']
    pace = run['pace'] = run['pace'] + max(-EASED * dt, min(EASED * dt, paced(seen) - run['pace']))
    t = run['t'] = clocked(plan, run['t'], pace, seen)
    s, soon = t / STEP_S, (t + pace * (LEAD_S + HELD * dt)) / STEP_S
    here, vel = on(plan['at'], s), on(plan['vel'], s)
    square, still = dot(vel, vel), BENT_M_S * BENT_M_S
    own = max(BENT[0] * pace, min(BENT[1] * pace, (dot(seen['vel'], vel) + pace * still) / (square + still)))
    pull, air = on(plan['pull'], soon), dragged(on(plan['vel'], soon))
    aim = (AIM_K * min(1.0, math.hypot(vel[0], vel[2]) / PLACED_M_S)
           * math.remainder(libm.arctan2(vel[0], vel[2]) - seen['heading'], math.tau))
    told = {'at': (here[0], here[1] + quad.SKID_M + quad.FOOT_M, here[2]), 'vel': scaled(vel, pace),
            'acc': scaled((pull[0] - air[0], pull[1] - air[1], pull[2] - air[2]), own * own),
            'turn': turning(plan, s + 0.5 * own * dt / STEP_S, own)[0], 'more': turning(plan, soon, own)[1]}
    return dict(FLOWN, height=here[1], climb=pace * vel[1], x=here[0], z=here[2],
                turn=math.degrees(max(-TURN_RAD_S, min(TURN_RAD_S, aim))), told=told)


def asked(told, frame, axis):
    """What a row `told` asks of the `frame` (`quad.Sky.state`), its rotors' `axis` in the world: (the way the axis is to
    point, a unit vector, the pull along it, m/s^2, gravity's in it and what the frame's miss asks, what that miss asks
    along the axis as it points besides, the collective's alone to give, at once)."""
    (x, y, z), (u, v, w), (ax, ay, az) = told['at'], told['vel'], told['acc']
    ox, oy, oz = x - float(frame['at'][0]), y - float(frame['at'][1]), z - float(frame['at'][2])
    su, sv, sw = u - float(frame['vel'][0]), v - float(frame['vel'][1]), w - float(frame['vel'][2])
    swept = dot(told['turn'], told['turn']) / (LINE_HOLD * LINE_HOLD)
    hold = 1.0 / (1.0 + swept * swept)
    kp, kd = hold * LINE_KP, hold * LINE_KD
    pull = (ax + kp * ox + kd * su, ay + kp * oy + kd * sv + quad.GRAVITY, az + kp * oz + kd * sw)
    size = max(math.sqrt(dot(pull, pull)), 1e-9)
    besides = hold * ((0.25 * KD * KD - LINE_KP) * dot(axis, (ox, oy, oz)) + (KD - LINE_KD) * dot(axis, (su, sv, sw)))
    return scaled(pull, 1.0 / size), size, besides


def began(route, start, seen):
    """The route's run of a line where its row begun at `route['at']` starts `start` s into it: the one it is on, or one
    from there - on from where the row before left the same line's clock."""
    was = route.get('run', {'at': None, 't': -1.0, 'pace': 1.0})
    past = was['t'] - start
    on_ = float(0.0 <= past) * float(past <= 2.0 * seen['dt'])
    fresh = {'at': route['at'], 't': start + past * on_, 'pace': on_ * was['pace'] + (1.0 - on_) * paced(seen)}
    run = route['run'] = (was, fresh)[int(was['at'] != route['at'])]
    return run


def _stage(route, _now, *, name, k):
    """The row of the kept line `name`'s `k`-th figure for now (`aerobatics.fly`'s giver): 'past' among what the row holds
    once the line's clock is by its end, 'weak' where the rotors have not the pull for the line."""
    plan, seen = kept(name), route['seen']
    ends = [0.0] + [end for _part, end in plan['stages']]
    run = began(route, ends[k], seen)
    out = row(plan, run, seen)
    past, weak = int(run['t'] >= ends[k + 1]), int(paced(seen) < plan['slowest'])
    route['holds'], route['lap'] = ((), ('past',))[past] + ((), ('weak',))[weak], None
    return out


def stages(name):
    """The kept line `name` as a card's rows, a figure each: (its name, its giver, 0 s, 0 s, 'past'), the last one's end
    `held` besides: by the line's own law, three times as firm as a stand's."""
    parts = [part for part, _spans, _seconds in line_rows.LINES[name]['pieces']]
    return tuple((part, functools.partial(_stage, name=name, k=k), 0.0, 0.0, ('past', 'past held')[int(k == len(parts) - 1)])
                 for k, part in enumerate(parts))
