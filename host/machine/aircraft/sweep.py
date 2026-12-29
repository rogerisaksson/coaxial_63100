"""The helicopter's and the ornithopter's sweep past the spectator: a line flown as a lap is.

    card = sweep.opened(helicopter.CARD, *helicopter.SWEEP) + helicopter.COURSE_CARD    # its page's

Out from home down the runway's line (`airfield.placed`) and back past the spectator beside its
middle, fast and low, over home and round to it again (`course.flown`); a craft's figures laid on its
legs in the order flown (`leg_at`), out and back.
"""
import functools
import math

from machine.aircraft import aerobatics, airfield, course

#: The line ACROSS_M off the runway's, on its far side from the spectator: out to OUT_M at HIGH_M, round TURN_M toward
#: the spectator and back past them at LOW_M over home to BACK_M, round and home again, on SHARE of its craft's pull. The
#: field's solids stand off it: the height pole 1.7 m, the houses 17 m, the spectator 5 m. Turned round 1.5 m at 20 m/s
#: a craft swung 8-98 degrees through each turnaround, braked and leant back: round 3.5 m the helicopter's body rates
#: reversed 4.7 times a second over its sweep where 6.6, the quad's 1.9 where 3.6. Low over the deck: at 12 m/s the
#: helicopter's tilted rotor 0.54 m under its middle, its tips 0.3 m over the runway at LOW_M.
ACROSS_M, OUT_M, BACK_M, TURN_M, HIGH_M, LOW_M, SHARE = 2.0, -30.0, 14.0, 3.5, 1.2, 0.85, 0.425
#: The line begins and ends over home, HOME_M up, and comes onto its first leg and off its last over JOIN_M: ended beside
#: it, 2.2 m aside and 2 m over its hover, each craft crept home for 1.5 to 2.4 s.
HOME_M, JOIN_M = 1.0, 10.0
DEFAULT_SMOOTH, LEAD_EXTRAP, RIB_STEPS = 4.8, 0.55, 24


def _blurred(at, wt, hw: int):
    """The closed line `at`'s points, each the weights `wt`'s mean of those `hw` either side of it."""
    n = len(at)
    return [tuple(sum(w * at[(j + m) % n][c] for m, w in zip(range(-hw, hw + 1), wt))
                  for c in range(3)) for j in range(n)]


def smoothed(out, smooth=DEFAULT_SMOOTH):
    """`out` (`course.laid`) with its points, tangents, bends and curve smoothed over `smooth`
    samples, its conservative `swings` kept."""
    at, step, n = out['at'], out['step'], len(out['at'])
    hw = max(1, int(round(2.5 * smooth)))
    wt = [math.exp(-0.5 * (m / smooth) ** 2) for m in range(-hw, hw + 1)]
    ws = sum(wt)
    wt = [w / ws for w in wt]
    at1 = _blurred(at, wt, hw)
    at2 = _blurred(at1, wt, hw)
    at = [tuple(at1[j][c] + LEAD_EXTRAP * (at1[j][c] - at2[j][c]) for c in range(3)) for j in range(n)]
    way = []
    for j in range(n):
        d = [b - a for a, b in zip(at[j - 1], at[(j + 1) % n])]
        size = math.sqrt(sum(x * x for x in d)) or 1.0
        way.append(tuple(x / size for x in d))
    bends = [(math.dist(way[j - 2], way[(j + 2) % n]) / (4.0 * step),
              (way[(j + 2) % n][1] - way[j - 2][1]) / (4.0 * step),
              ((math.atan2(way[(j + 2) % n][0], way[(j + 2) % n][2])
                - math.atan2(way[j - 2][0], way[j - 2][2]) + math.pi) % math.tau - math.pi)
              / (4.0 * step)) for j in range(n)]
    curve = [tuple((b - a) / (4.0 * step) for a, b in zip(way[j - 2], way[(j + 2) % n]))
             for j in range(n)]
    swings = [max(out['swings'][j], math.dist(curve[(j + 2) % n], curve[j - 2]) / (4.0 * step))
              for j in range(n)]
    out.update(at=at, way=way, bends=bends, curve=curve, swings=swings)
    return out


@functools.lru_cache(maxsize=None)
def track(trips=1, high=HIGH_M):
    """The sweep's line, laid as the course's (`course.laid`): no gates; from over home out at `high` and back at LOW_M past
    the spectator, `trips` times, and home again."""
    c, r, low = ACROSS_M, TURN_M, LOW_M

    def straight(a0, a1, across, up, home=0.0):
        n, out = max(1, round(abs(a1 - a0) / course.DS)), []
        for k in range(n):
            a = a0 + (a1 - a0) * k / n
            on = home * (1.0 - aerobatics.ease(min(1.0, abs(a) / JOIN_M)))       # how much of it is home's yet
            out.append((a, across * (1.0 - on), up + (HOME_M - up) * on))
        return out

    def bend(along, way, h0, h1):
        return [(along + way * r * math.sin(t), c - r - way * r * math.cos(t), h0 + (h1 - h0) * t / math.pi)
                for t in (k * math.pi / float(RIB_STEPS) for k in range(RIB_STEPS))]
    trip = (bend(OUT_M, -1.0, high, low) + straight(OUT_M, BACK_M, c - 2.0 * r, low)
            + bend(BACK_M, 1.0, low, high))
    points = straight(0.0, OUT_M, c, high, 1.0) + trip
    for _ in range(trips - 1):
        points += straight(BACK_M, OUT_M, c, high) + trip
    points += straight(BACK_M, 0.0, c, high, 1.0)
    return smoothed(course.laid([(x, h, z) for a, across, h in points for x, z in [airfield.placed(a, across)]], []))


def leg_at(leg):
    """Where the sweep's leg `leg` begins along its line, m, the legs in the order flown: out at the even ones - the
    first from home, each after it from BACK_M -, back low past the spectator at the odd; its figures laid by it, on
    a leg and never in a turn whatever its TURN_M (`figured`)."""
    out, back, half = -OUT_M, BACK_M - OUT_M, math.pi * TURN_M
    trip, low = divmod(leg, 2)
    start = float(trip > 0) * (out + 2.0 * half + back + (trip - 1) * 2.0 * (half + back))
    return start + low * ((out if trip == 0 else back) + half)


def faced(turned):
    """A figure's fields for a leg back flown with the craft's nose `turned` rad off the way it flies there, the
    runway's (`face`, told whole): pi tail first, -pi/2 toward the spectator."""
    return (('face', airfield.RUNWAY_RAD + turned), ('facing', 1.0))


def figured(route, now, out, along, figures):
    """The sweep's row `out` with the figure it is in: each of `figures` (the leg out it is flown on, m into
    that leg, its seconds, its row fields) begun once the craft is `along` that far, its fields in the row till
    its seconds are flown - whole turns at its rate, whatever the speed it is taken at."""
    lap = route['lap']
    begun = lap.setdefault('figures', {})
    for k, (leg, into, seconds, fields) in enumerate(figures):
        if along >= leg_at(leg) + into and now - begun.setdefault(k, now) < seconds:
            out = dict(out, **dict(fields))
    return out


def row(route, now, by, most_m_s, trips, figures, high):
    """The sweep's row for now (`aerobatics.fly`'s giver): its line flown once by `by` (`course.flown`) no faster
    than `most_m_s`, `swept` at its end; a craft's `figures` flown along it (`figured`)."""
    line = track(trips, high)
    out = course.flown(route, line, 1, 'swept', by, most_m_s)
    return figured(route, now, out, route['lap']['k'] * line['step'], figures)


@functools.lru_cache(maxsize=None)
def _rowed(by, most_m_s, trips, figures, high):
    """`row` as asked: one giver for one sweep, so cards of one sweep are equal."""
    return functools.partial(row, by=by, most_m_s=most_m_s, trips=trips, figures=figures, high=high)


def opened(card, by, most_m_s, trips, figures, high=HIGH_M):
    """`card` swept past the spectator (`row`) after its lift, flown by `by` (`course.Flier`) no faster than `most_m_s`:
    `trips` and `figures` a craft's own passes and what it flies on them, its legs out at `high`."""
    lift = [figure[0] for figure in card].index('lift') + 1
    return card[:lift] + (('sweep', _rowed(by, most_m_s, trips, figures, high), 0.0, 0.0, 'swept'),) + card[lift:]
