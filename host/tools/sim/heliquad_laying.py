"""A heliquad's line laid a piece at a time, each solved to come where it is asked to be.

    laying = Laying(line.START, line.NOSE)                    # from its pad, on its feet
    laying.go('shot', (0.0, 7.6, 5.0))                        # there and at rest, as fast as MOST_G lets it
    laying.loop('loop', centre, NEAR, math.pi, 9.4)           # half round a circle
    laying.spin('rolls', 1.15, 0.0, 1.0, 3.0)                 # three whole turns about its nose as it flies on
    laying.pieces, laying.misses                              # what `machine.aircraft.heliquad.line` flies, and how near each came

A `line.Piece` is flown on two accelerations; where it ends and how fast are six numbers, and so are those: a secant step in all six
at once (Broyden's), begun on what the two would do with no ramps, finds them on the line's own equations, its drag and its push and
the thrust's own bound in them. How long a piece takes is the least that asks no more than MOST_G of its thrust; how long its axis
takes to turn over is what the frame's moments give it, SPARED of them left for the law to fly it by.
"""
import math

from machine import blas, libm
from machine.aircraft import heliquad_form as form
from machine.aircraft.heliquad import line
from machine.aircraft.heliquad.airframe import GRAVITY
from machine.aircraft.planned import dot

#: The most of either acceleration's thrust a piece is timed by, g: of the 5.7 the rotors give at rest; what is left turns the frame.
MOST_G = 4.7
#: The angular acceleration a turn of the axis may take, rad/s^2, about the frame's x and z: a third and six tenths of what the rotors give; the least it lasts, s.
TURNING, LEAST_S = (60.0, 180.0), 0.07
#: The angular acceleration a whole turn is begun and ended by, rad/s^2, about the frame's x and z: seven tenths of what the rotors give.
SPUN = (105.0, 183.0)
#: The tick a piece is timed on, s, and how near it has to come there, m and m/s; how near it is brought on the line's own, and the tries that has.
COARSE_S, NEAR_COARSE, NEAR_FINE, TRIES = 0.01, 2e-3, 2e-4, 24
#: The longest a piece is let take, s; how near its least seconds are found; the largest step a try takes, m/s^2.
MOST_S, WITHIN_S, STRIDE = 2.4, 0.015, 30.0
#: The least seconds are sought from this on, s, or this share of what the way takes with no ramps, up by STEP_S; a coarse try is one within NEARLY, m and m/s, in so many tries.
FROM_S, SHARE, STEP_S, NEARLY, COARSE_TRIES = 0.2, 0.9, 0.1, 0.03, 10
#: What a piece is sought from: its thrust, m/s^2, its seconds, its axis's two ways over, s, the share of its time its nose turns for; the least seconds of a part of one.
BEGUN, BEGUN_S, RAMPS, NOSED, PART_S = 40.0, 0.8, (0.1, 0.08), 0.8, 0.02
#: ... till its seconds and its ramps change by no more than these, s, in so many rounds.
SETTLED, ROUNDS = (0.011, 0.012), 5
#: How near its nose is turned to where it is asked, rad, and the tries that has; how near a turned piece is brought on the coarse tick, m and m/s.
FACED_RAD, FACED, NEAR_ROUND = 2e-3, 14, 3e-3
#: The seconds a rocked axis takes to its whole swing and back, s, and the ones a spun or a rocked piece's second acceleration comes in: at once, after its end.
ROCKED_S, AT_ONCE, AFTER = 0.14, 0.02, 1.5
#: The share of its weight a turned piece's thrust is sought from, the steps its slope is told by, of that and rad, and the rounds that has.
GAIN, STEPS, BALANCED = 2.0, (0.1, 0.02, 0.02), 12
#: ... and the most of each it goes by in one; how long a rocked piece's first and last lean are held is sought from this, s.
LEANS, HOLDS_S = (1.5, 0.1, 0.1), 0.05
#: A quintic ramp's own numbers: its angular acceleration's peak a unit of angle over its seconds squared, its rate's a unit of its mean.
RAMP_PEAK, PEAK = 5.78, 1.875


def _size(a):
    return math.sqrt(dot(a, a))


def _less(a, b):
    return tuple(p - q for p, q in zip(a, b))


def _scaled(a, k):
    return tuple(k * p for p in a)


def asked_g(piece):
    """The most thrust either acceleration of `piece` asks, g."""
    return max(_size((x, y + GRAVITY, z)) for x, y, z in (piece.first, piece.second)) / GRAVITY


def _put(piece, six):
    """`piece` on the accelerations `six`."""
    return piece._replace(first=tuple(float(v) for v in six[:3]), second=tuple(float(v) for v in six[3:]))


def _weights(piece, tick):
    """What each of the two accelerations does to the place and to the speed at the end, with no more in it than their ramps: ((place, place), (speed, speed))."""
    seconds, (into, over) = piece.seconds, piece.ramps
    p0 = p1 = v0 = v1 = 0.0
    for k in range(int(round(seconds / tick))):
        t = (k + 0.5) * tick
        late = line.eased((t - piece.split * seconds + 0.5 * over) / over)
        early = line.eased(t / into) * (1.0 - late)
        p0, p1 = p0 + early * (seconds - t) * tick, p1 + late * (seconds - t) * tick
        v0, v1 = v0 + early * tick, v1 + late * tick
    return (p0, p1), (v0, v1)


def _stepped(slope, miss):
    """The step in all six that takes back `miss` by the `slope`, none longer than STRIDE."""
    step = [float(v) for v in blas.solve(slope, [-m for m in miss])]
    short = min(1.0, STRIDE / max(max(map(abs, step)), 1e-9))
    return [short * v for v in step]


def _bettered(slope, step, was, now):
    """`slope` with what the `step` has shown of it, the miss `was` before and `now`: Broyden's."""
    square = sum(v * v for v in step)
    offs = [(n - m - sum(s * v for s, v in zip(row, step))) / square for row, n, m in zip(slope, now, was)]
    return [[s + off * v for s, v in zip(row, step)] for row, off in zip(slope, offs)]


class Laying:

    """A line as far as it is laid: what has flown it, its pieces, how near each came where it was asked, m and m/s."""

    def __init__(self, at, nose):
        self.flown, self.pieces, self.misses = line.Flown(at, nose), [], []

    @property
    def at(self):
        """Where it is, the stage's axes, m."""
        return self.flown.at

    def beside(self, right=0.0, up=0.0, near=0.0):
        """A place that far from where it is."""
        return self.at[0] + right, self.at[1] + up, self.at[2] + near

    def put(self, piece, miss=0.0):
        """`piece` flown on, and kept."""
        self.pieces.append(piece)
        self.misses.append(miss)
        self.flown.fly(piece)

    def _missed(self, piece, want, tick=None):
        """How far `piece` flown from here comes from `want`, a place and a speed: six numbers."""
        end = self.flown.copied(tick).fly(piece)
        return [p - q for p, q in zip((*end.at, *end.vel), want)]

    def _reached(self, piece, want, tick=None, near=NEAR_FINE, tries=TRIES):
        """(`piece` on the accelerations that bring it to `want`, how far it still is): Broyden's steps, the nearest kept."""
        (p0, p1), (v0, v1) = _weights(piece, tick or line.TICK_S)
        slope = [[one * float(k == way) for one in (first, second) for k in range(3)] for first, second in ((p0, p1), (v0, v1)) for way in range(3)]
        x = [*piece.first, *piece.second]
        miss = self._missed(_put(piece, x), want, tick)
        best = max(map(abs, miss)), x
        for _ in range(tries):
            if best[0] < near:
                break
            step = _stepped(slope, miss)
            x = [p + q for p, q in zip(x, step)]
            was, miss = miss, self._missed(_put(piece, x), want, tick)
            slope = _bettered(slope, step, was, miss)
            best = min(best, (max(map(abs, miss)), x))
        return _put(piece, best[1]), best[0]

    def _timed(self, piece, want, most_g):
        """... in the least seconds that ask no more than `most_g`: tried a tenth of a second apart from what the way and the speed's change need, then halved."""
        way, change, pull = _size(_less(want[:3], self.at)), _size(_less(want[3:], self.flown.vel)), (most_g - 1.0) * GRAVITY
        seconds, short, found = max(FROM_S, SHARE * max(2.0 * math.sqrt(way / pull) if change < 0.5 else 0.0, change / pull)), None, None

        def tried(of, long):
            got, miss = self._reached(of._replace(seconds=round(long / COARSE_S) * COARSE_S), want, COARSE_S, NEAR_COARSE, COARSE_TRIES)
            return got if miss < NEARLY and asked_g(got) <= most_g else None
        while seconds < MOST_S and found is None:
            found = tried(piece, seconds)
            if found is None:
                short, seconds = seconds, seconds + STEP_S
        if found is None:
            return self._reached(piece, want)
        while short is not None and found.seconds - short > WITHIN_S:
            middle = 0.5 * (short + found.seconds)
            got = tried(found, middle)
            found, short = (found, middle) if got is None or got.seconds >= found.seconds else (got, short)
        return self._reached(found, want)

    def _ramped(self, piece):
        """`piece` with its ramps what its two turns of the axis take."""
        one, two = line.held(piece.first, piece.signs[0]), line.held(piece.second, piece.signs[1])
        there = self.flown.copied(None).fly(piece._replace(seconds=max(PART_S, piece.split * piece.seconds - 0.5 * piece.ramps[1])))
        return piece._replace(ramps=(turned_s(self.flown.frame, self.flown.was[1], one), turned_s(there.frame, one, two)))

    def _faced(self, piece, toward):
        """`piece` with its nose turned so it ends as near `toward` as its axis lets it."""
        rate, over = 0.0, piece.nose[1] * piece.seconds
        for _ in range(FACED):
            end = self.flown.copied(COARSE_S).fly(piece._replace(nose=(rate, piece.nose[1])))
            up, ahead = end.frame[1], end.frame[2]
            way = line.unit(_less(toward, _scaled(up, dot(toward, up))))
            off = libm.arctan2(dot(line.cross(ahead, way), up), dot(ahead, way))
            if abs(off) < FACED_RAD:
                break
            rate += off / over
        return piece._replace(nose=(rate, piece.nose[1]))

    def go(self, name, at, vel=(0.0, 0.0, 0.0), signs=(1.0, -1.0), **how):
        """From where it is to `at` at the speed `vel`, its thrust's sign `signs` on each acceleration: as fast as `most_g` lets it, or in `seconds`; `split`, where between
        them it changes over, `begun` the two it is sought from, `facing` where its nose is to look at its end, or `nosed` how far round its axis that goes, rad."""
        long = _size(_less(at, self.at))
        way = line.unit(_less(at, self.at)) if long > 1e-6 else (0.0, 1.0, 0.0)
        push = 4.0 * long / (how['seconds'] * how['seconds']) if 'seconds' in how else BEGUN                # from rest to rest in that time; or all it has
        first, second = how.get('begun', (_scaled(way, push), _scaled(way, -push)))
        piece = line.Piece(name, how.get('seconds', BEGUN_S), first, second, signs, RAMPS, how.get('split', 0.5), nose=(how.get('nosed', 0.0) / (NOSED * how.get('seconds', BEGUN_S)), NOSED))
        want, miss = (*at, *vel), math.inf
        for k in range(ROUNDS):
            was, piece = piece, self._ramped(piece)
            piece, miss = self._reached(piece, want) if 'seconds' in how else self._timed(piece, want, how.get('most_g', MOST_G))
            if k and abs(piece.seconds - was.seconds) < SETTLED[0] and max(abs(p - q) for p, q in zip(self._ramped(piece).ramps, piece.ramps)) < SETTLED[1]:
                break
        if 'facing' in how:
            piece, miss = self._reached(self._faced(piece, how['facing']), want)
        self.put(piece, miss)

    def level(self, name, high, seconds, sign=1.0, nosed=0.0):
        """Up or down to `high` and at rest there in so many `seconds`, its axis upright or, `sign` -1, on its head: level, for it does not lean to take back what little speed it has
        over the ground. The nose goes `nosed` rad round the axis meanwhile."""
        rise = 4.0 * (high - self.at[1]) / (seconds * seconds)
        piece = line.Piece(name, seconds, (0.0,) * 3, (0.0,) * 3, (sign, sign), (LEAST_S, LEAST_S), nose=(nosed / (NOSED * seconds), NOSED))

        def missed(first, second):
            """How far from there, and how fast, it ends on those two, m and m/s."""
            end = self.flown.copied(None).fly(_put(piece, (0.0, first, 0.0, 0.0, second, 0.0)))
            return [end.at[1] - high, end.vel[1]]
        asked = [rise, -rise]
        for _ in range(ROUNDS):
            miss = missed(*asked)
            columns = [[p - q for p, q in zip(missed(asked[0] + one, asked[1] + other), miss)] for one, other in ((1.0, 0.0), (0.0, 1.0))]
            asked = [v + float(d) for v, d in zip(asked, blas.solve([list(row) for row in zip(*columns)], [-m for m in miss]))]
        self.put(_put(piece, (0.0, asked[0], 0.0, 0.0, asked[1], 0.0)), max(map(abs, missed(*asked))))

    def loop(self, name, centre, axis, angle, fast, sign=1.0, carried=False):
        """Round `centre` about the unit `axis` by `angle` rad from where it is, at `fast` m/s: to the circle's own place and speed there; `carried`, its nose goes round
        with the circle, and looks along it, or to its middle, as it did when it came to it."""
        off = _less(self.at, centre)
        along = _scaled(axis, dot(off, axis))
        out = _less(off, along)
        radius, end = _size(out), line.about(axis, angle, out)
        seconds = round(abs(angle) * radius / (0.5 * (fast + max(_size(self.flown.vel), 1.0))) / line.TICK_S) * line.TICK_S
        pull = _scaled(out, -fast * fast / (radius * radius))
        over = turned_s(self.flown.frame, self.flown.was[1], line.held(pull, sign))
        round_ = dot(axis, line.held(pull, sign)) * angle / seconds if carried else 0.0
        piece = line.Piece(name, seconds, pull, pull, (sign, sign), (over, RAMPS[1]), 0.5, _scaled(axis, angle / seconds), (round_, 1.0))
        vel = _scaled(line.cross(axis, end), math.copysign(fast / radius, angle))
        want = (*(c + e + a for c, e, a in zip(centre, end, along)), *vel)
        self.put(*self._rounded(piece, want))

    def _rounded(self, piece, want):
        """A piece turned as it goes, on the accelerations that bring it to `want`: a slope told a number at a time on a coarse tick, then Broyden's on the line's own."""
        x, half = [*piece.first, *piece.second], 0.5
        slope = None
        for _ in range(7):
            miss = self._missed(_put(piece, x), want, COARSE_S)
            if max(map(abs, miss)) < NEAR_ROUND and slope is not None:
                break
            columns = [[(p - q) / half for p, q in zip(self._missed(_put(piece, [v + half * float(n == k) for n, v in enumerate(x)]), want, COARSE_S), miss)] for k in range(6)]
            slope = [[columns[k][row] for k in range(6)] for row in range(6)]
            x = [p + q for p, q in zip(x, _stepped(slope, miss))]
        return self._reached(_put(piece, x), want)

    def _over(self, x, z, side=False):
        """(how far round the frame's own `x` and `z` its axis is from upright, or, `side`, from the nearer side it rocks about, rad; that way, a unit)."""
        right, up, ahead = self.flown.frame
        axis = line.unit(tuple(x * p + z * q for p, q in zip(right, ahead)))
        over = line.unit(_less((0.0, 1.0, 0.0), _scaled(axis, axis[1])))
        if side:
            flat = line.cross(axis, over)
            over = _scaled(flat, math.copysign(1.0, dot(flat, up)))
        return libm.arctan2(dot(line.cross(up, over), axis), dot(up, over)), over

    def _balanced(self, piece, way):
        """A spun or a rocked `piece` with the thrust that leaves its climb none; a rocked one's first and last lean held as long as leaves it as high as it was and its speed along `way`, the
        side it rocks about."""
        turn, over = piece.spun[:4], piece.spun[5]
        rocked = bool(turn[3])

        def held(gain, first=0.0, last=0.0):
            """The piece on that thrust, those leans held so long."""
            return piece._replace(spun=(*turn, gain, over, first, last))

        def missed(*asked):
            """How far that is from it: the climb left and the speed gained along `way`, m/s, and how much higher it ends, m."""
            there = self.flown.copied(None).fly(held(*asked))
            return [there.vel[1], dot(_less(there.vel, self.flown.vel), way), there.at[1] - self.flown.at[1]] if rocked else [there.vel[1]]
        asked = [GAIN, HOLDS_S, HOLDS_S] if rocked else [GAIN]
        best = math.inf, asked
        for _ in range(BALANCED):
            miss = missed(*asked)
            best = min(best, (math.sqrt(math.fsum(m * m for m in miss)), asked))
            columns = [[(p - q) / step for p, q in zip(missed(*(v + step * float(n == k) for n, v in enumerate(asked))), miss)] for k, step in zip(range(len(asked)), STEPS)]
            ways = blas.solve([list(row) for row in zip(*columns)], [-m for m in miss])
            asked = [v + max(-most, min(most, float(d))) for v, d, most in zip(asked, ways, LEANS)]
        return held(*best[1])

    def spin(self, name, seconds, x, z, turns, nosed=0.0):
        """The craft's axis brought upright and turned `turns` turns on about the frame's own x and z as it flies on - a flip about its x, a roll about its z; half a one leaves it on
        its head, none takes it off that -, begun and ended as fast as SPUN lets it, its nose going `nosed` rad round its axis meanwhile."""
        over, way = self._over(x, z)
        share = PEAK * abs(math.tau * turns + over) / (SPUN[0] if abs(x) > abs(z) else SPUN[1])
        into = 0.5 * (seconds - math.sqrt(seconds * seconds - 4.0 * share))
        self.put(self._balanced(line.Piece(name, seconds, (0.0,) * 3, (0.0,) * 3, (1.0, 1.0), (into, AT_ONCE), AFTER, nose=(nosed / (NOSED * seconds), NOSED),
                                           spun=(x, z, turns, 0, 0.0, over, 0.0, 0.0)), way))

    def rock(self, name, seconds, much, beats, x=0.0, z=1.0):
        """The craft's axis rocked `much` rad to either side of level, `beats` whole beats, its rotors uppermost first and last: it leans into that from a stand, and is let out of it to one."""
        over, way = self._over(x, z, True)
        self.put(self._balanced(line.Piece(name, seconds, (0.0,) * 3, (0.0,) * 3, (1.0, 1.0), (ROCKED_S, AT_ONCE), AFTER, spun=(x, z, -much, beats, 0.0, over, 0.0, 0.0)), way))


def turned_s(frame, a, b):
    """The seconds the axis takes from `a` to `b` in a craft standing as `frame`: as long as its moments need, and as `heliquad_form.TURNED` is not passed."""
    axis = line.cross(a, b)
    size = _size(axis)
    angle = libm.arctan2(size, dot(a, b))
    if size < 1e-9:
        return LEAST_S
    x, z = (dot(axis, frame[k]) / size * angle for k in (0, 2))
    return round(max(LEAST_S, math.sqrt(RAMP_PEAK * libm.hypot(x / TURNING[0], z / TURNING[1])), PEAK * angle / form.TURNED), 3)
