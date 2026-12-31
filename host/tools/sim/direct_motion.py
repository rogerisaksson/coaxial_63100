"""What a line's nodes do: how fast it goes, how its axis and its nose turn, and the slopes of that.

    m = direct_motion.Motion(flown)                  # of a `Flown`
    m.vel, m.air, m.ahead, m.aside                   # how fast it goes, m/s: the world's axes; up its own axis, along its nose, over its wing
    m.sloped(Goes(air=a, ahead=b))                     # the slopes, by the line's unknowns, of what goes with each of those by so much, a node each

A line's unknowns are nine a node (KINDS): its place and its axis, three each, its pull along that, the seconds to the next node, and how far its nose is turned about the axis. An axis that
moves carries the nose along the shortest way, so what the axes from a node to the next sweep turns the one's nose from the other's.

What a node does goes by its own unknowns and by those of WIDE nodes either way round the line: slopes by one kind of them are a band, (2 WIDE + 1, n), the number at (WIDE + k, i) how much
node i's go by node i + k's; by all of them a band a kind. Worked element by element, they are the same bits on every machine.
"""
import functools
from typing import Any, NamedTuple

import numpy as np

#: What a node has: its place, its axis, its pull, its span's seconds, its nose's turn; how many nodes either way what one does goes by.
KINDS, WIDE = 9, 2


class Flown(NamedTuple):

    """A line: its places (n, 3), m, its axis (n, 3), its pull along that, m/s^2, the seconds from each node to the next, the node before each gate, and its nose (n, 3), across the axis."""

    at: np.ndarray
    up: np.ndarray
    lift: np.ndarray
    each: np.ndarray
    near: tuple
    nose: np.ndarray


class Goes(NamedTuple):

    """How much of a thing goes with each of what a node does, a number a node or one for all: its pull, m/s^2; its speed up its axis, along its nose and over its wing, m/s; what its axis' turn
    changes by toward the nose and toward the wing, rad/s^2, and that turn, rad/s; what its nose's turn about the axis changes by, and that turn."""

    lift: Any = 0.0
    air: Any = 0.0
    ahead: Any = 0.0
    aside: Any = 0.0
    nods: Any = 0.0
    banks: Any = 0.0
    nod: Any = 0.0
    bank: Any = 0.0
    yaws: Any = 0.0
    yaw: Any = 0.0

    def plus(self, **more):
        """... and so much more of those."""
        return self._replace(**{name: getattr(self, name) + much for name, much in more.items()})

    def times(self, much):
        """... `much` times all of it."""
        return Goes(*(much * share for share in self))


@functools.lru_cache(maxsize=8)
def onward(n):
    """(n, n): each node's next on the ring."""
    import scipy.sparse as sp
    k = np.arange(n)
    return sp.csr_matrix((np.ones(n), (k, (k + 1) % n)), (n, n))


def band(n, own: Any = 0.0, on: Any = 0.0, back: Any = 0.0):
    """What each of `n` nodes' goes by one kind of its `own` unknowns, by the next node's, `on`, and by that of the one before, `back`."""
    out = np.zeros((2 * WIDE + 1, n))
    out[WIDE], out[WIDE + 1], out[WIDE - 1] = own, on, back
    return out


def beside(slopes, by):
    """The `slopes` of the node `by` on from each, 1 the next and -1 the one before, as that node's own."""
    out, moved = np.zeros_like(slopes), np.roll(slopes, -by, -1)
    here, there = (slice(1, None), slice(None, -1)) if by > 0 else (slice(None, -1), slice(1, None))
    out[..., here, :] = moved[..., there, :]
    return out


def summed(weights, slopes):
    """(1, KINDS n): the slopes of what all the nodes do together, each by its weight, of theirs (KINDS, 2 WIDE + 1, n)."""
    by = weights * slopes
    return np.sum([np.roll(by[:, k], k - WIDE, -1) for k in range(2 * WIDE + 1)], axis=0).reshape(1, -1)


def rowed(slopes, rows):
    """Those `rows` of `slopes` as a sparse matrix (rows, KINDS n): of bands a kind (KINDS, 2 WIDE + 1, n), a node a row, or of rows laid whole."""
    import scipy.sparse as sp
    if slopes.ndim == 2:
        return sp.csr_matrix(slopes[rows])
    kinds, wide, n = slopes.shape
    held, of = slopes[..., rows], np.arange(kinds)[:, None, None] * n + (rows + np.arange(wide)[:, None] - WIDE) % n
    on = held != 0.0
    return sp.csr_matrix((held[on], (np.broadcast_to(np.arange(len(rows)), held.shape)[on], of[on])), (len(rows), kinds * n))


def dot(a, b):
    """The products of two rows of arrows, a row each."""
    return (a * b).sum(1)


def across(nose, up):
    """The unit of `nose` that lies across the axis `up`, a row each."""
    flat = nose - dot(nose, up)[:, None] * up
    return flat / np.sqrt(dot(flat, flat))[:, None]


def carried(nose, up, then):
    """`nose`, across the axis `up`, carried with it to the axis `then` the shortest way, a row each."""
    return nose - (dot(nose, then) / (1.0 + dot(up, then)))[:, None] * (up + then)


def stepped(flown, by):
    """`flown` a step on, `by` (KINDS, n) so much of each unknown: its nose turned about the axis as that was, and carried with it."""
    up, turn = flown.up + by[3:6].T, by[8][:, None]
    up = up / np.sqrt(dot(up, up))[:, None]
    nose = np.cos(turn) * flown.nose + np.sin(turn) * np.cross(flown.up, flown.nose)
    return flown._replace(at=flown.at + by[:3].T, up=up, lift=flown.lift + by[6], each=flown.each + by[7], nose=across(carried(nose, flown.up, up), up))


class Motion:

    """What a line's nodes do, and the slopes of that by the nodes about."""

    def __init__(self, flown):
        at, up, self.n = flown.at, flown.up, len(flown.at)
        self.flown, self.after, self.before = flown, flown.each, np.roll(flown.each, 1)
        self.both = self.after + self.before
        self.out, self.come = np.roll(at, -1, 0) - at, at - np.roll(at, 1, 0)
        self.vel = (self.out + self.come) / self.both[:, None]
        self.acc = 2.0 * (self.out / self.after[:, None] - self.come / self.before[:, None]) / self.both[:, None]
        self.fast = np.sqrt(dot(self.vel, self.vel) + 1e-9)
        self.rate = (np.roll(up, -1, 0) - up) / self.after[:, None]
        self.was = np.roll(self.rate, 1, 0)
        self.change, self.mean = 2.0 * (self.rate - self.was) / self.both[:, None], 0.5 * (self.rate + self.was)
        self.nose = across(flown.nose, up)
        self.wing = np.cross(up, self.nose)
        self.air, self.ahead, self.aside = (dot(self.vel, way) for way in (up, self.nose, self.wing))
        # what the axis' turn changes by along the nose and over the wing, rad/s^2; the turn itself so, rad/s
        (self.nods, self.nod), (self.banks, self.bank) = ([dot(of, way) for of in (self.change, self.mean)] for way in (self.nose, self.wing))
        # the nose's own turn from each node to the next, rad/s, and at the nodes: what it changes by, and it
        then = np.roll(up, -1, 0)
        way = carried(self.nose, up, then)
        there = np.roll(self.nose, -1, 0)
        self.swept = 0.5 * np.cross(then - up, 0.5 * (then + up))
        self.spin = np.arctan2(dot(then, np.cross(way, there)), dot(way, there)) / self.after
        self.yaws, self.yaw = 2.0 * (self.spin - np.roll(self.spin, 1)) / self.both, 0.5 * (self.spin + np.roll(self.spin, 1))

    def blocked(self, places=None, axes=None, pulls=None, spans=None, noses=None):
        """The slopes (KINDS, 2 WIDE + 1, n) by the places and the axes, three bands each, the pulls, the seconds and the noses' turns; none, 0."""
        out = np.zeros((KINDS, 2 * WIDE + 1, self.n))
        for at, block in ((slice(0, 3), places), (slice(3, 6), axes), (6, pulls), (7, spans), (8, noses)):
            out[at] = 0.0 if block is None else block
        return out

    def own(self, much):
        """The slopes of what a node has `much` of one of its own unknowns."""
        return band(self.n, much)

    def spanned(self, now, before):
        """The slopes of what a node has of its own span, `now`, and of the one before it."""
        return band(self.n, now, back=before)

    @functools.cached_property
    def speeds(self):
        """(a speed's slopes by its own axis' places; by the seconds, an axis each)."""
        slope = -self.vel / self.both[:, None]
        return band(self.n, on=1.0 / self.both, back=-1.0 / self.both), [self.spanned(slope[:, k], slope[:, k]) for k in range(3)]

    @functools.cached_property
    def turned(self):
        """(a turn's slopes by its own axis' axes, its change's, its mean's over the node)."""
        first = band(self.n, -1.0 / self.after, on=1.0 / self.after)
        last = beside(first, -1)
        return first, 2.0 / self.both * (first - last), 0.5 * (first + last)

    def _yawed(self, yaws, yaw):
        """The slopes of so much of what the nose's turn changes by and of that turn: (by the axes, by the seconds, by the noses)."""
        change, mean, held = 2.0 * yaws / self.both, 0.5 * yaw, yaws * self.yaws / self.both
        now, was = (change + mean) / self.after, (mean - change) / self.before               # by the turn over its own span, by that over the one before

        def spun(slopes):
            """... by what the `slopes` of a span's turn go by."""
            return now * slopes + was * beside(slopes, -1)
        axes = [-spun(band(self.n, self.swept[:, k], self.swept[:, k])) for k in range(3)]
        return axes, self.spanned(-now * self.spin - held, -was * np.roll(self.spin, 1) - held), spun(band(self.n, -1.0, 1.0))

    def sloped(self, goes):
        """The slopes of what goes with a node's doings by `goes` (`Goes`)."""
        lift, air, ahead, aside, nods, banks, nod, bank, yaws, yaw = (np.broadcast_to(much, self.n) for much in goes)
        up, nose, wing, (by_places, by_spans), (_first, by_change, by_mean) = self.flown.up, self.nose, self.wing, self.speeds, self.turned
        way, held = nods[:, None] * nose + banks[:, None] * wing, nod[:, None] * nose + bank[:, None] * wing
        by_speed = air[:, None] * up + ahead[:, None] * nose + aside[:, None] * wing
        inward, holds = dot(self.change, up), dot(self.mean, up)
        by_axis = air[:, None] * self.vel - self.air[:, None] * (ahead[:, None] * nose + aside[:, None] * wing) - inward[:, None] * way - holds[:, None] * held
        # its nose turned, what lay along it lies so much less so and more over the wing
        by_nose = nods * self.banks - banks * self.nods + nod * self.bank - bank * self.nod + ahead * self.aside - aside * self.ahead
        yaw_axes, yaw_spans, yaw_noses = self._yawed(yaws, yaw)
        axes = [way[:, k] * by_change + held[:, k] * by_mean + self.own(by_axis[:, k]) + yaw_axes[k] for k in range(3)]
        changes = dot(self.change, way)
        now = (2.0 / self.both * dot(self.rate, way) + 0.5 * dot(self.rate, held)) / self.after
        before = (2.0 / self.both * dot(self.was, way) - 0.5 * dot(self.was, held)) / self.before
        spans = self.spanned(-now - changes / self.both, before - changes / self.both) + sum(by_speed[:, k] * by_spans[k] for k in range(3)) + yaw_spans
        return self.blocked([by_speed[:, k] * by_places for k in range(3)], axes, self.own(lift), spans, self.own(by_nose) + yaw_noses)
