"""A least-time line sought directly: places, axis, pull, nose and each span's seconds, by programmes.

    line = Line(craft, course, held, counted)        # what the craft gives, what it flies among, the nodes that stay, those whose bounds count
    flown = line.sought_on(begun(at, each, near, craft), 90.0)      # shorter and shorter for so many seconds, every bound kept
    line.broken_by(flown)                               # {a bound: how far past it the line is, weighed and summed}

`leasttime` takes a line's bounds to none for the seconds it has, and shrinks those till they no longer go: it stands where the bounds' squares fall no more, and stood on a lap that asked
2.9 g where the drives gave 5. Here the seconds are unknowns with all else. A node has its place, its axis, its pull along that, its nose about it and the seconds to the next; the line is the cubic through
its places at those times, the one that is flown (`planned.splined`), so what its speed changes by at the nodes is the pull less the weight and the drag, by a spline's own relation. Near
the line each bound is as good as straight (`direct_bounds`): a step is a linear programme, its cost the seconds and, at PRICE, what is broken; it is let longer where it gives what the
programme said, shorter where not. A programme's answer lies on its bounds, and so does the lap: on all the drives have for nine tenths of it.
"""
import time
from typing import NamedTuple

import numpy as np

from tools.sim import direct_bounds as db, direct_nose
from tools.sim.direct_motion import KINDS, Flown, dot, onward, stepped

#: What a second is worth of what is broken, weighed; how far the pull may miss the spline's relation unpunished as a search begins and as it ends, m/s^2, halved between.
PRICE, EASE, EXACT = 5.0, 1.0, 0.05
#: A step of size 1: how far a place goes, m, an axis, its pull, m/s^2, a span's seconds, of their mean, and a nose, rad. The size a search begins at and each EASE again, the most and the least.
FAR_M, LEANS, PULLS, STRETCHED, TURNED = 1.2, 0.5, 60.0, 0.6, 1.0
BEGUN, AGAIN, MOST, LEAST = 0.1, 0.05, 0.5, 3e-3
#: A step is taken where it gives TAKEN of what the programme said, let longer by LONGER where it gives GOOD of it, and cut to SHORTER where it is not taken; the search is at its end where a
#: programme says less than LITTLE.
TAKEN, GOOD, LONGER, SHORTER, LITTLE = 0.05, 0.4, 1.5, 0.4, 2e-3
#: Two spans beside one another differ by no more than this of their mean, and none is under or over so much of it; how long a programme may take, s.
EVEN, SPAN, WAITED_S = 0.12, (0.35, 3.0), 60.0


class Line:

    """A round line's nodes or a way's: the nodes `held` as they are, the bounds at those `counted` alone - all, unless told; a way's ring is closed where neither counts."""

    def __init__(self, craft, course, held=None, counted=None):
        self.craft, self.course, self.held, self.counted = craft, course, held, counted

    def _counting(self, flown):
        n = len(flown.at)
        return np.zeros(n, bool) if self.held is None else self.held, np.ones(n, bool) if self.counted is None else self.counted

    def _bounds(self, flown, ease):
        """[`direct_bounds.Bound`] of the line, those of the nodes that count."""
        _held, on = self._counting(flown)
        return [bound.at_nodes(on[bound.nodes]) for bound in db.bounds(self.craft, self.course, flown, ease)]

    def broken_by(self, flown, ease=EXACT):
        """{a bound's name: how far past it the line is, weighed and summed over its nodes}."""
        out = {}
        for bound in self._bounds(flown, ease):
            out[bound.name] = out.get(bound.name, 0.0) + bound.weight * float(np.maximum(0.0, bound.past).sum())
        return out

    def _cost(self, flown, ease):
        return float(flown.each.sum()) + PRICE * sum(self.broken_by(flown, ease).values())

    def _programmed(self, flown, ease, size):
        """(the line a programme's step on, what it said the cost would fall to), None where the programme has no answer."""
        import scipy.sparse as sp
        from scipy.optimize import linprog
        n, mean = len(flown.at), float(flown.each.mean())
        held, on = self._counting(flown)
        rows = [bound.near(size) for bound in self._bounds(flown, ease)]
        rows = [(bound, bound.slopes()) for bound in rows if len(bound.nodes)]
        a, right, price = sp.vstack([slopes for _bound, slopes in rows]), np.concatenate([-b.past for b, _s in rows]), np.concatenate([np.full(len(b.nodes), PRICE * b.weight) for b, _s in rows])
        many = len(right)
        beside, gap = onward(n) - sp.identity(n), np.roll(flown.each, -1) - flown.each
        even = sp.hstack([sp.csr_matrix((n, 7 * n)), beside, sp.csr_matrix((n, n + many))]).tocsr()[on & np.roll(on, -1)]
        gap = gap[on & np.roll(on, -1)]
        straight = sp.hstack([sp.csr_matrix((n, 3 * n)), *(sp.diags(flown.up[:, k]) for k in range(3)), sp.csr_matrix((n, 3 * n + many))])
        free, turn = np.repeat(~held[None], KINDS, 0).ravel().astype(float), np.full(n, TURNED * size)
        reach = np.repeat((FAR_M * size, LEANS * size, PULLS * size), (3 * n, 3 * n, n))
        low = np.concatenate([-reach, np.maximum(-STRETCHED * size * mean, SPAN[0] * mean - flown.each), -turn]) * free
        high = np.concatenate([reach, np.clip(SPAN[1] * mean - flown.each, 0.0, STRETCHED * size * mean), turn]) * free
        got = linprog(np.concatenate([np.zeros(7 * n), np.ones(n), np.zeros(n), price]), A_ub=sp.vstack([sp.hstack([a, -sp.identity(many)]), even, -even]).tocsr(),
                      b_ub=np.concatenate([right, np.maximum(EVEN * mean - gap, 0.0), np.maximum(EVEN * mean + gap, 0.0)]), A_eq=straight.tocsr(), b_eq=np.zeros(n), method='highs-ipm',
                      bounds=np.vstack([np.stack([np.minimum(low, 0.0), np.maximum(high, 0.0)], 1), np.tile([0.0, np.inf], (many, 1))]), options={'time_limit': WAITED_S})
        if got.x is None:
            return None
        there = stepped(flown, got.x[:KINDS * n].reshape(KINDS, n))
        return there._replace(near=db.crossed(self.course, there)), float(got.fun) + float(flown.each.sum())

    def sought_on(self, flown, seconds, told=None):
        """`flown` made shorter for `seconds` of this machine's, or till no step gives more, its bounds kept to EXACT; `told` each step (its size, what it said, what it gave, the line)."""
        began, ease, size, cost = time.monotonic(), EASE, BEGUN, self._cost(flown, EASE)
        while time.monotonic() - began < seconds and ease >= EXACT:
            step = self._programmed(flown, ease, size)
            there, falls = step or (flown, cost)
            said, gave = cost - falls, cost - self._cost(there, ease)
            taken = gave > TAKEN * said > 0.0
            if told is not None:
                told(size, said, gave, flown)
            flown, cost = (there, cost - gave) if taken else (flown, cost)
            size = min(MOST, size * (LONGER if gave > GOOD * said else 1.0)) if taken else SHORTER * size
            done = size < LEAST or (step is not None and said < LITTLE)
            ease, size = (0.5 * ease, AGAIN) if done else (ease, size)
            cost = self._cost(flown, ease) if done else cost
        return flown


class Kept(NamedTuple):

    """A line as it is kept (`line_rows`): its places, m, a node, and the seconds from each to the next."""

    at: np.ndarray
    each: np.ndarray


def begun(kept, near, craft):
    """The `Flown` of a round line's `Kept`, its gates crossed near the nodes `near`: its axis and its pull as the cubic through its places has them."""
    from scipy.interpolate import CubicSpline
    t = np.concatenate([[0.0], np.cumsum(kept.each)])
    line = CubicSpline(t, np.vstack([kept.at, kept.at[:1]]), bc_type='periodic')
    return pulled(kept, line(t[:-1], 1), line(t[:-1], 2), near, craft)


def pulled(kept, vel, acc, near, craft, stands=None):
    """... of places gone through at the speeds `vel`, m/s, that change by `acc`, m/s^2; a way's, that `stands` at that node. The nose as `direct_nose` lays it."""
    pull = acc + craft.gravity * db.UP + craft.drag * np.sqrt(dot(vel, vel))[:, None] * vel
    size = np.sqrt(dot(pull, pull))
    up = pull / size[:, None]
    return Flown(kept.at, up, size, kept.each, tuple(near), direct_nose.laid(up, vel, kept.each, stands))
