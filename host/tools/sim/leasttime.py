"""The least-time line a craft's pull flies: its windows crossed, its figures turned, nothing struck.

    line = Line(limits, [Piece(60, 2.0), Piece(20, 0.4, FLIP), Piece(60, 2.0)], ends=(pad, stand), windows=[...])
    points = line.least_seconds(points)                 # its pieces' seconds shrunk till a bound no longer holds
    points = line.shaken(points, rng)                  # shaken and shrunk again: the shorter of the two
    line, points = line.renoded(points, [91, 18, 91])   # on so many spans a piece: as long as one another all along
    line.broken_bounds(points)                         # {a bound's name: how far the line breaks it at the worst}

A line is its points by time. What its rotors must give a kg at a point - the points' second difference, gravity and
the air's drag - is its pull: of a size the craft has (`Limits`), its way the rotors' axis, turned no faster and
its turn no sooner changed than the frame follows. A figure (`Figure`) tells that pull whole: the axis turned
over, on the thrust the turn's torque takes. A bound broken is a residual; Levenberg and Marquardt's steps
take them to none for the seconds the pieces have, and each piece's seconds are shrunk till they no longer go. That
is a least about the guess, not the least there is: shaken, the line finds a shorter one beside it.
"""
import math
import os
import sys
from typing import Any

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine import blas, sown
from machine.aircraft import planned
from tools.sim import leasttime_bounds as bd
from tools.sim.leasttime_bounds import EYE, UP, along

#: How far a bound reaches, nodes: that of the turn's change, two either side of its own.
REACH = 4
#: A line holds with its broken bounds, squared and summed, under HOLDS and HOLDS_NODE a node of it - its calm leans on
#: them a little all along, a pull 0.2 m/s^2 past its most; a step no longer than STRIDE_M; the pieces' seconds shrunk
#: by SHRINK first, and no longer once a shrink is under LEAST_SHRINK.
HOLDS, HOLDS_NODE, STRIDE_M, SHRINK, LEAST_SHRINK = 3.6e-3, 8.3e-6, 0.8, 0.06, 0.003
#: A try's steps at the most; those that gain less than LITTLE of what is left are the last; what is broken is looked at
#: every LOOK steps, and a try whose fall would leave it HOPE times over what holds is given up, for a line of so many
#: pieces that every try to its end is an hour: a lap, one piece, stopped at 9.96 s by it where 8.7 holds.
STEPS, LITTLE, LOOK, HOPE = 120, 1e-5, 8, 5.0
#: Marquardt's damping as a try begins, what a step that gains and one that does not make it, where a try gives up on it.
DAMP, EASIER, STIFFER, STIFFEST = 1e-3, 0.3, 10.0, 1e7
#: Where a line does not hold, the free pieces that break its bounds this share as much as the worst of them are given
#: GROWN times their seconds, so often at the most: all given as much, 21 pieces broke in new places each time and none
#: held. A shrink that does not hold is tried again as FINER of it.
GROWN_AT, GROWN, GROWTHS, FINER = 0.3, 1.02, 60, 0.4
#: The nodes past both its ends a round line's splines are laid with (`renoded`).
PAST = 8
#: A shake (`shaken`): the free pieces it takes together at the most, the waves of it, how many times each goes round over
#: them, their height, m, and what of their seconds they are given to settle in.
TOGETHER, WAVES, WAVES_LONG, SHAKEN_M, GROWN_AGAIN = 3, 6, (3, 25), 0.3, 1.05
#: A 3 x 3 block's places in a band, by the rows' nodes, their axes, the columns' nodes, theirs.
_BLOCK = (3 * np.arange(3)[:, None, None] + np.arange(3))[None, None]


class Line:

    """A line of `pieces` - round, or between two `ends` (`State`) -, among `windows`, over `low` m, clear of `solids`
    ([(x, z, radius, high)], [(x, z, half x, half z, high)]) and of the floor with its frame's lowest tip: `tip` (the
    middle's height at rest, the disc's over it, the middle to a tip, the room left), m, a node each its own or all one."""

    def __init__(self, limits, pieces, windows=(), ends: Any = None, low: Any = 0.0, solids=((), ()), tip: Any = (0.0, 0.0, 0.0, 0.0)):
        self.limits, self.pieces, self.windows, self.ends = limits, list(pieces), list(windows), ends
        self.spans = sum(p.spans for p in pieces)
        self.round = ends is None
        self.n = self.spans + (not self.round)
        self.low, self.solids, self.tip = np.broadcast_to(low, self.n), solids, np.broadcast_to(np.array(tip, float), (self.n, 4)).T
        self.first = np.cumsum([0] + [p.spans for p in pieces])
        self.inside = np.zeros(self.n, bool)
        for p, a, b in zip(pieces, self.first, self.first[1:]):
            if p.figure is not None:
                self.inside[a:b + 1] = True
        self.free, self.kept = np.ones(self.n, bool), HOLDS + HOLDS_NODE * self.n
        self.stands = []
        if not self.round:
            for end, k, sign in zip(ends, (0, self.n - 1), (1, -1)):
                self.free[k + sign * np.arange(len(end.nodes(0.0)))] = False
            self.stands = [q for q, end in zip((0, self.n - 1), ends) if end.still]
        self._blocks = self._cut_band()

    def line_seconds(self):
        """The line's, s."""
        return sum(p.seconds for p in self.pieces)

    def node_seconds(self):
        """The seconds of each of its nodes from its first."""
        return np.concatenate([[0.0], np.cumsum(self._span_seconds())])[:self.n]

    def _span_seconds(self):
        return np.concatenate([np.full(p.spans, p.seconds / p.spans) for p in self.pieces])

    def renoded(self, points, spans):
        """(this line with `spans` a piece, `points` read at its nodes)."""
        pieces = [p._replace(spans=k) for p, k in zip(self.pieces, spans)]
        was = np.append(self.node_seconds(), self.line_seconds()) if self.round else self.node_seconds()
        path = np.vstack([points, points[:1]]) if self.round else points
        new = Line(self.limits, pieces, self.windows, self.ends, solids=self.solids)
        at = new.node_seconds()
        near = np.clip(np.searchsorted(was, at, side='right') - 1, 0, len(was) - 2)
        new.low, new.tip = np.interp(at, was[:self.n], self.low), self.tip[:, np.minimum(near, self.n - 1)]
        new.windows = [w._replace(near=int(np.searchsorted(at, was[w.near], side='right')) - 1) for w in self.windows]
        if not self.round:
            read = planned.splined(list(was), path.tolist())
            return new, np.array([read(int(k), float(q))[0] for k, q in zip(near, at)])
        wrap, span = min(PAST, self.n - 1), was[-1]               # a round line's splines go on past both its ends
        t = np.concatenate([was[-1 - wrap:-1] - span, was, was[1:wrap + 1] + span])
        read = planned.splined(list(t), np.vstack([path[-1 - wrap:-1], path, path[1:wrap + 1]]).tolist())
        return new, np.array([read(int(k) + wrap, float(q))[0] for k, q in zip(near, at)])

    def pin_ends(self, points):
        """`points` with the ends where their states put them."""
        points = np.array(points, float)
        if not self.round:
            h = self._span_seconds()
            for end, k, sign, dt in zip(self.ends, (0, self.n - 1), (1, -1), (h[0], h[-1])):
                told = end.nodes(sign * dt)
                points[k + sign * np.arange(len(told))] = told
        return points

    def node_motion(self, points):
        """{'v', 'a': each node's speed and what it changes by, 'f': the pull it takes, 'size', 'way': that pull's, 'cv',
        'ca': the points before, at and after a node in its v and a, 'before', 'after': its spans' seconds}."""
        h, lim = self._span_seconds(), self.limits
        if self.round:
            points3, before, after = np.vstack([points[-1:], points, points[:1]]), np.roll(h, 1), h
        else:
            points3 = np.vstack([self.ends[0].past(-h[0]), points, self.ends[1].past(h[-1])])
            before, after = np.concatenate([h[:1], h]), np.concatenate([h, h[-1:]])
        both = before + after
        cv = np.stack([-after / (before * both), (after - before) / (before * after), before / (after * both)], 1)
        ca = np.stack([2.0 / (before * both), -2.0 / (before * after), 2.0 / (after * both)], 1)
        three = np.stack([points3[:-2], points3[1:-1], points3[2:]], 1)
        v, a = (cv[:, :, None] * three).sum(1), (ca[:, :, None] * three).sum(1)
        speed = np.sqrt(along(v, v) + 1e-9)
        f = a + lim.gravity * UP + lim.drag * speed[:, None] * v
        size = np.sqrt(along(f, f) + 1e-6)
        way = f / size[:, None]
        slope = lim.drag * (speed[:, None, None] * EYE + v[:, :, None] * v[:, None, :] / speed[:, None, None])
        return {'v': v, 'a': a, 'f': f, 'size': size, 'way': way, 'cv': cv, 'ca': ca, 'before': before, 'after': after,
                'of': ca[:, :, None, None] * EYE + cv[:, :, None, None] * slope[:, None],
                'turned': (EYE - way[:, :, None] * way[:, None, :]) / size[:, None, None]}

    def bound_rows(self, points):
        """([(residuals (m,), their nodes (m, k), their slopes by those nodes (m, k, 3), the bound's name, its weight)] of
        `points`, a kind of bound a row; the calm's, no bound; the windows near where `points` cross them)."""
        m, (crossed, windows) = self.node_motion(points), bd.crossings(self, points)
        out = [*bd.pulls(self, m), *bd.turnings(self, m), *bd.figured(self, m), *crossed, *bd.clearances(self, points, m)]
        return [row for row in out if len(row[0])], list(bd.calmed(self, m)), windows

    def _banded(self, rows):
        """The normal equations' band of `rows`: a node's 3 x 3 blocks with those REACH either side of it, a last place none."""
        n, wide, at, blocks = self.n, 2 * REACH + 1, [], []
        for _miss, nodes, slopes, *_said in rows:
            on = (nodes >= 0) & (nodes < n) | self.round
            nodes, slopes = np.where(on, nodes, 0) % n, slopes * on[:, :, None]
            off = (nodes[:, None, :] - nodes[:, :, None] + REACH) % n
            first = 9 * (wide * nodes[:, :, None] + np.where(on[:, :, None] & on[:, None, :], off, REACH))
            at.append((first[:, :, None, :, None] + _BLOCK).ravel())
            blocks.append((slopes[:, :, :, None, None] * slopes[:, None, None, :, :]).ravel())
        return np.bincount(np.concatenate(at), np.concatenate(blocks), 9 * wide * n + 1)

    def _equations(self, points, calm_band):
        """(the square of every row, the bounds' alone, their normal equations' band - the calm's `calm_band`, the same
        wherever the points are -, their right side, the windows there) at `points`."""
        bounds, calm, windows = self.bound_rows(points)
        cost, hard, right = 0.0, 0.0, np.zeros(3 * self.n)
        for j, (miss, nodes, slopes, *_said) in enumerate(bounds + calm):
            square = blas.dot(miss, miss)
            cost += square
            hard += square * (j < len(bounds))
            on = (nodes >= 0) & (nodes < self.n) | self.round
            at = 3 * (np.where(on, nodes, 0) % self.n)[:, :, None] + np.arange(3)
            right += np.bincount(at.ravel(), (slopes * (on * miss[:, None])[:, :, None]).ravel(), 3 * self.n)
        return cost, hard, (calm_band + self._banded(bounds) if bounds else calm_band), right, windows

    def _cut_band(self):
        """(the nodes' cuts, each at least REACH long; where in the band each cut's block lies with itself, with the next
        and, of a round line, with the last): `_newton`'s, once a line."""
        n, wide = self.n, 2 * REACH + 1

        def where(rows, cols):
            """Where in the band the nodes `rows` lie by `cols`, their 3 x 3 blocks side by side; past it, its last: none."""
            off = cols[None, :] - rows[:, None] + REACH
            off = off % n if self.round else off
            inside = (off >= 0) & (off < wide) & self.free[rows][:, None] & self.free[cols][None, :]
            first = np.where(inside, 9 * (wide * rows[:, None] + off), 9 * wide * n)[:, None, :, None]
            each = np.where(inside, 1, 0)[:, None, :, None] * (3 * np.arange(3)[None, :, None, None] + np.arange(3))
            return (first + each).reshape(3 * len(rows), 3 * len(cols))
        edges = np.linspace(0, n, max(3, n // 8) + 1).astype(int)
        cuts = [np.arange(a, b) for a, b in zip(edges, edges[1:])]
        last = cuts.pop() if self.round else np.arange(0)
        return cuts, last, [where(c, c) for c in cuts], [where(c, d) for c, d in zip(cuts, cuts[1:])], [
            where(c, last) for c in cuts], where(last, last)

    def _newton(self, band, right, damp):
        """The free nodes' step from their normal equations' `band`, `damp` on their diagonal: cut in blocks and taken out one
        after another, a round line's last block the border the others leave."""
        cuts, last, own, next_, border, end = self._blocks
        held = np.repeat(~self.free, 3)
        right = np.where(held, 0.0, right)
        solved, rest = [], []
        for k, cut in enumerate(cuts):                            # forward: each block less what the one before leaves
            at = slice(3 * cut[0], 3 * cut[-1] + 3)
            diag, side = band[own[k]], np.hstack([right[at, None], band[border[k]]])
            diag[np.diag_indices_from(diag)] += damp + held[at]
            if k:
                back = band[next_[k - 1]].T
                diag, side = diag - blas.mm(back, rest[-1]), side - blas.mm(back, solved[-1])
            over = band[next_[k]] if k + 1 < len(cuts) else np.zeros((len(diag), 0))
            got = blas.solve(diag, np.hstack([side, over]))
            solved.append(got[:, :side.shape[1]])
            rest.append(got[:, side.shape[1]:])
        for k in range(len(cuts) - 2, -1, -1):
            solved[k] -= blas.mm(rest[k], solved[k + 1])
        out = np.vstack(solved)
        if self.round:
            by, at, corner = np.vstack([band[b] for b in border]).T, slice(3 * last[0], 3 * last[-1] + 3), band[end]
            corner[np.diag_indices_from(corner)] += damp
            tail = blas.solve(corner - blas.mm(by, out[:, 1:]), right[at, None] - blas.mm(by, out[:, :1]))
            out = np.vstack([out[:, :1] - blas.mm(out[:, 1:], tail), tail])
        return -out[:, 0]

    def broken_bounds(self, points):
        """{a bound's name: how far the line through `points` breaks it at the worst, in the bound's own unit}."""
        out = {}
        for miss, _nodes, _slopes, name, weight in self.bound_rows(self.pin_ends(points))[0]:
            out[name] = max(out.get(name, 0.0), float(np.abs(miss).max()) / weight)
        return out

    def bounds_hold(self, points):
        """Whether the line's bounds hold through `points`: what is broken, weighed, squared and summed, under what is kept of them."""
        return sum(blas.dot(row[0], row[0]) for row in self.bound_rows(self.pin_ends(points))[0]) < self.kept

    def settle_nodes(self, points, steps, hope=math.inf):
        """(`points` moved till the line's bounds hold, its steps gain nothing or, by `hope`, would not take them there in
        `steps`; what is broken yet)."""
        points, damp, until = self.pin_ends(points), DAMP, 0.5 * self.kept
        calm = self._banded(self.bound_rows(points)[1])
        cost, hard, band, right, self.windows = self._equations(points, calm)
        was = hard
        for k in range(steps):
            looks = k and k % LOOK == 0                # what is broken falls by a share a look: at that rate, too late
            if looks and hard * (hard / was) ** ((steps - k) / LOOK) > hope * until:
                break
            was = hard if looks else was
            if hard < until or damp > STIFFEST:
                break
            step = self._newton(band, right, damp)
            step *= min(1.0, STRIDE_M / max(float(np.abs(step).max()), 1e-9))
            there = points + step.reshape(-1, 3)
            got = self._equations(there, calm)
            if got[0] >= cost:
                damp *= STIFFER
                continue
            small, points, damp = cost - got[0] < LITTLE * cost, there, max(EASIER * damp, 1e-9)
            cost, hard, band, right, self.windows = got
            if small:
                break
        return points, hard

    def _short(self, points):
        """The free pieces short of seconds: those that break the line's bounds, a figure's the free ones beside it."""
        broken = np.zeros(len(self.pieces))
        for miss, nodes, *_said in self.bound_rows(self.pin_ends(points))[0]:
            piece = np.searchsorted(self.first, np.clip(nodes[:, nodes.shape[1] // 2], 0, self.spans - 1), side='right') - 1
            broken += np.bincount(piece, miss * miss, len(broken))
        out = set()
        for k in np.nonzero(broken >= GROWN_AT * broken.max())[0]:
            out |= {int(j) for j in ((k,) if self.pieces[k].free else (k - 1, k + 1))}
        return {k for k in out if 0 <= k < len(self.pieces) and self.pieces[k].free}

    def _retimed(self, points, which, by):
        """`points` with the pieces `which` given `by` times their seconds, each read along its own way so that the speed at its
        ends stays: on the same places it jumped against the figure beside it, and the line settled into one twice as long
        there. A round line has no ends."""
        out = np.array(points)
        for k in which:
            a, b, piece = self.first[k], self.first[k + 1], self.pieces[k]
            self.pieces[k] = piece._replace(seconds=by * piece.seconds)
            u = np.arange(1, int(b - a)) / int(b - a)
            if self.round or not len(u):
                continue
            x = a + (b - a) * (u + (by - 1.0) * u * (1.0 - u) * (1.0 - 2.0 * u))
            j = np.clip(x.astype(int), 0, self.n - 2)
            f, (before, here, there, past) = (x - j)[:, None], (points[np.clip(j + d, 0, self.n - 1)] for d in (-1, 0, 1, 2))
            to, on, off = there - here, 0.5 * (there - before), 0.5 * (past - here)      # a cubic by the slopes at its ends
            out[a + 1:b] = here + f * (on + f * (3.0 * to - 2.0 * on - off + f * (on + off - 2.0 * to)))
        return out

    def _begin(self, points):
        """`points` settled, the pieces that do not hold (`_short`) given longer till they do, or None where they never do."""
        points, hard = self.settle_nodes(points, 2 * STEPS)
        for _ in range(GROWTHS):
            if hard < self.kept:
                break
            points, hard = self.settle_nodes(self._retimed(points, self._short(points), GROWN), STEPS)
        return self.pin_ends(points) if hard < self.kept else None

    def _shrink(self, points, which, by, hope):
        """(`points` with the pieces `which` shrunk by `by` where the line holds so, as they were where not; whether; what was
        broken)."""
        kept, windows = list(self.pieces), list(self.windows)
        there, hard = self.settle_nodes(self._retimed(points, which, 1.0 - by), STEPS, hope)
        if hard < self.kept:
            return self.pin_ends(there), True, hard
        self.pieces, self.windows = kept, windows
        return points, False, hard

    def _shrunk(self, points, groups, told, hope):
        """`points` with the pieces of each of `groups` shrunk in turn till the line no longer holds; `told` each try."""
        shrink = [SHRINK] * len(groups)
        while max(shrink, default=0.0) > LEAST_SHRINK:
            for g, by in enumerate(shrink):
                if not by > LEAST_SHRINK:
                    continue
                points, held, hard = self._shrink(points, groups[g], by, hope)
                shrink[g] = by if held else FINER * by
                if told is not None:
                    told(groups[g], by, hard, self.line_seconds())
        return points

    def least_seconds(self, points, told=None, hope=math.inf):
        """`points` settled, its pieces' seconds shrunk - all alike, then each its own in turn -, each till the line no longer
        holds: a short one that does, or None where none did; `told` each try, given up by `hope` (HOPE)."""
        points, own = self._begin(points), [k for k, p in enumerate(self.pieces) if p.free]
        if points is None:
            return None
        points = self._shrunk(points, [own], told, hope)
        return self._shrunk(points, [[k] for k in own] if len(own) > 1 else [], told, hope)

    def shaken(self, points, rng, hope=math.inf):
        """`points`, a line that holds, shaken by `rng` over up to TOGETHER free pieces beside one another - WAVES smooth waves,
        SHAKEN_M high -, those given GROWN_AGAIN times their seconds and shrunk again: the shorter line of the two. What
        least_seconds finds is the least about its guess alone: a lap came out at 8.93 s to 9.54 by the seconds it was
        begun at, shaken ten times at 8.48 to 8.80."""
        own = [k for k, p in enumerate(self.pieces) if p.free]
        first = int(rng.integers(len(own)))
        which = own[first:first + int(rng.integers(1, TOGETHER + 1))]
        a, b = self.first[which[0]], self.first[which[-1] + 1]
        u = np.clip((np.arange(self.n) - a) / (b - a), 0.0, 1.0)[:, None]
        waves = sum(np.cos(math.tau * k * u + sown.uniform(rng, 0.0, math.tau)) * rng.normal(size=3)
                    for k in rng.integers(*WAVES_LONG, WAVES))
        shake = SHAKEN_M / math.sqrt(WAVES) * (1.0 if self.round else np.sin(math.pi * u)) * waves
        kept, windows, was = list(self.pieces), list(self.windows), self.line_seconds()
        there, hard = self.settle_nodes(self._retimed(points, which, GROWN_AGAIN) + shake, STEPS, hope)
        short = hard < self.kept
        if short:
            there = self._shrunk(self.pin_ends(there), [[k] for k in which], None, hope)
        if short and self.line_seconds() < was:
            return there
        self.pieces, self.windows = kept, windows
        return points
