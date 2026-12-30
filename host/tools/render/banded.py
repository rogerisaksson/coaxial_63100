"""Leads laid by what they need: no tighter bent than a lead may be, out of every part and each other.

    room = banded.Room({a part's name: its solid}, low, high)     # how far off them each place in that box is, mm, and off which
    lines = banded.laid(room, {a lead's name: Band(line, r)})     # each lead's line as it lies of itself, a place each STEP
    for row in banded.told(room, bands): ...                      # a lead's length, its least room and to what, its tightest bend, the lead nearest it

A lead is a chain of places, its ends held. What it needs is reckoned as springs': it is stiff, it draws together, it is pushed by a part nearer than AIR and
by a lead nearer than BETWEEN, all leads at once; the least of it is found by the quasi-Newton method of little memory (Liu and Nocedal 1989). Which way
round a part it goes is its first line's to say: a band is moved, never lifted over.

Every size here that comes of a division is held to a most and refused past it, before any memory is asked (`counted`): a place that is no number, a step of
nought or a line told in m for mm would else ask all the machine has.
"""
import math
from typing import Any, NamedTuple

import numpy as np

from machine.errors import MachineError
from tools.render import cad_shapes as hs

#: The grid the room is told on, how far apart a lead's places are, mm; the grid's corner's offs, that no face of a part lies in its lines.
GRID, STEP, OFFS = 0.8, 2.5, (0.0137, 0.0291, 0.0413)
#: The most voxels a room may have, some 90 bytes each; the most places a lead's line and all of them together - whose pairs are held -; the most columns a body's
#: faces are looked for in at once; a length two places are never nearer than as they are divided by, mm.
MOST_VOXELS, MOST_PLACES, MOST_IN_ALL, AT_ONCE, LEAST = 30_000_000, 4000, 5000, 2_000_000, 1e-9
#: How far a lead is to lie off a part, and off another lead, mm; its tightest bend, of its radius.
AIR, BETWEEN, BEND = 0.5, 0.4, 4.0
#: At its ends a lead goes into what it joins: over so much of it, mm, it is not pushed; how much of it stays as it is told there - its way out.
INTO, HELD = 5.0, 2.6
#: The springs: a bend's, a length's, that of places unevenly far apart; a part's push, another lead's, a bend's that is tighter than BEND.
STIFF, DRAWN, EVEN, PUSHED, PARTED, TIGHT = 1.0, 0.02, 0.15, 40.0, 40.0, 60.0
#: The stages it is found in: a bend's spring's share, how much more room than AIR is asked - the push is felt before the part is met; how many steps each at the most.
STAGES, STEPS = ((0.3, 1.0), (1.0, 0.5), (1.0, 0.15)), 400
#: How fine a line is told as its room is measured, places a STEP.
FINE = 6


class Band(NamedTuple):

    """A lead: the places its line goes by, end to end, mm; its radius; how much of it at either end stays as it is told, mm."""

    line: Any
    r: float
    kept: tuple = (HELD, HELD)


def counted(value, most, what):
    """`value` as a whole number: refused where it is more than `most`, less than nought or no number at all."""
    if not 0.0 <= value <= most:
        raise MachineError('refused: %g %s, %d at the most: is it told in mm?' % (value, what, most))
    return int(math.ceil(value))


def evened(line, step=STEP):
    """The places `step` mm apart along the smooth line through those of `line`."""
    from scipy import interpolate
    at = np.asarray(line, float)
    far = _far(at)
    count = max(4, counted(float(far[-1]) / max(step, LEAST), MOST_PLACES, 'places a lead') if np.isfinite(at).all() else counted(math.nan, MOST_PLACES, 'places a lead'))
    apart = np.concatenate([[True], np.diff(far) > LEAST])                 # a place told twice is one
    smooth = interpolate.CubicSpline(far[apart], at[apart], bc_type='natural')(np.linspace(0.0, far[-1], 40 * min(len(at), MOST_PLACES)))
    far = _far(smooth)
    asked = np.linspace(0.0, far[-1], count + 1)
    return np.stack([np.interp(asked, far, smooth[:, k]) for k in range(3)], 1)


def _far(at):
    """How far along it each place of a line is, mm."""
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(at, axis=0), axis=1))])


def _filled(faces, low, n):
    """Which of `n` places of the grid from `low` are in the body of `faces` [(k, 3, 3)]: those a line along x comes to having crossed it an odd number of times."""
    foot = np.clip(np.ceil((faces.min(axis=1)[:, 1:] - low[1:]) / GRID), 0, n[1:]).astype(int)
    wide = np.maximum(np.clip(np.floor((faces.max(axis=1)[:, 1:] - low[1:]) / GRID) + 1, 0, n[1:]).astype(int) - foot, 0)
    many, crossed = wide.prod(axis=1), np.zeros((n[0] + 1, n[1], n[2]), np.uint8)
    parts = np.cumsum(many) // AT_ONCE                                    # so many faces at a time that their columns hold little
    for k in np.unique(parts[many > 0]):
        mine = (parts == k) & (many > 0)
        _crossings(faces[mine], low, n, (foot[mine], wide[mine], many[mine]), crossed)
    return np.cumsum(crossed[:-1], axis=0, dtype=np.uint8) % 2 == 1


def _crossings(faces, low, n, boxes, crossed):
    """Where a line along x through each of the grid's columns crosses the `faces`, counted in `crossed`; `boxes` the columns each face's own covers: from which, how
    many either way, how many in all."""
    a, e, f, (foot, wide, many) = faces[:, 0], faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0], boxes
    of = np.repeat(np.arange(len(faces)), many)
    k = np.arange(len(of)) - np.repeat(np.cumsum(many) - many, many)
    row, col = foot[of, 0] + k // wide[of, 1], foot[of, 1] + k % wide[of, 1]
    y, z = low[1] + GRID * row - a[of, 1], low[2] + GRID * col - a[of, 2]
    area = e[of, 1] * f[of, 2] - f[of, 1] * e[of, 2]
    flat = area == 0.0
    area = np.where(flat, 1.0, area)
    u, v = (y * f[of, 2] - f[of, 1] * z) / area, (e[of, 1] * z - y * e[of, 2]) / area
    hit = (u >= 0.0) & (v >= 0.0) & (u + v <= 1.0) & ~flat
    x = np.clip(np.ceil((a[of, 0] + u * e[of, 0] + v * f[of, 0] - low[0]) / GRID), 0, n[0]).astype(int)
    np.add.at(crossed, (x[hit], row[hit], col[hit]), 1)


class Room:

    """What is free between `parts` {name: solid} in the box from `low` to `high`, mm: `far`, how far off the nearest a place is, less than nought within one; `who`, which."""

    def __init__(self, parts, low, high):
        from scipy import ndimage

        from tools.render import cad, roomed
        self.low = np.floor(np.asarray(low, float)) + OFFS
        counted(math.prod(float(v) for v in (np.asarray(high, float) - self.low) / GRID), MOST_VOXELS, 'voxels a room')
        n = np.array(roomed.Grid(self.low / hs.MM, np.asarray(high, float) / hs.MM, GRID / hs.MM).shape)     # holds this process's memory besides
        self.names, owner = ['', *parts], np.zeros(n, np.int16)
        for k, solid in enumerate(parts.values(), 1):
            for body in hs.bodies(solid):
                faces = hs.MM * cad.told(body)
                first = np.clip(np.floor((faces.min(axis=(0, 1)) - self.low) / GRID), 0, n).astype(int)
                last = np.clip(np.ceil((faces.max(axis=(0, 1)) - self.low) / GRID) + 1, 0, n).astype(int)
                if (last > first).all():
                    part = owner[tuple(slice(a, b) for a, b in zip(first, last))]
                    part[_filled(faces, self.low + GRID * first, last - first)] = k
        solid = owner > 0
        found: Any = ndimage.distance_transform_edt(~solid, return_indices=True)
        within: Any = ndimage.distance_transform_edt(solid)
        out, near = found
        self._off = GRID * np.where(solid, 0.5 - within, out - 0.5)
        self._who = owner[tuple(near)]
        self._slope = [ndimage.sobel(self._off, axis=k, mode='nearest') / (32.0 * GRID) for k in range(3)]

    def _read(self, grid, at):
        from scipy import ndimage
        return ndimage.map_coordinates(grid, ((at - self.low) / GRID).T, order=1, mode='nearest')

    def far(self, at):
        """How far off the nearest part each place `at` is, mm."""
        return self._read(self._off, at)

    def slope(self, at):
        """The way that grows, and how fast."""
        return np.stack([self._read(grid, at) for grid in self._slope], 1)

    def nearest_to(self, at):
        """The name of the part nearest the place `at`."""
        return self.names[int(self._who[tuple(np.clip(np.round((at - self.low) / GRID).astype(int), 0, np.array(self._who.shape) - 1))])]


class _Need:

    """What all the bands need together at the places their free ones stand at, and its slope: what is made least."""

    def __init__(self, room, bands):
        self.room, lines = room, [evened(band.line) for band in bands]
        self.cuts = np.cumsum([0] + [len(line) for line in lines])
        counted(float(self.cuts[-1]), MOST_IN_ALL, 'places in all')
        self.at, self.r = np.concatenate(lines), np.repeat([band.r for band in bands], [len(line) for line in lines])
        self.free, self.felt = np.ones(len(self.at), bool), np.ones(len(self.at))
        for (a, b), band, line in zip(self.runs(), bands, lines):
            far = _far(line)
            back = far[-1] - far
            self.free[a:b] = (far > band.kept[0]) & (back > band.kept[1])
            self.felt[a:b] = np.clip(np.minimum(far, back) / (0.5 * INTO) - 1.0, 0.0, 1.0)
        of = np.repeat(np.arange(len(bands)), np.diff(self.cuts))
        one, other = np.triu_indices(len(self.at), 1)
        apart = of[one] != of[other]
        self.one, self.other = one[apart], other[apart]

    def runs(self):
        """Where in all the places each band's are, from and to."""
        return list(zip(self.cuts[:-1], self.cuts[1:]))

    def _bent(self, at, slope, stiff):
        """A band's own: how it bends, how long it is, how even."""
        need = 0.0
        for a, b in self.runs():
            q = at[a:b]
            turn = q[2:] - 2.0 * q[1:-1] + q[:-2]
            size = np.linalg.norm(turn, axis=1) + LEAST
            over = np.maximum(0.0, size - STEP * STEP / (BEND * max(self.r[a], LEAST)))
            need += stiff * float((size ** 2).sum()) + TIGHT * float((over ** 2).sum())
            pull = (2.0 * stiff + 2.0 * TIGHT * over / size)[:, None] * turn
            slope[a + 2:b] += pull
            slope[a + 1:b - 1] -= 2.0 * pull
            slope[a:b - 2] += pull
            way = q[1:] - q[:-1]
            long = np.linalg.norm(way, axis=1) + LEAST
            mean = long.mean()
            need += EVEN * float(((long - mean) ** 2).sum()) + DRAWN * float(long.sum())
            pull = ((2.0 * EVEN * (long - mean) + DRAWN) / long)[:, None] * way
            slope[a + 1:b] += pull
            slope[a:b - 1] -= pull
        return need

    def _parted(self, at, slope):
        """What one band needs of another."""
        near = np.abs(at[self.one] - at[self.other]).max(axis=1) < 2.0 * float(self.r.max()) + BETWEEN
        one, other = self.one[near], self.other[near]
        gap = at[one] - at[other]
        far = np.linalg.norm(gap, axis=1) + LEAST
        felt = np.minimum(self.felt[one], self.felt[other])
        short = np.maximum(0.0, self.r[one] + self.r[other] + BETWEEN - far) * felt
        push = (2.0 * PARTED * short * felt / far)[:, None] * gap
        np.add.at(slope, one, -push)
        np.add.at(slope, other, push)
        return PARTED * float((short ** 2).sum())

    def __call__(self, free, stiff, more):
        at, slope = self.at.copy(), np.zeros_like(self.at)
        at[self.free] = free.reshape(-1, 3)
        short = np.maximum(0.0, self.r + AIR + more - self.room.far(at)) * self.felt
        slope -= (2.0 * PUSHED * short * self.felt)[:, None] * self.room.slope(at)
        need = PUSHED * float((short ** 2).sum()) + self._bent(at, slope, stiff) + self._parted(at, slope)
        return need, slope[self.free].ravel()


def laid(room, bands):
    """{a lead's name: its line's places, STEP mm apart} of `bands` {name: Band}, as they lie of themselves together in `room`."""
    from scipy import optimize
    need = _Need(room, list(bands.values()))
    free = need.at[need.free].ravel()
    for stiff, more in STAGES:
        free = optimize.minimize(need, free, args=(STIFF * stiff, more), jac=True, method='L-BFGS-B', options={'maxiter': STEPS, 'maxfun': 2 * STEPS}).x
        if not np.isfinite(free).all():
            raise MachineError('refused: the leads were laid nowhere, a place of theirs no number')
    at = need.at.copy()
    at[need.free] = free.reshape(-1, 3)
    return {name: at[a:b] for name, (a, b) in zip(bands, need.runs())}


class Row(NamedTuple):

    """A lead as it lies: its length; its least room, to which part and where; its tightest bend's radius, of its own; the lead nearest it, how near and where; mm."""

    name: str
    long: float
    room: float
    to: str
    at: tuple
    bend: float
    lead: str
    near: float
    by: tuple


def told(room, bands):
    """[Row] of `bands` as they lie; what a lead goes into at its ends is not counted."""
    lines, out = {name: evened(band.line, STEP / FINE) for name, band in bands.items()}, []
    for name, at in lines.items():
        r, far = bands[name].r, _far(at)
        inner = (far > INTO) & (far < far[-1] - INTO)
        free = np.where(inner, room.far(at) - r, np.inf)
        k = int(free.argmin())
        coarse = evened(at)
        way = np.diff(coarse, axis=0)
        long = np.linalg.norm(way, axis=1) + LEAST
        turn = np.arccos(np.clip((way[1:] * way[:-1]).sum(axis=1) / (long[1:] * long[:-1]), -1.0, 1.0))
        bend = float((0.5 * (long[1:] + long[:-1]) / np.maximum(turn, LEAST)).min()) / max(r, LEAST)
        near = (np.inf, '', (0.0, 0.0, 0.0))
        for other, line in lines.items():
            if other != name:
                gap = np.where(inner, np.linalg.norm(at[:, None] - line[None, ::FINE], axis=2).min(axis=1) - r - bands[other].r, np.inf)
                near = min(near, (float(gap.min()), other, tuple(at[int(gap.argmin())])))
        out.append(Row(name, float(far[-1]), float(free[k]), room.nearest_to(at[k]), tuple(at[k]), bend, near[1], near[0], near[2]))
    return out
