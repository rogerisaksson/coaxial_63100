"""What a least-time line may not do: its craft's pull and turn, its windows, the floor, what stands.

    for miss, nodes, slopes, name, weight in leasttime_bounds.pulls(line, motion): ...

A bound broken is a residual: how far past it the line is at each node, weighed, with its slopes by the nodes about -
Gauss and Newton's (`leasttime.Line` takes them to none). Each kind here is a generator of rows: the residuals (m,), their
nodes (m, k), their slopes by those nodes (m, k, 3), the bound's name and its weight. A figure tells the pull whole.
"""
import functools
import math
from typing import Any, NamedTuple

import numpy as np

from machine import blas

#: The sides of a box a point is nearest, x's and z's; its top else.
ACROSS, ALONG = 0, 2

UP = np.array([0.0, 1.0, 0.0])
EYE = np.eye(3)
#: What a bound broken weighs: a pull past its size, its way's turn, that turn's change, a place (windows, floor, solids),
#: the pull's change a pass - what is left to choose where nothing is broken -, a figure's pull.
W_PULL, W_TURN, W_MORE, W_PLACE, W_CALM, W_FIGURE = 3.0, 1.5, 0.7, 6.0, 0.004, 3.0
#: A window never crossed draws the node nearest its middle there by this of a place's weight; one is looked for this many
#: nodes from where it was last crossed and this near its middle, m, a node off its last weighed as so many m^2.
DRAWN, SOUGHT, NEAR_M, STRAYED_M2 = 0.3, 40, 7.0, 0.05


class Limits(NamedTuple):

    """What a craft's pull may be: gravity, m/s^2; its drag, 1/m; the most and the least it is asked, m/s^2; how fast its way
    turns, rad/s, and that turn's change, rad/s^2; and what its rotors have for both at once: the most of them standing, m/s^2,
    the speed along their axis that is gone at, the least they are run at - without end below for blades that pull either way -,
    and what a turn's change takes of one side's pull and lays on the other's, m/s^2 a rad/s^2."""

    gravity: float
    drag: float
    most: float
    least: float
    turn: float
    more: float
    static: float
    gone: float
    idle: float
    arm: float


class Window(NamedTuple):

    """A place crossed along `way`, within `half` (across, under, over) of its `middle`, m, near the line's node `near`;
    `swept` (a craft's reach, its opening as `half` is), none told, none held: what goes through aslant sweeps wider."""

    middle: tuple
    way: tuple
    half: tuple
    near: int
    swept: tuple = ()


class Figure(NamedTuple):

    """The axis turned over: `turns` [(about 'wing' or 'nose', whole turns)] one after another, each its share of the
    piece's seconds alike, at rest at both its ends; begun leant `lean` rad ahead along the world's `heading`, rad from z
    toward x; on an even `pull`, m/s^2. The turn's torque is one side's rotors against the other's, and a pull that
    fell with it went 38, 7 and 47 N in 0.4 s: no rotor follows that."""

    turns: tuple
    heading: float
    lean: float
    pull: float

    @functools.lru_cache(maxsize=None)
    def pull_told(self, spans):
        """(spans + 1, 3) the pull at the piece's nodes."""
        ahead = np.array([math.sin(self.heading), 0.0, math.cos(self.heading)])
        right = np.array([ahead[2], 0.0, -ahead[0]])
        x = np.arange(spans + 1) / spans * len(self.turns)
        out, frame = np.zeros((spans + 1, 3)), _about(right, self.lean)
        for k, (about, turns) in enumerate(self.turns):
            on = (x >= k) & (x <= k + 1)
            u = np.clip(x[on] - k, 0.0, 1.0)
            angle = math.tau * turns * u ** 3 * (10.0 - 15.0 * u + 6.0 * u * u)
            axis = right if about == 'wing' else ahead
            out[on] = self.pull * np.array([blas.mm(_about(axis, a), blas.mm(frame, UP)) for a in angle])
            frame = blas.mm(_about(axis, math.tau * turns), frame)
        return out


def _about(axis, angle):
    """The rotation `angle` rad about the unit `axis`, right-handed."""
    c, s, (x, y, z) = math.cos(angle), math.sin(angle), axis
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return c * EYE + s * cross + (1.0 - c) * np.outer(axis, axis)


class Piece(NamedTuple):

    """`spans` of a line, `seconds` in all, a `figure` flown in them or None: its seconds are then its own, as they are where
    the piece is `told`, another line's (`Way`)."""

    spans: int
    seconds: float
    figure: Any = None
    told: bool = False

    @property
    def free(self):
        """Whether the piece's seconds are the line's to choose."""
        return self.figure is None and not self.told


class State(NamedTuple):

    """Where a line's end is, m, its speed, m/s, and what that changes by, m/s^2."""

    at: Any
    vel: Any = (0.0, 0.0, 0.0)
    acc: Any = (0.0, 0.0, 0.0)

    def nodes(self, dt):
        """The line's last places: the end's and the one `dt` s beside it, inward."""
        return np.array([self.at, self.past(dt)], float)

    def past(self, dt):
        """The place `dt` s beside the end."""
        at, vel, acc = (np.array(x, float) for x in self)
        return at + dt * (vel + 0.5 * dt * acc)

    @property
    def still(self):
        """Whether the end is a stand."""
        return not np.any(self.vel)


class Way(NamedTuple):

    """A line's end that is another line's own nodes, their spans' seconds the last piece's (`Piece.told`): `places` from the
    end inward, `beyond` the other's next past it. Read by its place, speed and pull there on spans of its own, a join
    asked the axis to swing at 960 rad/s^2; with its jerk, no line held beside bounds the other leans on."""

    places: Any
    beyond: Any
    still = False

    def nodes(self, _dt):
        """The line's last places, from its end inward."""
        return np.array(self.places, float)

    def past(self, _dt):
        """The other line's next place."""
        return np.array(self.beyond, float)


def along(a, b):
    """Each row of `a` along that of `b`."""
    return (a * b).sum(-1)


def _through(by, of):
    """`by` (m, 3) through the slopes `of` (m, b, 3, 3): (m, b, 3)."""
    return blas.mm(by[:, None, None, :], of)[:, :, 0]


def pulls(line, m):
    """The pull's size within what is asked of the craft: its most, its least - not at a stand."""
    lim, out, near = line.limits, ~line.inside, np.array([-1, 0, 1])
    light, c = out & (m['size'] < lim.least), W_PULL / lim.most
    light[line.stands] = False
    for name, on, miss, sign in (('most', out & (m['size'] > lim.most), m['size'] - lim.most, 1.0),
                                 ('least', light, lim.least - m['size'], -1.0)):
        q = np.nonzero(on)[0]
        yield c * miss[q], q[:, None] + near, sign * c * _through(m['way'][q], m['of'][q]), name, c


def turnings(line, m):
    """The way of the pull turned no faster than the frame follows, that turn changed no sooner, and by no more than the
    rotors have beside the pull itself, none past its top nor under its idle; at a stand the way is up and still."""
    way, by = m['way'], blas.mm(m['turned'][:, None], m['of'])      # each node's way, by the points about it
    yield from _turned(line, m, by)
    n = line.n
    k = np.arange(n) if line.round else np.arange(1, n - 1)
    low, high = (k - 1) % n, (k + 1) % n
    before, after = m['before'][k], m['after'][k]
    mid = 0.5 * (before + after)
    change = ((way[high] - way[k]) / after[:, None] - (way[k] - way[low]) / before[:, None]) / mid[:, None]
    # across the way alone: an even turn's change is along it, and takes no torque
    even = along(change, way[k])
    change = change - even[:, None] * way[k]
    size = np.sqrt(along(change, change) + 1e-9)
    unit = change / size[:, None] / mid[:, None]
    slopes = np.zeros((len(k), 5, 3))
    slopes[:, :3] += _through(unit / before[:, None], by[low])
    slopes[:, 1:4] -= _through(unit * (1.0 / after + 1.0 / before + even * mid)[:, None], by[k])
    slopes[:, 2:] += _through(unit / after[:, None], by[high])
    free = ~(line.inside[low] & line.inside[k] & line.inside[high])
    yield from _shared(line, m, k[free], size[free], slopes[free])
    yield from _stood(line, m, by)


def _turned(line, m, by):
    """The rows of `turnings`' way turned too fast between two nodes."""
    lim, n, way = line.limits, line.n, m['way']
    a = np.arange(n if line.round else n - 1)
    b = (a + 1) % n
    rate = (way[b] - way[a]) / m['after'][a][:, None]
    size = np.sqrt(along(rate, rate) + 1e-9)
    q = np.nonzero((size > lim.turn) & ~(line.inside[a] & line.inside[b]))[0]
    c, unit = W_TURN / lim.turn, rate[q] / size[q, None] / m['after'][a[q]][:, None]
    slopes = np.zeros((len(q), 4, 3))
    slopes[:, :3] -= _through(unit, by[a[q]])
    slopes[:, 1:] += _through(unit, by[b[q]])
    yield c * (size[q] - lim.turn), a[q][:, None] + np.arange(-1, 3), c * slopes, 'turn', c


def _shared(line, m, k, change, slopes):
    """The rows of `turnings`' turn's `change` at the nodes `k`, its `slopes` by the five about each: past its own most; and
    with the pull past what a side's rotors have at that speed along their axis, or under what they are run at. The air
    takes a thrust its root times that speed (`Limits.gone`), and gives it against the axis: at 18 m/s so the idle's 0.5 g
    is 1.5. Told the stand's at any speed, a lap swung its axis over on 1.1 g there: the rotors stood at their idle, both
    sides alike, the frame 78 degrees behind and in a gate's frame."""
    lim, c = line.limits, W_MORE / line.limits.more
    about, q = np.arange(-2, 3), np.nonzero(change > lim.more)[0]
    yield c * (change[q] - lim.more), k[q][:, None] + about, c * slopes[q], 'more', c
    size, way, v, c = m['size'][k], m['way'][k], m['v'][k], W_PULL / lim.most
    for name, sign, end in (('rotors', 1.0, lim.static), ('idle', -1.0, lim.idle)):
        air = math.sqrt(max(0.0, end) * lim.static) / lim.gone
        past = sign * (size - end + air * along(v, way)) + lim.arm * change
        q = np.nonzero((past > 0.0) & ~line.inside[k])[0]
        by = way[q] + air * _through(v[q], m['turned'][k[q], None])[:, 0]
        there = lim.arm * slopes[q]
        there[:, 1:4] += sign * (_through(by, m['of'][k[q]]) + air * m['cv'][k[q]][:, :, None] * way[q][:, None, :])
        yield c * past[q], k[q][:, None] + about, c * there, name, c


def _stood(line, m, by):
    """The rows of `turnings`' stands: the way come up and still there, on what a stand's pull leaves over the idle."""
    lim, n = line.limits, line.n
    most, c = min(lim.more, (lim.gravity - lim.idle) / lim.arm), W_MORE / lim.more
    for q in line.stands:
        k, h = (1, m['after'][0]) if q == 0 else (n - 2, m['before'][-1])
        change = (m['way'][k] - UP) / (h * h)
        size = math.sqrt(blas.dot(change, change) + 1e-9)
        if size > most:
            yield (np.array([c * (size - most)]), np.array([[k - 1, k, k + 1]]),
                   c * _through((change / size / (h * h))[None], by[k][None]), 'stand', c)


def figured(line, m):
    """Each figure's pull, told."""
    c = W_FIGURE / line.limits.gravity
    for piece, a, b in zip(line.pieces, line.first, line.first[1:]):
        if piece.figure is not None:
            q = np.arange(a, b + 1) % line.n
            miss = m['f'][q] - piece.figure.pull_told(piece.spans)
            for k in range(3):
                yield c * miss[:, k], q[:, None] + np.array([-1, 0, 1]), c * m['of'][q][:, :, k, :], 'figure', c


@functools.lru_cache(maxsize=None)
def _framed(way):
    """(the unit way, across it to its right, up across both) of a window crossed along `way`."""
    way = np.array(way) / blas.norm(way)
    flat = np.array([way[2], 0.0, -way[0]])
    right = flat / blas.norm(flat) if blas.norm(flat) > 1e-6 else np.array([1.0, 0.0, 0.0])
    up = np.cross(way, right)
    return way, right, up * math.copysign(1.0, up[1] or 1.0)


def _swept(window, here, onto, step, share):
    """[(how far past a `window`'s opening a craft comes that goes through it aslant, m; its slopes by the two nodes it goes
    through between)]: `here` off its middle, `share` of the `step` on, a frame parts its reach over the cosine from its way."""
    (way, right, up), (reach, opening) = _framed(window.way), window.swept
    size, through = math.sqrt(blas.dot(step, step)), blas.dot(step, way)
    wide, by_step = reach * size / through, reach / through * (step / size - size / through * way)
    for by, half in ((right, (opening[0],) * 2), (up, opening[1:])):
        miss = blas.dot(here, by)
        slope = math.copysign(1.0, miss) * blas.mm(by, onto)
        yield abs(miss) + wide - half[int(miss > 0.0)], (1.0 - share) * slope - by_step, share * slope + by_step


def crossings(line, points):
    """(the rows of the windows crossed inside: where the line goes through each one's plane its way, or, never, drawn to it;
    the windows, each near the node it is crossed at). The line keeps its own till it goes there: moved by a look at a step
    not taken, a window's node went to a crossing the line never made, and a line that held broke it by 4 m."""
    path, rows, windows = np.vstack([points, points[:1]]) if line.round else points, [], []
    for w, window in enumerate(line.windows):
        middle, (way, right, up) = np.array(window.middle), _framed(window.way)
        past, far = along(path - middle, way), along(path - middle, path - middle)
        q = np.nonzero((past[:-1] < 0.0) & (past[1:] >= 0.0) & (far[:-1] < NEAR_M * NEAR_M))[0]
        off = np.abs(q - window.near)
        off = np.minimum(off, line.n - off) if line.round else off
        q, off = q[off < SOUGHT], off[off < SOUGHT]
        if not len(q):
            about = np.arange(window.near - SOUGHT, window.near + SOUGHT)
            about = about % line.n if line.round else about[(about >= 0) & (about < line.n)]
            k = int(about[np.argmin(far[about])])
            rows.append((W_PLACE * DRAWN * (points[k] - middle), np.full((3, 1), k), W_PLACE * DRAWN * EYE[:, None, :],
                         'window %d never crossed' % w, W_PLACE * DRAWN))
            windows.append(window)
            continue
        k = int(q[np.argmin(far[q] + STRAYED_M2 * off ** 2)])
        windows.append(window._replace(near=k))
        share, step = -past[k] / (past[k + 1] - past[k]), path[k + 1] - path[k]
        onto = EYE - np.outer(step, way) / blas.dot(step, way)
        here = (1.0 - share) * path[k] + share * path[k + 1] - middle
        for by, half in ((right, (window.half[0],) * 2), (up, window.half[1:])):
            miss = blas.dot(here, by)
            over = abs(miss) - half[int(miss > 0.0)]
            if over > 0.0:
                slope = W_PLACE * math.copysign(1.0, miss) * blas.mm(by, onto)
                rows.append((np.array([W_PLACE * over]), np.array([[k, (k + 1) % line.n]]),
                             np.array([[(1.0 - share) * slope, share * slope]]), 'window %d' % w, W_PLACE))
        rows += [(np.array([W_PLACE * over]), np.array([[k, (k + 1) % line.n]]), W_PLACE * np.array([slopes]), 'window %d aslant' % w, W_PLACE)
                 for over, *slopes in (_swept(window, here, onto, step, share) if window.swept else ()) if over > 0.0]
    return rows, windows


def clearances(line, points, m):
    """Over its least height, the frame's lowest tip off the floor, clear of what stands."""
    q = np.nonzero(points[:, 1] < line.low)[0]
    yield W_PLACE * (line.low - points[:, 1])[q], q[:, None], np.tile(-W_PLACE * UP, (len(q), 1, 1)), 'low', W_PLACE
    rest, disc, reach, room = line.tip
    way = m['way']
    flat = np.sqrt(way[:, 0] ** 2 + way[:, 2] ** 2 + 1e-6)
    gap = points[:, 1] + rest + disc * way[:, 1] - reach * flat - room
    q = np.nonzero((gap < 0.0) & line.free)[0]
    by = np.stack([-reach[q] * way[q, 0] / flat[q], disc[q], -reach[q] * way[q, 2] / flat[q]], 1)
    slopes = _through(_through(by, m['turned'][q, None])[:, 0], m['of'][q])
    slopes[:, 1] += UP
    yield -W_PLACE * gap[q], q[:, None] + np.array([-1, 0, 1]), -W_PLACE * slopes, 'tip', W_PLACE
    for x, z, radius, high in line.solids[0]:
        dx, dz = points[:, 0] - x, points[:, 2] - z
        off = np.hypot(dx, dz)
        q = np.nonzero((off < radius) & (points[:, 1] < high))[0]
        unit = np.stack([dx[q], 0.0 * dx[q], dz[q]], 1) / np.maximum(off[q, None], 1e-6)
        yield W_PLACE * (radius - off[q]), q[:, None], -W_PLACE * unit[:, None, :], 'rod at (%g, %g)' % (x, z), W_PLACE
    for x, z, half_x, half_z, high in line.solids[1]:
        room3 = np.stack([half_x - np.abs(points[:, 0] - x), high - points[:, 1], half_z - np.abs(points[:, 2] - z)], 1)
        q = np.nonzero(room3.min(1) > 0.0)[0]
        side = room3[q].argmin(1)
        unit = np.zeros((len(q), 3))
        unit[np.arange(len(q)), side] = np.where(side == ACROSS, np.sign(points[q, 0] - x),
                                                 np.where(side == ALONG, np.sign(points[q, 2] - z), 1.0))
        yield W_PLACE * room3[q, side], q[:, None], -W_PLACE * unit[:, None, :], 'box at (%g, %g)' % (x, z), W_PLACE


def calmed(line, m):
    """The pull's change from a node to the next, small."""
    a = np.arange(line.n if line.round else line.n - 1)
    b = (a + 1) % line.n
    c = W_CALM / line.limits.gravity / m['after'][a]
    for k in range(3):
        slopes = np.zeros((len(a), 4, 3))
        slopes[:, :3, k] -= c[:, None] * m['ca'][a]
        slopes[:, 1:, k] += c[:, None] * m['ca'][b]
        yield c * (m['a'][b, k] - m['a'][a, k]), a[:, None] + np.arange(-1, 3), slopes
