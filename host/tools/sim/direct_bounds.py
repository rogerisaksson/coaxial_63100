"""What a line sought directly may not do, each bound straight near it: how far past, and its slopes.

    for bound in direct_bounds.bounds(craft, course, flown, ease): bound.name, bound.weight, bound.past, bound.nodes, bound.slopes()

A bound's `past` is what a node is past it, under 0 within; its slopes are by the line's unknowns, bands a kind of them (`direct_motion`). The programme and what its step is judged by are told by the same rows, so a step gives what it says the nearer the shorter it is: a turn told by its facets in the one and by its size in the
other stopped a search with half a second a lap to gain.
"""
import functools
from typing import Any, Callable, NamedTuple

import numpy as np

from machine import blas
from tools.sim import leasttime_bounds as bd
from tools.sim.direct_motion import KINDS, Goes, Motion, band, beside, dot, rowed, summed

UP = np.array([0.0, 1.0, 0.0])
#: The ways across the axis what a turn takes is told by.
FACETS = 12
#: What a node past a bound weighs, a unit of it: the spline's relation, m/s^2; the drives' pull, the frame's and the least; a turn, rad/s, what that takes, of the most it may; a rotor's
#: pull's change, of the most it may; the floor and what stands, m; a gate, m; a blade's room over its boom, m; a span, of the longest; how fast it goes across its nose, m/s; a drive's heat, of
#: what its board carries.
W_SPLINE, W_PULL, W_TURN, W_MORE, W_MOVED, W_PLACE, W_GATE, W_BOOM, W_SPAN, W_SKEW, W_WARM = 0.006, 0.02, 0.033, 0.35, 0.2, 0.2, 2.0, 5.0, 0.3, 0.02, 0.3
#: How far a pull and its air are moved to see what a drive's amps go by, m/s^2 and m/s.
NUDGED = 0.1
#: Within how far of a bound a node is told to a programme of step size 1, each in its own measure, and how far besides: a pull's, a turn's, what it takes, a rotor's pull's change's, a place's.
NEAR = {'pull': (60.0, 10.0), 'whole': (60.0, 1.0), 'least': (60.0, 1.0), 'turn': (40.0, 4.0), 'more': (24.0, 0.2), 'moved': (16.0, 0.2), 'place': (2.0, 0.2), 'boom': (0.5, 0.01), 'span': (2.0, 0.1),
        'yaw': (24.0, 0.2), 'skew': (60.0, 1.0)}
#: The longest a span is to be, of their mean: over 50 ms the pull went from 5.5 g to 0.9 and back, and the cubic between two nodes that both held down to 0.25.
LONG = 1.25
#: A gate is looked for so many nodes either side of where it was last gone through.
SOUGHT = 9


class Tilt(NamedTuple):

    """What a turn of a craft's axis one way asks - along its nose, or over its wing -: `arm` of its loaded rotors' pull, m/s^2 a rad/s^2 of what the turn changes by and, `held` 1/s of it, what
    their blades hold it back by, no more than `most` of that, rad/s^2; and how fast those rotors' discs go along their shafts as it turns, `swing` m a radian: into air of their own, that is
    no pull."""

    arm: float
    held: float
    most: float
    swing: float


class Nose(NamedTuple):

    """What a craft's nose asks as it is turned about the axis: `arm` of its loaded rotors' pull, m/s^2 a rad/s^2, one pair across the frame against the other, no more than `most` rad/s^2;
    what axis and nose turned together ask besides, a rad/s of each, toward the nose, over the wing and about the axis (`both`); and how far to the side of it the craft may go: `skew` of
    what it goes along it, and `free` m/s."""

    arm: float
    most: float
    both: tuple
    skew: float
    free: float


class Warm(NamedTuple):

    """What a drive's board carries for good, round after round: the most of its amps' mean square, A^2, and `amps` (a rotor's own pull, m/s^2; the air through its disc and over it, m/s: arrays), A."""

    most: float
    amps: Callable[..., Any]


class Craft(NamedTuple):

    """What a line may ask of a craft of four rotors: gravity, m/s^2, its drag, 1/m; the most pull its rotors give, m/s^2, `airs` m/s through their own discs the way they pull - what a drive
    holds, a blade and its linkage reach -, a rotor's own less what the axis' turn asks of it (`ahead` along the nose, `aside` over the wing: `Tilt`) and the nose's (`Nose`); what of its
    shafts stands up the axis and leans along the nose, a pair either way (`cant`): each rotor meets its own air; what its blades turn its axis back by as it goes along its nose and over its
    wing, rad/s^2 a m/s of that, a m/s^2 of its pull and a m/s of the air through it (`back`); the most its frame bears and the least it pulls; how fast its axis turns, rad/s, and how fast
    a rotor's pull may change, m/s^3; and what its blades have left over their own booms, m, a row a rotor (`Boom`); and what each of its drives carries over a whole round
    (`Warm`), none asked where none is told."""

    gravity: float
    drag: float
    airs: np.ndarray
    gives: np.ndarray
    ahead: Tilt
    aside: Tilt
    nose: Nose
    cant: tuple
    back: tuple
    whole: float
    least: float
    turn: float
    moved: float
    booms: tuple = ()
    warm: Any = None


class Boom(NamedTuple):

    """What the blades of the rotor on that `side`, at that `end`, have left over their own boom, m: `still`, and what of it goes with that rotor's own pull, the air through the craft and the
    axis' turn along the nose and over the wing, rad/s; with its speed along its nose and over its wing, m/s: by itself, by that pull, by the air and by that speed again."""

    side: float
    end: float
    still: float
    lift: float
    air: float
    turns: tuple
    ahead: tuple
    aside: tuple


class Course(NamedTuple):

    """What a line flies among: its gates (`leasttime_bounds.Window`), what stands (rods, boxes, as `leasttime.Line` has them), the least height of a node, m, and its frame's lowest tip:
    (its middle's height at rest, its discs' over that, its reach, the room left), m."""

    windows: tuple
    solids: tuple
    low: float
    tip: tuple


class Bound(NamedTuple):

    """A kind of bound: its name, what a unit past it weighs, how far past it each of its rows is, the rows' nodes, and their slopes when asked for (`direct_motion.rowed`)."""

    name: str
    weight: float
    past: np.ndarray
    nodes: np.ndarray
    told: Callable[[], Any]
    rows: np.ndarray

    def at_nodes(self, on):
        """... its rows where `on` alone."""
        return self._replace(past=self.past[on], nodes=self.nodes[on], rows=self.rows[on])

    def near(self, size):
        """... its rows a step of `size` may come past (NEAR), all of a kind that has no such row."""
        moves, beside = NEAR.get(self.name.split()[0], (np.inf, 0.0))
        return self.at_nodes(self.past > -moves * size - beside)

    def slopes(self):
        """The slopes of the rows it holds, a sparse matrix (rows, KINDS n)."""
        return rowed(self.told(), self.rows)


def _splined(m, craft, ease):
    """The spline's relation: what the speed changes by between a node's two spans is a sixth of what it does at the nodes beside, by their spans, and two thirds of its own: the pull there
    less the weight and the drag. Past `ease` either way it is broken."""
    flown, (after, before, both) = m.flown, (m.after, m.before, m.both)
    last, then = before / (3.0 * both), after / (3.0 * both)
    given = flown.lift[:, None] * flown.up - craft.drag * m.fast[:, None] * m.vel
    was, comes = np.roll(given, 1, 0), np.roll(given, -1, 0)
    miss = m.acc + craft.gravity * UP - (last[:, None] * was + 2.0 / 3.0 * given + then[:, None] * comes)
    leant = (was - comes) / (3.0 * both * both)[:, None]

    def shared(slopes):
        """The slopes of what is given at a node and beside it, of a node's."""
        return last * beside(slopes, -1) + 2.0 / 3.0 * slopes + then * beside(slopes, 1)

    def slopes(k, sign):
        by_places, by_spans = m.speeds
        drags = [craft.drag * (m.fast * (j == k) + m.vel[:, k] * m.vel[:, j] / m.fast) for j in range(3)]
        goes, came = 2.0 / (both * after), 2.0 / (both * before)
        bent = band(m.n, -goes - came, goes, came)
        places = [bent * (j == k) + shared(drags[j] * by_places) for j in range(3)]
        spans = m.spanned(-2.0 * m.out[:, k] / (after * after * both) - m.acc[:, k] / both + leant[:, k] * before,
                        2.0 * m.come[:, k] / (before * before * both) - m.acc[:, k] / both - leant[:, k] * after)
        axes = [shared(m.own(-flown.lift * (j == k))) for j in range(3)]
        return sign * m.blocked(places, axes, -shared(m.own(flown.up[:, k])), spans + sum(shared(drags[j] * by_spans[j]) for j in range(3)))
    for k in range(3):
        for sign in (1.0, -1.0):
            yield _bound('spline', W_SPLINE, sign * miss[:, k] - ease, functools.partial(slopes, k, sign))


def _bound(name, weight, past, slopes):
    return Bound(name, weight, past, np.arange(len(past)), slopes, np.arange(len(past)))


def _asked(m, craft, nod, bank):
    """(`nod` of what the rotors are to turn the axis by toward the nose and `bank` of that over the wing: what its turn changes by, what their blades hold it back by, what those turn it back
    by at speed and what it asks as the nose turns with it; how that `Goes`)."""
    (by_lift, by_air), (beside_lift, beside_air) = craft.back
    (toward, over, _about), lift = craft.nose.both, m.flown.lift
    along, beside = by_lift * lift + by_air * m.air, beside_lift * lift + beside_air * m.air
    asked = (nod * (m.nods + craft.ahead.held * m.nod + m.ahead * along + toward * m.yaw * m.bank)
             + bank * (m.banks + craft.aside.held * m.bank + m.aside * beside - over * m.yaw * m.nod))
    return asked, Goes(lift=nod * m.ahead * by_lift + bank * m.aside * beside_lift, air=nod * m.ahead * by_air + bank * m.aside * beside_air, ahead=nod * along, aside=bank * beside,
                       nods=nod, banks=bank, nod=nod * craft.ahead.held - bank * over * m.yaw, bank=bank * craft.aside.held + nod * toward * m.yaw,
                       yaw=nod * toward * m.bank - bank * over * m.nod)


def _pulled(m, craft, side, end):
    """(the pull of the rotor on that `side` at that `end`, m/s^2: the line's, and what the turning of the axis and of the nose asks of it beside that; how it `Goes`). The axis goes toward the
    nose as the pair behind pulls the more, and to a side as the other side's does; the nose as the one pair across does."""
    more, goes = _asked(m, craft, -end * craft.ahead.arm, -side * craft.aside.arm)
    pair, about = side * end * craft.nose.arm, craft.nose.both[2]
    return (m.flown.lift + more + pair * (m.yaws + about * m.nod * m.bank),
            goes.plus(lift=1.0, nod=pair * about * m.bank, bank=pair * about * m.nod, yaws=pair))


def _aired(m, craft):
    """[(a rotor's own pull, m/s^2; how that `Goes`; the air through its own disc, m/s; how that does)], the four."""
    (stands, leans), out = craft.cant, []
    for end in (1.0, -1.0):
        for side in (1.0, -1.0):
            own = stands * m.air - end * (leans * m.ahead + craft.ahead.swing * m.nod) - side * craft.aside.swing * m.bank
            out.append((*_pulled(m, craft, side, end), own, Goes(air=stands, ahead=-end * leans, nod=-end * craft.ahead.swing, bank=-side * craft.aside.swing)))
    return out


def _rotors(m, craft):
    """No rotor's pull more than it gives in the air through its own disc."""
    by_air = np.gradient(craft.gives, craft.airs)
    for pull, goes, own, blows in _aired(m, craft):
        less = -np.interp(own, craft.airs, by_air)
        yield _bound('pull', W_PULL, pull - np.interp(own, craft.airs, craft.gives), functools.partial(m.sloped, goes.plus(**blows.times(less)._asdict())))


def _warmed(m, craft):
    """The mean square of each drive's amps over the whole round no more than its board carries: a row a drive, every node in it."""
    if craft.warm is None:
        return
    most, amps = craft.warm
    lasts, whole, over = 0.5 * m.both, float(m.after.sum()), np.sqrt(m.ahead ** 2 + m.aside ** 2 + 1e-9)

    def slopes(squares, mean, pull, goes, own, blows):
        by_pull, by_own, by_over = (0.5 / NUDGED * (amps(pull + a, own + b, over + c) ** 2 - amps(pull - a, own - b, over - c) ** 2) for a, b, c in NUDGED * np.eye(3))
        both = Goes(*(by_pull * of + by_own * blown for of, blown in zip(goes, blows))).plus(ahead=by_over * m.ahead / over, aside=by_over * m.aside / over)
        return (summed(lasts / whole, m.sloped(both)) + summed(0.5 * (squares - mean) / whole, m.blocked(spans=m.spanned(1.0, 1.0)))) / most
    for told in _aired(m, craft):
        pull, _goes, own, _blows = told
        squares = amps(pull, own, over) ** 2
        mean = blas.dot(lasts, squares) / whole
        yield Bound('warm', W_WARM, np.array([mean / most - 1.0]), np.zeros(1, int), functools.partial(slopes, squares, mean, *told), np.zeros(1, int))


def _noses(m, craft):
    """The nose turned about the axis no harder than the rotors do that, and the way it goes no further to the side of it than it may lie."""
    nose, (_toward, _over, about) = craft.nose, craft.nose.both
    asked = (m.yaws + about * m.nod * m.bank) / nose.most
    for sign in (1.0, -1.0):
        share = sign / nose.most
        yield _bound('yaw', W_MORE, sign * asked - 1.0, functools.partial(m.sloped, Goes(yaws=share, nod=share * about * m.bank, bank=share * about * m.nod)))
        yield _bound('skew', W_SKEW, sign * m.aside - nose.skew * m.ahead - nose.free, functools.partial(m.sloped, Goes(aside=sign, ahead=-nose.skew)))


def _booms(m, craft):
    """No blade nearer its own boom than it may come."""
    for boom in craft.booms:
        pull, goes = _pulled(m, craft, boom.side, boom.end)
        (own, wide, deep, past), (beside, broad, low, over) = boom.ahead, boom.aside
        ahead, aside, by_pull = own + wide * pull + deep * m.air, beside + broad * pull + low * m.air, boom.lift + wide * m.ahead + broad * m.aside
        left = boom.still + boom.lift * pull + boom.air * m.air + boom.turns[0] * m.nod + boom.turns[1] * m.bank + m.ahead * (ahead + past * m.ahead) + m.aside * (aside + over * m.aside)
        yield _bound('boom', W_BOOM, -left, functools.partial(m.sloped, goes.times(-by_pull).plus(
            air=-boom.air - deep * m.ahead - low * m.aside, ahead=-ahead - 2.0 * past * m.ahead, aside=-aside - 2.0 * over * m.aside, nod=-boom.turns[0], bank=-boom.turns[1])))


def _turns(m, craft):
    """The axis turned no faster than it may, and that turn no sooner changed; the pull no more than the frame bears, no less than its least."""
    flown = m.flown
    for angle in 2.0 * np.pi * np.arange(FACETS) / FACETS:
        more, goes = _asked(m, craft, np.cos(angle) / craft.ahead.most, np.sin(angle) / craft.aside.most)
        yield _bound('more', W_MORE, more - 1.0, functools.partial(m.sloped, goes))
    yield _bound('whole', W_PULL, flown.lift - craft.whole, lambda: m.blocked(pulls=m.own(1.0)))
    yield _bound('least', W_PULL, craft.least - flown.lift, lambda: m.blocked(pulls=m.own(-1.0)))
    size = np.sqrt(dot(m.rate, m.rate) + 1e-12)
    ways = m.rate / size[:, None]
    yield _bound('turn', W_TURN, size - craft.turn, lambda: m.blocked(axes=[ways[:, k] * m.turned[0] for k in range(3)], spans=m.own(-size / m.after)))


def _moved(m, craft):
    """No rotor's pull changed faster than it may: its servo and its bending blades follow no quicker, and what the line asks between two nodes goes as far past them as it was changed there."""
    share = 1.0 / m.after / craft.moved

    def slopes(sign, goes, rises):
        by = m.sloped(goes)
        return sign * (share * (beside(by, 1) - by) - m.blocked(spans=m.own(rises / m.after)))
    for end in (1.0, -1.0):
        for side in (1.0, -1.0):
            pull, goes = _pulled(m, craft, side, end)
            rises = share * (np.roll(pull, -1) - pull)
            for sign in (1.0, -1.0):
                yield _bound('moved', W_MOVED, sign * rises - 1.0, functools.partial(slopes, sign, goes, rises))


def _placed(m, course):
    """A node over its least height, the frame's lowest tip off the floor, clear of what stands."""
    at, up = m.flown.at, m.flown.up

    def by_places(slopes):
        return m.blocked(places=[m.own(slopes[:, k]) for k in range(3)])
    yield _bound('place low', W_PLACE, course.low - at[:, 1], lambda: by_places(np.tile(-UP, (m.n, 1))))
    rest, disc, reach, room = course.tip
    flat = np.sqrt(up[:, 0] ** 2 + up[:, 2] ** 2 + 1e-9)
    leans = [m.own(reach * up[:, 0] / flat), m.own(-disc), m.own(reach * up[:, 2] / flat)]
    yield _bound('place tip', W_PLACE, reach * flat + room - at[:, 1] - rest - disc * up[:, 1], lambda: m.blocked([m.own(much) for much in -UP], leans))
    for x, z, radius, high in course.solids[0]:
        dx, dz = at[:, 0] - x, at[:, 2] - z
        off, under = np.hypot(dx, dz) + 1e-9, at[:, 1] < high
        yield _bound('place rod', W_PLACE, np.where(under, radius - off, -np.inf), functools.partial(by_places, -np.stack([dx / off, 0.0 * dx, dz / off], 1)))
    for x, z, half_x, half_z, high in course.solids[1]:
        rooms = np.stack([half_x - np.abs(at[:, 0] - x), high - at[:, 1], half_z - np.abs(at[:, 2] - z)], 1)
        side = rooms.argmin(1)
        slopes = np.zeros((m.n, 3))
        slopes[np.arange(m.n), side] = -np.stack([np.sign(at[:, 0] - x), np.ones(m.n), np.sign(at[:, 2] - z)], 1)[np.arange(m.n), side]
        yield _bound('place box', W_PLACE, rooms.min(1), functools.partial(by_places, slopes))


def _gone(window, here, there):
    """How far past a `window`'s room the way from the place `here` to `there` goes through its plane, m, its four sides, and past what a craft gone through aslant sweeps."""
    way, right, up = bd.framed(window.way)
    middle, step = np.array(window.middle), there - here
    through = max(blas.dot(step, way), 1e-6)
    off = here - blas.dot(here - middle, way) / through * step - middle
    aside, over, (half, under, high) = blas.dot(off, right), blas.dot(off, up), window.half
    out = [aside - half, -aside - half, over - high, -over - under]
    if window.swept:
        reach, (half, under, high) = window.swept
        wide = reach * blas.norm(step) / through
        out += [aside + wide - half, wide - aside - half, over + wide - high, wide - over - under]
    return np.array(out)


def crossed(course, flown):
    """The node before each gate as the line goes through it now, about where it last did."""
    n, near = len(flown.at), []
    for window, was in zip(course.windows, flown.near):
        about = (was + np.arange(-SOUGHT, SOUGHT + 1)) % n
        past = blas.mm(flown.at[about] - np.array(window.middle), np.array(window.way))
        hits = np.nonzero((past[:-1] < 0.0) & (past[1:] >= 0.0))[0]
        near.append(int(about[hits[np.abs(hits - SOUGHT).argmin()]]) if len(hits) else was)
    return tuple(near)


def _gates(m, course):
    """Each gate gone through within its room."""
    at, tiny, unit = m.flown.at, 1e-6, np.eye(3)

    def slopes(window, k, n, base):
        ends, held = (at[k], at[(k + 1) % n]), np.isfinite(base)
        out = np.zeros((len(base), KINDS * n))
        for end, node in enumerate((k, (k + 1) % n)):
            for axis in range(3):
                moved = [ends[0] + tiny * unit[axis] * (end == 0), ends[1] + tiny * unit[axis] * (end == 1)]
                out[:, axis * n + node] = np.where(held, (np.where(held, _gone(window, *moved), 0.0) - np.where(held, base, 0.0)) / tiny, 0.0)
        return out
    for window, k in zip(course.windows, m.flown.near):
        base = _gone(window, at[k], at[(k + 1) % m.n])
        yield Bound('gate', W_GATE, base, np.full(len(base), k), functools.partial(slopes, window, k, m.n, base), np.arange(len(base)))


def bounds(craft, course, flown, ease):
    """Every `Bound` of the line `flown` of the `craft` on its `course`, the spline's relation let miss by `ease` m/s^2."""
    m = Motion(flown)
    yield from _splined(m, craft, ease)
    longest = LONG * float(flown.each.mean())
    yield _bound('span', W_SPAN, flown.each / longest - 1.0, lambda: m.blocked(spans=m.own(1.0 / longest)))
    for told in (_rotors, _warmed, _moved, _turns, _noses, _booms):
        yield from told(m, craft)
    yield from _placed(m, course)
    yield from _gates(m, course)
