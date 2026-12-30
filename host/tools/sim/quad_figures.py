"""The quad's figures before the spectator as they are laid: places crossed, the axis turned over.

    line, guess = quad_figures.laid_out(limits, stand)       # their `leasttime.Line` off the pad and back, a guess of it

In the runway's frame: along it from home, across it - the spectator 2 m back and 10 m aside, the pad between them
(`runway.PAD_AT`) -, up, m.
A figure is a free piece through places, windows it crosses, a circle or upright loops, or the rotors' axis turned over in
its own seconds; the least time joins them (`leasttime`), so a figure's numbers here are where it is, not how fast.
"""
import math
from typing import NamedTuple

import numpy as np

from machine.aircraft import airfield, grounds, quad, runway
from tools.sim import leasttime as lt, leasttime_bounds as bd


class Flown(NamedTuple):

    """A free piece begun at `seconds` through `places` [(its share, along, across, up)], crossing `crossed` [(its share, a
    place, the way there, half its size across, under and over)]."""

    name: str
    seconds: float
    places: tuple
    crossed: tuple = ()


class Turned(NamedTuple):

    """The axis turned over by `turns` [(about 'wing' or 'nose', whole turns)] in its own `seconds`, guessed to end at `end`:
    flown out along the runway or `back`, begun leant `lean` rad ahead."""

    name: str
    seconds: float
    end: tuple
    turns: tuple
    back: bool = False
    lean: float = 0.0


class Circled(NamedTuple):

    """Round `middle` (along, across) from the side nearest the spectator, `turned` degrees - more than none out along the
    runway first -, from `up`[0] to `up`[1]."""

    name: str
    seconds: float
    middle: tuple
    radius: float
    turned: float
    up: tuple


class Looped(NamedTuple):

    """`loops` upright circles about `middle`, entered at the bottom going out along the runway."""

    name: str
    seconds: float
    middle: tuple
    radius: float
    loops: int


#: A figure's even pull, g; a whole turn's seconds, a half's, two whole ones' at once. The turn takes 21.8 m/s^2 of one side
#: at its most, a half 22.9, the two 17.0: of 2.8 g the low side stands 4.6 over none, its idle and a reserve, the double
#: flip's so to 11 m/s against the axis. On 2.25 the low side had 0.3 where its idle gives 1.6, and in rough air the quad
#: came out of its roll 3.4 m off its line where 1.05.
FIGURE_G, WHOLE_S, HALF_S, DOUBLE_S = 2.8, 0.42, 0.29, 0.672
#: A free span's seconds and a figure's, and the least of them a piece has.
SPAN_S, TURN_SPAN_S, LEAST_SPANS, LEAST_TURN_SPANS = 0.045, 0.022, 8, 12
#: The room about the quad, m: what stands past a propeller's tip, the floor under the lowest at a launch - its first
#: LAUNCHED nodes, a tip no lower than it stands on the pad, 0.187 - and after it; the height pole (along, across) by `coaxial.graphics.scenery`'s POLE_AT, and its middle's
#: room from that.
ROOM_M, LAUNCH_ROOM_M, FLOOR_ROOM_M, LAUNCHED, POLE, POLE_ROOM_M = 0.35, 0.18, 0.12, 12, (-3.52, 0.31), 1.6
#: Where the quad's middle rises from over its pad, m; the least height it is flown at, come to over nodes RISING to RISEN
#: and left over the last STOPPING.
PAD_UP_M, LOW_M, RISING, RISEN, STOPPING = 0.02, 1.0, 3, 16, 12
#: How wide a window is about its place, m, across, under and over: a turn's far end, a pass low down, a circle's, a
#: loop's, the top; a circle's windows, and those a loop has.
WIDE, LOW, ROUND, UPRIGHT, HIGH = (1.5, 1.0, 1.0), (0.7, 0.4, 0.6), (0.5, 0.4, 0.4), (0.6, 0.45, 0.45), (1.0, 1.0, 1.0)
CIRCLE_WINDOWS, LOOP_WINDOWS, EIGHTH_DEG = 6, 4, 45.0
_FLIP, _ROLL = ('wing', 1.0), ('nose', 1.0)
_OUT, _BACK, _FAR = (1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0)
#: The circles' middle, clear of the pole, and their radius; the pad the line goes off and comes down over.
_MIDDLE, _RADIUS, _PAD = (2.5, 2.5), 4.0, runway.PAD_AT

#: The figures as they are flown: out past the spectator and round a loop at the runway's far half, back over a roll and
#: through a split-S; an orbit and its corkscrew, a cube tossed off its top; two loops abreast of the spectator, a flick
#: rewound; the orbit the other way, a sprint low down the whole runway, a turn on edge, a double flip; straight up on all
#: the quad is given, and the fall burned over the pad.
FIGURES = (
    Flown('punch', 1.2, ((0.4, 1.5, -2.5, 0.9), (1.0, 8.0, 1.0, 2.2))),
    Turned('flip', WHOLE_S, (14.0, 1.5, 3.0), (_FLIP,), lean=0.3),
    Flown('loop', 1.9, ((0.35, 23.0, 2.0, 4.5), (0.5, 24.0, 2.0, 7.5), (0.75, 17.0, 1.0, 5.0), (1.0, 9.0, -0.8, 1.8)),
          ((0.5, (23.0, 2.0, 7.5), _BACK, (2.0, 1.0, 1.0)), (0.97, (9.0, -0.8, 1.8), _BACK, LOW))),
    Turned('roll', WHOLE_S, (1.0, -1.4, 2.0), (_ROLL,), back=True),
    Flown('split-s', 2.0, ((0.25, -7.0, -1.4, 3.5), (0.5, -11.0, -1.2, 6.5), (0.75, -9.0, -1.4, 3.5), (1.0, -2.0, -1.5, 1.6)),
          ((0.5, (-11.0, -1.2, 6.5), _OUT, WIDE), (0.97, (-2.0, -1.5, 1.6), _OUT, LOW))),
    Circled('orbit', 1.9, _MIDDLE, _RADIUS, 360.0, (1.6, 1.6)),
    Circled('corkscrew', 1.9, _MIDDLE, _RADIUS, 360.0, (1.6, 4.6)),
    Flown('eject', 0.7, ((1.0, 5.0, -0.5, 5.5),)),
    Turned('cube', 4.0 * HALF_S, (6.5, -0.3, 4.5), (('nose', 0.5), ('wing', 0.5), ('nose', 0.5), ('wing', 0.5))),
    Flown('dive', 0.9, ((0.5, 6.5, 0.0, 2.5), (1.0, 8.0, 0.0, 1.5)), ((0.97, (8.0, 0.0, 1.5), _OUT, LOW),)),
    Looped('power loops', 2.9, (8.0, 0.0, 4.1), 2.6, 2),
    Flown('toss', 0.6, ((1.0, 11.0, 0.3, 3.5),)),
    Turned('flick', 2.0 * HALF_S, (13.0, 0.8, 3.5), (('wing', 0.5), ('wing', -0.5))),
    Flown('catch', 1.1, ((0.4, 14.5, 1.0, 1.8), (0.7, 11.0, -0.8, 1.6), (1.0, 3.0, -1.5, 1.6)),
          ((0.97, (3.0, -1.5, 1.6), _BACK, LOW),)),
    Circled('unwind', 1.9, _MIDDLE, _RADIUS, -360.0, (1.6, 1.6)),
    Flown('hairpin', 1.5, ((0.4, -8.0, -1.5, 2.8), (0.6, -12.5, 0.5, 3.5), (0.85, -8.0, 2.5, 2.0), (1.0, -4.0, 2.5, 1.5)),
          ((0.55, (-13.0, 0.5, 3.5), _FAR, WIDE),)),
    Flown('sprint', 1.8, ((0.2, 0.0, 2.5, 1.4), (0.8, 20.0, 1.0, 1.6), (1.0, 24.0, 2.0, 3.0)),
          ((0.25, (1.0, 2.5, 1.4), _OUT, LOW), (0.95, (24.0, 2.0, 3.5), _FAR, WIDE))),
    Flown('knife turn', 0.9, ((0.5, 21.0, 4.0, 4.0), (1.0, 13.0, 2.5, 3.5)), ((0.97, (13.0, 2.5, 3.5), (-1.0, 0.0, 0.1), WIDE),)),
    Turned('tumble', DOUBLE_S, (3.0, 1.5, 4.0), (('wing', 2.0),), back=True),
    Flown('full tilt', 1.2, ((0.25, 0.0, 0.5, 5.0), (0.6, 0.0, -3.0, 13.0), (1.0, *_PAD, 20.0)),
          ((0.97, (*_PAD, 20.0), (0.0, -0.3, 1.0), HIGH),)),
    Flown('burn', 1.8, ((0.5, *_PAD, 11.0), (1.0, *_PAD, 0.5))),
)


#: What the quad is told by one word (`machine.aircraft.repertoire`): the figure of its show that is, flown by itself from a stand
#: STOOD_M over its pad and back to that. A way to a figure or home from it is guessed at so many m a second, past so many seconds.
TOLD = {'flip': 'flip', 'loop': 'loop', 'roll': 'roll', 'split-s': 'split-s', 'orbit': 'orbit', 'corkscrew': 'corkscrew', 'cube': 'cube',
        'power loops': 'power loops', 'flick': 'flick', 'unwind': 'unwind', 'sprint': 'sprint', 'knife turn': 'knife turn',
        'double-flip': 'tumble', 'full tilt': 'full tilt'}
STOOD_M, GUESS_M_S, GUESS_S = 0.5, 8.0, 0.7
#: What a word tells where the show has it otherwise: straight up from over the pad, the show's climb comes at that from the runway; and
#: one whole loop before the spectator, the show's of that name turns back over the runway's end and leans the frame 110 degrees.
_OWN = {'full tilt': Flown('full tilt', 1.5, ((0.3, *_PAD, 4.0), (0.6, *_PAD, 12.0), (1.0, *_PAD, 20.0)), ((0.97, (*_PAD, 20.0), (0.0, 0.0, 1.0), HIGH),)),
        'loop': Looped('loop', 1.5, (8.0, 0.0, 4.1), 2.6, 1)}


def _left(figure):
    """Where a `figure` of the show ends (along, across, up)."""
    flown = _circle(figure) if isinstance(figure, Circled) else _loop(figure) if isinstance(figure, Looped) else figure
    return flown.end if isinstance(flown, Turned) else flown.places[-1][1:]


def _between(name, a, b):
    """The way `name` from the place `a` to `b`, over half of it at the higher one's height."""
    half = (0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), max(a[2], b[2]))
    return Flown(name, GUESS_S + math.dist(a, b) / GUESS_M_S, ((0.5, *half), (1.0, *b)))


def by_itself(word):
    """The figures of the line that flies what `word` tells: out from over the pad to where its show begins the figure, that, home."""
    names, stand = [f.name for f in FIGURES], (*_PAD, STOOD_M)
    k = names.index(TOLD[word])
    figure = _OWN.get(word, FIGURES[k])
    if word == 'full tilt':
        return figure, FIGURES[k + 1]
    begins = _left(figure) if isinstance(figure, Looped) else _left(FIGURES[k - 1])      # a loop begins where it ends, at the bottom
    return _between('out', stand, begins), figure, _between('home', _left(figure), stand)


def placed(along, across, up):
    """That place of the runway's frame in the world, m."""
    x, z = airfield.placed(along, across)
    return np.array([x, up, z])


def _circle(figure):
    """A `Circled` as the `Flown` of it."""
    way, (a0, c0) = math.copysign(1.0, figure.turned), figure.middle

    def at(u):
        """(along, across, up) `u` of the way round."""
        a = math.radians(figure.turned) * u
        return a0 + figure.radius * math.sin(a), c0 - figure.radius * math.cos(a), figure.up[0] + (figure.up[1] - figure.up[0]) * u

    def to(u):
        """The way there."""
        a = math.radians(figure.turned) * u
        return way * math.cos(a), way * math.sin(a), 0.0
    n = max(3, round(abs(figure.turned) / EIGHTH_DEG))
    return Flown(figure.name, figure.seconds, tuple((k / n, *at(k / n)) for k in range(1, n + 1)),
                 tuple((k / CIRCLE_WINDOWS, at(k / CIRCLE_WINDOWS), to(k / CIRCLE_WINDOWS), ROUND)
                       for k in range(1, CIRCLE_WINDOWS + 1)))


def _loop(figure):
    """A `Looped` as the `Flown` of it."""
    def at(u):
        """(along, across, up) `u` of the way round."""
        a = math.tau * figure.loops * u
        return (figure.middle[0] + figure.radius * math.sin(a), figure.middle[1], figure.middle[2] - figure.radius * math.cos(a))

    def to(u):
        """The way there."""
        a = math.tau * figure.loops * u
        return math.cos(a), 0.0, math.sin(a)
    n = LOOP_WINDOWS * figure.loops
    return Flown(figure.name, figure.seconds, tuple((k / (2 * n), *at(k / (2 * n))) for k in range(1, 2 * n + 1)),
                 tuple((k / n, at(k / n), to(k / n), UPRIGHT) for k in range(1, n + 1)))


class Craft(NamedTuple):

    """What a line is kept clear for: how high a craft's middle stands, how high its discs are over that, how far from it its
    tips reach, m."""

    stands: float
    discs: float
    reach: float


def own():
    """The quad's (`Craft`), as it is sized."""
    return Craft(quad.SKID_M + quad.FOOT_M, quad.DISC_M - quad.DISC_HALF_M, quad.reach())


def tips(n, launched=0, craft=None):
    """`leasttime.Line`'s tip a node: the `craft`'s, the quad's unless told, LAUNCH_ROOM_M over the floor over its first `launched`."""
    room = np.where(np.arange(n) < launched, LAUNCH_ROOM_M, FLOOR_ROOM_M)
    return np.stack([*(np.full(n, m) for m in craft or own()), room], 1)


def standing(field, over=(), craft=None, room=ROOM_M):
    """What stands on `field` grown by the `craft`'s reach, the quad's unless told, and `room`: `leasttime.Line`'s rods and boxes;
    `over` more rods."""
    reach = (craft or own()).reach
    r = reach + room
    rods = [(x, z, crown + r, high + r) for x, z, high, crown in field.TREES] + list(over)
    car = math.hypot(grounds.CAR_M[0], grounds.CAR_M[2]) / 2.0
    rods += [(x, z, car + r, grounds.CAR_M[1] + r) for x, z, _heading in field.CARS]
    rods += [(x, z, side * math.sqrt(0.5) + r, high + r) for x, z, side, high in field.MASTS]
    boxes = [(x, z, wide / 2.0 + r, deep / 2.0 + r, ridge + r) for x, z, wide, deep, _wall, ridge in field.HOUSES]
    boxes += [(m[0], m[2], h[0] + r, h[2] + r, m[1] + h[1] + r) for hall in field.HALLS
              for m, h in grounds.walls(hall)[0] if m[1] == h[1] and h[1] > reach]
    return rods, boxes


def smooth(places, seconds, at):
    """The rounded way through `places` at `seconds`, read at the times `at`: a line's first guess."""
    t, p = np.array(seconds, float), np.array(places, float)
    m = np.gradient(p, t, axis=0)
    k = np.clip(np.searchsorted(t, at) - 1, 0, len(t) - 2)
    h = (t[k + 1] - t[k])[:, None]
    u = np.clip((at - t[k])[:, None] / h, 0.0, 1.0)
    return ((2 * u ** 3 - 3 * u ** 2 + 1) * p[k] + (u ** 3 - 2 * u ** 2 + u) * h * m[k]
            + (3 * u ** 2 - 2 * u ** 3) * p[k + 1] + (u ** 3 - u ** 2) * h * m[k + 1])


def _piece(figure):
    """A `Flown`'s or a `Turned`'s `leasttime_bounds.Piece`."""
    if isinstance(figure, Flown):
        return bd.Piece(max(LEAST_SPANS, round(figure.seconds / SPAN_S)), figure.seconds)
    turned = bd.Figure(figure.turns, airfield.RUNWAY_RAD + math.pi * figure.back, figure.lean, FIGURE_G * quad.GRAVITY)
    return bd.Piece(max(LEAST_TURN_SPANS, round(figure.seconds / TURN_SPAN_S)), figure.seconds, turned)


def laid_out(limits, figures=FIGURES, from_m=PAD_UP_M):
    """(the `leasttime.Line` of `figures` from `from_m` over the pad to a stand over it, a guess of it), on `limits`."""
    flown = [_circle(f) if isinstance(f, Circled) else _loop(f) if isinstance(f, Looped) else f for f in figures]
    pieces, windows, places, seconds = [_piece(f) for f in flown], [], [(*_PAD, from_m)], [0.0]
    first, began = 0, 0.0
    for figure, piece in zip(flown, pieces):
        through = figure.places if isinstance(figure, Flown) else ((1.0, *figure.end),)
        places += [at for _share, *at in through]
        seconds += [began + share * figure.seconds for share, *_at in through]
        windows += [bd.Window(tuple(placed(*at)), tuple(placed(*way)), half, first + round(share * piece.spans))
                    for share, at, way, half in (figure.crossed if isinstance(figure, Flown) else ())]
        first, began = first + piece.spans, began + figure.seconds
    n = first + 1
    low = np.interp(np.arange(n), [0, RISING, RISEN, n - STOPPING, n - 1], [0.0, 0.0, LOW_M, LOW_M, 0.0])
    x, _y, z = placed(*POLE, 0.0)
    ends = bd.State(placed(*places[0])), bd.State(placed(*places[-1]))
    line = lt.Line(limits, pieces, windows, ends, low, standing(airfield, [(x, z, POLE_ROOM_M, math.inf)]), tips(n, LAUNCHED))
    return line, smooth([placed(*at) for at in places], seconds, line.node_seconds())
