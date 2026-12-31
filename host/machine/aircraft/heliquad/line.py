"""The heliquad's lines of signed pull: what it does by time, laid to where that takes it.

    rows, ends = line.kept('show')            # a kept line as its law is told it, a row every TICK_S, and when each figure ends
    card = line.stages('show')                # its figures as a card's rows (`aerobatics.fly`)
    plan = line.laid(pieces, at, nose)        # ... any pieces' from a stand

The craft's thrust goes either way, so a place alone does not say how the craft stands there: thrown to one side it brakes with its
blades turned over, its frame as it was. So a line is told by what the craft does. A `Piece` is flown on two accelerations,
one after the other, each with the thrust's sign: the rotors' axis stands along what that takes against gravity, or against
it, and goes from one to the next the shortest way, its nose carried along, turned besides about the axis at `nose`. A piece
spun or rocked turns its axis about the frame's own way instead, its thrust the axis's share of what holds the craft up. The
table is that laid out: the thrust with the air it climbs through, the drag, the push of a pitch, step by step to where the
craft then is - so what a line tells is what the craft can fly, and nothing in it is a miss to make good.

The stage's axes: x right along the runway as the spectator sees it, y up, z toward them, from home on the floor.
The pieces are solved (`tools.sim.heliquad_lines`) and kept in `line_rows`; what they are laid to is this plant's own, so they are solved anew where it changes.
"""
import functools
import math
from typing import NamedTuple

from machine import libm
from machine.aircraft import aerobatics, pitched, pull, runway
from machine.aircraft.heliquad import blades
from machine.aircraft.heliquad.airframe import (BODY_CDA, GOV_RAD_S, GRAVITY, HEAD, INERTIA, K_THRUST, MANIFEST, MASS_KG, RHO, ROTOR,
                                                FOOT_M, K_PITCH, K_ROLL, K_YAW, PUSH, SKID_M, TILT, TURN, inflow_v0)
from machine.aircraft.heliquad.line_rows import LINES
from machine.aircraft.planned import dot
from machine.body.figure import cross
from machine.carried import carrying

#: A table's row, s: the law's own tick.
TICK_S = 0.002
#: What a line asks of the drives at the most: their rotors held at their one speed, none let slow, on this share of war emergency's amps. A line laid on its thrust alone asked
#: twice what they have wherever it climbed fast: they sank to a tenth of their speed, and the craft fell out of its third figure.
LADEN = 0.85
HELD, GIVES = HEAD._replace(least=GOV_RAD_S), pull.given(GOV_RAD_S, pull.FULL_VOLTS, LADEN * pull.I_WEP, ROTOR)
#: The most of the collective's whole pitch a line asks for thrust, climbing through its own air; what is left turns the frame.
STICK = 1.12
#: The nose comes to a piece's turn at this, rad/s^2: two thirds of what the four rotors' lean gives it.
NOSE_RAD_S2 = 26.0
#: A piece that is spun or rocked lets go of what the last one asked in this, s: the servos' own way from one end to the other and half that again.
LET_GO_S = 0.07
#: The thrust of a unit of the pitch along the axis, m/s^2, the climb that takes one, m/s, the drag a (m/s)^2, 1/m.
PULL = K_THRUST * GOV_RAD_S * GOV_RAD_S / MASS_KG
CLIMB = inflow_v0(GOV_RAD_S)
DRAG = 0.5 * RHO * BODY_CDA / MASS_KG
#: The stage's axes in the world, a column each.
_S, _C = libm.sin(runway.RUNWAY_RAD), libm.cos(runway.RUNWAY_RAD)
STAGE = ((_S, 0.0, -_C), (0.0, 1.0, 0.0), (_C, 0.0, _S))
#: Where the frame's middle stands over the floor on its feet, m.
STANDS_M = SKID_M + FOOT_M
#: Where a show begins, on the pad before the spectator (`runway.PAD`), and how its nose stands there, rad from toward them: along the world's own z, as a craft is set down.
START, NOSE = (runway.PAD_AT[0], STANDS_M, -runway.PAD_AT[1]), 0.5 * math.pi - runway.RUNWAY_RAD


class Piece(NamedTuple):

    """A figure of a line: its name; its seconds; its accelerations one after the other, m/s^2, the stage's axes, turned as it
    goes by `bend` rad/s about each; the thrust's sign on each; the `ramps`, the seconds the axis goes over in, onto the first and
    between them; where between them that is, of its time; its nose's turn about the axis, rad/s, and the share of its time
    that is held for. `spun` (about the frame's x, about its z, turns or rad, beats, the thrust's gain, rad): its axis turned so
    many turns that way, or rocked so many rad so many beats, first brought that many rad round to where it turns or rocks."""

    name: str
    seconds: float
    first: tuple
    second: tuple
    signs: tuple = (1.0, 1.0)
    ramps: tuple = (0.17, 0.06)
    split: float = 0.5
    bend: tuple = (0.0, 0.0, 0.0)
    nose: tuple = (0.0, 1.0)
    spun: tuple = ()


def eased(x):
    """The share of a turn come over at `x` of its time: no turning and no torque at either end."""
    x = min(1.0, max(0.0, x))
    return x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)


def gone(x):
    """What `eased` has come to in all by `x`: half of its time at its end, all of it from there on."""
    y = min(1.0, max(0.0, x))
    return y * y * y * y * (2.5 - 3.0 * y + y * y) + max(0.0, x - 1.0)


def unit(a):
    """`a`, a long."""
    size = math.sqrt(dot(a, a))
    return a[0] / size, a[1] / size, a[2] / size


def about(axis, angle, v):
    """`v` turned `angle` rad about the unit `axis`."""
    c, s = libm.cos(angle), libm.sin(angle)
    x, k = cross(axis, v), dot(axis, v) * (1.0 - c)
    return tuple(c * p + s * q + k * r for p, q, r in zip(v, x, axis))


def between(a, b, share):
    """The unit `share` of the shortest way from `a` to `b`."""
    c = min(1.0, max(-1.0, dot(a, b)))
    n = cross(a, b)
    size = math.sqrt(dot(n, n))
    return b if size < 1e-9 else about((n[0] / size, n[1] / size, n[2] / size), share * libm.arctan2(size, c), a)


def held(a, sign):
    """The axis that gives the acceleration `a` against gravity by a thrust of that `sign`."""
    return unit((sign * a[0], sign * (a[1] + GRAVITY), sign * a[2]))


def _bent(piece, a, t):
    """The acceleration `a` of `piece` as it has turned by `t`."""
    size = math.sqrt(dot(piece.bend, piece.bend))
    return a if size == 0.0 else about(tuple(v / size for v in piece.bend), size * t, a)


def _spun(piece, frame, t):
    """(the axis, the thrust's gain) of a piece spun or rocked, `t` s in, from the `frame` (right, up, ahead) it began in."""
    x, z, much, beats, gain, over, first, last = piece.spun
    right, up, ahead = frame
    n = unit(tuple(x * p + z * q for p, q in zip(right, ahead)))
    into, d = piece.ramps[0], piece.seconds
    if beats:
        swell, swing = eased(t / into) * eased((d - t) / into), libm.cos(math.tau * beats * max(0.0, min(1.0, (t - first) / (d - first - last))))
        kick = gain * swing * swing * swing * swing                                        # thrown up at its swing's ends, it falls between them: held up evenly it seemed to weigh nothing
        return about(n, over * eased(t / into) + much * swell * swing, up), 1.0 + (kick - 1.0) * swell
    rate = (math.tau * much + over) / (d - into)
    angle = rate * into * (gone(t / into) - gone((t - d + into) / into))
    return about(n, angle, up), 1.0 + (gain - 1.0) * eased(t / into) * eased((d - t) / into)


def _asked(piece, was, frame, t):
    """(the acceleration asked, the axis, the thrust's gain) `t` s into `piece`, the last one's left at `was` (its acceleration,
    its axis)."""
    over, mid = piece.ramps
    if piece.spun:                                         # its axis goes over in all of that; what the last one asked is let go at once, or it is flung aside by it
        over = min(over, LET_GO_S)
    on, late = eased(t / over), eased((t - piece.split * piece.seconds + 0.5 * mid) / mid)
    a, b = _bent(piece, piece.first, t), _bent(piece, piece.second, t)
    acc = tuple((r + (p - r) * on) * (1.0 - late) + q * late for r, p, q in zip(was[0], a, b))
    if piece.spun:
        return (acc, *_spun(piece, frame, t))
    axis = between(was[1], held(a, piece.signs[0]), on)
    return acc, axis if late <= 0.0 else between(axis, held(b, piece.signs[1]), late), 1.0


def _most(along):
    """The most thrust, m/s^2, the craft going `along` m/s the way it pulls: what STICK gives through that air, or what the drives hold there."""
    return PULL * min(STICK - along / CLIMB, pitched.most(HELD, GIVES, GOV_RAD_S, along, 1.0))


def _thrust(acc, vel, axis, gain, turned=0.0):
    """The thrust along `axis`, m/s^2, for the acceleration `acc` at `vel`: no more than there is (`_most`), less the `turned` the rotors that turn the frame give besides."""
    k = DRAG * math.sqrt(dot(vel, vel))
    want = gain * dot((acc[0] + k * vel[0], acc[1] + GRAVITY + k * vel[1], acc[2] + k * vel[2]), axis)
    through = dot(vel, axis)
    return max(-max(0.0, _most(-through) - turned), min(max(0.0, _most(through) - turned), want))


class Flown:

    """A line laid as far as it is: where the craft is, how it stands and turns, a row a `tick`."""

    def __init__(self, at, nose, tick=TICK_S):
        s, c = libm.sin(nose), libm.cos(nose)
        self.tick = tick
        self.at, self.vel, self.nosing = tuple(at), (0.0, 0.0, 0.0), 0.0
        self.frame = ((c, 0.0, -s), (0.0, 1.0, 0.0), (s, 0.0, c))
        self.was = ((0.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        self.rows: dict = {name: [] for name in ('at', 'vel', 'frame', 'lift')}
        self.ends: list = []

    def copied(self, tick=None):
        """One like it to fly on from here, by itself, at `tick` or its own: of what it has laid only what the next step reads."""
        other = Flown(self.at, 0.0, tick or self.tick)
        other.vel, other.nosing, other.frame, other.was = self.vel, self.nosing, self.frame, self.was
        if other.tick == self.tick:
            other.rows = {name: laid_[-3:] for name, laid_ in self.rows.items()}
        return other

    def fly(self, piece):
        """`piece` flown on from there: its rows laid, its end kept."""
        dt, rows = self.tick, self.rows
        count, began, (rate, share) = max(1, int(round(piece.seconds / dt))), self.frame, piece.nose
        for k in range(count):
            acc, axis, gain = _asked(piece, self.was, began, k * dt)
            self._stood(axis, rate * float(k < share * count))
            (push, turned), (_right, _up, ahead) = self._turning(), self.frame
            lift = _thrust(acc, self.vel, axis, gain, turned)
            for column, value in zip(rows.values(), (self.at, self.vel, self.frame, lift)):
                column.append(value)
            slow = DRAG * math.sqrt(dot(self.vel, self.vel))
            a = tuple(lift * u + push * p - slow * v - g for u, p, v, g in zip(axis, ahead, self.vel, (0.0, GRAVITY, 0.0)))
            self.at = tuple(p + dt * v + 0.5 * dt * dt * w for p, v, w in zip(self.at, self.vel, a))
            self.vel = tuple(v + dt * w for v, w in zip(self.vel, a))
        acc, axis, _gain = _asked(piece, self.was, began, piece.seconds)
        self.was = (acc, axis)
        self.ends.append((piece.name, len(rows['at']) * dt))
        return self

    def _stood(self, axis, nose):
        """The frame's axis brought to `axis` the shortest way, its nose turned on about it toward `nose` rad/s."""
        most = NOSE_RAD_S2 * self.tick
        self.nosing += max(-most, min(most, nose - self.nosing))
        right, up, _ahead = self.frame
        n = cross(up, axis)
        size = math.sqrt(dot(n, n))
        if size > 1e-12:
            right = about((n[0] / size, n[1] / size, n[2] / size), libm.arctan2(size, dot(up, axis)), right)
        right = about(axis, self.nosing * self.tick, right)
        off = dot(right, axis)
        right = unit(tuple(r - off * u for r, u in zip(right, axis)))
        self.frame = (right, axis, cross(right, axis))

    def _turning(self):
        """(what the pitch that turns the frame as it has turned pushes it ahead by, what the rotor that gives the most to its turning pulls for that), m/s^2."""
        frames = self.rows['frame']
        if len(frames) < 3:
            return 0.0, 0.0
        now, then = _spin(frames[-2], frames[-1], self.tick), _spin(frames[-3], frames[-2], self.tick)
        (wx, wy, wz), (jx, jy, jz), (_right, up, ahead), (by_pull, by_air) = now, INERTIA, frames[-1], blades.backs()
        # what the frame's turn changes by, what the bent blades hold it back by, and what those turn the nose up by at speed: the discs' own way as it turns is air to them, no pull
        about_x, about_y, about_z = (j * (w - was) / self.tick + held * w - gyro for j, w, was, held, gyro in zip(
            INERTIA, now, then, blades.holds(), ((jy - jz) * wy * wz, (jz - jx) * wz * wx, (jx - jy) * wx * wy)))
        about_x += dot(self.vel, ahead) * (by_pull * MASS_KG * self.rows['lift'][-1] + by_air * dot(self.vel, up))
        whole = PULL / (GOV_RAD_S * GOV_RAD_S)
        return PUSH * about_x, whole * (TILT * (abs(about_x) / K_PITCH + abs(about_z) / K_ROLL) + TURN * abs(about_y) / K_YAW)


def _spin(a, b, tick=TICK_S):
    """The frame's turning from its axes `a` to `b` a `tick` on, rad/s, about its own: small enough to be its sine."""
    rate = 0.5 / tick
    return (rate * (dot(a[2], b[1]) - dot(a[1], b[2])), rate * (dot(a[0], b[2]) - dot(a[2], b[0])),
            rate * (dot(a[1], b[0]) - dot(a[0], b[1])))


def laid(pieces, at, nose):
    """The line of `pieces` from a stand at `at`, the stage's axes, its nose `nose` rad from toward the spectator: the arrays
    'at', 'vel', 'turn' (its frame in the world, a row an axis of the world's), 'spin' and 'more' (its turning and what that
    changes by, its own axes), 'lift' (m/s^2 along its axis), and 'ends' [(a figure's name, the seconds it ends at)]."""
    flown = Flown(at, nose)
    for piece in pieces:
        flown.fly(piece)
    return tabled(flown)


def _turnings(frames):
    """(the turning of a frame that stands as `frames` (right, up, ahead) a tick, rad/s, what that changes by, rad/s^2), about its own axes."""
    import numpy as np
    spin = np.array([_spin(a, b) for a, b in zip(frames[:1] + frames[:-1], frames)])
    more = np.zeros_like(spin)
    more[1:-1] = (spin[2:] - spin[:-2]) / (2.0 * TICK_S)
    return spin, more


def arrayed(at, vel, frames, lift, ends):
    """A line told a tick in the world's axes - where the middle is, its speed, its frame (right, up, ahead), its thrust -, with its figures' `ends`, as arrays (`laid`)."""
    import numpy as np
    spin, more = _turnings(frames)
    return {'at': np.array(at), 'vel': np.array(vel), 'turn': np.array(frames).transpose(0, 2, 1), 'spin': spin, 'more': more, 'lift': np.array(lift), 'ends': list(ends)}


def tabled(flown):
    """A line as far as it is `flown` as arrays, the world's axes."""
    import numpy as np
    rows, stage = flown.rows, np.array(STAGE)
    frames = np.array(rows['frame'])                       # a row an axis of the frame, in the stage's
    spin, more = _turnings(rows['frame'])
    turn = np.stack([sum(stage[i, k] * frames[:, :, k] for k in range(3)) for i in range(3)], 1)

    def world(v):
        return np.stack([sum(stage[i, k] * v[:, k] for k in range(3)) for i in range(3)], 1)
    return {'at': world(np.array(rows['at'])), 'vel': world(np.array(rows['vel'])), 'turn': turn, 'spin': spin, 'more': more,
            'lift': np.array(rows['lift']), 'ends': list(flown.ends)}


#: How far ahead of a pass a line's thrust and its turning's change are read, in its ticks: what the servos take to follow; and how long a lean for a miss lasts, s, that is laid by the most the
#: line pulls meanwhile.
LEAD, LEANS_S = 3, 0.1


def told(table):
    """A line's `table` as its law is told it, a row a tick (`heliquad.step.T_AT` on): the place, the speed, the frame and its
    turning as they are, what that changes by and the thrust LEAD ticks on, and the most thrust there is from then on in LEANS_S."""
    import numpy as np
    n = len(table['lift'])
    on, lift = np.minimum(np.arange(n) + LEAD, n - 1), np.abs(table['lift'])
    soon = np.max([lift[np.minimum(on + k, n - 1)] for k in range(int(round(LEANS_S / TICK_S)))], axis=0)
    return np.concatenate([table['at'], table['vel'], table['turn'].reshape(n, 9), table['spin'], table['more'][on],
                           table['lift'][on][:, None], soon[:, None]], 1)


@functools.lru_cache(maxsize=None)
def kept(name):
    """(the kept line `name` from its pad as its law is told it (`told`), the seconds each of its figures ends at)."""
    table = laid([Piece(*row) for row in LINES[name]], START, NOSE)
    return told(table), tuple(end for _name, end in table['ends'])


def _stage(route, now, name, k):
    """The row for `now` of the kept line `name`'s figure `k`: a stand's at the line's own height, and the line it is told from the tick it has come to by the line's own clock."""
    if not k:
        route['line'] = route['at']
    rows, _ends = kept(name)
    tick = min(len(rows) - 1, max(0, int(round((now - route['line']) / TICK_S))))
    return dict(aerobatics.HOVER, height=float(rows[tick, 1]) - STANDS_M, x=runway.PAD[0], z=runway.PAD[1], told={'rows': rows, 'k': tick})


def stages(name):
    """The kept line `name` as a card's rows, a figure each: (its name, its giver, that carries what lays its line, its seconds, 0 s eased in, waits for nothing)."""
    lays = functools.partial(kept, name)
    return tuple((row[0], carrying(functools.partial(_stage, name=name, k=k), lays=lays), row[1], 0.0, '') for k, row in enumerate(LINES[name]))


#: What the craft flies: its text's rows on the pad, its line among them.
CARD = aerobatics.carded(MANIFEST['routines']['heliquad_3d'], stages)
