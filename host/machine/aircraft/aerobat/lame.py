"""The aerobat with half its wing gone: told by its roll, home on its side and scraped in on that.

    watch = Watch(); watch.step(state, wind, dt)   # None while it rolls as it should, then its controls
    lame = Lame(state, wind)                       # its way home from there (`watch.down`), by `homed.Way`
    answer = lame.step(state, dt)                  # its propeller's speed and its surfaces; `lame.cut` as its motor is, `lame.done` once it lies

On its side the one half meets the air edge on and lifts nothing, so the one aileron holds it; the fuselage's side and the
propeller bear it. Which half it has is told by how the air on that rolls it. As its tail's tip comes down its motor is cut, its nose
is let down, and it slides on its side till it lies.
"""
import math

from machine import libm
from machine.aircraft.aerobat import homed, torn
from machine.aircraft.aerobat.airframe import (A_DISC, ATT_KD, ATT_KP, FORM, GRAVITY, IDLE_RAD_S, INERTIA, K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW_Q, RHO, ROLL_KD,
                                               ROLL_KP, SIDE_AREA, W_TOP, WING, YAW_KD, YAW_KP, aero_cda, aero_inflow, prop_drag, prop_speed, slipstream)
from machine.aircraft.aerobat.observer import gear_clear, tail_kinematics
from machine.aircraft.aerobatics import ease
from machine.aircraft.besides import Besides
from machine.aircraft.helicopter.kit import Answer, plain
from machine.aircraft.turns import dot
from machine.body.figure import cross

#: A roll nothing of it accounts for, rad/s, at which its wing is gone; how quickly that is read, rad/s.
ODD_RAD_S, ROLLED = 2.5, 60.0
#: How much of that is forgotten, rad/s^2: still, a pascal of the air it flies through, a rad/s it rolls.
FORGETS = 12.0, 0.2, 3.0
#: Nothing of it touches the runway so far off that, m.
OFF_M = 0.05

#: What is left of it, as its law has it: on the one side as on the other.
LEFT = torn.LEFT[1.0]
ROLLS_Q, WEIGHS_N = torn.SHARE * K_ROLL_Q * LEFT.arm / (LEFT.arm + LEFT.off), LEFT.mass * GRAVITY
#: What the wing it has holds its roll back by, N m a m/s it goes and a rad/s it rolls.
DAMPS = WING.q * WING.area * torn.SHARE * libm.sq(0.25 * WING.span)
#: What the air bears it by on its side, N a (m/s)^2 of its way and its slip, and holds it back by, N a (m/s)^2.
BEARS, DRAGS = RHO * SIDE_AREA, 0.5 * RHO * aero_cda()
#: How far out its tail's tip is from the middle it has now, behind that and along its belly, m.
TIP = abs(FORM['tail'][0][0]) + LEFT.off, *FORM['tail'][0][1:]

#: How its way is held, 1/s: along the floor; up, and in over the runway; the most it is pushed along, m/s^2, and the least it is borne by, g.
GOES, RISES, ALONG_MS2, BORNE_G = 2.0, (2.5, 5.0), 11.0, 0.35
#: How quickly what has long rolled it, and loaded its wing, is left out as which half it has is told, 1/s: a wind read wrong is there all the time.
LEFT_OUT = 0.7
#: Which way it goes where it hardly does, m/s, and how much that has to say of where its wing is to point, a share.
AHEAD_M_S, LIES = 3.0, 0.3
#: Slower than so the air has no way through it, m/s; the air through its wing past which its nose goes into that first, and whole, m/s: loaded, that holds its roll.
STILL_M_S, UNLOADS = 0.5, (5.0, 10.0)
#: How far it rolls for at the most, rad.
ROLLS_FOR = 0.6
#: The motor cut: its tip so low, m, is down, or so long after, s; how fast the nose is let down then, rad/s, and how low, rad, as it lies.
TIPPED_M, TIPPED_S, NODS, LIES_RAD = 0.015, 0.35, 1.3, -0.16
#: Slower than so its surfaces have no air then, and faster they have all, m/s.
AIRED_M_S = 2.0, 6.0
#: What of its tail's reach is asked of it, and the most air its propeller blows over that for it alone, Pa.
AUTHORITY, BLOWS_PA = 0.7, 150.0
#: So slow, m/s and rad/s, for so long, s, it lies.
QUIET, LIES_S = (0.15, 0.3), 0.5


def _held(x, most=1.0):
    """`x` within `most` either way."""
    return max(-most, min(most, x))


def _drawn(state, wind):
    """(its rows in the world, its speed, its rates, the air through it, its propeller's speed, the air along its nose and across)."""
    turn, vel, spin = plain(state)
    (_sx, nx, _bx), (_sy, ny, _by), (_sz, nz, _bz) = turn
    u = ux, uy, uz = tuple(v - float(a) for v, a in zip(vel, wind))
    return turn, vel, spin, u, max(IDLE_RAD_S, float(state['speeds'][0])), ux * nx + uy * ny + uz * nz, math.hypot(ux, uz)


def _unit(v):
    """`v` one long."""
    size = math.sqrt(dot(v, v)) or 1.0
    return tuple(x / size for x in v)


def _across(v, nose):
    """What of `v` is across the `nose`."""
    along = dot(v, nose)
    return tuple(x - along * n for x, n in zip(v, nose))


class Watch:

    """Whether it rolls as its ailerons, its propeller and both halves of its wing have it, by its gyro alone; its way `down` (`Lame`) once not."""

    def __init__(self):
        self.rate, self.due, self.odd, self.down = None, 0.0, 0.0, None

    def step(self, state, wind, dt):
        """The controls of its way down a pass of `dt` s on; None while its wing is whole."""
        if self.down is None and self.told(state, wind, dt):
            self.down = Lame(state, wind)
        return None if self.down is None else self.down.step(state, dt)

    def told(self, state, wind, dt):
        """`dt` s on, on a `state` in a `wind`: whether it has rolled ODD_RAD_S that nothing of it whole accounts for."""
        turn, vel, (wx, wy, wz), u, w, along, across = _drawn(state, wind)
        (_pitch, elev, ail, _rud), share, h = state['controls'], aero_inflow(along, across, w), float(state['h'])
        rolls = (K_ROLL_Q * slipstream(along, K_THRUST * w * w * share) * ail - prop_drag(share, elev, ail, w)
                 + WING.moments(u, turn, (0.0, 0.0, 0.0, wx, wy, wz))[1])
        due, part = (rolls - (INERTIA[0] - INERTIA[2]) * wz * wx) / INERTIA[1], min(1.0, ROLLED * dt)
        self.rate = wy if self.rate is None else self.rate
        gave = ROLLED * (wy - self.rate)
        self.rate, self.due = self.rate + part * (wy - self.rate), self.due + part * (due - self.due)
        tail, _falls, tips = tail_kinematics(h, turn, vel, (wx, wy, wz))
        odd = (self.odd + dt * (gave - self.due)) * float(min(tail, tips, gear_clear(h, turn)) > OFF_M)
        still, blown, spun = FORGETS
        less = dt * (still + blown * 0.5 * RHO * libm.sq(max(0.0, along)) + spun * abs(wy))
        self.odd = math.copysign(max(0.0, abs(odd) - less), odd)
        return abs(self.odd) > ODD_RAD_S


class Lame:

    """One aerobat with half its wing brought home, `done` once it lies there."""

    def __init__(self, state, wind=(0.0, 0.0, 0.0)):
        _turn, vel, spin, *_rest = _drawn(state, wind)
        self.wind, self.way, self.other = tuple(wind), homed.Way(), Besides(spin, vel)
        #: Which side its wing stands on, 1 or -1, by what the air on that has rolled it; how that and its roll have long been.
        self.side, self.leans, self.long = 1.0, 0.0, (0.0, 0.0)
        #: How high its nose is as its motor is cut and after, rad; how long that is ago, s.
        self.nosed, self.coasts = 0.0, 0.0
        self.cut, self.lies, self.done = False, 0.0, False

    def _sided(self, u, axes, dt):
        """Which half it has, `dt` s on: the air's push on that rolls it, and nothing else of it goes by that."""
        _span, nose, belly = axes
        now = self.other.swings[1], dot(u, belly) * max(0.0, dot(u, nose))
        rolls, loads = (a - b for a, b in zip(now, self.long))
        self.long = tuple(b + LEFT_OUT * dt * (a - b) for a, b in zip(now, self.long))
        self.leans += dt * rolls * loads
        self.side = math.copysign(1.0, self.leans)

    def _clear(self, turn, at):
        """How far off the floor its tail's tip is, on the side its wing is gone from, m."""
        out, behind, below = TIP
        return at[1] - turn[1][0] * self.side * out + turn[1][1] * behind + turn[1][2] * below

    def _force(self, vel, want, lifts):
        """What it is to be pushed by, N in the world, to go as it is to `want` and `lifts`."""
        (wx, wy, wz), (u, v, w), (ox, oy, oz) = want, vel, self.other.pushes
        px, pz = GOES * (wx - u) - ox, GOES * (wz - w) - oz
        py = max(BORNE_G * GRAVITY, RISES[int(self.way.stage == homed.IN)] * (wy - v) + lifts + GRAVITY - oy)
        less = min(1.0, max(ALONG_MS2, 0.5 * py) / max(math.hypot(px, pz), 1e-9))
        return px * less * LEFT.mass, py * LEFT.mass, pz * less * LEFT.mass

    def _edge(self, force, u, want):
        """(where its nose is to point, where the wing it has, the pull along its nose, N) for the `force`, on its side in the air `u`: the slip that
        bears it with the propeller. Hardly going it hangs on that."""
        fast = math.sqrt(dot(u, u))
        to = tuple(x / fast for x in u) if fast > STILL_M_S else (0.0, 1.0, 0.0)
        along, lift = dot(force, to), _across(force, to)
        size = math.sqrt(dot(lift, lift))
        bears, drags = BEARS * fast * fast, DRAGS * fast * fast
        rise = libm.arctan2(size, along + drags + bears)
        c, s = libm.cos(rise), libm.sin(rise)
        nose = tuple(c * p + s * q / max(size, 1e-9) for p, q in zip(to, lift))
        ahead = _unit((want[0], 0.0, want[2]))
        goes = _unit((u[0] + AHEAD_M_S * ahead[0], 0.0, u[2] + AHEAD_M_S * ahead[2]))
        held, back = _across(_across(force, goes), nose), _across(goes, nose)
        return nose, _unit(tuple(a / WEIGHS_N - LIES * b for a, b in zip(held, back))), (along + drags) * c + size * s

    def _aimed(self, axes, to, level, spin):
        """How it is to be turned about its own axes, rad/s^2, its nose to `to` and its span to `level`."""
        span, nose, belly = axes
        off, level = cross(nose, to), _across(level, nose)
        size = math.sqrt(dot(off, off))
        by = libm.arctan2(size, dot(nose, to)) / size if size > 1e-6 else 0.0
        faces = libm.arctan2(dot(cross(span, level), nose), dot(span, level))
        return (ATT_KP * by * dot(off, span) - ATT_KD * spin[0], ROLL_KP * _held(faces, ROLLS_FOR) - ROLL_KD * spin[1], YAW_KP * by * dot(off, belly) - YAW_KD * spin[2])

    def _slides(self, axes, spin, clear, dt):
        """How it is to be turned with its motor cut, rad/s^2: its wing straight up, its nose let down once its tip is, `clear` m off the floor."""
        (x, _y, z), nose = self.way.along, axes[1]
        self.coasts += dt
        self.nosed = max(LIES_RAD, self.nosed - NODS * dt * float(clear < TIPPED_M or self.coasts > TIPPED_S))
        c = libm.cos(self.nosed)
        return self._aimed(axes, (c * x, libm.sin(self.nosed), c * z), tuple(self.side * a for a in _across((0.0, 1.0, 0.0), nose)), spin)

    def _asks(self, state, axes, u, dt):
        """(how it is to be turned, rad/s^2, and pulled, N) a pass of `dt` s on the `state`, going `u` m/s through the air."""
        turn, vel, spin = plain(state)
        at = tuple(map(float, state['at']))
        clear = self._clear(turn, at)
        if self.cut:
            return self._slides(axes, spin, clear, dt), 0.0
        want, lifts = self.way.step(at, vel, h=float(state['h']), clear=clear)
        to, wing, pull = self._edge(self._force(vel, want, lifts), u, want)
        self.cut, self.nosed = self.way.stage == homed.CUT, libm.arcsin(_held(axes[1][1]))
        loads = ease((abs(dot(u, axes[2])) - UNLOADS[0]) / (UNLOADS[1] - UNLOADS[0]))
        to = _unit(tuple((1.0 - loads) * a + loads * b for a, b in zip(to, _unit(u))))
        return self._aimed(axes, to, tuple(self.side * x for x in wing), spin), (1.0 - loads) * pull * max(0.0, min(1.0, 2.0 * dot(axes[1], to)))

    def _does(self, state, air, rolls):
        """(its propeller's pull, N; what blows over its tail, Pa; what holds its roll back, N m; what it turns itself by, rad/s^2) as its surfaces
        stand and its propeller turns now, in the `air` (that one's speed, the air along its nose and across), as it `rolls`, rad/s."""
        (w, along, across), (_pitch, elev, ail, rud) = air, map(float, state['controls'])
        share = aero_inflow(along, across, w)
        thrust = K_THRUST * w * w * share
        q, drag = max(1.0, slipstream(along, thrust)), prop_drag(share, elev, ail, w) + DAMPS * abs(along) * rolls
        return thrust, q, drag, tuple(t / j for t, j in zip((K_PITCH_Q * q * elev, ROLLS_Q * q * ail - drag, K_YAW_Q * q * rud), LEFT.inertia))

    def _set(self, turns, pulls, air, q, drag):
        """(its propeller's speed, rad/s, its surfaces) for how it is to be turned, rad/s^2, and pulled, N, `q` Pa over its tail and `drag` N m against its roll."""
        _w, along, across = air
        tx, ty, tz = (j * (a - t) for j, a, t in zip(LEFT.inertia, turns, self.other.swings))
        aired = ease((along - AIRED_M_S[0]) / (AIRED_M_S[1] - AIRED_M_S[0])) if self.cut else 1.0
        surfaces = tuple(aired * _held(a) for a in (tx / (K_PITCH_Q * q), (ty + drag) / (ROLLS_Q * q), tz / (K_YAW_Q * q)))
        if self.cut:
            return 0.0, (1.0, *surfaces)
        # its tail is blown for what it is asked; never for its lone aileron, for that it would climb
        needs = min(BLOWS_PA, max(abs(tx) / K_PITCH_Q, abs(tz) / K_YAW_Q) / AUTHORITY) - 0.5 * RHO * libm.sq(max(0.0, along))
        return max(IDLE_RAD_S, min(W_TOP, prop_speed(max(0.0, pulls, A_DISC * needs), along, across))), (1.0, *surfaces)

    def step(self, state, dt):
        """The controls a pass of `dt` s on the `state`."""
        turn, vel, spin, u, *air = _drawn(state, self.wind)
        axes = span, nose, _belly = tuple(zip(*turn))
        thrust, q, drag, own = self._does(state, air, spin[1])
        fast, slip = math.sqrt(dot(u, u)), dot(u, span)
        pulls = tuple((thrust * n - BEARS * fast * slip * s - DRAGS * fast * v) / LEFT.mass - g for n, s, v, g in zip(nose, span, u, (0.0, GRAVITY, 0.0)))
        self.other.step(spin, vel, own, pulls, dt)
        self._sided(u, axes, dt)
        ask, controls = self._set(*self._asks(state, axes, u, dt), air, q, drag)
        still = self.cut and max(map(abs, vel)) < QUIET[0] and max(map(abs, spin)) < QUIET[1]
        self.lies = (self.lies + dt) * float(still)
        self.done = self.done or self.lies > LIES_S
        return Answer((ask, ask), controls, (thrust, 0.0), (self.way.along[2], self.way.along[0]), self.wind)
