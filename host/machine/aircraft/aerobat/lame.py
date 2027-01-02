"""The aerobat with half its wing gone: told by its roll, hung on its propeller, flown home and down.

    watch = Watch(); watch.step(state, wind, dt)   # None while it rolls as it should, then its controls
    lame = Lame(state, wind)                       # its way down from there (`watch.down`)
    answer = lame.step(state, dt)                  # its propeller's speed and its surfaces
"""
import math

from machine import libm
from machine.aircraft.aerobat import torn
from machine.aircraft.aerobat.airframe import (A_DISC, ATT_KD, ATT_KP, FOOT_M, GEAR_TAIL_Z, GRAVITY, IDLE_RAD_S, INERTIA, K_PITCH_Q, K_ROLL_Q, K_THRUST, K_YAW_Q,
                                               RHO, ROLL_KD, ROLL_KP, RUNWAY_RAD, SKID_M, STRUT_Z, W_TOP, WING, YAW_KD, YAW_KP, aero_inflow, prop_drag, prop_speed,
                                               slipstream)
from machine.aircraft.aerobat.observer import gear_clear, tail_kinematics
from machine.aircraft.aerobatics import ease
from machine.aircraft.helicopter.kit import Answer, plain
from machine.aircraft.runway import placed
from machine.aircraft.wingborne import PITCH_REST

#: A roll nothing of it accounts for, rad/s, at which its wing is gone; how quickly that is read, rad/s.
ODD_RAD_S, ROLLED = 2.5, 60.0
#: How much of that is forgotten, rad/s^2: still, a pascal of the air it flies through, a rad/s it rolls.
FORGETS = 12.0, 0.2, 3.0
#: Nothing of it touches the runway so far off that, m.
OFF_M = 0.05

#: What is left of it, as its law has it: on the one side as on the other.
LEFT = torn.LEFT[1.0]
ROLLS_Q = torn.SHARE * K_ROLL_Q * LEFT.arm / (LEFT.arm + LEFT.off)
#: How far its tail wheel is under its middle as it hangs, and out along its belly, m.
TAIL_M, TAIL_OUT_M = -STRUT_Z[0], GEAR_TAIL_Z
#: How quickly what turns it and what pushes it is read off its rates and its speed, rad/s.
SWUNG, PUSHED = 60.0, 10.0

#: How far short of home it is laid down, m, along the runway, its belly the way it runs out then: into the wind, one past so many m/s.
SHORT_M, BLOWS_M_S = 6.0, 0.5
#: How fast it goes home, m/s; how much of its way, and of its height, a second; how it is held to that, 1/s.
HOME_M_S, NEARS, RISES, GOES = 7.0, 0.5, 2.5, 2.0
#: How fast it sinks and rises on its way at the most, m/s, and how high it goes, m, near its place and farther.
CLIMBS, HIGH_M, FAR_M = (-2.0, 4.0), (2.2, 12.0), 30.0
#: How far it leans for its way, and to stop from a faster one, slopes; the least it is borne by, g.
LEANS, BORNE_G = (0.5, 1.2), 0.35
#: Within how far of its place it sinks, m, going no faster, m/s, stood so upright; how fast, m/s, and a metre.
NEAR_M, SLOW_M_S, UPRIGHT, SINKS = 1.0, 1.0, 0.9, (0.12, 0.7)
#: How low its tail wheel is as it is laid down, m, or as the runway bears that, and by how much, m/s^2.
LOW_M, STANDS_M, BORNE = 0.03, 0.12, 1.0
#: ... its belly so near its way, rad, and going no faster, m/s.
FACES, STILL_M_S = 0.2, 0.5
#: How far its tail wheel is kept off the runway then, m; how fast it sinks, at the most and last, m/s.
GAP_M, SINK_M_S = 0.02, (0.65, 0.28)
#: How that is slowed, m/s^2, and held, 1/s; the least its propeller bears, g; how fast its nose may go down, rad/s.
SLOWS, HOLDS, LEAST_G, NODS = 3.0, 7.0, 0.3, 4.0
#: The least its tail is reckoned to be out behind it, m, and its pull to be up, a share.
LEAST_M, LEAST_UP = 0.2, 0.25
#: So low, m, it is down, or so flat and sinking no faster, m/s.
DOWN_M, FLAT, RESTS_M_S = 0.015, 0.34, 0.15
#: Down, its tail is up as it runs faster and on the ground as it runs slower, m/s.
RUNS_M_S = 4.0, 7.0
#: Across its nose faster than so its wing turns it more than its aileron can, m/s: it is let trail.
TRAILS = 4.0, 8.0
#: How hard it is turned about its nose as it hangs, shares of its law's.
TURNS = 0.25, 0.5
#: What of its tail's reach is asked of it, and the most air its propeller blows over that for it alone, Pa.
AUTHORITY, BLOWS_PA = 0.7, 150.0
#: So slow, m/s and rad/s, for so long, s, it stands.
QUIET, STANDS_S = (0.15, 0.3), 0.5


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]


def _held(x, most=1.0):
    """`x` within `most` either way."""
    return max(-most, min(most, x))


def _drawn(state, wind):
    """(its rows in the world, its speed, its rates, the air through it, its propeller's speed, the air along its nose and across)."""
    turn, vel, spin = plain(state)
    (_sx, nx, _bx), (_sy, ny, _by), (_sz, nz, _bz) = turn
    u = ux, uy, uz = tuple(v - float(a) for v, a in zip(vel, wind))
    return turn, vel, spin, u, max(IDLE_RAD_S, float(state['speeds'][0])), ux * nx + uy * ny + uz * nz, math.hypot(ux, uz)


def _read(was, more, now, by, quick, dt):
    """(a rate `was` read as, `dt` s on beside what it is `now`, where its craft changes it `by` itself; what `more` changes it), as `quick` as that, rad/s."""
    off = [a - b for a, b in zip(now, was)]
    return (tuple(w + dt * (b + m + 2.0 * quick * o) for w, b, m, o in zip(was, by, more, off)),
            tuple(m + dt * quick * quick * o for m, o in zip(more, off)))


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

    """One aerobat with half its wing brought down, `done` once it stands."""

    def __init__(self, state, wind=(0.0, 0.0, 0.0)):
        _turn, vel, spin, *_rest = _drawn(state, wind)
        up = -1.0 if wind[0] * libm.sin(RUNWAY_RAD) + wind[2] * libm.cos(RUNWAY_RAD) > BLOWS_M_S else 1.0
        self.way, self.spot = (up * libm.sin(RUNWAY_RAD), 0.0, up * libm.cos(RUNWAY_RAD)), placed(-up * SHORT_M, 0.0)
        self.wind, self.laid, self.down, self.stands, self.done = tuple(wind), False, False, 0.0, False
        #: What its rates and its speed are read as, what turns and pushes it that it does not itself, and what it did itself last.
        self.spun, self.swung, self.went, self.pushed = tuple(spin), (0.0, 0.0, 0.0), tuple(vel), (0.0, 0.0, 0.0)
        self.by, self.pulled = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        self.controls = tuple(map(float, state['controls']))

    def _felt(self, vel, spin, dt):
        """What turns it and what pushes it beside its own propeller and surfaces, `dt` s on."""
        self.spun, self.swung = _read(self.spun, self.swung, spin, self.by, SWUNG, dt)
        self.went, self.pushed = _read(self.went, self.pushed, vel, self.pulled, PUSHED, dt)

    def _wants(self, h, vel, at, upright, clear):
        """(how it is to go, m/s in the world; how far it may lean for that, a slope), its tail wheel `clear` m off the runway."""
        x, z = self.spot[0] - at[0], self.spot[1] - at[2]
        far, runs = math.hypot(x, z), math.hypot(vel[0], vel[2])
        if far < NEAR_M and runs < SLOW_M_S and upright > UPRIGHT:
            return (NEARS * x, -(SINKS[0] + SINKS[1] * max(0.0, clear)), NEARS * z), LEANS[0]
        up = max(CLIMBS[0], min(CLIMBS[1], RISES * (HIGH_M[int(far > FAR_M)] - h)))
        fast = min(HOME_M_S, NEARS * far) * float(runs < HOME_M_S + 2.0 * SLOW_M_S) / max(far, 1e-9)
        return (x * fast, up, z * fast), LEANS[int(runs > HOME_M_S + SLOW_M_S)]

    def _hung(self, vel, want, leans):
        """(where its nose is to point, the push it is to have, m/s^2), hung on its propeller and going as it `want`s."""
        px, pz = GOES * (want[0] - vel[0]) - self.pushed[0], GOES * (want[2] - vel[2]) - self.pushed[2]
        py = max(BORNE_G * GRAVITY, RISES * (want[1] - vel[1]) + GRAVITY - self.pushed[1])
        less = min(1.0, leans * py / max(math.hypot(px, pz), 1e-9))
        push = px * less, py, pz * less
        size = math.sqrt(_dot(push, push))
        return tuple(x / size for x in push), push

    def _laid(self, h, vel, nose):
        """(how far its nose is to be over, rad, how fast that goes, rad/s, the pull along it, m/s^2): as low as its middle is its nose
        is down, its tail wheel GAP_M off the runway."""
        lean = libm.arctan2(TAIL_OUT_M, TAIL_M) + libm.arccos(_held((h + SKID_M + FOOT_M - GAP_M) / math.hypot(TAIL_M, TAIL_OUT_M)))
        nods = -vel[1] / max(LEAST_M, TAIL_M * libm.sin(lean) - TAIL_OUT_M * libm.cos(lean))
        most, last = SINK_M_S
        sinks = min(most, math.sqrt(last * last + 2.0 * SLOWS * max(0.0, h)))
        pull = max(LEAST_G * GRAVITY, GRAVITY + HOLDS * (-sinks - vel[1]) - self.pushed[1])
        return min(PITCH_REST, lean), max(0.0, min(NODS, nods)), pull / max(LEAST_UP, nose)

    def _rolled_out(self, along):
        """How far its nose is to be over as it rolls out at `along` m/s, rad."""
        return PITCH_REST + (0.5 * math.pi - PITCH_REST) * ease((along - RUNS_M_S[0]) / (RUNS_M_S[1] - RUNS_M_S[0]))

    def _turns(self, axes, up, u, nods, spin):
        """How it is to be turned about its own axes, rad/s^2: its nose to `up`, going down by `nods` rad/s, and its span level."""
        span, nose, belly = axes
        off = _cross(nose, up)
        size = math.sqrt(_dot(off, off))
        by = libm.arctan2(size, _dot(nose, up)) / size if size > 1e-6 else 0.0
        level = self.way[2], 0.0, -self.way[0]                                  # its span, hung with its belly its way or laid down
        faces = libm.arctan2(_dot(_cross(span, level), nose), _dot(span, level))
        trails = 1.0 - min(1.0, max(0.0, (math.hypot(_dot(u, span), _dot(u, belly)) - TRAILS[0]) / (TRAILS[1] - TRAILS[0])))
        kp, kd = (ROLL_KP, ROLL_KD) if self.laid else (trails * TURNS[0] * ROLL_KP, TURNS[1] * ROLL_KD)
        return (ATT_KP * by * _dot(off, span) + ATT_KD * (nods - spin[0]), kp * (faces if self.laid else _held(faces)) - kd * spin[1],
                YAW_KP * by * _dot(off, belly) - YAW_KD * spin[2]), faces

    def _asks(self, axes, h, vel, at, along, clear):
        """(where its nose is to point, how fast it is to go down, rad/s, the pull along it, N)."""
        nose, nods = axes[1], 0.0
        if not self.laid:
            up, push = self._hung(vel, *self._wants(h, vel, at, nose[1], clear))
            return up, nods, LEFT.mass * max(0.0, _dot(push, nose))
        if self.down:
            lean, pull = self._rolled_out(along), 0.0
        else:
            lean, nods, pull = self._laid(h, vel, nose[1])
            self.down = h < DOWN_M or (nose[1] < FLAT and vel[1] > -RESTS_M_S)
        return (self.way[0] * libm.sin(lean), libm.cos(lean), self.way[2] * libm.sin(lean)), nods, LEFT.mass * pull

    def _set(self, turns, pulls, w, along, across):
        """(its propeller's speed, rad/s, its surfaces, the pull that gives, N) for how it is to be turned, rad/s^2, and pulled, N."""
        share = aero_inflow(along, across, w)
        thrust = K_THRUST * w * w * share
        q, drag, less = max(1.0, slipstream(along, thrust)), prop_drag(share, self.controls[1], self.controls[2], w), (0.0, 0.0, 0.0) if self.down else self.swung
        tx, ty, tz = (j * (a - t) for j, a, t in zip(LEFT.inertia, turns, less))
        elev, ail, rud = _held(tx / (K_PITCH_Q * q)), _held((ty + drag) / (ROLLS_Q * q)), _held(tz / (K_YAW_Q * q))
        # its tail is blown for what it is asked; never for its lone aileron, for that it would climb
        needs = min(BLOWS_PA, max(abs(tx) / K_PITCH_Q, abs(tz) / K_YAW_Q) / AUTHORITY) - 0.5 * RHO * libm.sq(max(0.0, along))
        pulls = pulls if self.down else max(pulls, A_DISC * needs)
        self.controls = 1.0, elev, ail, rud
        self.by = tuple(t / j for t, j in zip((K_PITCH_Q * q * elev, ROLLS_Q * q * ail - drag, K_YAW_Q * q * rud), LEFT.inertia))
        return max(IDLE_RAD_S, min(W_TOP, prop_speed(pulls, along, across))), self.controls, thrust

    def step(self, state, dt):
        """The controls a pass of `dt` s on the `state`."""
        turn, vel, spin, u, w, along, across = _drawn(state, self.wind)
        at, h = tuple(map(float, state['at'])), float(state['h'])
        axes = _span, nose, belly = tuple(zip(*turn))
        self._felt(vel, spin, dt)
        clear = h + SKID_M - TAIL_M * nose[1] + TAIL_OUT_M * belly[1]
        up, nods, pulls = self._asks(axes, h, vel, at, along, clear)
        turns, faces = self._turns(axes, up, u, nods, spin)
        low = clear < LOW_M or (clear < STANDS_M and self.pushed[1] > BORNE)
        self.laid = self.laid or (low and abs(faces) < FACES and math.hypot(vel[0], vel[2]) < STILL_M_S)
        ask, controls, thrust = self._set(turns, pulls, w, along, across)
        self.pulled = tuple(thrust * n / LEFT.mass - g for n, g in zip(nose, (0.0, GRAVITY, 0.0)))
        still = self.down and max(map(abs, vel)) < QUIET[0] and max(map(abs, spin)) < QUIET[1]
        self.stands = (self.stands + dt) * float(still)
        self.done = self.done or self.stands > STANDS_S
        return Answer((ask, ask), controls, (thrust, 0.0), (self.way[2], self.way[0]), self.wind)
