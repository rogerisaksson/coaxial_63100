"""The heliquad on three rotors: a part of the fourth gone, it comes home and sets itself down.

    lame = limp.Lame('rod', 0, wind=wind, spot=spot)      # what is lost, its 'rod', its 'blades' or its 'drive', of which rotor, the wind as it was told last, m/s, where its home is, (x, z), m
    lame.step(state, dt)                                  # a pass: a speed a motor, rad/s, the four controls, and what those take of each drive, N m; `lame.done` once it stands there
    law, home = limp.Limp(...), limp.Home(spot)           # ... its two halves: the craft held to a way it `want`s, m/s in the world, and that way

Three rotors hold the lift, the roll and the pitch, whatever they are; the nose is left, and what becomes of that is the lost corner's. One whose blades lie free, near flat, bears as the
air comes up through its disc: as the craft sinks at 2 m/s, or flies the way its shaft leans back from at 6, or as its nose turns, 9 rad/s and no more. One the air alone turns bears too, and asks
for three times that air. One that is bare bears nothing: the craft turns about an axis leant in it, so that the rotor across bears as well and the turning is held at 14 rad/s.
So the lean is held of an axis the craft turns about and not of its own, and what a lost corner bears is told by how the craft is turned by more than its three rotors turn it.
Down, a rotor that nothing drives would turn for a minute yet: all four press the craft on the floor, that one's pitch brakes it, and the one beside it goes down with it, in step.
"""
import functools
from typing import Any

from machine import blas, libm
from machine.aircraft import pitched, pull
from machine.aircraft.helicopter.kit import Answer
from machine.aircraft.heliquad import blades
from machine.aircraft.heliquad.airframe import (BODY_CDA, CANT_C, CANT_S, COLL_RAD, GEAR, GOV_RAD_S, GRAVITY, HEAD, INERTIA, INFLOW_FLOOR, INFLOW_J0, K_DRAG, K_EACH, LINKAGE, MASS_KG, PITCH_PER_RAD, RHO, ROTOR_AT,
                                                ROTOR, ROTORS, SHAFTS, SIDES, TILT, TIP_R, TURN, WAKE_FLOOR_M_S)
from machine.aircraft.heliquad.heads import BESIDE, LOST, SLOW_RAD_S

#: What each rotor bears as the craft stands, N; how much of what a held blade lifts by the air up through its disc a free one does; so much of that air a free one asks, m/s, and one it turns.
SHARE = MASS_KG * GRAVITY / (ROTORS * CANT_C)
_FLAT = blades.FLAT * (GOV_RAD_S / GEAR) * (GOV_RAD_S / GEAR)
FREED = 1.0 / (1.0 - blades.BEHIND * K_EACH * GOV_RAD_S * GOV_RAD_S / COLL_RAD / _FLAT)
FREE_M_S, MILLED_M_S = SHARE / (K_EACH * GOV_RAD_S * GOV_RAD_S) * INFLOW_J0 * PITCH_PER_RAD * GOV_RAD_S / FREED, 5.4
#: The rotor across from each; the speed one that the air turns is held over, a share of the governed.
ACROSS = tuple(next(k for k, row in enumerate(SIDES) if row == (-side, -end)) for side, end in SIDES)
MILLS = 0.62
#: ... and from what share of it down that asks for air, all it needs at MILLS: what it has over is spent first.
ASKS_FROM = 0.95
#: The lean's loop, 1/s^2 and 1/s; the speed's, 1/s, across the floor and up; the most it asks across, m/s^2, and up, down and up.
TURNS_KP, TURNS_KD, GOES, RISES, ACROSS_MOST, UP_MOST = 160.0, 20.0, 0.9, 3.0, 4.0, (-5.0, 8.0)
#: The turning a bare corner is held at, rad/s, and from what share of that on the rotor across bears what of its whole, N; the most of that, and how much more a rad/s over it.
SPUN, FROM, BEARS, MORE = 18.0, 0.35, (42.0, 60.0), 4.0
#: In how long a corner's bearing is told, s, a blade's pitch comes to what it is asked, the thrust goes as it settles; what a corner may be told to bear, N, down and up; how hard a neighbour is
#: kept in step, 1/s.
TOLD_S, COMES_S, SETTLES_S, SEEN_N, STEPS = 0.03, 0.012, 0.25, (-60.0, 120.0), 90.0
#: What a rotor is pitched to of all its drive gives, N m, and the one beside a windmill, that has to come up and down with it.
GIVES_NM, FOLLOWS_NM = 0.9 * pull.I_WEP * ROTOR.kt, 0.5 * pull.I_WEP * ROTOR.kt
#: What a windmilling rotor is asked of its share at the most, and of its whole pitch; what each presses with as that one is braked, N, all four alike: no more than that one can.
MILLED, MILL_PITCH, PRESSES_N = 1.4, 1.2, 40.0


def _made():
    """(what a N of each rotor gives: up the axis, about x, y and z (4, ROTORS); for each that is lost, what turns (lift, pitch, roll, what that one bears) into the four's thrusts)."""
    import numpy as np
    by = np.stack([np.concatenate([[shaft[1]], np.cross(at, shaft)]) for at, shaft in zip(np.array(ROTOR_AT), np.array(SHAFTS))], 1)
    return by, np.stack([blas.inv(np.concatenate([by[[0, 1, 3]], np.eye(ROTORS)[k:k + 1]])) for k in range(ROTORS)])


BY, SOLVED = _made()
#: A pass's input: the frame's turn, its turning, its speed, the wind, the way wanted, which rotor is lost, whether it bears by free blades and whether the air turns it, its own speed as its
#: motor's, how far it is past its neighbour, whether it settles, whether it is braked, and the seconds; what is kept: the turning before, the thrusts, what the lost corner bears, whether a pass
#: was, what is left of the thrust.
I_TURN, I_SPIN, I_VEL, I_WIND, I_WANT, I_LOST, I_FREE, I_MILLS, I_OWN, I_PARTED, I_SETTLES, I_BRAKES, I_DT, TOLD = 0, 9, 12, 15, 18, 21, 25, 26, 27, 28, 29, 30, 31, 32
M_SPIN, M_THRUST, M_CORNER, M_BEGUN, M_LEFT, KEPT = 0, 3, 7, 8, 9, 10


def _crossed(a, b):
    import numpy as np
    return np.stack([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def _axis_np(turning, arms):
    """The axis in the frame the craft is to turn about at `turning` rad/s: leant so far that the rotor across from the lost one, a N of it `arms` N m about x and z, bears more the quicker that is."""
    import numpy as np
    fast, (most, whole) = np.abs(turning), BEARS
    bears = np.minimum(whole, most * np.clip((fast - FROM * SPUN) / ((1.0 - FROM) * SPUN), 0.0, 1.0) + MORE * np.maximum(0.0, fast - SPUN))
    by = np.where(fast > 1.0, turning, 1.0)
    x, z = np.where(fast > 1.0, arms[1] * bears / ((INERTIA[1] - INERTIA[0]) * by), 0.0), np.where(fast > 1.0, arms[0] * bears / ((INERTIA[2] - INERTIA[1]) * by), 0.0)
    long = np.sqrt(x * x + by * by + z * z)
    way = np.where(fast > 1.0, np.copysign(1.0, turning), 1.0) / long
    return np.stack([x * way, by * way, z * way])


def limp_np(mem, inp, out):
    """A pass: `out` the four controls, then the motors' speeds, then what each drive's rotor takes of it, N m."""
    import numpy as np
    turn, spin, vel, wind, want, lost = (inp[I_TURN:I_TURN + 9].reshape(3, 3), inp[I_SPIN:I_SPIN + 3], inp[I_VEL:I_VEL + 3], inp[I_WIND:I_WIND + 3], inp[I_WANT:I_WANT + 3], inp[I_LOST:I_LOST + ROTORS])
    free, mills, own, parted, settles, brakes, dt = (inp[k] for k in (I_FREE, I_MILLS, I_OWN, I_PARTED, I_SETTLES, I_BRAKES, I_DT))
    inertia, by, at, shafts = np.array(INERTIA, dtype=float), np.array(BY), np.array(ROTOR_AT, dtype=float), np.array(SHAFTS, dtype=float)
    beside, across = lost[np.array(BESIDE)], lost[np.array(ACROSS)]
    gone = vel - wind
    u = blas.mm(turn.T, gone)
    # the air along each shaft, m/s: the frame's way through it and its hub's own as that turns
    airs = blas.mm(shafts, u) + (at[:, 1] * shafts[:, 2] - at[:, 2] * shafts[:, 1]) * spin[0] + (at[:, 2] * shafts[:, 0] - at[:, 0] * shafts[:, 2]) * spin[1] + (
        at[:, 0] * shafts[:, 1] - at[:, 1] * shafts[:, 0]) * spin[2]
    turns = _crossed(spin, inertia * spin) + np.array(blades.holds(), dtype=float) * spin                     # what its turning asks of itself, N m
    # what the lost corner bears: free blades', by what the craft is turned by past what the other three do; one that the air turns, what that and its own turning give it
    left = inertia * (spin - mem[M_SPIN:M_SPIN + 3]) / dt + turns - blas.mm(by[1:], (1.0 - lost) * mem[M_THRUST:M_THRUST + ROTORS])
    corner = blas.mm(by, lost)
    seen = (left[0] * corner[1] + left[2] * corner[3]) / (corner[1] * corner[1] + corner[3] * corner[3])
    told = mem[M_CORNER] + np.where(mem[M_BEGUN] > 0.5, dt / TOLD_S, 0.0) * (np.clip(seen, *SEEN_N) - mem[M_CORNER])
    along = np.sum(airs * lost)
    fast = libm.hypot(u[0], u[2])
    edge = 1.0 + (1.0 - INFLOW_FLOOR) * np.minimum(INFLOW_FLOOR, fast / np.maximum(own * TIP_R, WAKE_FLOOR_M_S))
    whole = K_EACH * own * own * edge
    most = np.where((along < 0.0) | (own > MILLS * GOV_RAD_S), pitched.most_np(HEAD._replace(least=MILLS * GOV_RAD_S, b=0.0), 0.0, own, along, edge), 0.0)
    bears = np.where(mills > 0.5, np.clip(np.minimum(most, MILL_PITCH) * whole, 0.0, MILLED * SHARE), np.where(free > 0.5, told, 0.0))
    # the way wanted: the pull it asks, and the axis that is to lie along it
    ask = np.array([GOES, RISES, GOES]) * (want - vel)
    flat = np.minimum(1.0, ACROSS_MOST / np.maximum(1e-9, libm.hypot(ask[0], ask[2])))
    ask = np.stack([ask[0] * flat, np.clip(ask[1], *UP_MOST) + GRAVITY, ask[2] * flat])
    push = MASS_KG * ask + (0.5 * RHO * BODY_CDA * np.sqrt(np.sum(gone * gone))) * gone
    size = np.sqrt(np.sum(push * push))
    axis = _axis_np(spin[1], (blas.mm(by[1], across), blas.mm(by[3], across)))
    off = _crossed(axis, blas.mm(turn.T, push) / size)
    about = np.sum(spin * axis)
    moment = inertia * (TURNS_KP * off - TURNS_KD * (spin - about * axis)) + turns
    asked = np.stack([size / np.maximum(0.5, axis[1]), moment[0], moment[2], bears])
    keeps = np.where(settles > 0.5, np.maximum(0.0, mem[M_LEFT] - dt / SETTLES_S), 1.0)
    thrusts = blas.mm(np.sum(np.array(SOLVED) * lost[:, None, None], 0), asked)
    speeds = np.where((lost + beside) * mills > 0.5, own, GOV_RAD_S)
    gives = np.where(beside * mills > 0.5, FOLLOWS_NM, GIVES_NM) + HEAD.j * (HEAD.least - speeds) / pitched.GIVE_S        # what turns lends nothing: it is to stay in step
    can = K_EACH * speeds * speeds * pitched.most_np(HEAD, gives, speeds, airs * np.copysign(1.0, thrusts), 1.0)
    thrusts = np.where(brakes > 0.5, -np.minimum(PRESSES_N, K_EACH * own * own), np.where(lost > 0.5, bears, np.clip(thrusts, -can, can)) * keeps)
    pulls = thrusts / (K_EACH * speeds * speeds * np.where(mills > 0.5, edge, 1.0))
    pitch = pulls + airs / (INFLOW_J0 * np.maximum(1.0, PITCH_PER_RAD * speeds)) * keeps
    pitch = np.where(lost * (1.0 - mills) > 0.5, 0.0, np.clip(pitch, -LINKAGE, LINKAGE))
    side, end = np.array([row[0] for row in SIDES], dtype=float), np.array([row[1] for row in SIDES], dtype=float)
    out[0:4] = np.stack([0.25 * np.sum(pitch), -0.25 / TILT * np.sum(end * pitch), 0.25 / TILT * np.sum(side * pitch), 0.25 / TURN * np.sum(side * end * pitch)])
    out[4:4 + ROTORS] = np.where(lost * (1.0 - free) > 0.5, 0.0, speeds + beside * mills * STEPS * GEAR * parted)
    out[4 + ROTORS:4 + 2 * ROTORS] = np.where(lost * (1.0 - free) > 0.5, 0.0, K_DRAG * speeds * speeds * pitched.load_np(HEAD, pulls, airs, 1.0, speeds))
    mem[M_SPIN:M_SPIN + 3], mem[M_CORNER], mem[M_BEGUN], mem[M_LEFT] = spin, np.where(mills > 0.5, bears, told), 1.0, keeps
    mem[M_THRUST:M_THRUST + ROTORS] = mem[M_THRUST:M_THRUST + ROTORS] + (thrusts - mem[M_THRUST:M_THRUST + ROTORS]) * np.minimum(1.0, dt / COMES_S)


@functools.cache
def _compiled():
    """`limp_np` compiled."""
    from tools.cores import bodied
    return bodied.on_args(limp_np, 'heliquad_limp', (0, 1, 2))


class Limp:

    """One crippled heliquad held to the way it is told, on its three rotors."""

    def __init__(self, what, k, wind):
        import numpy as np
        self.what, self.k, self.wind = what, k, tuple(float(w) for w in wind)
        self._mem, self._inp, self._out = np.zeros(KEPT), np.zeros(TOLD), np.zeros(4 + 2 * ROTORS)
        self._mem[M_THRUST:M_THRUST + ROTORS], self._mem[M_LEFT] = SHARE, 1.0
        self._inp[I_WIND:I_WIND + 3], self._inp[I_LOST + k] = wind, 1.0
        self._inp[I_FREE], self._inp[I_MILLS] = float(what == 'rod'), float(what == MILLED_BY)

    def built(self, state, dt):
        """The C of `limp_np` built and held now, on a `state`, for passes of `dt` s."""
        self.step(state, (0.0, 0.0, 0.0), dt)
        _compiled().wait(self._mem, self._inp, self._out)

    @property
    def corner(self):
        """What the lost corner bears, N."""
        return float(self._mem[M_CORNER])

    def step(self, state, want, dt, own=GOV_RAD_S, parted=0.0, settles=False, brakes=False):
        """`dt` s of the way `want`, m/s: the lost rotor's `own` speed, as its motor's, rad/s, and how far it is past its neighbour, rad, where the air alone turns it; its thrust let go as it
        `settles`, and then what turns alone where it `brakes`."""
        inp = self._inp
        inp[I_TURN:I_TURN + 9], inp[I_SPIN:I_SPIN + 3], inp[I_VEL:I_VEL + 3], inp[I_WANT:I_WANT + 3] = [c for row in state['turn'] for c in row], state['spin'], state['vel'], want
        inp[I_OWN], inp[I_PARTED], inp[I_SETTLES], inp[I_BRAKES], inp[I_DT] = own, parted, float(settles), float(brakes), dt
        _compiled()(self._mem, inp, self._out)
        out, answer = self._out.tolist(), Answer((), (), (0.0, 0.0), (1.0, 0.0), self.wind)
        told: Any = answer
        told.controls, told.speeds, told.loads = tuple(out[:4]), tuple(out[4:4 + ROTORS]), tuple(out[4 + ROTORS:])
        told.apart = (self.k, BESIDE[self.k]) if self.what == MILLED_BY else ((self.k,) if self.what == 'blades' else ())
        return told


#: What leaves a rotor to the air: its drive, that its belt turns with it yet, so its motor's sensor tells of it.
MILLED_BY = LOST[-1]
#: How fast it goes home, m/s, by what is lost, how much of what is left of its way it goes a second at the most, how it gathers that and lets go of what it has over, m/s^2; how quickly its way
#: turns, rad/s, and what turning of its nose is none.
FAST, NEARS, GATHERS, SHEDS, COMES_ROUND, STILL_RAD_S = {'rod': 9.0, 'drive': 15.0, 'blades': 7.0}, 0.8, 3.0, 5.0, 0.7, 4.0
#: Over what stands about, m, it goes home, and how fast it rises to there at the most, m/s; what windmills cannot stay up there: with so much speed to spare it goes up by that, m/s; else it stays
#: between these, m, and may sink as its corner asks over so much more.
CLEARS_M, RISES_M_S, SPARES_M_S, STAYS_M, SINKS_M = 12.0, 5.0, 3.0, (5.0, 8.0), 5.0
#: How fast that climbs between those, m/s a m it lacks, and at the most, m/s.
CLIMBS = 0.6, 2.0
#: Within how far of its place it comes down, and how far past that it goes on again, m; as fast as this it goes on the way it went, and faster than that over its place, m/s; it does not sink there before it is so near, m, but what
#: windmills from so high, m; how fast it goes there, m/s a m and at the most; how it slows over the floor, m/s and m/s a m, and at the most; so low it settles, m.
OVER_M, PAST_M, GOES_BY, STOPS_BY, STEADY_M, LOWS_M, CREEPS, SLOWS, TOUCHES_M = {'rod': 9.0, 'drive': 9.0, 'blades': 1.5}, 40.0, 7.0, 10.0, 3.0, 4.0, (0.6, 4.0), (0.8, 0.9, 1.2), 0.10
#: What windmills and turns no faster than this, a share of the governed, so low, m, comes down where it is: the one beside it lifts no more than that. What it slows by then, m/s^2.
TIRED, LOW_M, STOPS = 0.25, 7.0, 3.0


class Home:

    """The way home of a crippled heliquad: up over what stands about, off the way it flew or its lost corner bears on, round to its place, down on it."""

    def __init__(self, spot):
        self.spot, self.fast, self.lands, self.settles, self.told = spot, 0.0, False, False, 0.0
        #: The way it goes, (x, z) one long, None till its first pass.
        self.way: Any = None

    def step(self, state, law, dt, own=GOV_RAD_S):
        """The way it wants now, m/s in the world."""
        turn, (u, _v, w), (x, _y, z), h = state['turn'], map(float, state['vel']), state['at'], float(state['h'])
        side_x, side_z, runs, self.told = self.spot[0] - float(x), self.spot[1] - float(z), libm.hypot(u, w), self.told + dt
        far, mills = libm.hypot(side_x, side_z), law.what == MILLED_BY
        to = side_x / max(far, 1e-9), side_z / max(far, 1e-9)
        end = SIDES[law.k][1]
        nose = float(turn[0][2]) * end, float(turn[2][2]) * end
        long = max(1e-9, libm.hypot(*nose))
        good = nose[0] / long, nose[1] / long                                                  # the way its lost corner's shaft leans back from
        if self.way is None:
            self.way, self.fast = ((u / runs, w / runs), runs) if runs > GOES_BY else (good, 0.0)
        meets = (u - law.wind[0]) * good[0] + (w - law.wind[2]) * good[1]
        asks = {'rod': FREE_M_S, 'blades': 0.0}.get(law.what, MILLED_M_S * min(1.0, max(0.0, (ASKS_FROM - own / GOV_RAD_S) / (ASKS_FROM - MILLS))))
        sinks = max(0.0, (asks - CANT_S * meets) / CANT_C)
        if mills and not self.lands and h < LOW_M and own < TIRED * GOV_RAD_S:
            self.spot, self.lands = (float(x) + u * runs / (2.0 * STOPS), float(z) + w * runs / (2.0 * STOPS)), True
        self.lands = far < PAST_M if self.lands else far < OVER_M[law.what] and (mills or runs < STOPS_BY)
        if self.lands:
            return self._down(law, to, far, h, asks)
        return self._on(law, state, (to, far, h, runs), sinks, dt)

    def _on(self, law, state, place, sinks, dt):
        """On its way."""
        (to, far, h, runs), way, mills = place, self.way, law.what == MILLED_BY
        round_ = libm.arctan2(way[1] * to[0] - way[0] * to[1], way[0] * to[0] + way[1] * to[1])
        turning, comes = abs(float(state['spin'][1])) > STILL_RAD_S or law.what == 'blades', dt * min(COMES_ROUND, ACROSS_MOST / max(1.0, self.fast))
        goes = float(self.told > 0.5 or law.what == 'blades') * (round_ if turning else max(-comes, min(comes, round_)))
        c, s, most = libm.cos(goes), libm.sin(goes), min(max(3.0, NEARS * far), FAST[law.what])
        self.way = way[0] * c + way[1] * s, way[1] * c - way[0] * s
        self.fast = min(most, self.fast + GATHERS * dt) if self.fast < most else max(most, self.fast - SHEDS * dt)
        rises = max(-2.0, min(RISES_M_S, CLEARS_M - h))
        if mills:
            (low, high), spare = STAYS_M, min(1.0, max(0.0, (runs - FAST[law.what]) / SPARES_M_S))
            room = min(1.0, max(0.0, (h - low) / SINKS_M))
            up = max(spare * rises, (1.0 - room) * min(CLIMBS[1], max(0.0, CLIMBS[0] * (high - h)))) - (1.0 - spare) * room * sinks
        else:
            up = rises if rises > 0.0 else -sinks
        return self.way[0] * self.fast, up, self.way[1] * self.fast

    def _down(self, law, to, far, h, asks):
        """Down on its place."""
        self.settles = self.settles or h < TOUCHES_M
        (near, most), (least, more, bare) = CREEPS, SLOWS
        goes = min(most, near * far)
        slow = least + more * h
        sinks = min(slow, bare) if law.what == 'blades' else min(slow, asks / CANT_C) if asks > 0.0 else slow
        return to[0] * goes, -sinks * float(far < STEADY_M or (h > LOWS_M and law.what == MILLED_BY)), to[1] * goes


#: So slowly a craft that is down turns and goes, rad/s and m/s, that it stands; for so long, s, it is to.
QUIET, STANDS_S = (0.3, 0.15), 0.5


class Lame:

    """A crippled heliquad from the moment it knows what it lost: home, down, standing for `stands` s, and `done` once no rotor of it turns fast that nothing drives."""

    def __init__(self, what, k, *, wind, spot):
        self.what, self.k, self.stands, self.done = what, k, 0.0, False
        self.law, self.home = Limp(what, k, wind), Home(spot)

    def step(self, state, dt):
        """A pass of `dt` s on the `state`: the four's answer (`Limp.step`)."""
        mills = self.what == MILLED_BY
        own, parted = (state['drives'][self.k], (state.get('parted') or (0.0,) * ROTORS)[self.k]) if mills else (GOV_RAD_S, 0.0)
        stood = self.stands > STANDS_S
        out = self.law.step(state, self.home.step(state, self.law, dt, own), dt, own, parted, self.home.settles, stood and mills)
        (turns, goes), vel = QUIET, state['vel']
        still = self.home.settles and max(abs(float(w)) for w in state['spin']) < turns and max(abs(float(v)) for v in vel) < goes
        self.stands, self.done = (self.stands + dt) * float(still or stood), stood and not (mills and own > SLOW_RAD_S)
        return out


@functools.cache
def _first():
    """A law to build its C by."""
    return Limp('rod', 0, (0.0, 0.0, 0.0))


def ahead(state, dt):
    """The law that flies it home built and held now, on a `state` of it whole, for passes of `dt` s, as `heads.ahead`."""
    _first().built(state, dt)
