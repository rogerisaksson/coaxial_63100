"""The 700 with its tail rotor gone: told by its nose, flown down on the air its head meets.

    watch = Watch(); watch.step(state, wind, dt)   # None while its tail turns its nose as it should, then its controls
    lame = Lame(state)                            # its way down from there (`watch.down`), its motor's torque its rudder
    answer = lame.step(state, dt)                 # its controls; `lame.torque`, N m, holds its nose
"""
import math

from machine.aircraft import quad
from machine.aircraft.heli700.airframe import (ATT_KD, ATT_KP, BODY_CDA, DISC_M, FOOT_M, GOV_RAD_S, GRAVITY, IDLE_RAD_S, INERTIA, K_TAIL,
                                               K_THRUST, MAIN_GEAR, MASS_KG, RHO, ROLL_KD, ROLL_KP, ROTOR_R, SKID_M, TAIL_M, gyred, inflow_v0,
                                               rotor_drag, rotor_edge)
from machine.aircraft.heli700.steering import steered
from machine.aircraft.helicopter.kit import Answer, so3_error

#: A tail that is to turn the nose so hard, rad/s^2, and gives less than so much of it has that nose fall behind: so far, rad/s, and the tail is gone; asked less, that is forgotten, rad/s^2.
TELLS_RAD_S2, GIVES, BEHIND_RAD_S, FORGETS = 40.0, 0.45, 0.8, 15.0
#: How quickly the gyro's rate is read for how the nose is turned, rad/s.
READS = 80.0
#: The 700 is brought down from where its axis stands so far up, a share.
UPRIGHT = 0.3
#: How fast it glides, sinks on its head's speed held, and goes as it sets down, m/s.
GLIDE_M_S, SINK_M_S, SLOW_M_S, SETTLES_M_S = 11.0, 6.0, 0.9, 0.28
#: How hard it is braked along the ground and down, and reckoned to be, m/s^2.
BRAKES, RECKONED, STOPS = 4.0, 3.0, 4.0
#: Over this, m/s, its way comes round to where it goes, and how quickly, 1/s.
FOLLOWS = (2.0, 4.0)
#: How long it is to have over as it brakes, s.
SPARES_S = 1.0
#: Where it brakes to a stand over the ground, m, what of its governed speed its head must keep, and how near its last speed along it is when it is let down there, times that.
HOLD_M, TIRED, NEARLY = 0.45, 0.62, 1.25
#: The least time it is to lose its height in as it brakes, s.
SOONEST_S = 0.15
#: What sinking faster or slower gives its head, m/s a share of its speed it lacks or has over.
LACKS, OVER = (0.98, 14.0), (1.02, 12.0)
#: The loops: along the ground and down, 1/s; the nose's, 1/s^2 and 1/s.
GOES, FALLS, NOSE_KP, NOSE_KD = 1.2, 5.0, 36.0, 9.0
#: The most its motor turns its nose by, N m at its shaft.
TURNS_NM = 0.9
#: How far it leans at the most, a slope: on the ground, a metre up, and ever; its fin is 10 mm off it.
LEANS = (0.06, 0.42, 0.45)
#: How far its nose is held down as it sets down, and it leans against a drift, slopes.
BOWS, DRIFTS = 0.022, (0.06, 0.03)
#: The least it is borne by, of its weight, and what its collective is kept within.
BORNE, COLLECTIVE = 0.2, (-0.5, 0.9)
#: So low, m, it is down; so slow, m/s and rad/s, for so long, s, it stands.
DOWN_M, QUIET, STANDS_S = 0.012, (0.15, 0.3), 0.5


class Watch:

    """Whether its tail turns its nose as it should, by its gyro alone, and its way `down` (`Lame`) once that does not."""

    def __init__(self):
        self.behind, self.rate, self.tail, self.rest, self.down = 0.0, None, 0.0, 0.0, None

    def step(self, state, wind, dt):
        """The controls of its way down a pass of `dt` s on; None while its tail is whole, or its axis too low to begin."""
        if self.down is None and self.told(state, wind, dt) and float(state['turn'][1][1]) > UPRIGHT:
            self.down = Lame(state, wind)
        return None if self.down is None else self.down.step(state, dt)

    def told(self, state, wind, dt):
        """`dt` s on, on a `state` in a `wind`: whether the nose has ever fallen BEHIND_RAD_S behind its tail."""
        (coll, cyc_p, cyc_r, tail_p), w = state['controls'], float(state['speeds'][0])
        turn, (wx, wy, wz) = state['turn'], map(float, state['spin'])
        u = [float(v) - float(a) for v, a in zip(state['vel'], wind)]
        along = u[0] * float(turn[0][1]) + u[1] * float(turn[1][1]) + u[2] * float(turn[2][1])
        tail = -TAIL_M * K_TAIL * w * w * tail_p / INERTIA[1]
        rest = (rotor_drag(coll, cyc_p, cyc_r, w, along, math.hypot(u[0], u[2])) + gyred((wx, wy, wz), w)[1] - (INERTIA[0] - INERTIA[2]) * wz * wx) / INERTIA[1]
        self.rate, share = wy if self.rate is None else self.rate, min(1.0, READS * dt)
        turned = READS * (wy - self.rate)
        self.rate, self.tail, self.rest = self.rate + share * (wy - self.rate), self.tail + share * (tail - self.tail), self.rest + share * (rest - self.rest)
        gave = (turned - self.rest) * math.copysign(1.0, self.tail)
        lacks = GIVES * abs(self.tail) - gave if abs(self.tail) > TELLS_RAD_S2 else -FORGETS
        behind = max(0.0, self.behind + dt * lacks)
        self.behind = math.inf if behind > BEHIND_RAD_S else behind
        return self.behind > BEHIND_RAD_S


def _normal(v):
    """`v` one long."""
    long = math.sqrt(sum(x * x for x in v)) or 1.0
    return tuple(x / long for x in v)


def _stood(up, way):
    """The frame whose axis is `up` and whose nose lies over `way`, its rows the world's."""
    ahead = way[0], 0.0, way[1]
    off = sum(p * q for p, q in zip(ahead, up))
    nose = _normal(tuple(a - off * u for a, u in zip(ahead, up)))
    side = up[1] * nose[2] - up[2] * nose[1], up[2] * nose[0] - up[0] * nose[2], up[0] * nose[1] - up[1] * nose[0]
    return tuple(zip(side, up, nose))


class Lame:

    """One 700 brought down with no tail, `done` once it stands."""

    def __init__(self, state, wind=(0.0, 0.0, 0.0)):
        (u, _v, w), turn = map(float, state['vel']), state['turn']
        fast = math.hypot(u, w)
        nose = (float(turn[0][2]), float(turn[2][2]))
        self.way = (u / fast, w / fast) if fast > SLOW_M_S + 1.0 else tuple(x / max(1e-9, math.hypot(*nose)) for x in nose)
        self.wind, self.settles, self.torque, self.stands, self.done = tuple(wind), False, 0.0, 0.0, False

    def _asks(self, h, goes, share):
        """(how fast it is to go along its way, how fast to sink), m/s, `h` m up with `share` of its head's speed."""
        over, needs = max(0.0, h - HOLD_M), max(0.0, goes - SLOW_M_S) / RECKONED
        self.settles = self.settles or (h < 2.0 * HOLD_M and (goes < NEARLY * SLOW_M_S or share < TIRED))
        if self.settles:
            return 0.0, SETTLES_M_S + 0.5 * h
        free = SINK_M_S + LACKS[1] * max(0.0, LACKS[0] - share) - OVER[1] * max(0.0, share - OVER[0])
        stops = math.sqrt(2.0 * STOPS * over)
        left = over / SINK_M_S + 0.5 * stops / STOPS
        glides = max(SLOW_M_S, min(GLIDE_M_S, RECKONED * (left - SPARES_S)))
        return glides, min(free, stops, over / max(needs - 0.5, SOONEST_S))

    def _pulls(self, state, h, asks, sinks):
        """(the push it is to have, m/s^2 in the world, the way its axis is to stand)."""
        (u, v, w), (x, z) = map(float, state['vel']), self.way
        drag = 0.5 * RHO * BODY_CDA / MASS_KG * math.sqrt(u * u + v * v + w * w)
        ax, az = (max(-BRAKES, min(BRAKES, GOES * (asks * to - now))) for to, now in ((x, u), (z, w)))
        most = GRAVITY * min(LEANS[2], LEANS[0] + LEANS[1] * h) / max(math.hypot(ax, az), 1e-9)
        push = ax * min(1.0, most) + drag * u, max(BORNE * GRAVITY, FALLS * (-sinks - v) + GRAVITY + drag * v), az * min(1.0, most) + drag * w
        if self.settles:
            bow, aside = BOWS * float(u * x + w * z < 1.5 * SLOW_M_S), max(-DRIFTS[1], min(DRIFTS[1], DRIFTS[0] * (u * z - w * x)))
            return push, _normal((bow * x - aside * z, 1.0, bow * z + aside * x))
        return push, _normal(push)

    def step(self, state, dt):
        """The controls a pass of `dt` s on the `state`."""
        turn, spin, h = state['turn'], [float(x) for x in state['spin']], float(state['h'])
        (u, v, w), speed = map(float, state['vel']), max(IDLE_RAD_S, float(state['speeds'][0]))
        goes, still = math.hypot(u, w), max(abs(u), abs(v), abs(w)) < QUIET[0] and max(map(abs, spin)) < QUIET[1]
        if goes > FOLLOWS[0] and not self.settles:
            to, comes = (u / goes, w / goes), min(1.0, FOLLOWS[1] * dt)
            self.way = _normal(tuple(a + comes * (b - a) for a, b in zip(self.way, to)))
        down = self.settles and h < DOWN_M
        self.stands = (self.stands + dt) * float(down and still)
        self.done = self.done or self.stands > STANDS_S
        if down:
            self.torque = 0.0
            return Answer((speed, speed), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0), self.way, self.wind)
        push, up = self._pulls(state, h, *self._asks(h, goes, speed / GOV_RAD_S))
        er = so3_error(turn, _stood(up, self.way))
        along, thrust = u * turn[0][1] + v * turn[1][1] + w * turn[2][1], MASS_KG * sum(p * float(turn[k][1]) for k, p in enumerate(push))
        over = quad.ground_effect(h, turn[1][1], thrust, SKID_M + FOOT_M, DISC_M, ROTOR_R)
        coll = thrust / (K_THRUST * speed * speed * rotor_edge(math.hypot(u, w), speed) * over) + along / inflow_v0(speed)
        gyre = gyred(spin, speed)
        bends = INERTIA[0] * (ATT_KP * er[0] - ATT_KD * spin[0]) - gyre[0], INERTIA[2] * (ROLL_KP * er[2] - ROLL_KD * spin[2]) - gyre[2]
        cyclic = steered(bends, (ATT_KP / ATT_KD * er[0], ROLL_KP / ROLL_KD * er[2]), spin, speed, lift=max(0.0, thrust), gives=(1.0, 1.0))
        self.torque = max(-TURNS_NM, min(TURNS_NM, INERTIA[1] * (NOSE_KP * er[1] - NOSE_KD * spin[1]) / MAIN_GEAR))
        return Answer((speed, speed), (max(COLLECTIVE[0], min(COLLECTIVE[1], coll)), *cyclic, 0.0), (thrust, 0.0), self.way, self.wind)
