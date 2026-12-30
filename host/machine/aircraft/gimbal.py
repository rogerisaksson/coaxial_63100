"""A camera on a stabilised gimbal: its sight the world's, leant a little into a turn.

    aim = gimbal.step(aim, turn, vel, dt)        # (pan, tilt, roll), rad, a step on
    seat = gimbal.seated('heliquad')             # how a craft's own camera is seated, the crafts' shared one where it has none
    aim = gimbal.step(aim, turn, vel, dt, seat)
    eye = gimbal.lens(at, turn, seat.mount)      # where the lens is, m
    rolled, panned, tilted = gimbal.motors(turn, aim)       # how far its three motors stand for it, out in, rad

Three axes - none lags what it is asked: the pan and the tilt after the way the frame
goes, its speed over the ground and its climb, FOLLOW a second - at rest after its nose, as far
as it stands upright: on its side or its back it has no nose over the ground, and the sight
keeps its own. The tilt looks TILT under that way, within its axis' ends. Under way the sight
takes a share of the frame's lean across its way: looked into the turn, rolled with it - at
rest none, the horizon level.

A seat of a craft's own says how far under its way it looks, or over it, what share of the frame's lean ahead it takes - so that a spurt
is felt -, and how far its motors go: past that the frame carries the sight along, as it does a real one's.
"""
import math
from typing import NamedTuple

from machine import libm
from machine.aircraft import compile as aircraft_compile

_GM = aircraft_compile.part('gimbal')
MOUNT = _GM['mount']
FOLLOW, NOSE_M_S, TILT = _GM['follow'], _GM['nose_m_s'], _GM['tilt']
TILTS = _GM['tilts']
LOOK, LEAN, MOST, LEAN_M_S = _GM['look'], _GM['lean'], _GM['most'], _GM['lean_m_s']
REST = (0.0, -TILT, 0.0)


class Seat(NamedTuple):

    """How a craft's camera is seated: where, m in its frame; how far under its way it looks, rad, what share of the frame's lean ahead it takes, and how
    far its three motors go, ((low, high) rad of the roll's, the pan's and the tilt's), or None, any way."""

    mount: tuple = MOUNT
    tilt: float = TILT
    bow: float = 0.0
    ends: tuple | None = None


#: The crafts' shared one, and those of the crafts that have their own.
SHARED, SEATS = Seat(), {name: Seat(**seat) for name, seat in _GM['seats'].items()}


def seated(craft):
    """How the camera of the `craft` of that name is seated."""
    return SEATS.get(craft, SHARED)


def step(aim, turn, vel, dt, seat=SHARED):
    """The sight `dt` s on, (pan, rad about up from z toward x; tilt, rad over the horizon;
    roll, rad, leant to the side a growing pan looks to): `aim` come round to the way the
    frame goes - `vel`, m/s, and its nose, `turn`'s z -, and to its shares of the frame's
    lean across that way, the rotors' axis off up to that side of it, and ahead."""
    pan, tilt, roll = aim
    speed = math.hypot(float(vel[0]), float(vel[2]))
    upright, fast = NOSE_M_S * max(0.0, float(turn[1][1])), speed / NOSE_M_S
    x = fast * float(vel[0]) + upright * float(turn[0][2])
    z = fast * float(vel[2]) + upright * float(turn[2][2])
    firm, share = math.hypot(x, z), -libm.expm1(-FOLLOW * dt)
    ahead = libm.arcsin(max(-1.0, min(1.0, (float(turn[0][1]) * x + float(turn[2][1]) * z) / (firm + 1e-9))))
    bow = max(-MOST, min(MOST, seat.bow * ahead))
    want = max(TILTS[0], min(TILTS[1], libm.arctan2(float(vel[1]), speed + NOSE_M_S) - seat.tilt - bow))
    across = (float(turn[0][1]) * z - float(turn[2][1]) * x) / (firm + 1e-9)
    lean = libm.arcsin(max(-1.0, min(1.0, across))) * speed / (speed + LEAN_M_S)
    look, bank = (max(-MOST, min(MOST, k * lean)) for k in (LOOK, LEAN))
    got = (pan + math.remainder(libm.arctan2(x, z) + look - pan, math.tau) * share * firm
           / (firm + NOSE_M_S), tilt + (want - tilt) * share, roll + (bank - roll) * share)
    return got if seat.ends is None else held(turn, got, seat.ends)


def _axes(aim):
    """The sight's own axes for `aim`: beside it, up it and along it, a unit each."""
    pan, tilt, roll = aim
    sp, cp, st, ct, sr, cr = libm.sin(pan), libm.cos(pan), libm.sin(tilt), libm.cos(tilt), libm.sin(roll), libm.cos(roll)
    return ((cr * cp + sr * st * sp, -sr * ct, sr * st * cp - cr * sp), (sr * cp - cr * st * sp, cr * ct, -cr * st * cp - sr * sp), (sp * ct, st, cp * ct))


def _along(way, unit):
    """How far a `way` goes along a `unit`."""
    (a, b, c), (x, y, z) = way, unit
    return a * x + b * y + c * z


def _within(turn, way):
    """The world's `way` in the axes of a frame turned `turn`."""
    ((a, b, c), (d, e, f), (g, h, i)), (x, y, z) = turn, way
    return a * x + d * y + g * z, b * x + e * y + h * z, c * x + f * y + i * z


def _without(turn, way):
    """The `way` in a frame turned `turn` in the world's axes."""
    ((a, b, c), (d, e, f), (g, h, i)), (x, y, z) = turn, way
    return a * x + b * y + c * z, d * x + e * y + f * z, g * x + h * y + i * z


def stages(rolled, panned, tilted):
    """How the three stages stand in the frame for their motors' angles, rad, out in, each on the last, a turn's three rows each: the roll's about the nose, the pan's about up, the
    tilt's about across."""
    (sr, cr), (sp, cp), (st, ct) = ((libm.sin(a), libm.cos(a)) for a in (rolled, panned, tilted))
    return (((cr, -sr, 0.0), (sr, cr, 0.0), (0.0, 0.0, 1.0)), ((cr * cp, -sr, cr * sp), (sr * cp, cr, sr * sp), (-sp, 0.0, cp)),
            ((cr * cp, cr * sp * st - sr * ct, cr * sp * ct + sr * st), (sr * cp, sr * sp * st + cr * ct, sr * sp * ct - cr * st), (-sp, cp * st, cp * ct)))


def motors(turn, aim):
    """How far the three motors stand, rad, for the sight `aim` in a frame turned `turn`, out in: the roll's about the nose, the pan's about up, the tilt's
    about across, that lowers the sight as it grows."""
    beside, up, along = _axes(aim)
    (right, over, ahead), high, far = _within(turn, beside), _within(turn, up)[2], _within(turn, along)[2]
    return libm.arctan2(over, right), libm.arcsin(max(-1.0, min(1.0, -ahead))), libm.arctan2(high, far)


def held(turn, aim, ends):
    """The sight as far as the motors go: `aim` itself where they reach it, else as they stand at their `ends` in a frame turned `turn`."""
    rolled, panned, down = motors(turn, aim)
    got = (max(ends[0][0], min(ends[0][1], rolled)), max(ends[1][0], min(ends[1][1], panned)), max(-ends[2][1], min(-ends[2][0], down)))
    if got == (rolled, panned, down):
        return aim
    _besides, ups, alongs = zip(*stages(*got)[2])
    (x, y, z), way = _without(turn, alongs), _without(turn, ups)
    pan, tilt = libm.arctan2(x, z), libm.arcsin(max(-1.0, min(1.0, y)))
    beside, up, _ahead = _axes((pan, tilt, 0.0))
    return pan, tilt, libm.arctan2(_along(way, beside), _along(way, up))


def lens(at, turn, mount=MOUNT):
    """Where the lens is, m: `mount` in the frame at `at`, turned `turn`."""
    return tuple(float(at[k]) + sum(float(turn[k][j]) * mount[j] for j in range(3))
                 for k in range(3))
