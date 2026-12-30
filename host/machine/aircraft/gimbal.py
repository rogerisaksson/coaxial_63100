"""A camera on a stabilised gimbal: its sight the world's, leant a little into a turn.

    aim = gimbal.step(aim, turn, vel, dt)        # (pan, tilt, roll), rad, a step on
    seat = gimbal.seated('heliquad')             # how a craft's own camera is seated, the crafts' shared one where it has none
    aim = gimbal.step(aim, turn, vel, dt, seat, was)        # ... `was` how the frame was turned a step before
    eye = gimbal.lens(at, turn, seat.mount)      # where the lens is, m
    panned, raised = gimbal.motors(turn, aim)    # how far its two servos stand for it, out in, rad
    far = gimbal.ranged(eye, aim, place, seat)   # how far off its two eyes tell a place to be, and how far off that may be, m

Three axes - none lags what it is asked: the pan and the tilt after the way the frame
goes, its speed over the ground and its climb, FOLLOW a second - at rest after its nose, as far
as it stands upright: on its side or its back it has no nose over the ground, and the sight
keeps its own. The tilt looks TILT under that way, within its axis' ends. Under way the sight
takes a share of the frame's lean across its way: looked into the turn, rolled with it - at
rest none, the horizon level.

A seat of a craft's own says how far under its way it looks, or over it, what share of the frame's lean ahead it takes - so that a spurt
is felt -, how far its two servos go, a pan's and on that a tilt's, and how fast: past that the frame carries the sight along, as it does a
real one's. No servo rolls it: the picture is turned as it is read, its horizon told by an IMU, so its roll is what is asked.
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

    """How a craft's camera is seated: where, m in its frame; how far under its way it looks, rad, what share of the frame's lean ahead it takes; how
    far its two servos go, ((low, high) rad of the pan's and of the sight's tilt over the frame), or None, any way; how fast they turn, rad/s; whether it is a
    stereo board, two eyes."""

    mount: tuple = MOUNT
    tilt: float = TILT
    bow: float = 0.0
    ends: tuple | None = None
    rate: float = math.inf
    paired: bool = False


#: The crafts' shared one, and those of the crafts that have their own.
SHARED, SEATS = Seat(), {name: Seat(**seat) for name, seat in _GM['seats'].items()}
#: The stereo board's optics (`compile_parts`): what a lens sees, the px its two pictures are apart of what is a metre off, how near a match is, px.
STEREO = _GM['stereo']


def seated(craft):
    """How the camera of the `craft` of that name is seated."""
    return SEATS.get(craft, SHARED)


def step(aim, turn, vel, dt, seat=SHARED, was=None):
    """The sight `dt` s on, (pan, rad about up from z toward x; tilt, rad over the horizon;
    roll, rad, leant to the side a growing pan looks to): `aim` come round to the way the
    frame goes - `vel`, m/s, and its nose, `turn`'s z -, and to its shares of the frame's
    lean across that way, the rotors' axis off up to that side of it, and ahead. The servos go
    on from how they stood in the frame turned `was` the step before, no faster than they turn;
    told none, they are where they are asked."""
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
    return got if seat.ends is None else held(turn, got, seat, None if was is None else motors(was, aim), seat.rate * dt)


def _along(pan, tilt):
    """The way a sight looks that is turned `pan` about up from z toward x and `tilt` over the level, a unit."""
    return libm.sin(pan) * libm.cos(tilt), libm.sin(tilt), libm.cos(pan) * libm.cos(tilt)


def _toward(way):
    """(its pan, its tilt) of a sight along `way`."""
    return libm.arctan2(way[0], way[2]), libm.arcsin(max(-1.0, min(1.0, way[1])))


def _within(turn, way):
    """The world's `way` in the axes of a frame turned `turn`."""
    ((a, b, c), (d, e, f), (g, h, i)), (x, y, z) = turn, way
    return a * x + d * y + g * z, b * x + e * y + h * z, c * x + f * y + i * z


def _without(turn, way):
    """The `way` in a frame turned `turn` in the world's axes."""
    ((a, b, c), (d, e, f), (g, h, i)), (x, y, z) = turn, way
    return a * x + b * y + c * z, d * x + e * y + f * z, g * x + h * y + i * z


def stages(panned, raised):
    """How the two stages stand in the frame for their servos' angles, rad, out in, the second on the first, a turn's three rows each: the pan's about up, the
    tilt's about across, that raises the sight as it grows."""
    (sp, cp), (st, ct) = ((libm.sin(a), libm.cos(a)) for a in (panned, raised))
    return ((cp, 0.0, sp), (0.0, 1.0, 0.0), (-sp, 0.0, cp)), ((cp, -sp * st, sp * ct), (0.0, ct, st), (-sp, -cp * st, cp * ct))


def motors(turn, aim):
    """How far the two servos stand, rad, for the sight `aim` in a frame turned `turn`: the pan's about the frame's up, the tilt's over its level."""
    return _toward(_within(turn, _along(*aim[:2])))


def held(turn, aim, seat, stood=None, far=math.inf):
    """The sight as far as a `seat`'s servos go: `aim` itself where they reach it, else as they stand at their ends in a frame turned `turn`, or `far` rad on
    from how they `stood`. The picture's roll is no servo's."""
    asked = motors(turn, aim)
    got = tuple(max(low, min(high, max(at - far, min(at + far, want)))) for want, at, (low, high) in zip(asked, stood or asked, seat.ends))
    return aim if got == asked else (*_toward(_without(turn, _along(*got))), aim[2])


def lens(at, turn, mount=MOUNT):
    """Where the lens is, m: `mount` in the frame at `at`, turned `turn`."""
    return tuple(float(at[k]) + sum(float(turn[k][j]) * mount[j] for j in range(3))
                 for k in range(3))


def ranged(eye, aim, place, seat):
    """(how far off the `eye`, m, a `place` is, how far off that may be, m) as the two eyes of a `seat` tell it that look along `aim`: by how many px apart their pictures
    have it, as near as a match of those is; None of a seat with one, and where either eye does not see it."""
    if not seat.paired:
        return None
    way, (sp, cp) = _along(*aim[:2]), (libm.sin(aim[0]), libm.cos(aim[0]))
    off = [float(p) - float(e) for p, e in zip(place, eye)]
    deep, aside = sum(o * w for o, w in zip(off, way)), abs(off[0] * cp - off[2] * sp)
    whole, (across, up) = math.sqrt(sum(o * o for o in off)), STEREO['sees']
    over = math.sqrt(max(0.0, whole * whole - deep * deep - aside * aside))
    if deep <= 0.0 or aside > across * deep or over > up * deep:
        return None
    steps = max(1, round(STEREO['apart'] / (deep * STEREO['match'])))
    told = STEREO['apart'] / (steps * STEREO['match'])
    return told * whole / deep, told * told * STEREO['match'] / STEREO['apart'] * whole / deep


def middle(eye, aim):
    """Where on the ground the middle of a sight along `aim` from the `eye` is, m; None where it looks over the horizon."""
    (wx, wy, wz), (x, y, z) = _along(*aim[:2]), eye
    far = 0.0 if wy >= 0.0 else -float(y) / wy
    return (float(x) + far * wx, 0.0, float(z) + far * wz) if far > 0.0 else None
