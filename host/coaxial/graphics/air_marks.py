"""The air's marks about a craft: its own speed's lines and the wind's gusts, apart in weight and tone.

    props = air_marks.props(wind, vel, clock, centre, reach, m, cam)     # for `coaxial.graphics.lit.braille`

The speed's lines stand still in the world along the craft's own way, so the craft flies through them and they meet at
the point it flies to: solid heads, the nearest bold, on dashed tails, more and longer a step of speed at a time. The
wind's gusts go with the air: a few packets of level, dotted strands with a curl at the head, each swelling and passing.
Laid and stamped in C (`tools.cores.raster_air`), in NumPy where none is built (`air_marks_twin`).
"""
import ctypes
import functools
import math

from coaxial.graphics import scenery

#: Inks (RGB): the speed's lines, an ice white over the ground's teal; the wind's gusts, a bone grey.
SPEED_INK = (150, 204, 216)
WIND_INK = (184, 172, 136)
#: The box the marks stand in about the view's centre: across and deep, and up, shares of the view's reach; the lowest they
#: stand, m; the points sown in it, and what each of their three places steps by and starts at - a golden-ratio sequence.
BOX_OF, BOX_UP_OF, LOW_M, SOWN = 4.0, 2.0, 0.30, 36
SOWN_STEPS, SOWN_FROM = (0.61803398875, 0.32471795724, 0.22074408460), (0.0, 0.17, 0.41)
#: The speeds a step of the speed's lines begins at, m/s, and the lines sown at each step, none below the first.
SPEED_STEPS_MS = (2.0, 5.0, 9.0, 14.0)
SPEED_LINES = (0, 5, 9, 13, 18)
#: A line's length a step, a share of the reach; the air about the craft's way left clear, a share of the reach; the share
#: of a line that is its solid head, the rest its dashed tail, and a dash's length, dots.
SPEED_LONG_OF, CLEAR_OF, HEAD_OF, DASH = 0.30, 0.5, 0.45, 2
#: The lines' three layers - near, middle, far, a line's by its number: their shares of the length; the three inks drawn,
#: shares of SPEED_INK.
LAYERS_LONG, SPEED_SHARES = (1.0, 0.7, 0.45), (1.0, 0.6, 0.36)
#: The winds a step of the gusts begins at, m/s; the packets sown at each step and their ink's share of WIND_INK.
WIND_STEPS_MS = (1.5, 3.0, 5.0, 7.5)
GUSTS = (0, 2, 3, 4, 5)
WIND_SHARES = (0.0, 0.55, 0.7, 0.85, 1.0)
#: A packet's length a step, a share of the reach; a gust's period, s, the share of it a packet is seen, the shares of
#: that it swells and fades in, and the least swell drawn.
WIND_LONG_OF, GUST_S, GUST_ON, GUST_IN, GUST_OUT, GUST_LEAST = 0.36, 3.2, 0.6, 0.3, 0.4, 0.1
#: A packet, in its length: the curl's radius, the chords it is drawn in and the turn it makes, rad; the two short strands
#: (from, to, how far under or over the long one); the lean of its plane off upright, rad, to the wind's side - half way,
#: so a packet shows its strands apart both from beside the wind and along it.
CURL_OF, CURL_CHORDS, CURL_RAD, LEAN_RAD = 0.09, 6, 1.5 * math.pi, 0.25 * math.pi
STRANDS = ((0.25, 0.80, -0.14), (-0.15, 0.55, 0.13))
#: The least level share of a wind's way for its side to be told from it; a wind steeper leans to the world's x.
LEVEL_LEAST = 1e-6
#: The longest step of the clock the air is carried over, s: a longer one, or one back, is a cut and carries none.
DRIFT_MOST_S = 0.5
#: A segment's kind, as `raster_air.c` reads it: its ink's plane - the gusts', then the lines' three, brightest first -
#: and its style's bits over it.
GUST, DASHED, DOTTED, BOLD = 0, 4, 8, 16
#: The lines' kinds, a layer's head then its tail: the near layer's head bold, every tail dashed and an ink dimmer.
LINE_KINDS = (1 | BOLD, 2 | DASHED, 2, 3 | DASHED, 3, 3 | DASHED)
#: What the C reads of the law, in its order (`raster_air.c`'s RS_LAW_*).
LAW = (ctypes.c_double * 15)(BOX_OF, BOX_UP_OF, LOW_M, SPEED_LONG_OF, CLEAR_OF, HEAD_OF, *LAYERS_LONG,
                             WIND_LONG_OF, GUST_S, GUST_ON, GUST_IN, GUST_OUT, GUST_LEAST)
KINDS6 = (ctypes.c_int32 * 6)(*LINE_KINDS)

#: The way the air has gone since the first frame, m, and the clock it was told at.
_AIR: dict = {'t': None, 'way': (0.0, 0.0, 0.0)}


def reset():
    """The air's way forgotten: a flight begun again."""
    _AIR.update(t=None, way=(0.0, 0.0, 0.0))


def _drifted(wind, clock):
    """The way the air has gone, m: the `wind` summed over the clock's steps, so a change of wind moves no mark."""
    was, (x, y, z) = _AIR['t'], _AIR['way']
    dt = 0.0 if was is None else float(clock) - was
    dt = dt if 0.0 <= dt <= DRIFT_MOST_S else 0.0
    _AIR.update(t=float(clock), way=(x + wind[0] * dt, y + wind[1] * dt, z + wind[2] * dt))
    return _AIR['way']


@functools.lru_cache(maxsize=None)
def _sown():
    """(SOWN, 3) points in [0, 1), the same every run: the lines take them from the first, the gusts from the last."""
    from coaxial.model.blocks import numpy as np
    k = np.arange(1.0, SOWN + 1.0)[:, None]
    return np.ascontiguousarray((k * np.array(SOWN_STEPS) + np.array(SOWN_FROM)) % 1.0)


@functools.lru_cache(maxsize=None)
def _packet():
    """(2n, 2): a gust's packet's segments' ends, (along the wind, up its plane) in its length - the long strand, the curl
    at its head and the two short strands."""
    from coaxial.model.blocks import numpy as np
    turn = np.linspace(0.0, CURL_RAD, CURL_CHORDS + 1)
    curl = np.stack([1.0 + CURL_OF * np.sin(turn), CURL_OF * (1.0 - np.cos(turn))], axis=1)
    ends = [np.array(((0.0, 0.0), (1.0, 0.0))), np.stack([curl[:-1], curl[1:]], axis=1).reshape(-1, 2)]
    ends += [np.array(((a, up), (b, up))) for a, b, up in STRANDS]
    return np.ascontiguousarray(np.concatenate(ends))


def _stepped(speed, steps):
    """The step `speed` stands on: how many of `steps` it has reached."""
    return sum(speed >= s for s in steps)


def _went(vel):
    """(the unit way of `vel`, its length): (0, 0, 0) and 0 for None or none."""
    if vel is None:
        return (0.0, 0.0, 0.0), 0.0
    x, y, z = float(vel[0]), float(vel[1]), float(vel[2])
    speed = math.hypot(x, y, z)
    return ((x / speed, y / speed, z / speed), speed) if speed > 0.0 else ((0.0, 0.0, 0.0), 0.0)


def _leant(way):
    """The unit way a packet's plane rises: upright leant LEAN_RAD to the side of the wind's `way`."""
    level = math.hypot(way[0], way[2])
    side = (way[2] / level, -way[0] / level) if level > LEVEL_LEAST else (1.0, 0.0)
    return math.sin(LEAN_RAD) * side[0], math.cos(LEAN_RAD), math.sin(LEAN_RAD) * side[1]


def marks(wind, vel, clock, about, reach, view, *, twin=False):
    """(planes, dots, the wind's step) or None: the marks of the air about `about` in the camera `view` (m, cam, centre) -
    a bool `(4, height, width)`, the gusts' plane then the lines' three, nearest and brightest first, and each plane's
    dots; None with no wind's step nor speed's reached. `twin` has NumPy lay them, not the C."""
    from coaxial.graphics import air_marks_twin
    from tools.cores import raster_air
    way, speed = _went(vel)
    blown, blows = _went(wind)
    step, gust = _stepped(speed, SPEED_STEPS_MS), _stepped(blows, WIND_STEPS_MS)
    gone = _drifted(wind, clock) if wind is not None else (0.0, 0.0, 0.0)
    if not (step or gust):
        return None
    air = (float(about[0]), float(about[1]), float(about[2]), float(reach), *way, float(step), *blown, *_leant(blown), *gone,
           float(gust), float(clock))
    laid = ((_sown(), _packet(), KINDS6, GUST | DOTTED), (SPEED_LINES[step], GUSTS[gust], len(_packet()) // 2),
            (*view, scenery.NEAR_M), DASH)
    got = None if twin else raster_air.marks(LAW, air, *laid)
    planes, dots = air_marks_twin.marks_twin(LAW, air, *laid) if got is None else got
    return planes, dots, gust


def _ink(rgb, share):
    return tuple(int(c * share) for c in rgb)


def props(wind, vel, clock, centre, reach, m, cam):
    """[(dots, ink)]: the wind's gusts, then the craft's own speed's lines over them, dimmest first; `wind` or `vel` None
    draws none of its marks."""
    got = marks(wind, vel, clock, centre, reach, (m, cam, centre))
    if got is None:
        return []
    planes, dots, gust = got
    gusts, near, middle, far = planes
    laid = ((dots[0], gusts, _ink(WIND_INK, WIND_SHARES[gust])), (dots[3], far, _ink(SPEED_INK, SPEED_SHARES[2])),
            (dots[2], middle, _ink(SPEED_INK, SPEED_SHARES[1])), (dots[1], near, _ink(SPEED_INK, SPEED_SHARES[0])))
    return [(plane, ink) for stamped, plane, ink in laid if stamped]
