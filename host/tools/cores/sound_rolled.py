"""A craft's landing gear as its engine is told it (sound_rolled.c): wheels, a road, a body.

    hub = sound.Hub(..., gear=Gear((Wheel(..), Wheel(..), Wheel(..)), (0.011, 0.6, 886.0, 0.06, 0.75, 0.32, 0.1), ((370.0, 0.11, 0.5), ..)))
    geared(lib, engine_at, hub.gear, doubles)
"""
import ctypes
from typing import NamedTuple

#: sound_places.h's: the most wheels, a road's numbers, the beats of a body.
WHEELS, OF_ROAD, BODIED = 3, 7, 6


class Wheel(NamedTuple):

    """One of them: how often it turns a metre; how soft it goes over a stone, two poles so often a metre; how much higher one stone is under it than the next, a share; how loud it rolls, a share of a
    narrow one's on asphalt under its craft alone."""

    turns: float
    soft: float
    oddly: float
    loud: float


class Gear(NamedTuple):

    """The `wheels`, each on the floor told by its own bit (`touched`'s skin under none); the `road`: its stones apart, m, how unevenly, a share, how fine its grain is, a pole so often a metre,
    how much of that there is beside a stone and what of it comes as one does, how far the wheels are out of round, a share of their sound once a turn and twice; the `body`: each beat's Hz, one over its Q and how loud, the two its loose things ring first."""

    wheels: tuple
    road: tuple
    body: tuple


def typed(lib):
    """What `lib`'s function takes."""
    lib.sd_wheeled.argtypes, lib.sd_wheeled.restype = [ctypes.c_void_p, ctypes.c_void_p], None


def geared(lib, at, gear, doubles):
    """The engine at `at` told its craft's `gear`."""
    if not 0 < len(gear.wheels) <= WHEELS or len(gear.road) != OF_ROAD or len(gear.body) != BODIED:
        raise ValueError('%d wheels, a road of %d and %d beats: the engine has 1 to %d, %d and %d' % (len(gear.wheels), len(gear.road), len(gear.body), WHEELS, OF_ROAD, BODIED))
    wheels = [v for wheel in gear.wheels for v in wheel] + [0.0] * (len(Wheel._fields) * (WHEELS - len(gear.wheels)))
    lib.sd_wheeled(at, doubles([*wheels, *gear.road, *(v for beat in gear.body for v in beat)]))
