"""A drive's turns as its engine is told them (sound_worn.c): lines, what rolls, a frame's beats.

    hub = sound.Hub(..., train=Train(9, lines, rolls, rings))       # the first hub's that has one
    laid(lib, engine_at, train, doubles)
"""
import ctypes
import math
from typing import NamedTuple

#: sound_places.h's: the places round, the sounds laid at each, the frame's beats.
WORN, WEARS, RINGING = 16384, 4, 8
#: The sounds: the teeth's, what runs, how the motor's pull swings, how far that strays.
TEETH, RUNS, SWINGS, STRAYS = range(WEARS)


class Train(NamedTuple):

    """What comes round in so many `turns` of its hub, and what its frame `rings` at."""

    turns: int
    #: Each (its sound, how often a turn, how loud, where in a cycle it begins).
    lines: tuple
    #: A sound each: (its rms, the least and the most a turn it swings).
    rolls: tuple
    #: (What is heard beside the beats, a share; each beat's Hz, one over its Q, how loud).
    rings: tuple


def typed(lib):
    """What `lib`'s function takes."""
    vp, f64 = ctypes.c_void_p, ctypes.c_double
    lib.sd_wears.argtypes, lib.sd_wears.restype = [vp, f64, vp, ctypes.c_uint32, vp, vp], None


def _pole(often, turns):
    """The share a place of a pole at `often` a turn."""
    return 1.0 - math.exp(-math.tau * often * turns / WORN)


def laid(lib, at, train, doubles):
    """`train` laid in the engine at `at`, its numbers as `doubles` has them."""
    plain, beats = train.rings
    if len(train.rolls) != WEARS or len(beats) != RINGING:
        raise ValueError('%d sounds roll and %d beats ring: the engine has %d and %d' % (len(train.rolls), len(beats), WEARS, RINGING))
    lines = [v for into, often, loud, first in train.lines for v in (float(into), float(round(often * train.turns)), loud, first)]
    rolls = [v for loud, under, over in train.rolls for v in (loud, _pole(under, train.turns), _pole(over, train.turns))]
    rings = [plain, *(v for beat in beats for v in beat)]
    lib.sd_wears(at, float(train.turns), doubles(lines), len(train.lines), doubles(rolls), doubles(rings))
