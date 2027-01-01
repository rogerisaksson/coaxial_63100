"""A drive's turns as its engine is told them (sound_worn.c): lines, what rushes, a frame's beats.

    hub = sound.Hub(..., train=Train((9, 0.35), lines, knocks, rush, bell, rings))     # the first hub's that has one
    laid(lib, engine_at, train, doubles)
"""
import ctypes
from typing import NamedTuple

#: sound_places.h's: the places round, the sounds laid at each, the frame's beats.
WORN, WEARS, RINGING = 16384, 4, 8
#: The sounds: the teeth's, what runs, the motor's pull, its cogs.
TEETH, RUNS, PULLS, COGS = range(WEARS)


class Train(NamedTuple):

    """What lies round a drive's turns, and what its frame `rings` at."""

    #: The turns of its hub till its teeth and what runs come round, and till its motor's two do.
    turns: tuple
    #: Each (its sound, how often a turn, how loud, where in a cycle it begins).
    lines: tuple
    #: Each (its sound, where in those turns, a share, how loud, half of it, places): a push and back.
    knocks: tuple
    #: (How much of each sound rushes as well, whatever it turns by, a share; what of that is heard: over so many Hz, and under, its hub at so many rad/s;
    #: how far its turns stray then, a turn of its hub, and by how many Hz).
    rush: tuple
    #: What the motors' bells ring at: its Hz, one over its Q, how loud.
    bell: tuple
    #: (What is heard beside the beats, a share; each beat's Hz, one over its Q, how loud).
    rings: tuple


def typed(lib):
    """What `lib`'s function takes."""
    vp = ctypes.c_void_p
    lib.sd_wears.argtypes, lib.sd_wears.restype = [vp] * 7, None


def laid(lib, at, train, doubles):
    """`train` laid in the engine at `at`, its numbers as `doubles` has them."""
    (shares, *ends), (plain, beats) = train.rush, train.rings
    if len(shares) != WEARS or len(beats) != RINGING:
        raise ValueError('%d sounds rush and %d beats ring: the engine has %d and %d' % (len(shares), len(beats), WEARS, RINGING))
    lines = [v for into, often, loud, first in train.lines for v in (float(into), float(round(often * train.turns[into // 2])), loud, first)]
    rings = [plain, *train.bell, *(v for beat in beats for v in beat)]
    knocks, many = [float(v) for knock in train.knocks for v in knock] or [0.0], (ctypes.c_uint32 * 2)(len(train.lines), len(train.knocks))
    lib.sd_wears(at, doubles(train.turns), doubles(lines), doubles(knocks), many, doubles([*shares, *ends]), doubles(rings))
