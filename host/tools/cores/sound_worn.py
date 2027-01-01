"""A machine's drives as its engine is told them (sound_worn.c): lines, a rush, one frame.

    hub = sound.Hub(..., train=Train((9, 0.35), lines, knocks, rush, frame))     # each hub's own kind, or None
    laid(lib, engine_at, [hub.train for hub in hubs], room, doubles)             # so many hubs there is room for
"""
import ctypes
from typing import NamedTuple

#: sound_places.h's: the places round, the sounds laid at each, the frame's beats.
WORN, WEARS, RINGING = 16384, 4, 8
#: The sounds: the teeth's, what runs, the motor's pull, its cogs.
TEETH, RUNS, PULLS, COGS = range(WEARS)


class Frame(NamedTuple):

    """What a machine's drives shake, and what lies on that."""

    #: What of a rush in it is heard, Hz: over the one and, its drives at the speed they are told for, under the other.
    rushes: tuple
    #: What its motors' bells ring at: its Hz, one over its Q, how loud.
    bell: tuple
    #: What is heard beside its beats, a share, and each of those: its Hz, one over its Q, how loud.
    plain: float
    beats: tuple
    #: How far each of those swings before what lies there chatters, Pa at 1 m, and how loud that is of how far it is past that.
    holds: tuple
    chats: float


class Train(NamedTuple):

    """What lies round a kind of drive's turns, and the `frame` it shakes."""

    #: The turns of its hub till its teeth and what runs come round, and till its motor's two do.
    turns: tuple
    #: Each (its sound, how often a turn, how loud, where in a cycle it begins).
    lines: tuple
    #: Each (its sound, where in those turns, a share, how loud, half of it, places): a push and back.
    knocks: tuple
    #: (How much of each sound rushes as well, whatever it turns by, a share; at so many rad/s of its hub as it is told; how far its turns
    #: stray then, a turn of its hub, and by how many Hz).
    rush: tuple
    frame: Frame


def typed(lib):
    """What `lib`'s functions take."""
    vp = ctypes.c_void_p
    lib.sd_wears.argtypes, lib.sd_wears.restype = [vp, ctypes.c_uint32] + [vp] * 5, None
    lib.sd_framed.argtypes, lib.sd_framed.restype = [vp] * 3, None


def _wears(lib, at, kind, train, doubles):
    (shares, *how) = train.rush
    if len(shares) != WEARS:
        raise ValueError('%d sounds rush: the engine has %d' % (len(shares), WEARS))
    lines = [v for into, often, loud, first in train.lines for v in (float(into), float(round(often * train.turns[into // 2])), loud, first)]
    knocks, many = [float(v) for knock in train.knocks for v in knock] or [0.0], (ctypes.c_uint32 * 2)(len(train.lines), len(train.knocks))
    lib.sd_wears(at, kind, doubles(train.turns), doubles(lines), doubles(knocks), many, doubles([*shares, *how]))


def laid(lib, at, trains, room, doubles):
    """The hubs' `trains` laid in the engine at `at`, that has `room` for (kinds, hubs); none where no hub has one."""
    kinds = list(dict.fromkeys(train for train in trains if train is not None))
    if not kinds:
        return
    frame, (most, hubs) = kinds[0].frame, room
    if len(kinds) > most or len(frame.beats) != RINGING or len(frame.holds) != RINGING:
        raise ValueError('%d kinds of drive on a frame of %d beats: the engine has %d and %d' % (len(kinds), len(frame.beats), most, RINGING))
    for k, train in enumerate(kinds):
        _wears(lib, at, k, train, doubles)
    of = (ctypes.c_uint32 * hubs)(*[kinds.index(train) if train is not None else most for train in trains], *([most] * (hubs - len(trains))))
    lib.sd_framed(at, of, doubles([*frame.rushes, *frame.bell, frame.chats, frame.plain, *(v for beat in frame.beats for v in beat), *frame.holds]))
