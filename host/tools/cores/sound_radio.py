"""A far radio (sound_radio.c) in a large room (sound_hall.c): what each is told, a block at a time.

    told = Set(lib, laid, seed)                 # `lib` is sound.library()'s
    told.rows([Row(0.05, static=1.0), ..])      # what the set hears, one after another, each come to in a straight line
    told.beep(after_s, hz, slides_hz, rings_s, loud)
    told.pad(k, hz, loud, bright_hz, seconds)   # a tone that lies there, on its way there so long
    told.goes(RAIN, loud, seconds)
    told.block(was, gain)                       # BLOCK stereo samples in `told.out`, from as loud as it was to `gain`
"""
import ctypes
import math
from typing import NamedTuple

#: sound_radio.h's: a block's samples at the card's rate; how many of the room's one of the set's is, and its taps; how many of the card's one of the room's is, and its taps.
BLOCK, FINER, TAPS, TWICE, WIDER = 960, 4, 8, 2, 16
#: ... the pads at a time; what goes.
PADS, RUMBLE, RAIN = 12, 0, 1
#: The card's rate, the room's and the set's own, samples a second; the least a row takes, s.
RATE, ROOM, SLOW = 96000, 48000, 12000
LEAST_S = 1.0 / SLOW
#: The dampings of a fourth order's two sections (Butterworth's), one over twice the Q.
BUTTER = (0.92388, 0.38268)
#: Where a sample's taps are to part what a set gives from its images, and what a room gives, Hz; where nothing hisses, a hiss's middle and breadth, Hz.
PARTED_HZ, WIDER_HZ, HISS_HZ, HISS_BROAD = 5400.0, 22000.0, 2000.0, 1000.0
#: A mouth's resonances, Hz, and a throat's pitch, Hz, where none speaks.
STILL_HZ, PITCH_HZ = (500.0, 1500.0, 2500.0), 100.0


class Row(NamedTuple):

    """What the set hears `long` s on: a mouth's `rings`, Hz; how loud a `voice` is and its `pitch`, Hz; a `hiss`, its middle and its breadth, Hz; a `tone` and its Hz;
    the `static` under it all, and how `loud` the whole is."""

    long: float
    rings: tuple = STILL_HZ
    voice: float = 0.0
    pitch: float = PITCH_HZ
    hiss: float = 0.0
    hiss_hz: float = HISS_HZ
    broad: float = HISS_BROAD
    tone: float = 0.0
    tone_hz: float = 0.0
    static: float = 0.0
    loud: float = 1.0


class Laid(NamedTuple):

    """A set and its room: a mouth's `broad` resonances, Hz, the `fourth`'s own place, a throat's `tilt`, what a station `lifts`, all Hz; its `band`'s two ends, Hz; the hall's `lines`,
    s, how long it `lasts`, s, and where it `dulls`, Hz; how much the radio, a beep and a pad `sends` into it; how far a pad's sides are `apart`, a share; the `rumble`'s pole and
    the `rain`'s two, Hz; its `drops`: what one rings at, how much higher the hardest, Hz, for how long, s, how many a second."""

    broad: tuple
    fourth: float
    tilt: float
    lifts: float
    band: tuple
    lines: tuple
    lasts: float
    dulls: float
    sends: tuple
    apart: float
    rumble: float
    rain: tuple
    drops: tuple


def _section(hz, damps, high):
    """One section of a band's end at `hz`: b0, b1, b2, a1, a2."""
    k = math.tan(math.pi * hz / SLOW)
    whole = 1.0 / (1.0 + 2.0 * damps * k + k * k)
    b0 = whole if high else k * k * whole
    return [b0, -2.0 * b0 if high else 2.0 * b0, b0, 2.0 * (k * k - 1.0) * whole, (1.0 - 2.0 * damps * k + k * k) * whole]


def _taps(finer, taps, hz, rate):
    """What each of the `finer` samples between two takes of the last `taps`, parted at `hz` of `rate`: a sine's over a raised cosine."""
    many = finer * taps
    at = [k - 0.5 * (many - 1) for k in range(many)]
    turn = 2.0 * math.pi * hz / rate
    whole = [math.sin(turn * x) / x * (0.5 + 0.5 * math.cos(2.0 * math.pi * x / many)) for x in at]
    rows = [whole[p::finer] for p in range(finer)]
    return [v / sum(row) for row in rows for v in row]


def _pole(hz, rate):
    return 1.0 - math.exp(-2.0 * math.pi * hz / rate)


def laid(told):
    """A `Laid` as sr_laid_t lays it."""
    out = [math.exp(-math.pi * hz / SLOW) for hz in told.broad]
    out += [told.fourth / SLOW, _pole(told.tilt, SLOW), SLOW / (2.0 * math.pi * told.lifts)]
    out += [v for hz, high in zip(told.band, (True, False)) for damps in BUTTER for v in _section(hz, damps, high)]
    out += _taps(FINER, TAPS, PARTED_HZ, ROOM) + _taps(TWICE, WIDER, WIDER_HZ, RATE)
    out += [v for late in told.lines for v in (round(late * ROOM), 10.0 ** (-3.0 * late / told.lasts))]
    out += [_pole(told.dulls, ROOM), *told.sends, told.apart, _pole(told.rumble, ROOM), *(_pole(hz, RATE) for hz in told.rain)]
    plinks, higher, rings, many = told.drops
    out += [plinks / RATE, higher / RATE, math.exp(-1.0 / (rings * RATE)), many / RATE]
    return [*out, float(SLOW)]


def _told(*values):
    """`values` to twelve digits, doubles in a row: two hosts' own mathematics part after them."""
    return (ctypes.c_double * len(values))(*(float('%.12g' % v) for v in values))


def typed(lib):
    """What `lib`'s functions take."""
    vp, f64, u32 = ctypes.c_void_p, ctypes.c_double, ctypes.c_uint32
    lib.sr_bytes.argtypes, lib.sr_bytes.restype = [], ctypes.c_size_t
    lib.sr_begin.argtypes, lib.sr_begin.restype = [vp, vp, u32], None
    lib.sr_free.argtypes, lib.sr_free.restype = [vp], u32
    lib.sr_waits.argtypes, lib.sr_waits.restype = [vp], f64
    lib.sr_rows.argtypes, lib.sr_rows.restype = [vp, vp, u32], None
    lib.sr_beep.argtypes, lib.sr_beep.restype = [vp, vp], None
    lib.sr_pad.argtypes, lib.sr_pad.restype = [vp, u32, vp], None
    lib.sr_goes.argtypes, lib.sr_goes.restype = [vp, u32, f64, f64], None
    lib.sr_block.argtypes, lib.sr_block.restype = [vp, f64, f64, vp], None


class Set:

    """A set told its rows, a block after another in `out`."""

    def __init__(self, lib, told, seed):
        self.lib, self._raw = lib, (ctypes.c_double * (lib.sr_bytes() // 8 + 1))()
        self.at = ctypes.addressof(self._raw)
        lib.sr_begin(self.at, _told(*laid(told)), seed)
        #: The last block, left and right a sample.
        self.out = (ctypes.c_float * (2 * BLOCK))()

    def waits(self):
        """How long what it was told still takes, s."""
        return self.lib.sr_waits(self.at)

    def rows(self, told):
        """What comes after, a `Row` after another; those it has no room for are lost: how many."""
        room = self.lib.sr_free(self.at)
        flat = [v for row in told for v in (max(LEAST_S, row.long) * SLOW, *row.rings, *row[2:])]
        self.lib.sr_rows(self.at, (ctypes.c_float * len(flat))(*flat), len(told))
        return max(0, len(told) - room)

    def beep(self, after_s, hz, slides, rings_s, loud):
        """A beep `after_s` from now, from `hz` to `slides`, that rings `rings_s`."""
        self.lib.sr_beep(self.at, _told(after_s * ROOM, hz / ROOM, slides / ROOM, math.exp(-1.0 / (rings_s * ROOM)), loud))

    def pad(self, k, hz, loud, bright, seconds):
        """The pad `k` on its way to as `loud` and as `bright`, Hz; another `hz` is taken while it is silent alone."""
        self.lib.sr_pad(self.at, k, _told(hz / ROOM, loud, bright / ROOM, seconds * RATE / BLOCK))

    def goes(self, which, loud, seconds):
        """RUMBLE or RAIN on its way to as `loud`."""
        self.lib.sr_goes(self.at, which, loud, seconds * RATE / BLOCK)

    def block(self, was=1.0, gain=1.0):
        """The next block into `out`."""
        self.lib.sr_block(self.at, was, gain, self.out)
        return self.out
