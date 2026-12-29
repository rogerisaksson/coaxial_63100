"""A craft heard in C (sound.c): begun on its hubs, told its states, asked a block at a time.

    engine = sound.engine([hub, ..], sound.Air(c, rho, ..), [colour, ..])     # None where this host has no compiler: flown silent
    engine.said(sound.state(t, at, vel, turn, through, loads, noises))
    db = engine.block(t0, t1, ear0, ear1, fade)                 # BLOCK stereo samples in `engine.out`, and how loud
    engine.cut()                                                # another flight, or the same begun again

A `Hub` is what turns or beats at a place of the craft, a `Load` what it does in a state, a noise the airframe's.
"""
import ctypes
import functools
import math
import os
from typing import NamedTuple

from tools.cores import build, found

SOURCES = [os.path.join(os.path.dirname(os.path.abspath(__file__)), name) for name in ('sound.c', 'sound_way.c', 'sound_blade.c', 'sound_noise.c', 'sound_ear.c')]
#: sound.h lies beside its sources: its bytes in the library's digest (`build.beside`).
INCLUDES: list[str] = []
FLAGS = ('-O3', '-ffp-contract=off', '-fno-math-errno', '-fno-trapping-math', '-fvect-cost-model=dynamic') + build.native()
#: sound.h's: a block's samples and the samples a second it is heard at; the most hubs, tones and noises; a blade's strips; a
#: state's, a hub's and a laid hub's doubles; an ear's: its place, its right hand's way, its speed.
BLOCK, RATE = 480, 48000.0
HUBS, BLADES, STRIPS, TONES, NOISES, WAYS = 4, 3, 4, 6, 4, 2
STATE, OF_HUB, LAID, EAR, MOTOR = 87, 15, 49, 9, 4
#: A noise's colour where none is told: its pole over its hump and its pole under it, of that one's Hz; no resonance.
PLAIN = (1.3, 0.5, 1.0, 0.0)
#: The engine's memory's alignment, bytes: a cache line, and the widest register's.
LINE = 64
#: Where on its radius a blade's speed is told and its hiss heard from, a share: seven tenths out, as a rotor's laws have it.
OUT = 0.7
#: The floor where none is told: what it gives back of a pressure, a share, and over how many Hz less - short grass, half at 1 kHz and
#: a fifth at 4 (Delany and Bazley's law at 200 kPa s/m2, a third of a right angle up); kept whole its echo swept like a flanger.
FLOOR, DULL_HZ = 0.85, 1000.0
#: The air's pole a metre off, Hz: at 20 C and 60 % (`coaxial.audio.acoustics.air_pole_hz`).
AIR_HZ = 54500.0
#: A head's radius, m: a grown man's mean.
HEAD_M = 0.0875
#: The ear: what is put out by a root of a pascal, the least pressure it opens up for, Pa(A), and how long it takes to be used to a
#: louder and to a quieter sound, s.
LEVEL, LEAST_PA, RISE_S, FALL_S = 0.4, 1e-3, 0.15, 1.5
#: A stretch's time, s: a quarter of a block, at whose ends the craft is told.
STRETCH_S = BLOCK / 4.0 / RATE


class Hub(NamedTuple):

    """What turns or beats at a place of a craft: its `blades`, `at` in the craft's axes, m, its `axes` there (two in its
    plane, the way it turns, and its thrust's), its radius, m; its blade's strips' `radii`, m, shares of `thrust` and `torque`
    and `volumes`, m3; its tones' `orders` of its own turn - the first MOTOR its motor's, the rest its gear's -; its wing's `beat`,
    rad (none: it turns); the way in its plane of what its blades `passed` once a turn (cos, sin); its turn as it begins, rad; its
    hiss's `colour` (sound.h, SD_COLOUR); how much slower than its mean a beat `slows` through a stroke's middle, a share, and its
    gear's load as that `heaves` the wings' mass, over the mean; the share of a beat's lift that `flips` as the wings turn over at
    the stroke's ends, and until what share of a stroke's speed that lasts; how much its gear's tones grow and fade a turn."""

    blades: int
    at: tuple
    axes: tuple
    radius: float
    radii: tuple
    thrust: tuple
    torque: tuple
    volumes: tuple
    orders: tuple = ()
    beat: float = 0.0
    passed: tuple = (1.0, 0.0)
    first: float = 0.0
    colour: tuple = PLAIN
    slows: float = 0.0
    heaves: float = 0.0
    flips: float = 0.0
    flip: float = 1.0
    runout: float = 0.0


class Load(NamedTuple):

    """What a hub does in a state: rad/s, N, N m; its hiss a blade, Pa rms at 1 m, that one's hump, Hz; the share of its load
    its air's unrest is and how fast that turns over, Hz; how far under its blades what they pass once a turn is, m, and what that
    adds to a blade's load there, a share; its tones, Pa at 1 m."""

    omega: float
    thrust: float
    torque: float
    hiss: float = 0.0
    hump: float = RATE / 48.0
    gust: float = 0.0
    gusts: float = 10.0
    gap: float = 1.0
    pull: float = 0.0
    tones: tuple = ()


class Air(NamedTuple):

    """What a sound goes through and is heard by, sound.h's places: the speed of sound, m/s, the air's density, kg/m3, the
    samples a second; the share the floor gives back and its pole, Hz; the air's pole a metre off, Hz; the head's radius, m;
    the level out of a root of a pascal, the least pressure the ear opens up for, Pa, and what of a louder and of a quieter
    sound it is used to a stretch on."""

    c: float
    rho: float
    rate: float = RATE
    floor: float = FLOOR
    dull: float = DULL_HZ
    far: float = AIR_HZ
    head: float = HEAD_M
    level: float = LEVEL
    least: float = LEAST_PA
    rise: float = STRETCH_S / RISE_S
    fall: float = STRETCH_S / FALL_S


def laid(hub):
    """`hub` as sound.h lays it, LAID doubles."""
    out = [float(hub.blades), hub.beat, *hub.at, *hub.axes[0], *hub.axes[1], *hub.axes[2], *hub.passed, OUT * hub.radius, hub.first]
    for part in (hub.radii, hub.thrust, hub.torque, hub.volumes):
        out += list(part)
    out += list(hub.orders) + [0.0] * (TONES - len(hub.orders))
    out += [*hub.colour, hub.slows, hub.heaves, hub.flips, hub.flip, hub.runout]
    if len(out) != LAID:
        raise ValueError('a hub of %d strips and %d tones: sound.h lays %d and %d' % (len(hub.radii), len(hub.orders), STRIPS, TONES))
    return out


def state(t, at, vel, turn, through, loads, noises):
    """A state's row, STATE doubles: the time, s, the craft's place, m, speed, m/s, turn (nine, a row an axis of the world) and
    way through the air in its own axes, m/s; a `Load` a hub; the airframe's noises, each (Pa rms at 1 m, Hz)."""
    out = [t, *at, *vel, *turn, *through]
    for load in loads:
        out += [*load[:9], *load.tones] + [0.0] * (TONES - len(load.tones))
    out += [0.0] * ((HUBS - len(loads)) * OF_HUB)
    for pa, hz in noises:
        out += [pa, hz]
    out += [0.0] * (2 * (NOISES - len(noises)))
    if len(out) != STATE:
        raise ValueError('a state of %d hubs and %d noises: sound.h holds %d and %d' % (len(loads), len(noises), HUBS, NOISES))
    return out


def current() -> bool:
    """Whether the engine is already loaded or compiled on disk for this host."""
    return found.here(library, SOURCES, INCLUDES, 'sound', FLAGS)


def ensure():
    """Compile and load the engine if a host C compiler is available."""
    return library()


@functools.lru_cache(maxsize=1)
def library():
    """The engine loaded, built where it is not yet; None where neither can be (`found`): the crafts fly silent."""
    path = found.library(SOURCES, INCLUDES, 'sound', FLAGS, 'is left out, the crafts fly silent')
    if path is None:
        return None
    lib = ctypes.CDLL(path)
    vp, f64, u32 = ctypes.c_void_p, ctypes.c_double, ctypes.c_uint32
    lib.sd_bytes.argtypes, lib.sd_bytes.restype = [], ctypes.c_size_t
    lib.sd_begin.argtypes, lib.sd_begin.restype = [vp, u32, vp, vp, vp, u32], None
    lib.sd_cut.argtypes, lib.sd_cut.restype = [vp], None
    lib.sd_said.argtypes, lib.sd_said.restype = [vp, vp], None
    lib.sd_block.argtypes, lib.sd_block.restype = [vp, f64, f64, vp, f64, vp], f64
    lib.sd_pressed.argtypes, lib.sd_pressed.restype = [vp, vp], None
    return lib


def engine(hubs, air, body=(PLAIN,) * NOISES, seed=1):
    """An `Engine` of `hubs` in `air`, its airframe's noises coloured `body`, or None where this host has none."""
    lib = library()
    return None if lib is None else Engine(lib, hubs, air, body, seed)


class Engine:

    """A craft heard: its states `said`, `block` after block of it in `out`; `cut` between two flights."""

    def __init__(self, lib, hubs, air, body, seed=1):
        if not 0 < len(hubs) <= HUBS or len(body) != NOISES:
            raise ValueError('%d hubs and %d noises: the engine holds 1 to %d, and %d' % (len(hubs), len(body), HUBS, NOISES))
        self._lib, self.air = lib, air
        self._raw = (ctypes.c_uint8 * (lib.sd_bytes() + LINE))()
        self._at = math.ceil(ctypes.addressof(self._raw) / LINE) * LINE
        flat, shed = [v for hub in hubs for v in laid(hub)], [v for colour in body for v in colour]
        lib.sd_begin(self._at, len(hubs), (ctypes.c_double * len(flat))(*flat), (ctypes.c_double * len(shed))(*shed),
                     (ctypes.c_double * len(air))(*air), seed)
        self._state, self._ears = (ctypes.c_double * STATE)(), (ctypes.c_double * (2 * EAR))()
        #: The last block, left and right a sample, within one either way.
        self.out = (ctypes.c_float * (2 * BLOCK))()

    def said(self, row):
        """The craft's next state (`state`)."""
        self._state[:] = row
        self._lib.sd_said(self._at, self._state)

    def cut(self):
        """The states so far let go: the next are another flight's."""
        self._lib.sd_cut(self._at)

    def block(self, t0, t1, ear0, ear1, fade=1.0):
        """The next block into `out`: the craft from its time `t0` to `t1` heard by an ear that goes from `ear0` to `ear1` (EAR
        doubles each), faded to `fade` by its end; how loud it is there, dB."""
        self._ears[:EAR], self._ears[EAR:] = ear0, ear1
        return self._lib.sd_block(self._at, t0, t1, self._ears, fade, self.out)

    def pressed(self):
        """The last block's pressure at the head's middle, Pa, before what the air and the floor take: (straight, off the floor)."""
        out = (ctypes.c_float * (WAYS * BLOCK))()
        self._lib.sd_pressed(self._at, out)
        return out[:BLOCK], out[BLOCK:]
