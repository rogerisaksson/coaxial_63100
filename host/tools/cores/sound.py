"""A craft heard in C (sound.c): begun on its hubs, told its states, asked a block at a time.

    engine = sound.engine([hub, ..], sound.Air(c, rho, ..), [colour, ..])     # None where this host has no compiler: flown silent
    engine.said(sound.state(t, at, vel, turn, through, loads, noises))
    db = engine.block(t0, t1, ear0, ear1, fade)                 # BLOCK stereo samples in `engine.out`, and how loud
    engine.cut()                                                # another flight, or the same begun again
    score = sound.Score(engine, laws, law, shed)                # what of a flight is played when, off its states and its page's frames
    score.took(states, frames)
    db = score.block(wall, on, ahead)                           # the next block in `engine.out`, None where nothing is heard

A `Hub` is what turns or beats at a place of the craft, a `Load` what it does in a state, a noise the airframe's. An engine is built for a
`Size`: a craft's, or the robot's, whose hubs are its joints' motors and whose limbs strike a ground (`Ground`) in a room (`Room`).
"""
import ctypes
import functools
import math
import os
from typing import NamedTuple

from tools import REPO
from tools.cores import build, found

SOURCES = [os.path.join(os.path.dirname(os.path.abspath(__file__)), name) for name in (
    'sound.c', 'sound_way.c', 'sound_rows.c', 'sound_blade.c', 'sound_noise.c', 'sound_tone.c', 'sound_struck.c', 'sound_room.c',
    'sound_ear.c', 'sound_law.c', 'sound_shown.c', 'sound_score.c')]
#: The robot's own elementary functions (wbc_libm.h); sound.h and sound_score.h lie beside their sources, in the library's digest
#: (`ccode.included`).
SOUND_INCLUDES = [os.path.join(REPO, 'wbc', 'inc')]
FLAGS = ('-O3', '-ffp-contract=off', '-fno-math-errno', '-fno-trapping-math', '-fvect-cost-model=dynamic') + build.native()
#: sound.h's: a block's samples and the samples a second it is heard at; the most tones and noises; a blade's strips; a state's before
#: its hubs, a hub's, a limb's and a laid hub's doubles; an ear's: its place, its right hand's way, its speed.
BLOCK, RATE = 480, 48000.0
STRIPS, TONES, NOISES, WAYS = 4, 6, 4, 2
MOVES, OF_HUB, OF_LIMB, LAID, EAR, MOTOR, ORDERS = 19, 15, 2, 45, 9, 4, 2
#: sound_score.h's: a craft's state as its flight tells it before its hubs, a hub's of that, a hub's law, the laws' numbers, a noise's, a
#: frame's doubles; the passes a second a limb's force is told at.
TOLD, OF_DRIVE, LAW, LAWS, OF_SHED, SHOWN, PASS_HZ = 20, 5, 19, 32, 4, 9, 1000.0
#: How a score stands (`Score.stage`): nothing heard, or the craft.
SILENT, HEARD = 0.0, 1.0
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
#: A stretch's samples and time, s: a quarter of a block, at whose ends the craft is told.
STRETCH = BLOCK // 4
STRETCH_S = STRETCH / RATE


class Size(NamedTuple):

    """What an engine is built for: the most hubs, a hub's blades, the noise's lanes, and the limbs that strike something."""

    hubs: int = 4
    blades: int = 3
    lanes: int = 16
    limbs: int = 1

    @property
    def state(self):
        """A state's doubles (SD_STATE)."""
        return MOVES + self.hubs * OF_HUB + 2 * NOISES + self.limbs * OF_LIMB

    @property
    def raw(self):
        """... as its flight tells it (SD_RAW)."""
        return TOLD + self.hubs * OF_DRIVE + NOISES + self.limbs * OF_LIMB

    @property
    def flags(self):
        """What the compiler is told of it: nothing of a craft's, sound.h's own."""
        return () if self == CRAFT else ('-DSD_HUBS=%dU' % self.hubs, '-DSD_BLADES=%dU' % self.blades, '-DSD_LANES=%dU' % self.lanes,
                                         '-DSD_LIMBS=%dU' % self.limbs)


#: A craft's engine; the robot's: its driven joints, none a blade, its feet, its arms, its shanks, its seat and its back.
CRAFT, ROBOT = Size(), Size(hubs=23, blades=1, lanes=4, limbs=8)
#: ... and a craft's state's doubles, as its engine hears it and as its flight tells it.
HUBS, STATE, RAW = CRAFT.hubs, CRAFT.state, CRAFT.raw


class Ground(NamedTuple):

    """What limbs strike (sound.h's SD_GROUND): the boards' first beat between two joists, Hz, and one over its Q; what a newton on them is heard
    as a metre off over that beat, Pa; what a sole hisses by the newtons a second that come on to it, to the power 1.5, Pa rms a metre off,
    in the colour of the last of the airframe's noises; each limb's sole's own beat, Hz, and one over its Q."""

    board_hz: float
    board_rings: float
    loud: float
    tread: float
    soles: tuple


class Room(NamedTuple):

    """What a sound is heard in (sound.h's SD_ROOM): how loud it is there over how loud a metre off, a share; how long it takes to go down by
    60 dB, s, over how many Hz it takes half as long; how large it is, m3."""

    loud: float
    lasts_s: float
    dull_hz: float
    large_m3: float


class Hub(NamedTuple):

    """What turns or beats at a place of a craft: its `blades`, `at` in the craft's axes, m, its `axes` there (two in its
    plane, the way it turns, and its thrust's), its radius, m; its blade's strips' `radii`, m, shares of `thrust` and `torque`
    and `volumes`, m3; its motor's first tone's order of its own turn, and its gear's (`orders`); its wing's `beat`, rad (none: it
    turns); the way in its plane of what its blades `passed` once a turn (cos, sin); its turn as it begins, rad; its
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
    adds to a blade's load there, a share; its tones, Pa at 1 m: its motor's MOTOR - at once, twice, three and six times its first's
    order -, its gear's at once and twice."""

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
    out += list(hub.orders) + [0.0] * (ORDERS - len(hub.orders))
    out += [*hub.colour, hub.slows, hub.heaves, hub.flips, hub.flip, hub.runout]
    if len(out) != LAID:
        raise ValueError('a hub of %d strips and %d orders: sound.h lays %d and %d' % (len(hub.radii), len(hub.orders), STRIPS, ORDERS))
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
    out += [0.0] * (2 * (NOISES - len(noises)) + CRAFT.limbs * OF_LIMB)
    if len(out) != STATE:
        raise ValueError('a state of %d hubs and %d noises: sound.h holds %d and %d' % (len(loads), len(noises), HUBS, NOISES))
    return out


def current() -> bool:
    """Whether the engine is already loaded or compiled on disk for this host, a craft's and the robot's."""
    return found.here(library, SOURCES, SOUND_INCLUDES, 'sound', FLAGS) and build.is_built(SOURCES, SOUND_INCLUDES, 'sound', FLAGS + ROBOT.flags)


def ensure():
    """Compile and load the engine if a host C compiler is available, a craft's and the robot's."""
    return library(ROBOT) and library()


@functools.lru_cache(maxsize=None)
def library(size=CRAFT):
    """The engine of a `size` loaded, built where it is not yet; None where neither can be (`found`): the crafts fly silent."""
    path = found.library(SOURCES, SOUND_INCLUDES, 'sound', FLAGS + size.flags, 'is left out, the crafts fly silent')
    if path is None:
        return None
    lib = ctypes.CDLL(path)
    vp, f64, u32 = ctypes.c_void_p, ctypes.c_double, ctypes.c_uint32
    lib.sd_bytes.argtypes, lib.sd_bytes.restype = [], ctypes.c_size_t
    lib.sd_begin.argtypes, lib.sd_begin.restype = [vp, u32, vp, vp, vp, u32], None
    lib.sd_grounded.argtypes, lib.sd_grounded.restype = [vp, vp], None
    lib.sd_roomed.argtypes, lib.sd_roomed.restype = [vp, vp], None
    lib.sd_clicked.argtypes, lib.sd_clicked.restype = [vp, u32, vp], None
    lib.sd_cut.argtypes, lib.sd_cut.restype = [vp], None
    lib.sd_said.argtypes, lib.sd_said.restype = [vp, vp], None
    lib.sd_block.argtypes, lib.sd_block.restype = [vp, f64, f64, vp, f64, vp], f64
    lib.sd_pressed.argtypes, lib.sd_pressed.restype = [vp, vp], None
    lib.sd_score_bytes.argtypes, lib.sd_score_bytes.restype = [], ctypes.c_size_t
    lib.sd_score_begin.argtypes, lib.sd_score_begin.restype = [vp, vp, vp, vp, vp], None
    lib.sd_score_state.argtypes, lib.sd_score_state.restype = [vp, f64, vp], None
    lib.sd_score_bears.argtypes, lib.sd_score_bears.restype = [vp, f64, f64, u32, vp], None
    lib.sd_score_frame.argtypes, lib.sd_score_frame.restype = [vp, vp], None
    lib.sd_score_block.argtypes, lib.sd_score_block.restype = [vp, f64, f64, f64, vp], f64
    lib.sd_voiced.argtypes, lib.sd_voiced.restype = [vp, vp, vp], None
    return lib


def engine(hubs, air, body=(PLAIN,) * NOISES, seed=1, size=CRAFT):
    """An `Engine` of `size` of `hubs` in `air`, its airframe's noises coloured `body`, or None where this host has none."""
    lib = library(size)
    return None if lib is None else Engine(lib, hubs, air, body, seed, size)


def _aligned(size):
    """(`size` bytes, where in them a cache line begins)."""
    raw = (ctypes.c_uint8 * (size + LINE))()
    return raw, math.ceil(ctypes.addressof(raw) / LINE) * LINE


def alike(values):
    """`values` to nine digits, more than a sample holds: the same on every machine, whose mathematics' last bits part."""
    return [float('%.9g' % v) for v in values]


def _doubles(values):
    return (ctypes.c_double * len(values))(*alike(values))


class Engine:

    """A craft heard: its states `said`, `block` after block of it in `out`; `cut` between two flights; what its limbs strike and the room it is
    in where `within` them."""

    def __init__(self, lib, hubs, air, body, seed=1, size=CRAFT):
        if not 0 < len(hubs) <= size.hubs or len(body) != NOISES:
            raise ValueError('%d hubs and %d noises: the engine holds 1 to %d, and %d' % (len(hubs), len(body), size.hubs, NOISES))
        self.lib, self.air, self.hubs, self.size = lib, air, len(hubs), size
        self._raw, self.at = _aligned(lib.sd_bytes())
        lib.sd_begin(self.at, len(hubs), _doubles([v for hub in hubs for v in laid(hub)]), _doubles([v for colour in body for v in colour]),
                     _doubles(air), seed)
        self._state, self._ears = (ctypes.c_double * size.state)(), (ctypes.c_double * (2 * EAR))()
        #: The last block, left and right a sample, within one either way.
        self.out = (ctypes.c_float * (2 * BLOCK))()

    def within(self, ground=None, room=None):
        """This engine on a `Ground` its limbs strike and in a `Room`, each where it is told."""
        if ground is not None:
            self.lib.sd_grounded(self.at, _doubles([*ground[:-1], *(v for sole in ground.soles for v in sole)]))
        if room is not None:
            self.lib.sd_roomed(self.at, _doubles(room))
        return self

    def clicked(self, seconds):
        """What a click is heard as in its room, so many `seconds` of it, left and right a sample; the room silent again after it."""
        stretches = math.ceil(seconds / STRETCH_S)
        out = (ctypes.c_float * (2 * STRETCH * stretches))()
        self.lib.sd_clicked(self.at, stretches, out)
        return out

    def said(self, row):
        """The craft's next state (`state`)."""
        self._state[:] = row
        self.lib.sd_said(self.at, self._state)

    def cut(self):
        """The states so far let go: the next are another flight's."""
        self.lib.sd_cut(self.at)

    def block(self, t0, t1, ear0, ear1, fade=1.0):
        """The next block into `out`: the craft from its time `t0` to `t1` heard by an ear that goes from `ear0` to `ear1` (EAR
        doubles each), faded to `fade` by its end; how loud it is there, dB."""
        self._ears[:EAR], self._ears[EAR:] = ear0, ear1
        return self.lib.sd_block(self.at, t0, t1, self._ears, fade, self.out)

    def pressed(self):
        """The last block's pressure at the head's middle, Pa, before what the air and the floor take: (straight, off the floor)."""
        out = (ctypes.c_float * (WAYS * BLOCK))()
        self.lib.sd_pressed(self.at, out)
        return out[:BLOCK], out[BLOCK:]


class Score:

    """What of a flight is played when (sound_score.c): told its states and what its page has shown, `block` after block of it into its
    `engine`'s `out`. By the `laws`' numbers (LAWS), each hub's `law` (LAW each), how its airframe `shed`s (OF_SHED a noise)."""

    def __init__(self, engine, laws, law, shed):
        if len(laws) != LAWS or len(law) != LAW * engine.hubs or len(shed) != OF_SHED * NOISES:
            raise ValueError('%d laws, %d of the hubs, %d of the airframe: sound_score.h holds %d, %d a hub, %d' % (
                len(laws), len(law), len(shed), LAWS, LAW, OF_SHED * NOISES))
        self.engine, self._raw, self._frame = engine, (ctypes.c_double * engine.size.raw)(), (ctypes.c_double * SHOWN)()
        self._state = (ctypes.c_double * engine.size.state)()
        self._bytes, self._at = _aligned(engine.lib.sd_score_bytes())
        engine.lib.sd_score_begin(self._at, engine.at, _doubles(laws), _doubles(law), _doubles(shed))
        self._told = (ctypes.c_double * 3).from_address(self._at)

    @property
    def stage(self):
        """SILENT or HEARD."""
        return self._told[0]

    @property
    def t(self):
        """Where in its flight the craft heard is, s."""
        return self._told[1]

    @property
    def scene(self):
        """The number of the scene it is of."""
        return self._told[2]

    def state(self, scene, raw):
        """A state of flight `scene` (RAW doubles, sound_score.h's)."""
        self._raw[:] = raw
        self.engine.lib.sd_score_state(self._at, scene, self._raw)

    def bears(self, scene, last, rows):
        """What the limbs bear, N, in flight `scene` since the state before: `rows` of the engine's size's limbs, one after another, a pass apart
        (PASS_HZ), the last at the flight's time `last`, s."""
        self.engine.lib.sd_score_bears(self._at, scene, last, len(rows) // self.engine.size.limbs, (ctypes.c_double * len(rows))(*rows))

    def frame(self, frame):
        """What the page shows (SHOWN doubles): when it is seen, the flight's time, its scene, the eye's place, its right hand's way."""
        self._frame[:] = frame
        self.engine.lib.sd_score_frame(self._at, self._frame)

    def voiced(self, raw):
        """A state's row as the engine hears it (`state`), its wash on from the last asked."""
        self._raw[:] = raw
        self.engine.lib.sd_voiced(self._at, self._raw, self._state)
        return self._state[:]

    def block(self, wall, on=True, ahead=0.0):
        """The next block into the engine's `out`, heard from `wall` on, `ahead` s from now: how loud, dB(A), None where nothing is."""
        loud = self.engine.lib.sd_score_block(self._at, wall, float(on), ahead, self.engine.out)
        return loud if loud >= 0.0 else None
