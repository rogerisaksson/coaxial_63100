"""A drive's sound by its own numbers, whichever machine's: magnets, teeth, belts, balls, its frame.

    drive = trains.Drive(pairs=5, slots=12, motor=11.6, own=230.0, kg=6.75, watt=3800.0, wheels=(trains.Wheel(..), ..), balls=((11.6, 0.5), ..))
    train = trains.of(drive)                                 # its `Train`: every hub's that turns by it (`sound.Hub`)
    pa = trains.runs(drive)                                  # how loud it runs, Pa at 1 m a rad/s of its motor to 3/2
"""
import functools
import math
from typing import NamedTuple

from coaxial.audio import acoustics
from tools.cores.sound_worn import COGS, PULLS, RUNS, TEETH, WORN, Frame, Train

#: A tooth's overtones over its first, shares.
OVERTONES = (1.0, 0.45, 0.25, 0.12)
#: The lines a wheel out of true gives either side of a tooth's, and each further one's share.
BESIDE, LESS, LOWER = 4, 0.6, 0.7
#: How far out of true each wheel is, a share of its teeth's sound; assumed.
PINION, WHEEL, PLANETS, ROLLER, LOOP = 0.45, 0.3, 0.5, 0.45, 0.4
#: How loud a second set of teeth is, and a motor's, a roller's and a slow shaft's balls; assumed.
QUICKER, MOTOR_BALLS, ROLLER_BALLS, SLOW_BALLS = 0.7, 0.5, 0.45, 0.3
#: The fewest and the most turns of its hub a drive is laid in, and how many of its quickest wheel's overtones find room there: a 700's belt comes round in ten.
TURNS, ROOMS = (5, 16), 2
#: How often a turn eight balls pass their outer and their inner ring, and turn themselves.
BALLS, BALL_OVERTONES, INNER = (3.05, 4.95, 2.0), (1.0, 0.6, 0.35), 0.3
#: How loud a motor is at so many of its electrical turns, dB: a 700's filmed as it starts, but the sixth's: our board's own law leaves 14 dB less of them than a bridge that steps.
ELECTRICAL = {2: 0.0, 4: -10.0, 6: -25.0, 8: -20.0, 10: -26.0, 12: -32.0}
#: ... at so many times its slots a turn, and at every turn of it else, more or less.
SLOTTED, EVERY_DB, EVERY_BY = {2: -28.0, 3: -26.0}, -36.0, 6.0
#: Past so many turns of a second a motor's they fall, dB an octave, till so many.
FALLS_BY, FALLS_DB, ORDERS = 60, 9.0, 260
#: A magnet let go of by a slot is a thud and a click on it: how loud, and half of them, places of the motor's table.
KNOCK = ((1.0, 34.0), (0.04, 5.0))
#: How unlike its cogs and its turns knock, tenths of a ten; how far off its place one comes.
UNLIKE, OFF = (0.05, 0.03), 0.08
#: Where round that circle each of those begins (`_strays`).
COGGED, TURNED, COMES = 7, 101, 211
#: The turns of a motor its own table holds.
MOTOR_TURNS = 4
#: What a knock one loud and one place wide has of its table's mean square.
KNOCKED = 0.5 * math.sqrt(math.pi) * math.e / WORN
#: How much of each sound rushes, whatever it turns by, beside its lines: a share of those.
ROUGH = {TEETH: 2.5, RUNS: 8.0, PULLS: 0.7, COGS: 0.2}
#: What of that is heard, Hz: over the one, under the other as its craft turns at so much of its speed: its treble goes by that one's cube root.
RUSHES_HZ, RUSHES_AT = (1200.0, 9880.0), 0.5
#: How far a drive's turns stray, a turn of its motor as its craft turns at RUSHES_AT of its speed and past that, and by how many Hz: a filmed 700's lines are so wide.
STRAYS, STRAYS_HZ = 0.014, 40.0
#: How wide a line of a drive with no wheels is beside those, a share: no belt and no teeth sway it.
BARE_WIDE = 0.2
#: White noise's, one either way, mean square; what it is heard by, and to, as it is summed, Hz.
WHITE, CELL_HZ, LAST_HZ = 1.0 / 3.0, 40.0, 48000.0
#: What a motor's bell rings at, Hz, one over its Q, how loud: a 700's sixty cogs a turn come by it as its drive has locked, its ten poles as it flies.
BELL = (3050.0, 0.50, 5.5)
#: How loud each sound is in a craft beside what is reckoned of it by itself, as they stand to each other in that 700's start.
SHARES = {TEETH: 0.7, RUNS: 1.0, PULLS: 0.45, COGS: 4.0}
#: The rms a tooth's first tone and its second come to, and a tone's alone.
WHOLE, PURE = math.sqrt(0.5 * (1.0 + acoustics.MESH_SECOND ** 2)), math.sqrt(0.5)
#: What is heard of a drive beside its frame's beats, a share.
PLAIN = 0.8
#: A 700's frame's beats, Hz, one over their Q and how loud: with those, what rushes on its pad is a filmed 700's to 0.3 dB.
BEATS = ((195.0, 0.32, 0.20), (535.0, 0.45, 2.05), (1027.0, 0.28, 1.85), (1350.0, 0.23, 1.99),
         (2742.0, 0.21, 1.40), (3954.0, 0.15, 2.23), (4900.0, 0.18, 1.00), (7527.0, 0.14, 2.06))
#: That 700, kg, what its motor gives at the most, W, and how fast that goes, rad/s: a frame so much lighter rings by the cube root of that higher.
KG, WATT, FAST = 6.75, 3780.0, 2662.0
#: What a drive is held in: how much more goes of each of a frame's beats and of its bell's a turn than in that one's plates of carbon, how loud it is beside that, dB, and how much
#: lower all of it is heard, a ratio. Assumed: printed composite is shaken as plates are and rings half as long, a thorax of film is hardly there, and a unit closed in its own housing and
#: clamped in pockets gives those little, its hiss least: they are a third as stiff for their weight and lie under cloth.
HELD = {'plates': (1.0, 0.0, 1.0), 'printed': (2.0, 0.0, 1.0), 'clamped': (2.5, -14.0, 0.4), 'film': (1.5, -10.0, 1.0),
        'nose': (1.5, 0.0, 0.4)}        # the firewall of a hollow shell, a sounding board: assumed
#: How loud that drive runs at 1 m at its own speed, whatever it carries, dB(A), assumed; one with no wheels, its balls alone, is so much quieter.
RUNS_DB, BARE_DB = 71.0, -12.0
#: How far past its own run's rms a beat of a frame swings before what lies there chatters, and how loud that is of what it is past that: covers on a frame, a gimbal, a lead. Assumed.
HOLDS, CHATS = 1.7, 1.5
#: The most cycles a line has in all the turns laid: four places each.
MOST = WORN // 4
#: A step round a circle that falls on no place twice.
STEP = 0.6180339887498949
#: A number's bits mixed: each turn's shift and factor, and the word they are kept in.
MIXED, WORD = ((16, 0x85EBCA6B), (13, 0xC2B2AE35)), 0xFFFFFFFF


class Wheel(NamedTuple):

    """Teeth that bite, a belt's or rollers that pass: into TEETH by what its drive carries, or into RUNS by how fast it goes."""

    into: int
    #: How often a turn of its hub, and how loud beside the drive's first.
    often: float
    loud: float
    #: Each wheel it goes round: ((its turns a turn, how far out of true), ...).
    outs: tuple


class Drive(NamedTuple):

    """A kind of drive, whatever it turns."""

    pairs: int
    slots: int
    #: The motor's turns a turn of its hub, and how fast that hub goes at its work, rad/s.
    motor: float
    own: float
    #: What it shakes, kg; what its motor gives at the most, W; what it is held in (HELD).
    kg: float
    watt: float
    held: str = 'plates'
    wheels: tuple = ()
    #: Each bearing's (turns a turn, how loud); whether nothing in it has teeth.
    balls: tuple = ()
    smooth: bool = False


def ringed(teeth, goes, sun, planets, loud=1.0):
    """A ring's `teeth` in which so many `planets` go round `goes` times a turn of the hub, their sun `sun` times."""
    return Wheel(TEETH, teeth * goes, loud, ((planets * goes, PLANETS), (sun - goes, PINION), (goes, WHEEL)))


def geared(teeth, pinion, loud=1.0):
    """A hub's wheel of so many `teeth`, its pinion `pinion` turns a turn of it."""
    return Wheel(TEETH, float(teeth), loud, ((pinion, PINION), (1.0, WHEEL)))


def belted(into, teeth, small, roller=0.0, loud=1.0):
    """A belt of which so many `teeth` go by a turn of the hub, its small wheel `small` turns and what leads it `roller`."""
    return Wheel(into, float(teeth), loud, ((small, PINION), (1.0, WHEEL), *(((roller, ROLLER),) if roller else ())))


def level(drive):
    """How loud the `drive` runs at 1 m at its own speed in plates, dB(A): by its motor's torque and the square of how fast that goes."""
    return RUNS_DB + 10.0 * math.log10(drive.watt / WATT * drive.own * drive.motor / FAST) + BARE_DB * drive.smooth


def runs(drive):
    """... Pa at its peak a rad/s of its motor to 3/2: as a filmed 700's grows."""
    fast = drive.own * drive.motor
    return math.sqrt(2.0) * acoustics.pa(level(drive)) / (fast * math.sqrt(fast))


def _heard(hz, lower=1.0):
    """What of what rushes, so much `lower` than a 700's, is let through at `hz`, a power's share."""
    over, under = ((hz / (at * lower)) ** 2 for at in RUSHES_HZ)
    return over / (1.0 + over) / (1.0 + under) ** 2


def _rings(hz, beat):
    """What a `beat` of a frame has at `hz` of what shakes that."""
    at, damps, loud = beat
    x = hz / at
    return loud * damps * 1j * x / (1.0 - x * x + damps * 1j * x)


def _shaken(hz, plain, beats):
    """What a frame of those `beats`, and `plain` beside them, has of what shakes it at `hz`, a power's share."""
    told = [_rings(hz, beat) for beat in beats]
    return abs(plain + sum(told[::2]) - sum(told[1::2])) ** 2


def shaken(hz, frame):
    """... that `frame` (`Frame`)."""
    return _shaken(hz, frame.plain, frame.beats)


@functools.cache
def _rushed(beats, lower=1.0):
    """(The rms of what rushes so much `lower`; what a frame of those `beats` makes of that, a share; what each of them has of it, rms)."""
    at = [CELL_HZ * (k + 0.5) for k in range(int(LAST_HZ / CELL_HZ))]
    each = [_heard(hz, lower) for hz in at]
    whole = sum(v * _shaken(hz, PLAIN, beats) for hz, v in zip(at, each))
    swung = tuple(math.sqrt(WHITE * sum(v * abs(_rings(hz, beat)) ** 2 for hz, v in zip(at, each)) / len(each)) for beat in beats)
    return math.sqrt(WHITE * sum(each) / len(each)), math.sqrt(whole / sum(each)), swung


@functools.cache
def framed(kg, held, loud):
    """The `Frame` of a machine of `kg` whose drives are `held` so and run so `loud`, Pa at their peak at 1 m."""
    damps, db, lower = HELD[held]
    higher = lower * (KG / kg) ** (1.0 / 3.0)
    beats = tuple((hz * higher, min(1.0, damp * damps), ring) for hz, damp, ring in BEATS)
    rms, whole, swung = _rushed(beats, lower)
    share, rushes = 10.0 ** (db / acoustics.TENFOLD_DB) / whole, loud * ROUGH[RUNS] / math.hypot(1.0, ROUGH[RUNS]) * WHOLE / rms
    bell = BELL[0] * higher, min(1.0, BELL[1] * damps), BELL[2] / damps
    return Frame(tuple(hz * lower for hz in RUSHES_HZ), bell, PLAIN * share, tuple((hz, damp, ring * share) for hz, damp, ring in beats), tuple(HOLDS * rushes * swings * share for swings in swung), CHATS)


def _strays(k):
    """One way or the other, by no rule that is heard: `k`'s bits mixed."""
    for turn, by in MIXED:
        k = (k ^ k >> turn) * by & WORD
    return (k ^ k >> 16) / (0.5 * WORD) - 1.0


class Round:

    """A drive's turns as they are laid, a line after another, each begun elsewhere in its cycle."""

    def __init__(self, turns, motor):
        """`turns` of a hub, its `motor` so many a turn."""
        self.turns, self.motor, self.lines, self.knocks = (turns, MOTOR_TURNS / motor), motor, [], []

    def line(self, into, often, loud):
        """One that swings `often` a turn, none too quick for its places."""
        if 0 < round(often * self.turns[into // 2]) <= MOST:
            self.lines.append((into, often, loud, math.fmod(len(self.lines) ** 2 * STEP, 1.0)))

    def meshed(self, into, often, loud, wheels):
        """Teeth that bite `often` a turn; `wheels`: their turns a turn, how far out of true."""
        for n, over in enumerate(OVERTONES, 1):
            self.line(into, n * often, loud * over)
            for k in range(1, BESIDE + 1):
                for turned, out in wheels:
                    beside = 0.5 * loud * over * out * LESS ** (k - 1)
                    self.line(into, n * often + k * turned, beside)
                    self.line(into, n * often - k * turned, LOWER * beside)

    def balled(self, turned, loud):
        """A bearing whose inner ring turns `turned` a turn."""
        for often in BALLS:
            for n, over in enumerate(BALL_OVERTONES, 1):
                self.line(RUNS, n * often * turned, loud * over)
                self.line(RUNS, (n * often + 1.0) * turned, INNER * loud * over)

    def wound(self, pairs, slots):
        """A motor of so many pole `pairs` and `slots`: a line at every turn of it, no two alike."""
        told = {**{k * pairs: db for k, db in ELECTRICAL.items()}, **{k * slots: db for k, db in SLOTTED.items()}}
        for k in range(1, ORDERS):
            every = EVERY_DB + EVERY_BY * _strays(k) - FALLS_DB * math.log2(max(1.0, k / FALLS_BY))
            self.line(PULLS, k * self.motor, 10.0 ** (told.get(k, every) / acoustics.TENFOLD_DB))

    def cogged(self, pairs, slots):
        """... and at a crawl a knock at each of its cogs: none is its bridge's, whose currents are sines."""
        cogs, (each, turns) = math.lcm(2 * pairs, slots), UNLIKE
        for k in range(cogs * MOTOR_TURNS):
            own = 10.0 ** (each * _strays(k % cogs + COGGED) + turns * _strays(k + TURNED))
            at = (k + 0.5 + OFF * _strays(k + COMES)) / (cogs * MOTOR_TURNS)
            self.knocks += [(COGS, at, own * loud, wide) for loud, wide in KNOCK]

    def balanced(self):
        """(The lines, the knocks, how much of each sound rushes), as loud together as SHARES has them."""
        most = {into: share * (WHOLE if into in (TEETH, RUNS) else PURE) for into, share in SHARES.items()}
        sums = {into: math.sqrt(sum(0.5 * line[2] ** 2 for line in self.lines if line[0] == into)) for into in most}
        sums[COGS] = math.sqrt(KNOCKED * sum(loud * loud * wide for _into, _at, loud, wide in self.knocks))
        less = {into: most[into] / math.hypot(1.0, ROUGH[into]) / held if held else 0.0 for into, held in sums.items()}
        lines = tuple((into, often, loud * less[into], first) for into, often, loud, first in self.lines)
        knocks = tuple((into, at, loud * less[into], wide) for into, at, loud, wide in self.knocks)
        return lines, knocks, tuple(ROUGH[into] * sums[into] * less[into] for into in (TEETH, RUNS, PULLS, COGS))


@functools.cache
def of(drive):
    """The `Train` of a `drive`."""
    quickest = max([1.0, *(wheel.often for wheel in drive.wheels)])
    least, most = TURNS
    turns = max(least, min(most, int(MOST / (ROOMS * quickest))))
    laid = Round(turns, drive.motor)
    for wheel in drive.wheels:
        laid.meshed(wheel.into, wheel.often, wheel.loud, (*wheel.outs, (1.0 / turns, LOOP)))
    for turned, loud in drive.balls:
        laid.balled(turned, loud)
    laid.wound(drive.pairs, drive.slots)
    laid.cogged(drive.pairs, drive.slots)
    lines, knocks, rough = laid.balanced()
    frame = framed(drive.kg, drive.held, math.sqrt(2.0) * acoustics.pa(level(drive)))
    rms = _rushed(BEATS, HELD[drive.held][2])[0]
    wide = (1.0, BARE_WIDE)[drive.smooth]
    rush = tuple(share / rms for share in rough), RUSHES_AT * drive.own, wide * STRAYS / drive.motor, wide * STRAYS_HZ
    return Train(laid.turns, lines, knocks, rush, frame)
