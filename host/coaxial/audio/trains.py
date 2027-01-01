"""What a craft's drive lays round its hub's turns: teeth, belts, balls, magnets; and how it rushes.

    train = trains.heli700(head_rad_s, pairs, slots)         # a `Train`, its first hub's (`sound.Hub`)
    pa = trains.runs(trains.RUNS_DB['heli700'], rad_s)       # Pa at 1 m a rad/s of its motor to 3/2
"""
import functools
import math

from coaxial.audio import acoustics
from tools.cores.sound_worn import COGS, PULLS, RUNS, TEETH, WORN, Train

#: A tooth's overtones over its first, shares.
OVERTONES = (1.0, 0.45, 0.25, 0.12)
#: The lines a wheel out of true gives either side of a tooth's, and each further one's share.
BESIDE, LESS, LOWER = 4, 0.6, 0.7
#: How far out of true each wheel is, a share of its teeth's sound; assumed.
PINION, WHEEL, PLANETS, ROLLER, LOOP = 0.45, 0.3, 0.5, 0.45, 0.4
#: How loud a second set of teeth is, and a motor's, a roller's and a slow shaft's balls; assumed.
QUICKER, MOTOR_BALLS, ROLLER_BALLS, SLOW_BALLS = 0.7, 0.5, 0.45, 0.3
#: The turns of its hub in which a drive comes round, near enough: a 700's belt does in ten.
TURNS = {'heli700': 9, 'helicopter': 5, 'heliquad': 7, 'ornithopter': 7, 'quad': 16, 'aerobat': 16}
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
BEATS = ((195.0, 0.32, 0.20), (535.0, 0.47, 2.35), (1027.0, 0.28, 1.97), (1350.0, 0.23, 1.99),
         (2742.0, 0.21, 1.54), (3954.0, 0.15, 2.23), (4900.0, 0.18, 1.00), (7527.0, 0.14, 2.06))
#: How much higher and louder than a 700's each craft's frame rings; a thorax of film hardly does.
FRAMES = {'heli700': (1.0, 1.0), 'helicopter': (1.25, 1.0), 'heliquad': (0.85, 1.0), 'ornithopter': (1.5, 0.2), 'quad': (1.6, 1.0), 'aerobat': (1.3, 1.0)}
#: How loud a drive runs at 1 m at its craft's own speed, whatever it carries, dB(A); assumed.
RUNS_DB = {'heli700': 71.0, 'helicopter': 69.0, 'heliquad': 67.0, 'ornithopter': 61.0, 'quad': 55.0, 'aerobat': 57.0}
#: The most cycles a line has in all the turns laid: four places each.
MOST = WORN // 4
#: A step round a circle that falls on no place twice.
STEP = 0.6180339887498949
#: A number's bits mixed: each turn's shift and factor, and the word they are kept in.
MIXED, WORD = ((16, 0x85EBCA6B), (13, 0xC2B2AE35)), 0xFFFFFFFF


def runs(db, rad_s):
    """What is `db` loud a metre off at `rad_s` of its motor, Pa at its peak a rad/s to 3/2: as a filmed 700's grows."""
    return math.sqrt(2.0) * acoustics.pa(db) / (rad_s * math.sqrt(rad_s))


def _heard(hz):
    """What of what rushes is let through at `hz`, a power's share."""
    over, under = ((hz / at) ** 2 for at in RUSHES_HZ)
    return over / (1.0 + over) / (1.0 + under) ** 2


def _shaken(hz, beats):
    """How loud a frame of those `beats` has what shakes it at `hz`, a power's share."""
    told = [loud * damps * 1j * x / (1.0 - x * x + damps * 1j * x) for x, damps, loud in ((hz / at, damps, loud) for at, damps, loud in beats)]
    return abs(PLAIN + sum(told[::2]) - sum(told[1::2])) ** 2


@functools.cache
def _rushed(beats):
    """(The rms of what rushes; what a frame of those `beats` makes of that, a share)."""
    each = [_heard(CELL_HZ * (k + 0.5)) for k in range(int(LAST_HZ / CELL_HZ))]
    shaken = sum(v * _shaken(CELL_HZ * (k + 0.5), beats) for k, v in enumerate(each))
    return math.sqrt(WHITE * sum(each) / len(each)), math.sqrt(shaken / sum(each))


def _strays(k):
    """One way or the other, by no rule that is heard: `k`'s bits mixed."""
    for turn, by in MIXED:
        k = (k ^ k >> turn) * by & WORD
    return (k ^ k >> 16) / (0.5 * WORD) - 1.0


class Round:

    """A drive's turns as they are laid, a line after another, each begun elsewhere in its cycle."""

    def __init__(self, turns, motor, rad_s):
        """`turns` of a hub that is flown at `rad_s`, its `motor` so many a turn."""
        self.turns, self.motor, self.own, self.lines, self.knocks = (turns, MOTOR_TURNS / motor), motor, rad_s, [], []
        self.once = 1.0 / turns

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

    def as_train(self, kind, pairs, slots):
        """The `Train` of the craft `kind`, its motor's pole `pairs` and `slots` told."""
        self.wound(pairs, slots)
        self.cogged(pairs, slots)
        most = {into: share * (WHOLE if into in (TEETH, RUNS) else PURE) for into, share in SHARES.items()}
        sums = {into: math.sqrt(sum(0.5 * line[2] ** 2 for line in self.lines if line[0] == into)) for into in most}
        sums[COGS] = math.sqrt(KNOCKED * sum(loud * loud * wide for _into, _at, loud, wide in self.knocks))
        less = {into: most[into] / math.hypot(1.0, ROUGH[into]) / held if held else 0.0 for into, held in sums.items()}
        lines = tuple((into, often, loud * less[into], first) for into, often, loud, first in self.lines)
        knocks = tuple((into, at, loud * less[into], wide) for into, at, loud, wide in self.knocks)
        higher, louder = FRAMES[kind]
        beats = tuple((hz * higher, damps, loud * louder) for hz, damps, loud in BEATS)
        rms, whole = _rushed(beats)
        rush = tuple(ROUGH[into] * sums[into] * less[into] / rms for into in (TEETH, RUNS, PULLS, COGS)), *RUSHES_HZ, RUSHES_AT * self.own, STRAYS / self.motor, STRAYS_HZ
        return Train(self.turns, lines, knocks, rush, (BELL[0] * higher, *BELL[1:]), (PLAIN / whole, tuple((hz, damps, loud / whole) for hz, damps, loud in beats)))


@functools.cache
def heli700(head_rad_s, *poles):
    """The 700's: two stages of planets in one ring, and its tail's belt over its rollers."""
    from machine.aircraft.heli_form import form
    gears, belt, rollers = form.GEARS, form.BELT, form.ROLLERS
    (sun, _planet), (slow_sun, _slow_planet) = gears.stages
    inner = 1.0 + gears.ring / slow_sun
    motor = inner * (1.0 + gears.ring / sun)
    roller, small = belt.pitch * belt.pulleys[0] / (math.tau * rollers.r), belt.pulleys[0] / belt.pulleys[1]
    train = Round(TURNS['heli700'], motor, head_rad_s)
    train.meshed(TEETH, float(gears.ring), 1.0, ((float(gears.planets), PLANETS), (inner - 1.0, PINION), (train.once, LOOP)))
    train.meshed(TEETH, gears.ring * inner, QUICKER, ((gears.planets * inner, PLANETS), (motor - inner, PINION), (inner, WHEEL)))
    train.meshed(RUNS, float(belt.pulleys[0]), 1.0, ((small, PINION), (roller, ROLLER), (1.0, WHEEL), (train.once, LOOP)))
    for turned, loud in ((motor, MOTOR_BALLS), (roller, ROLLER_BALLS), (small, SLOW_BALLS)):
        train.balled(turned, loud)
    return train.as_train('heli700', *poles)


@functools.cache
def helicopter(head_rad_s, motor, teeth, small, *poles):
    """The 550's: a wheel of `teeth`, and a tail's belt whose wheel does `small` turns a turn."""
    from coaxial.audio import loose
    train = Round(TURNS['helicopter'], motor, head_rad_s)
    train.meshed(TEETH, float(teeth), 1.0, ((motor, PINION), (1.0, WHEEL)))
    train.meshed(RUNS, loose.BELT_550.teeth * small, 1.0, ((small, PINION), (1.0, WHEEL), (train.once, LOOP)))
    for turned, loud in ((motor, MOTOR_BALLS), (small, SLOW_BALLS)):
        train.balled(turned, loud)
    return train.as_train('helicopter', *poles)


@functools.cache
def heliquad(rotor_rad_s, *poles):
    """The heliquad's: a belt from each motor out along its boom, over the rollers that lead it."""
    from machine.aircraft import heliquad_form as form
    motor, teeth = form.TEETH[1] / form.TEETH[0], float(form.TEETH[1])
    roller = teeth * form.PITCH / (math.tau * form.ROLLER_R)
    train = Round(TURNS['heliquad'], motor, rotor_rad_s)
    train.meshed(TEETH, teeth, 1.0, ((motor, PINION), (1.0, WHEEL), (roller, ROLLER), (train.once, LOOP)))
    train.meshed(RUNS, teeth, QUICKER, ((roller, ROLLER), (train.once, LOOP)))
    for turned, loud in ((motor, MOTOR_BALLS), (roller, ROLLER_BALLS), (1.0, SLOW_BALLS)):
        train.balled(turned, loud)
    return train.as_train('heliquad', *poles)


@functools.cache
def ornithopter(beat_rad_s, motor, teeth, *poles):
    """The ornithopter's: a wheel of `teeth` that does a turn a beat."""
    train = Round(TURNS['ornithopter'], motor, beat_rad_s)
    train.meshed(TEETH, float(teeth), 1.0, ((motor, PINION), (1.0, WHEEL)))
    train.balled(motor, MOTOR_BALLS)
    return train.as_train('ornithopter', *poles)


@functools.cache
def direct(kind, rad_s, *poles):
    """That of a propeller on its motor's own shaft: its balls and its magnets."""
    train = Round(TURNS[kind], 1.0, rad_s)
    train.balled(1.0, MOTOR_BALLS)
    return train.as_train(kind, *poles)
