"""What a craft's drive lays round its hub's turns: teeth no two alike, belts, balls, magnets.

    train = trains.heli700(head_rad_s)                       # a `Train`, its first hub's (`sound.Hub`)
    pa = trains.runs(trains.RUNS_DB['heli700'], rad_s)       # Pa at 1 m a rad/s of its motor
"""
import functools
import math

from coaxial.audio import acoustics
from tools.cores.sound_worn import RUNS, STRAYS, SWINGS, TEETH, WORN, Train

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
#: The overtones of a motor's turn that its uneven magnets give; assumed.
MAGNETS, MAGNETIC, FADES = 24, 0.5, 0.6
#: What rolls at a craft's own speed, Hz; its share of the lines it lies under.
ROLLS_HZ, ROUGH, TOOTH_ROUGH = (900.0, 5500.0), 1.1, 0.25
#: How a motor's pull swings once and twice a turn, and roughly, shares; assumed.
SWUNG, SWUNG_ROUGH = (0.20, 0.12), 0.22
#: How far a motor's first tone strays a turn, and roughly, turns of that tone; assumed.
STRAYED, STRAYED_ROUGH = 0.02, 0.035
#: The least and the most of those rough swings a turn of the motor.
ROUGH_BY = (0.25, 7.0)
#: The rms a tooth's first tone and its second come to.
WHOLE = math.sqrt(0.5 * (1.0 + acoustics.MESH_SECOND ** 2))
#: What is heard of a drive beside its frame's beats, a share.
PLAIN = 0.8
#: A 700's frame's beats: Hz, one over their Q, how loud; assumed, but the shell's two (`loose`).
BEATS = ((190.0, 0.10, 1.2), (430.0, 0.07, 2.8), (760.0, 0.06, 1.3), (1125.0, 0.14, 2.6),
         (1740.0, 0.06, 1.4), (2900.0, 0.10, 2.9), (4350.0, 0.09, 1.5), (6500.0, 0.12, 2.6))
#: How much higher and louder than a 700's each craft's frame rings; a thorax of film hardly does.
FRAMES = {'heli700': (1.0, 1.0), 'helicopter': (1.25, 1.0), 'heliquad': (0.85, 1.0), 'ornithopter': (1.5, 0.2), 'quad': (1.6, 1.0), 'aerobat': (1.3, 1.0)}
#: How loud a drive runs at 1 m at its craft's own speed, whatever it carries, dB(A); assumed.
RUNS_DB = {'heli700': 74.0, 'helicopter': 72.0, 'heliquad': 70.0, 'ornithopter': 64.0, 'quad': 58.0, 'aerobat': 60.0}
#: The most cycles a line has in all the turns laid: four places each.
MOST = WORN // 4
#: Two steps round a circle that fall on no place twice.
STEP, LEAP = 0.6180339887498949, 0.7548776662466927


def runs(db, rad_s):
    """What is `db` loud a metre off at `rad_s` of its motor, Pa at its peak a rad/s."""
    return math.sqrt(2.0) * acoustics.pa(db) / rad_s


class Round:

    """A drive's turns as they are laid, a line after another, each begun elsewhere in its cycle."""

    def __init__(self, turns, motor, hz):
        """`turns` of a hub that does `hz` of them a second, its `motor` so many a turn."""
        self.turns, self.motor, self.hz, self.lines = turns, motor, hz, []
        self.once = 1.0 / turns

    def line(self, into, often, loud):
        """One that swings `often` a turn, none too quick for its places."""
        if 0 < round(often * self.turns) <= MOST:
            self.lines.append((into, often, loud, math.fmod(len(self.lines) * STEP, 1.0)))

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

    def done(self, kind):
        """The `Train` of the craft `kind`."""
        for k in range(1, MAGNETS + 1):
            self.line(RUNS, k * self.motor, MAGNETIC * k ** -FADES * (0.5 + math.fmod(k * LEAP, 1.0)))
        for k, out in enumerate(SWUNG, 1):
            self.line(SWINGS, k * self.motor, out)
        self.line(STRAYS, self.motor, STRAYED)
        teeth, running = (math.sqrt(sum(0.5 * line[2] ** 2 for line in self.lines if line[0] == into)) for into in (TEETH, RUNS))
        less = {TEETH: WHOLE / math.hypot(teeth, TOOTH_ROUGH * teeth) if teeth else 1.0, RUNS: WHOLE / math.hypot(running, ROUGH * running)}
        lines = tuple((into, often, loud * less.get(into, 1.0), first) for into, often, loud, first in self.lines)
        heard, slow = tuple(hz / self.hz for hz in ROLLS_HZ), tuple(by * self.motor for by in ROUGH_BY)
        rolls = ((TOOTH_ROUGH * teeth * less[TEETH], *heard), (ROUGH * running * less[RUNS], *heard), (SWUNG_ROUGH, *slow), (STRAYED_ROUGH, *slow))
        higher, louder = FRAMES[kind]
        return Train(self.turns, lines, rolls, (PLAIN, tuple((hz * higher, damps, loud * louder) for hz, damps, loud in BEATS)))


@functools.cache
def heli700(head_rad_s):
    """The 700's: two stages of planets in one ring, and its tail's belt over its rollers."""
    from machine.aircraft.heli_form import form
    gears, belt, rollers = form.GEARS, form.BELT, form.ROLLERS
    (sun, _planet), (slow_sun, _slow_planet) = gears.stages
    inner = 1.0 + gears.ring / slow_sun
    motor = inner * (1.0 + gears.ring / sun)
    roller, small = belt.pitch * belt.pulleys[0] / (math.tau * rollers.r), belt.pulleys[0] / belt.pulleys[1]
    train = Round(TURNS['heli700'], motor, head_rad_s / math.tau)
    train.meshed(TEETH, float(gears.ring), 1.0, ((float(gears.planets), PLANETS), (inner - 1.0, PINION), (train.once, LOOP)))
    train.meshed(TEETH, gears.ring * inner, QUICKER, ((gears.planets * inner, PLANETS), (motor - inner, PINION), (inner, WHEEL)))
    train.meshed(RUNS, float(belt.pulleys[0]), 1.0, ((small, PINION), (roller, ROLLER), (1.0, WHEEL), (train.once, LOOP)))
    for turned, loud in ((motor, MOTOR_BALLS), (roller, ROLLER_BALLS), (small, SLOW_BALLS)):
        train.balled(turned, loud)
    return train.done('heli700')


@functools.cache
def helicopter(head_rad_s, motor, teeth, small):
    """The 550's: a wheel of `teeth`, and a tail's belt whose wheel does `small` turns a turn."""
    from coaxial.audio import loose
    train = Round(TURNS['helicopter'], motor, head_rad_s / math.tau)
    train.meshed(TEETH, float(teeth), 1.0, ((motor, PINION), (1.0, WHEEL)))
    train.meshed(RUNS, loose.BELT_550.teeth * small, 1.0, ((small, PINION), (1.0, WHEEL), (train.once, LOOP)))
    for turned, loud in ((motor, MOTOR_BALLS), (small, SLOW_BALLS)):
        train.balled(turned, loud)
    return train.done('helicopter')


@functools.cache
def heliquad(rotor_rad_s):
    """The heliquad's: a belt from each motor out along its boom, over the rollers that lead it."""
    from machine.aircraft import heliquad_form as form
    motor, teeth = form.TEETH[1] / form.TEETH[0], float(form.TEETH[1])
    roller = teeth * form.PITCH / (math.tau * form.ROLLER_R)
    train = Round(TURNS['heliquad'], motor, rotor_rad_s / math.tau)
    train.meshed(TEETH, teeth, 1.0, ((motor, PINION), (1.0, WHEEL), (roller, ROLLER), (train.once, LOOP)))
    train.meshed(RUNS, teeth, QUICKER, ((roller, ROLLER), (train.once, LOOP)))
    for turned, loud in ((motor, MOTOR_BALLS), (roller, ROLLER_BALLS), (1.0, SLOW_BALLS)):
        train.balled(turned, loud)
    return train.done('heliquad')


@functools.cache
def ornithopter(beat_rad_s, motor, teeth):
    """The ornithopter's: a wheel of `teeth` that does a turn a beat."""
    train = Round(TURNS['ornithopter'], motor, beat_rad_s / math.tau)
    train.meshed(TEETH, float(teeth), 1.0, ((motor, PINION), (1.0, WHEEL)))
    train.balled(motor, MOTOR_BALLS)
    return train.done('ornithopter')


@functools.cache
def direct(kind, rad_s):
    """That of a propeller on its motor's own shaft: its balls and its magnets."""
    train = Round(TURNS[kind], 1.0, rad_s / math.tau)
    train.balled(1.0, MOTOR_BALLS)
    return train.done(kind)
