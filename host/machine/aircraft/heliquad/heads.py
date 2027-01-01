"""The heliquad's rotors with a part of them lost: its rod, its belt or its blades.

    heads = heads.Heads()                                          # all whole
    heads.lose('rod', 0, pitches, motors)                          # ... LOST: 'rod' its blades let go, 'belt' its rotor let go, 'blades' nothing left of it
    pitch, speeds = heads.step(pitches, motors, airs, edge, dt)    # `dt` s on: what each rotor's blades are pitched to, of the collective's whole, and its motor's speed that it turns as, rad/s
    heads.lifts, heads.bears                                       # what of its pull a rotor has, what of its drag its drive bears, 1 or 0 a rotor
    heads.slipped                                                  # how far each has come from its motor, rad of that
    heads.knocks, heads.torn                                       # [(rotor, N s)] its loose parts struck the craft with in those `dt` s; what is left to hear of blades that tore out, a share

A rod that breaks lets a rotor's two blades go, tied to each other by the spider yet: they turn to where what they lift, behind or ahead of the line they are pitched about, and what flings them
flat again hold each other (`blades.FLAT`, `blades.BEHIND`), as a spring and a weight damped by the air. While that spring is the stiffer they lie near flat and lift as the air comes up through
their disc; the softer it is the more, and were it the weaker they went over to their stop. A belt that breaks leaves the rotor to the air: that slows it, or turns it where enough comes up
through it, and its motor turns alone. A rotor whose blades are gone is its motor.

What breaks rattles. A belt goes round at 13 m/s: snapped it is thrown whole against its housing, and what lies round its rotor's wheel then is carried along and thrown again as often as not,
softer as that slows. A drive dies as a magnet comes off in its bell: that goes round in there at 20 m/s, the board trips on what it does to the current, and the motor turns on with its rotor by
the belt, the magnet thrown about in it. Blades tear the grip they leave by; a rod's stub ticks in its guides, moved by blades that lie free.
"""
import functools
import math
import random

from machine import libm, sown
from machine.aircraft import heliquad_form as form, pitched
from machine.aircraft.heliquad import blades
from machine.aircraft.heliquad.airframe import COLL_RAD, GEAR, HEAD, IDLE_RAD_S, INFLOW_J0, K_DRAG, K_EACH, LINKAGE, MANIFEST, PITCH_PER_RAD, RHO, ROTORS, SIDES, STALL

#: What may be lost of a rotor: a part of the first three, or its drive, that turns with it yet and gives nothing.
PARTS = ('rod', 'belt', 'blades')
LOST = (*PARTS, 'drive')
#: What a rotor's blades and what turns with them hold back a turn, kg m^2 at the motor.
TURNS = MANIFEST['aerodynamics']['collective_rotors']['rotor_inertia']
_M, _G = 1e-3, 1e-3
#: What a rotor's two blades hold back a turn about the line they are pitched about, kg m^2: their chords' and their weights'.
#: known(form: a thin plate's about its middle, on that line as `blades.FLAT` has it; the weights' own places)
FEATHERS = form.BLADES * _M * _M * (blades.KG * form.CHORD * form.CHORD / 12.0 + 2.0 * _G * form.EVENED[0] * form.EVENED[1] * form.EVENED[1])
#: What the air holds that turn back by, N m a rad/s a (rotor's rad/s): known(form: a thin foil that turns about its chord's quarter, pi/8 of its chord's cube, along the blade)
FANS = form.BLADES * 0.5 * RHO * (math.pi / 8.0) * (_M * form.CHORD) * (_M * form.CHORD) * (_M * form.CHORD) * 0.5 * _M * _M * (form.TIP * form.TIP - form.ROOT * form.ROOT)
#: A rotor let go is reckoned to turn so fast at the least, rad/s of its motor.
STILL_RAD_S = 1.0
#: What a belt weighs, kg, as it is drawn; how much of it is thrown again, how often a turn of its rotor. What the frame is knocked by as a rotor's blades tear out, N s: a third of what a blade of 43 g
#: holds whose middle goes at 110 m/s; as a rod snaps, assumed. A rod's stub with its ball link, kg, and how far it goes to and fro a turn, m. What a knock is off its mean, shares; how soon what
#: tore out is silent, s.
BELT_KG, THROWN, OFTEN = 0.045, 0.25, 0.5
#: What one of a motor's magnets weighs, kg, and how far out it goes round, m, a 4035's: 22 mm; how often a turn of that it strikes.
MAGNET_KG, BELL_M, STRIKES = 0.004, 0.022, 0.25
BREAKS_NS, SNAPS_NS, STUB_KG, STUB_M, UNLIKE, TORN_S = 1.6, 0.15, 0.007, 0.001, (0.2, 1.8), 0.1
#: How a rotor's motor goes round into a belt's speed, m.
_WHEEL_M = _M * form.pulley(form.TEETH[0])
#: The rotor each shares its side with; no faster than this, rad/s of a motor, they turn slowly.
BESIDE = tuple(next(k for k, row in enumerate(SIDES) if row == (side, -end)) for side, end in SIDES)
SLOW_RAD_S = 1.1 * IDLE_RAD_S
#: What a pass keeps: the blades' own pitch, rad, how fast that changes, their rotor's speed as its motor's, rad/s, how far that has slipped, rad; what it is told:
#: the servos' pitches, of the collective's whole, the motors' speeds, the air up through each disc, m/s, whether its rod, its belt and its blades are whole, a rotor each; then what a disc
#: gains edge on, and its seconds.
KEEPS, TOLD = 4, 6


def lost_np(mem, inp, out):
    """The rotors `mem` (KEEPS, n) a pass on by `inp` (TOLD n + 2); `out` (2, n): their blades' pitch, of the collective's whole, and their speeds as their motors'."""
    import numpy as np
    n = ROTORS
    servos, motors, airs, rod, belt, bladed = inp[0:n], inp[n:2 * n], inp[2 * n:3 * n], inp[3 * n:4 * n], inp[4 * n:5 * n], inp[5 * n:6 * n]
    edge, dt = inp[6 * n], inp[6 * n + 1]
    turns = belt > 0.5
    w = np.where(turns, motors, np.maximum(mem[2], STILL_RAD_S))
    # the blades about the line they are pitched about
    pitch, rate, v0 = mem[0], mem[1], INFLOW_J0 * np.maximum(1.0, PITCH_PER_RAD * w)
    pull = K_EACH * w * w * np.clip(pitch / COLL_RAD - airs / v0, -STALL, STALL) * edge
    spun = w / GEAR
    asks = blades.BEHIND * pull - 0.5 * blades.FLAT * spun * spun * libm.sin(2.0 * pitch) - FANS * spun * rate
    rate = rate + dt * asks / FEATHERS
    goes, stop = pitch + dt * rate, LINKAGE * COLL_RAD
    free = rod < 0.5
    pitch = np.where(free, np.clip(goes, -stop, stop), servos * COLL_RAD)
    rate = np.where(free & (np.abs(goes) < stop), rate, 0.0)
    # the rotor about its shaft: the air alone turns one that is off its belt
    held = np.clip(pitch / COLL_RAD - airs / v0, -STALL, STALL)
    own = np.maximum(STILL_RAD_S, w - dt * bladed * K_DRAG * w * w * pitched.load_np(HEAD, held, airs, edge, w) / TURNS)
    speed = np.where(turns, motors, own)
    mem[3] = np.where(turns, mem[3], mem[3] + dt * (speed - motors))
    mem[0], mem[1], mem[2] = pitch, rate, speed
    out[0], out[1] = pitch / COLL_RAD, speed


@functools.cache
def _compiled():
    """`lost_np` compiled."""
    from tools.cores import bodied
    return bodied.on_args(lost_np, 'heliquad_heads', (0, 1, 2))


class Heads:

    """One heliquad's rotors, whole till a part of one is lost."""

    def __init__(self):
        import numpy as np
        self._mem, self._inp, self._out = np.zeros((KEEPS, ROTORS)), np.zeros(TOLD * ROTORS + 2), np.zeros((2, ROTORS))
        #: What each rotor has lost (LOST), None while it is whole.
        self.lost: list[str | None] = []
        self.whole()

    def whole(self):
        """Every part of every rotor in its place."""
        self.lost = [None for _ in range(ROTORS)]
        self._mem[:], self._breaks, self._dice = 0.0, [], random.Random(ROTORS)
        self.knocks, self.torn = [], 0.0
        self._inp[3 * ROTORS:6 * ROTORS] = 1.0
        self.bears, self.lifts, self.slipped = [1.0] * ROTORS, [1.0] * ROTORS, [0.0] * ROTORS

    @property
    def crippled(self):
        """Whether a part of any is lost."""
        return any(self.lost)

    def lose(self, what, k, pitches, motors):
        """The part `what` (LOST) of the rotor `k` lost, its blades at their pitch of `pitches`, of the collective's whole, and its rotor at its motor's speed of `motors`, rad/s, till then."""
        if not self.crippled:
            self._mem[:] = 0.0
            self._mem[0], self._mem[2] = [COLL_RAD * pitch for pitch in pitches], motors
        self.lost[k] = what
        self._breaks.append((k, {'belt': BELT_KG * _WHEEL_M * motors[k], 'blades': BREAKS_NS, 'rod': SNAPS_NS, 'drive': MAGNET_KG * BELL_M * motors[k]}[what]))
        self.torn = max(self.torn, float(what == 'blades'))
        if what in PARTS:
            self._inp[(3 + PARTS.index(what)) * ROTORS + k] = 0.0
        self.bears[k], self.lifts[k] = float(what not in ('belt', 'blades')), float(what != 'blades')

    def step(self, pitches, motors, airs, edge, dt):
        """`dt` s on: (each rotor's blades' pitch, of the collective's whole; the speed it turns at as its motor's, rad/s), its servos holding `pitches` and its `motors` at so many rad/s, in the
        `airs` up through their discs, m/s, that gain `edge` flown edge on."""
        inp, n = self._inp, ROTORS
        inp[:n], inp[n:2 * n], inp[2 * n:3 * n], inp[6 * n:] = pitches, motors, airs, (edge, dt)
        _compiled()(self._mem, inp, self._out)
        self.slipped = self._mem[3].tolist()
        self._rattled(self._out[1].tolist(), dt)
        return self._out[0].tolist(), self._out[1].tolist()

    def built(self, dt):
        """The C of `lost_np` built and held now, for passes of `dt` s."""
        still = [0.0] * ROTORS
        self.lose(PARTS[0], 0, still, still)
        self.step(still, still, still, 1.0, dt)
        _compiled().wait(self._mem, self._inp, self._out)

    def _rattled(self, turns, dt):
        """What is loose at each rotor, that turns at `turns` as its motor's, knocks the craft with in `dt` s."""
        how = {'belt': (OFTEN / GEAR, THROWN * BELT_KG * _WHEEL_M), 'rod': (1.0 / GEAR, STUB_KG * STUB_M / GEAR), 'drive': (STRIKES, MAGNET_KG * BELL_M)}
        loose = [(k, w, *how[what]) for k, (what, w) in enumerate(zip(self.lost, turns)) if what in how]
        self.knocks, self._breaks = self._breaks, []
        self.knocks = self.knocks + [(k, hard * w * sown.uniform(self._dice, *UNLIKE)) for k, w, often, hard in loose if self._dice.random() < often * w / math.tau * dt]
        self.torn *= 1.0 - dt / TORN_S


@functools.cache
def _first():
    """Four rotors to build that C by."""
    return Heads()


def ahead(dt):
    """What a rotor turns and pitches by with a part of it lost built and held now, for passes of `dt` s: begun as one was lost, it was numpy's own for the first of its way down."""
    _first().built(dt)
