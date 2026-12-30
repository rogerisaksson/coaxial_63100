"""The heliquad's electronic shafts: a side's two rotors held in step, their blades in one air.

    shaft = Shaft()
    asks = shaft.asked(rotors, speeds, dt)     # each loop's speed for a tick, rad/s: a side's slower rotor sets its pace
    rad = shaft.parted(rotors)                 # how far a front rotor's phase and its rear one's part, rad of the rotor

A front rotor and the one behind it turn opposite ways and their discs cross along one line between them: a quarter of a turn apart their
blades are never nearer than 129 mm there, and meet once they have slipped by eighty degrees. No belt goes between them, so each
board's own sensor tells its motor's angle, and the converter that tells the four their speed trims each by how far it is
from a shaft turned in a number: it runs on at the speed the law asks, and slower as far as its slower rotor lags - one out of
torque takes the other down with it. The two sides' rotors never reach each other, so each side has a shaft of its own: a roll
loads the whole of one side, and on one shaft for all four it parted the pairs by 77 degrees.
"""
import math

from machine.aircraft import heliquad, heliquad_form as form

#: A shaft runs no more than AHEAD rad/s faster than its slower rotor turns - what asks that one's motor for all it has -, and
#: slower by PACE rad/s a rad that one lags; its speed changes by no more than SLEW, rad/s^2; a rotor is asked HOLD rad/s more a
#: rad it lags: its loop feeds the setpoint's own slope ahead, so that is torque at once. On 45 a shuttle's stops parted a
#: front rotor and the rear one by 72 degrees and the cube's by 101, on 120 by 20 and 34. No more than TRIM of the shaft's own speed is asked
#: besides: two that start a quarter turn apart are led into step at their idle, gently - all of it asked at once took a hundred amps, and a sensorless
#: motor lost its rotor.
AHEAD, PACE, HOLD, SLEW, TRIM = 60.0, 60.0, 120.0, 4000.0, 0.3


def off(a, b):
    """How far the angle `a` is on from `b`, rad, the nearest way round: a board's sensor knows its motor's one turn, and that is a blade's place on to
    the next. By the turns counted besides, rotors put on their pad at rest were asked back over all those their shaft had made, and never started."""
    return math.remainder(a - b, math.tau)


class Side:

    """One shaft's angle and speed, of its motors', rad and rad/s, while it is `held`: driving a side's two. Let go as they are, it takes hold of them where they
    then are."""

    def __init__(self):
        self.angle, self.w, self.held = 0.0, 0.0, False

    def caught(self, rotors):
        """The shaft laid where its rotors are, where it was not held: amid them, at their mean speed."""
        if not self.held:
            first, n = rotors[0]['angle'], len(rotors)
            self.angle = (first + sum(off(r['angle'], first) for r in rotors) / n) % math.tau
            self.w, self.held = sum(r['w'] for r in rotors) / n, True

    def asked(self, rotors, speed, dt):
        """The rotors' speeds for a tick of `dt` s on the way to `speed`, rad/s: the shaft's, each with what it lags by made good."""
        self.caught(rotors)
        lags = [off(self.angle, r['angle']) for r in rotors]
        pace = min(speed, min(r['w'] for r in rotors) + AHEAD) - PACE * max(0.0, *lags)
        self.w += max(-SLEW * dt, min(SLEW * dt, pace - self.w))
        self.angle = (self.angle + self.w * dt) % math.tau
        return [self.w + max(-TRIM * self.w, min(TRIM * self.w, HOLD * lag)) for lag in lags]


class Shaft:

    """The craft's two shafts, the left side's and the right's (`heliquad_form.ROTORS`)."""

    def __init__(self):
        self.sides = [(Side(), [k for k, (_name, on, _end, _ahead) in enumerate(form.ROTORS) if on == side]) for side in (-1.0, 1.0)]

    def caught(self, rotors):
        """Each shaft laid where its rotors are (`Side.caught`)."""
        for side, own in self.sides:
            side.caught([rotors[k] for k in own])

    def let_go(self):
        """Neither shaft on its rotors: they run down, or are being started, each on its own."""
        for side, _own in self.sides:
            side.held = False

    def limits(self, _limits):
        """None: what a rotor lags by, its shaft waits for (`Side.asked`), so the law is told no limit of a drive."""

    def asked(self, rotors, speeds, dt):
        """The four's speeds for a tick of `dt` s on the way to the law's `speeds`, rad/s (`Side.asked`)."""
        out = [speeds[0]] * len(rotors)
        for side, own in self.sides:
            for k, ask in zip(own, side.asked([rotors[k] for k in own], speeds[0], dt)):
                out[k] = ask
        return out

    def parted(self, rotors):
        """How far a front rotor's phase and that of the one behind it part, rad of the rotor: the worse side's."""
        return max(abs(off(rotors[a]['angle'], rotors[b]['angle'])) for _side, (a, b) in self.sides) / heliquad.GEAR
