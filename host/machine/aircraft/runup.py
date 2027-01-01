"""How a governed head is run up on its pad: let in softly, held as its drive locks, then by power.

    up = runup.within(IDLE_RAD_S, GOV_RAD_S)            # from the one to where it may lift, in RUNS_UP_S
    up.quick(w)                                         # the most it is sped up by at `w`, rad/s^2
    runup.let_in_s(CARD)                                # how long its pitch is let in over as it lifts, s
"""
import math
from typing import NamedTuple

from machine.aircraft.repertoire import LIFT

#: How long a head is run up in, s, and the share of its speed it leaves its pad at.
RUNS_UP_S, SPUN = 5.0, 0.97
#: A 700 filmed as it starts: its motor's rad/s, and what it speeds up by there, rad/s^2, till its drive has locked.
LET_IN = ((87.0, 50.0), (130.0, 55.0), (170.0, 75.0), (212.0, 70.0), (232.0, 35.0), (248.0, 35.0))
#: ... past that, rad/s, and how much of the most it is sped up by there, a share; how fast it goes at the last, rad/s.
LOCKED, FAST = ((290.0, 0.8), (460.0, 0.8), (520.0, 1.0)), 2660.0
#: The last share of the way, come over slower and slower, and the least it ends on, a share of the most.
LANDS, ENDS = 0.08, 0.05
#: The steps its time is summed in, and how often the most is halved in between.
CELLS, HALVES = 400, 30


def _between(rows, w):
    """The `rows`' second number at `w` of their first, straight from one to the next."""
    (was, got), *rest = rows
    for at, now in rest:
        if w < at:
            return got + (now - got) * max(0.0, w - was) / (at - was)
        was, got = at, now
    return got


class Up(NamedTuple):

    """A head's way from its `idle` to its `top`, rad/s, at the `most`, rad/s^2, its motor as fast as that 700's or so much `slower`, a share."""

    idle: float
    top: float
    most: float
    slower: float = 1.0

    def quick(self, w):
        """The most it is sped up by at `w`, rad/s^2."""
        onto = (self.top - w) / (LANDS * (self.top - self.idle))
        rows = *((at, up * self.slower) for at, up in LET_IN), *((at, share * self.most) for at, share in LOCKED)
        return min(_between(rows, w / self.slower), self.most * max(ENDS, onto))

    def lifts(self, fastest):
        """How fast it turns before it leaves its pad, rad/s, where its pack gives it `fastest`."""
        return SPUN * min(self.top, fastest)

    def takes(self):
        """How long it is from its idle to where it lifts, s."""
        cell = (self.lifts(math.inf) - self.idle) / CELLS
        return sum(cell / self.quick(self.idle + (k + 0.5) * cell) for k in range(CELLS))


def let_in_s(card):
    """How long a head has its pitch let in over as it leaves its pad in the show `card`, s: that stage's own ramp."""
    return next(ramp for name, _flown, _lasts, ramp, _gate in card if name == LIFT)


def within(idle, top, seconds=RUNS_UP_S, slower=1.0):
    """The `Up` that has a head from its `idle` where it may lift in so many `seconds`, its motor so much `slower` than that 700's, a share."""
    low, high = 0.0, top * top / idle
    for _ in range(HALVES):
        most = 0.5 * (low + high)
        low, high = (low, most) if Up(idle, top, most, slower).takes() < seconds else (most, high)
    return Up(idle, top, high, slower)
