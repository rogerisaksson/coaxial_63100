"""How a governed head is run up on its pad: soft off its idle, then by power, soft onto its speed.

    up = runup.within(IDLE_RAD_S, GOV_RAD_S)            # from the one to where it may lift, in RUNS_UP_S
    up.quick(w)                                         # the most it is sped up by at `w`, rad/s^2
"""
import functools
import math
from typing import NamedTuple

#: How long a head is run up in, s, and the share of its speed it leaves its pad at.
RUNS_UP_S, SPUN = 3.5, 0.97
#: Shares of the way up: by the one it is sped up by the most, and past the other by power alone.
RISES, POWERS = 0.10, 0.42
#: The last share of the way, come over slower and slower.
LANDS = 0.16
#: What it begins on, and the least it ends on, shares of the most.
BEGINS, ENDS = 0.10, 0.02
#: The steps its time is summed in.
CELLS = 400


def _share(x):
    """How quick it is sped up at `x` of the way, a share of the most."""
    onto = (1.0 - x) / LANDS * POWERS / (1.0 - LANDS)
    return max(ENDS, min(1.0, math.sqrt(BEGINS * BEGINS + max(0.0, x) / RISES), POWERS / max(x, POWERS), onto))


@functools.cache
def _takes(to):
    """How long `to` of the way takes, by the most's own time for all of it."""
    return sum(to / CELLS / _share((k + 0.5) * to / CELLS) for k in range(CELLS))


class Up(NamedTuple):

    """A head's way from its `idle` to its `top`, rad/s, at the `most`, rad/s^2."""

    idle: float
    top: float
    most: float

    def quick(self, w):
        """The most it is sped up by at `w`, rad/s^2."""
        return self.most * _share((w - self.idle) / (self.top - self.idle))

    def lifts(self, fastest):
        """How fast it turns before it leaves its pad, rad/s, where its pack gives it `fastest`."""
        return SPUN * min(self.top, fastest)


def within(idle, top, seconds=RUNS_UP_S):
    """The `Up` that has a head from its `idle` where it may lift in so many `seconds`."""
    way = top - idle
    return Up(idle, top, way * _takes((SPUN * top - idle) / way) / seconds)
