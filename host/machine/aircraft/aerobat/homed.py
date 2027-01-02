"""The way home of an aerobat on its side: to the runway's line and in along that, its motor cut.

    way = Way()                                          # up the runway, as the whole aerobat lands
    want, lifts = way.step(at, vel, h=h, clear=c)        # how fast it is to go, m/s in the world, and to be lifted besides, m/s^2, its tip `c` m off the floor
    way.stage                                            # HOME, IN, and CUT: its motor is, and it goes as the runway has it
"""
import math

from machine import libm
from machine.aircraft.airfield import RUNWAY_RAD

#: The stages.
HOME, IN, CUT = range(3)
#: How fast it goes home, in along the runway's line, and as its tip comes down, m/s; how that is slowed for, m/s^2.
HOME_M_S, IN_M_S, TIP_ON_M_S, SHEDS = 16.0, 14.0, 13.0, 1.5
#: How far short of the runway's middle it turns in and its tip comes down, m; how high over what stands about it goes, m.
TURNS_IN_M, TIP_ON_M, HIGH_M = 60.0, 15.0, 11.0
#: So near where it turns in it does, or so near the line, m, going so fast along it, m/s, from so far, m, and under so steep a way in, a slope.
NEAR_M, LINED_M, LINED_M_S, LINED_FROM_M, STEEP = 6.0, 6.0, 6.0, 30.0, 0.36
#: How it slows to where it turns in, m/s^2, and what it has left there, m/s; what of its height it goes a second; how fast it sinks and rises on its way at the most, m/s.
BRAKES, LEFT_M_S, RISES, CLIMBS = 2.5, 3.0, 2.5, (-4.0, 6.0)
#: So far under its height it goes no farther than it must, m, and how little that is, a share.
LOW_M, CREEPS = 5.0, 0.15
#: How fast its tip comes down at the most and as it touches, m/s; how that is taken out, m/s^2, and in how long the last of it, s.
SINKS_M_S, TOUCHES_M_S, FLARES, LAST_S = 5.0, 0.35, 3.5, 0.5
#: How a miss of its way down is taken back, 1/s: the most of it, m, under it and over.
MENDS, MISSED_M = (1.5, 1.0), (3.0, 2.5)
#: How it comes back to the line, 1/s; so far off it, m, it goes slower, a share a metre, and no less than so much.
COMES, OFF_M, SLOWER, LEAST = 1.2, 3.0, 1.0 / 6.0, 0.2
#: The tip so low, m, the motor is cut.
CUT_M = 0.10
#: So high, m, and so far short, m, its way down begins to be taken out.
FLARE_M, FLARE_AT_M = (SINKS_M_S * SINKS_M_S - TOUCHES_M_S * TOUCHES_M_S) / (2.0 * FLARES), IN_M_S * (SINKS_M_S - TOUCHES_M_S) / FLARES


def _sinks(clear):
    """(how fast its tip is to come down `clear` m off the runway, m/s; how that is slowed, m/s^2)."""
    up = max(0.0, clear)
    last, quick = TOUCHES_M_S + up / LAST_S, math.sqrt(TOUCHES_M_S * TOUCHES_M_S + 2.0 * FLARES * up)
    sinks = min(SINKS_M_S, last, quick)
    return sinks, (0.0 if sinks == SINKS_M_S else sinks / LAST_S if sinks == last else FLARES)


class Way:

    """One way home, and its stage."""

    def __init__(self):
        self.along, self.stage = (libm.sin(RUNWAY_RAD), 0.0, libm.cos(RUNWAY_RAD)), HOME

    def place(self, at):
        """(how far up the runway from its middle it is, how far across that), m."""
        x, _y, z = self.along
        return at[0] * x + at[2] * z, at[0] * z - at[2] * x

    def step(self, at, vel, *, h, clear):
        """(how fast it is to go, m/s in the world; how it is to be lifted besides, m/s^2), its middle `h` m up."""
        along, across = self.place(at)
        ahead, left = vel[0] * self.along[0] + vel[2] * self.along[2], -TIP_ON_M - along
        if self.stage == HOME:
            return self._home(at, h, lined=left > LINED_FROM_M and abs(across) < LINED_M and ahead > LINED_M_S and h < STEEP * left + 0.5 * LOW_M), 0.0
        return self._in(vel, across, left, clear)

    def _down_it(self, fast, across, up):
        """Along the runway's line at `fast` m/s and back onto it, `up` m/s."""
        x, _y, z = self.along
        return fast * x - COMES * across * z, up, fast * z + COMES * across * x

    def _home(self, at, h, *, lined):
        """To where it turns in, high."""
        (ahead, _y, aside), (ax, _h, az) = self.along, at
        x, z = -TURNS_IN_M * ahead - ax, -TURNS_IN_M * aside - az
        far = math.hypot(x, z)
        self.stage = IN if lined or (far < NEAR_M and h < HIGH_M + LOW_M) else HOME
        fast = min(HOME_M_S, math.sqrt(LEFT_M_S * LEFT_M_S + 2.0 * BRAKES * max(0.0, far - NEAR_M))) * max(CREEPS, min(1.0, (h - HIGH_M) / LOW_M + 2.0)) / max(far, NEAR_M)
        return x * fast, max(CLIMBS[0], min(CLIMBS[1], RISES * (HIGH_M - h))), z * fast

    def _in(self, vel, across, left, clear):
        """In along the line and down, its tip's sinking taken out."""
        fast = min(IN_M_S, math.sqrt(TIP_ON_M_S * TIP_ON_M_S + 2.0 * SHEDS * max(0.0, left))) * max(LEAST, min(1.0, 1.0 - SLOWER * (abs(across) - OFF_M)))
        sinks, slows = _sinks(clear)
        off = (FLARE_M + (left - FLARE_AT_M) * SINKS_M_S / IN_M_S - clear) * float(left > FLARE_AT_M)
        mends = MENDS[0] * min(MISSED_M[0], off) if off > 0.0 else MENDS[1] * max(-MISSED_M[1], off)
        self.stage = CUT if clear < CUT_M else IN
        return self._down_it(fast, across, mends - sinks), slows * max(0.0, min(1.0, 2.0 * -vel[1] / max(sinks, TOUCHES_M_S) - 1.0))
