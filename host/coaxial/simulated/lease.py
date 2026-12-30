"""An armed stage's lease on the board's own clock (gate op 11): the stage drops as it runs out.

    lease = Lease(clock)                   # `clock()` the board's clock now: the wall's, or the seconds it is told
    lease.counts()                         # anew from now: a motion write taken, or the stage armed
    lease.out(plays)                       # whether it has run out, asked on every look at the stage; `plays()` holds it
"""
from typing import Any

from coaxial.devices.gates import LEASE_S

#: Where a lease stands (`Lease.since`) that does not count: none runs; it ran out, till it is stated or the stage armed anew.
NONE, LAPSED = 'none', 'lapsed'


class Lease:

    """How long an armed stage stands without a motion write, and since when."""

    def __init__(self, clock):
        self.clock, self.seconds = clock, LEASE_S
        #: Since when it counts, (the clock, its time), or NONE or LAPSED.
        self.since: Any = NONE

    def counts(self):
        """Counted from now on."""
        clock = self.clock()
        self.since = clock, clock.at

    def rests(self):
        """None runs: its stage is off. One that ran out has all the same."""
        self.since = LAPSED if self.since == LAPSED else NONE

    def out(self, plays):
        """Whether it runs out now. Held while `plays()`, and counted anew where the board is told its seconds another way
        since: on the wall's, a page told its seconds on a loaded host held a setpoint 4.2 s for 5.2 of the wall's, and
        its stage dropped under its load."""
        if self.since in (NONE, LAPSED):
            return False
        clock, at = self.since
        if clock is self.clock() and clock.at - at < self.seconds:
            return False
        if clock is not self.clock() or plays():
            self.counts()
            return False
        self.since = LAPSED
        return True
