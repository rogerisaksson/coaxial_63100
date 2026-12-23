"""The stand-in's cycle counter, tied to the host's clock as the board ties it to UTC."""
import time

from coaxial.acquire.clock import Timebase
from coaxial.simulated.values import SYSCLK_HZ


class SimulatedClock(Timebase):
    """The cycle counter tied to this host's clock, 12 ppm off: against UTC it
    shows this host's error plus its own."""

    NOMINAL_HZ = SYSCLK_HZ
    #: The crystal 12 ppm off, and the wait a trigger settles in, s.
    SKEW = 1 - 12e-6
    TRIGGER_SETTLE_S = 0.05

    def __init__(self):
        self._seq = 0
        self._latched = 0
        self._t0 = None

    def _cycles(self):
        if self._t0 is None:
            self._t0 = time.perf_counter()
        return int((time.perf_counter() - self._t0) * self.NOMINAL_HZ
                   * self.SKEW) % (1 << 32)

    def trigger(self, settle=TRIGGER_SETTLE_S):
        self._latched = self._cycles()
        self._seq += 1

    def read(self, count=None, timeout=None):
        return {'seq': self._seq, 'latched': self._latched,
                'now': self._cycles(), 'sysclk_hz': self.NOMINAL_HZ}

    def _bracket(self):
        """One latch, bracketed - on `perf_counter`, as the real one is."""
        before = time.perf_counter()
        self.trigger()
        after = time.perf_counter()
        return (before + after) / 2.0, after - before
