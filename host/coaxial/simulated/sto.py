"""The stand-in's STO chain on the C core (`world/src/world_sto.c`, `tools.cores.stand`)."""
import time
from typing import Callable

from tools.cores.stand import StoCore

#: The master's pilot (sto.asc's PAM8406): amplitude V, Hz.
PILOT_VOLTS, PILOT_HZ = 1.5, 5000.0
#: The board's keepalive burst (board_sto.c): its edges, the edges left below which main() renews it, and their
#: rate, Hz. A loop that stalls holds PA10 at most BURST_EDGES / BURST_HZ before it goes quiet, and never less than
#: BURST_REARM / BURST_HZ after a pass renewed it.
BURST_EDGES, BURST_REARM, BURST_HZ = 1024, 768, 200000
#: The chain's time to release or trip from any input and settle, s of the board's: 1.5 ms at the circuit's
#: (world_sto.c), many times over.
SETTLE_S = 0.05


class SimulatedSto:
    """One board's chain (`world_sto.c`): stepped to the wall's time at every look, its inputs
    as they stood since the last."""

    def __init__(self, link_volts):
        self._core = StoCore()
        self.pilot = (PILOT_VOLTS, PILOT_HZ, 0.0)
        #: +5 (AFE_ON), and whether main() runs to toggle PA10 - asleep in WFI it does not;
        #: the board wires both.
        self.rail5: Callable[[], bool] = lambda: False
        self.pumping: Callable[[], bool] = lambda: True
        self.link_volts = link_volts
        self.cinj, self.clevel, self.faultout, self.vgate = 0.0, 0.0, False, 0.0
        self._at = time.perf_counter()

    def set_pilot(self, volts, hz=PILOT_HZ, noise=0.0):
        """The master's pilot from now: amplitude V (0 none), Hz; the far end's noise, V."""
        self.advance()
        self.pilot = (float(volts), float(hz), float(noise))

    def advance(self):
        """The chain on to now, by time.perf_counter: time.monotonic steps 15.6 ms on Windows before Python 3.13,
        and a look within a step of the last moved the chain by no time (tools/dev/stepped.py)."""
        now = time.perf_counter()
        dt, self._at = now - self._at, now
        self._step(dt, self.pumping())

    def stalled(self, burst_s, held_s):
        """The chain through main() held since the last look: the keepalive's burst pumping `burst_s`, then `held_s`
        unpumped - each the stall's own span of the board's time -, the wall's since taken by the stall. Read off the
        wall, a starved processor's yield inside a 1 ms hold outlasted the burst and dropped MOE. A span of none is
        no step: a regime of no time would still be adopted."""
        for span, pumping in ((burst_s, self.pumping()), (held_s, False)):
            if span > 0.0:
                self._step(span, pumping)
        self._at = time.perf_counter()

    def _step(self, dt, pumping):
        self.cinj, self.clevel, self.faultout, self.vgate = self._core.step(
            dt, self.pilot, self.link_volts, self.rail5(), pumping)
