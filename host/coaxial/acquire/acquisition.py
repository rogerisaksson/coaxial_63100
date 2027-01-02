"""The acquisition surface, named in one place: a Stream of records."""
from abc import ABC, abstractmethod
from typing import Any

from coaxial.comm.hostclock import clock_of
from machine.rig.roles import Run, Stream

#: Between two looks at whether a timed burst has ended, s.
LOOK_S = 0.005


class Acquisition(Stream, ABC):

    """Configure a task, run it, take records off it."""

    def __repr__(self):
        return ('<%s - configure(), start(), acquire(), stop()>'
                % type(self).__name__)

    @abstractmethod
    def configure(self, *args, **kwargs) -> Any:
        """Set the task up, replacing whatever was there."""

    @abstractmethod
    def start(self) -> Any:
        """Begin sampling into the board's buffer."""

    @abstractmethod
    def stop(self) -> Any:
        """Stop sampling. What is already buffered stays readable."""

    @abstractmethod
    def acquire(self, *args, **kwargs) -> Any:
        """One block of records, oldest first."""

    @abstractmethod
    def latest(self, *args, **kwargs) -> Any:
        """The newest reading, taken from the live accumulator."""

    @abstractmethod
    def state(self) -> dict:
        """How the task is doing: rate, what is buffered, what was lost."""

    @abstractmethod
    def shape(self, sections=(), decimate=1) -> Any:
        """Load an anti-alias chain; none clears it."""

    def collect(self, count=-1, timeout=None):
        """Start, read `count` within `timeout`, stop: one `Run`, its seconds the board's as its read waits them
        (`clock_of`) - the stand-in's told seconds where its world is told, the PC's perf_counter on the PC's."""
        clock = clock_of(self)
        began = clock.perf()
        self.start()
        try:
            records = self.read(count, timeout)
            state = self.state()
        finally:
            self.stop()
        return Run(records, state, clock.perf() - began)

    def sweep_rate(self, channels, records=300, timeout=6.0):
        """Sweeps a second the poll loop manages over `channels`: a finite burst, timed."""
        self.shape()
        self.configure(channels, accumulate=1, digital=True, records=records, interval_us=0)
        clock = clock_of(self)
        began = clock.perf()
        self.start()
        try:
            while clock.perf() - began < timeout and not self.state()['done']:
                clock.sleep(LOOK_S)
            span = clock.perf() - began
            state = self.state()
        finally:
            self.stop()
        return (state['produced'] + state['dropped']) / max(span, 1e-6)
