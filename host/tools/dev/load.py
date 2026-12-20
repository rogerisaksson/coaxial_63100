"""The machine's threads that are busy, measured between two asks: what holds a relay's width.

A job's processes wait as often as they work - of those the relays booked more than half used under a tenth of a thread -,
so 28 places taken by count were 8 threads at work and the processor stood at 38 %. Past a desk's cores a relay goes by
what is busy, whoever it is: it fills what is free and stands back where other work already does. A CI runner is the
relay's alone, its threads few: there a job holds a place, and its other processes what they are busy with (`shared`).
"""
import collections
import math
import time
from contextlib import suppress

#: The least time a measure is taken over, s: shorter, one thread's slice reads as a machine's load. A job younger than
#: that is counted whole, its work not in the measure yet.
OVER_S = 3.0
#: The looks kept: one an ask, a second apart at the closest, and what a measure needs of them.
LOOKS = 16


def _idle():
    """The seconds the machine's threads have stood idle since it began, all of them together."""
    import psutil
    told = psutil.cpu_times()
    return told.idle + getattr(told, 'iowait', 0.0)


class Load:
    """The machine's busy threads, of `threads`; `idle` and `clock` a test's."""

    def __init__(self, threads, idle=_idle, clock=time.monotonic):
        self.threads, self.idle, self.clock = threads, idle, clock
        self.looks = collections.deque(maxlen=LOOKS)

    def busy(self):
        """The threads busy since the newest look OVER_S old at least; None where there is none yet, or none is told."""
        with suppress(ImportError, OSError):
            now, idle = self.clock(), self.idle()
            old = next(((t, was) for t, was in reversed(self.looks) if now - t >= OVER_S), None)
            self.looks.append((now, idle))
            if old is not None:
                return min(self.threads, max(0.0, self.threads - (idle - old[1]) / (now - old[0])))
        return None


def taken(count, young, busy, cores):
    """The places taken of a batch's width: the `count` of the jobs' processes up to the desk's `cores` - what the relays
    have whatever runs beside them -, past it the threads `busy` and the `young` jobs' own, no fewer than those cores."""
    if busy is None or count < cores:
        return count
    return max(cores, math.ceil(busy) + young)


def shared(count, jobs, young, busy):
    """The places taken of a CI runner's few threads: each of its `jobs` one, and past those what is `busy` and the
    `young` jobs' own, no more than the `count` of their processes. By count alone a suite's helpers, asleep, held a
    runner of four from its next suites: two batons idle 60 to 90 s of a part's 260."""
    return count if busy is None else max(jobs, min(count, round(busy) + young))
