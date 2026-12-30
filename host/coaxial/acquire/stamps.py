"""A stream's records on the host's clock: each one's time and span, the board's count unwrapped.

    stamps = stamps.Stamps()                              # a run's: nothing timed yet
    records = stamps.timed(records, sync, fields, now)    # a block's, each a `Record`; `now()` the host's seconds
"""
from coaxial.acquire.clock import WRAP
from coaxial.acquire.record import build


class Stamps:

    """A run's stamps: the count followed from block to block, and each record's span from the one before it."""

    def __init__(self):
        #: The last stamp: (its raw count, the cycles its count had wrapped by), None before one.
        self.last: tuple | None = None
        #: The last block's last record's time, None where it had none; and the run's first record while it stands alone:
        #: its span is told by the block after it.
        self.before, self.alone = None, []

    def timed(self, records, sync, fields, now):
        """The time on each of `records`, and each as a `Record` of `fields`; without `sync` they have none."""
        if not records:
            return records
        stamps = None if sync is None else [sync.to_host(count) for count in self._unwrapped(records, sync, now)]
        for record, when in zip(records, stamps or ()):
            record['time'] = when
        before, self.before = self.before, stamps[-1] if stamps else None
        out = build(records, fields, stamps, before)
        if stamps:
            began = stamps[0]
            for first in self.alone:
                first.dt = began - first.start_time
            self.alone = out if before is None and len(out) == 1 else []
        return out

    def _unwrapped(self, records, sync, now):
        """The records' stamps as monotonic cycle counts, across blocks."""
        out = []
        for raw in (record['at'] for record in records):
            self.last = raw, self._wrapped(raw, sync, now)
            out.append(sum(self.last))
        return out

    def _wrapped(self, raw, sync, now):
        """The cycles the count had wrapped by at the stamp `raw`: the host's clock picks the wrap the first is in, and
        every stamp after follows the last, a wrap added where the count falls."""
        if self.last is None:
            expected = sync.at_cycles + (now() - sync.at_host) * sync.hz
            return int(round((expected - raw) / WRAP)) * WRAP
        was, wrapped = self.last
        return wrapped + WRAP if raw < was else wrapped
