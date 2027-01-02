"""The board's time on this host: the PC's clocks, or an emulated board's virtual seconds.

One emulated at a 28th of real time is stamped, timed out and waited on at its own pace
(tools.emu), so a record 20 ms apart on the board is 20 ms apart here."""
import threading
import time

#: The least a board's time may stand still before a sleep on it gives up, wall s.
STALL_S = 5.0


class HostClock:

    """`now()` a `time.time()` value, `perf()` a `perf_counter()` one, `sleep(s)` s of the
    board's: the PC's clocks, or `virtual` - the board's seconds - offset to read like them. Every interval here
    is time.perf_counter's: time.monotonic steps 15.6 ms on Windows before Python 3.13, and a pace measured over a
    READ_S of 50 ms by it was a third off. `now()` hands the wall on, a stamp, never an interval's clock."""

    #: How often the board's time is read, wall s; between, it runs on at the scale.
    READ_S = 0.05

    def __init__(self, virtual=None, scale=None):
        self._virtual = virtual
        self._read_board = virtual or (lambda: 0.0)
        self._scale = scale or (lambda: 1.0)
        self._pace = 1.0
        #: Held while the board's time is read: a bus's boards armed side by side read one clock.
        self._reading = threading.Lock()
        if virtual is not None:
            at = virtual()
            self._wall_at, self._perf_at = time.time() - at, time.perf_counter() - at
            self._read, self._read_at = at, time.perf_counter()
            self._last = at

    @property
    def virtual(self):
        """Whether this is an emulated board's time, not the PC's."""
        return self._virtual is not None

    def _sync_locked(self):
        now, wall = self._read_board(), time.perf_counter()
        if wall - self._read_at > self.READ_S and now > self._read:
            self._pace = (wall - self._read_at) / (now - self._read)
        self._read, self._read_at = now, wall
        self._last = max(self._last, now)
        return self._last

    def _sync(self):
        """The board's time read, and its pace since the last read - wall s a board s, over a
        read period at least, under one the monitor's own latency."""
        with self._reading:
            return self._sync_locked()

    def _board(self):
        """The board's seconds: read every READ_S, carried between at the scale, never back."""
        if self._virtual is None:
            return 0.0
        with self._reading:
            gone = time.perf_counter() - self._read_at
            if gone > self.READ_S:
                return self._sync_locked()
            self._last = max(self._last, self._read + gone / max(1.0, self._scale(), self._pace))
            return self._last

    def now(self):
        return time.time() if self._virtual is None else self._wall_at + self._board()

    def perf(self):
        return time.perf_counter() if self._virtual is None else self._perf_at + self._board()

    @property
    def at(self):
        """`perf()` as a look that tells the clock nothing (`Told.at`)."""
        return self.perf()

    def synced_perf(self):
        """`perf()` anchored to a fresh board read when virtual, so a quiet gap never starts from a stale estimate."""
        if self._virtual is not None:
            self._sync()
        return self.perf()

    def sleep(self, seconds):
        """`seconds` of the board's: the PC's at the scale; an emulated board's read as it
        goes, its pace between two reads being a guess - CI's runner fell behind the scale
        and a chain's settle was cut short."""
        import math
        if not (seconds > 0.0) or not math.isfinite(seconds):
            return
        if self._virtual is None:
            time.sleep(seconds * self._scale())
            return
        now_v = self._sync()
        until = now_v + seconds
        moved_v, moved_w = now_v, time.perf_counter()
        stall_s = max(STALL_S, 4.0 * self.READ_S * max(1.0, self._scale()))
        while True:
            cur_v = self._sync()
            left = until - cur_v
            if left <= 0.0:
                return
            now_w = time.perf_counter()
            if cur_v > moved_v:
                moved_v, moved_w = cur_v, now_w
            elif now_w - moved_w >= stall_s:
                return
            time.sleep(min(left * self._scale(), self.READ_S))


def _unpaced(_seconds):
    """No law run by a clock's seconds."""


class Told:

    """A stand-in's seconds: its law run by what it is told (`paced`) and by no wall, a read of
    the clock `STEP` s on. On the wall's, six processes on two logical cores, a 23 Hz ring was
    read 131 ms apart and one board's two reads came 100-134 % apart; a velocity lane's 2 s
    ended where the wall left it on its 0.7 Hz ring, 1421 rpm on Python 3.12, told 1446."""

    STEP = 0.0002
    virtual = True

    def __init__(self, paced=None):
        """The seconds told also handed to `paced`, a law run by them; None, a law its world steps itself."""
        self._paced, self._at = paced or _unpaced, 0.0
        self._paced(0.0)

    @property
    def at(self):
        """The seconds told so far, read without a STEP: what its own law may read as it runs."""
        return self._at

    def sleep(self, seconds):
        self._paced(seconds)
        self._at += seconds

    def perf(self):
        self.sleep(self.STEP)
        return self._at

    now = perf


#: The PC's own.
WALL = HostClock()


def clock_of(owner):
    """The clock of whatever `owner` - a rig, a board, a device - talks through: the board's own
    (`host_clock`, a stand-in told its seconds), its transport's, else the PC's (the stand-in,
    a broker)."""
    board = getattr(owner, 'board', owner)
    return (getattr(board, 'host_clock', None)
            or getattr(getattr(board, 'transport', None), 'host_clock', None) or WALL)
