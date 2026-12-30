"""The page's writer walked whole: a frame handed over, written, failed, the writer closed."""
import threading
import time

from terminal.ui import tty_out
from walked_kit import Replayed, walked

#: How long a write may take on any host, and how often the writer is looked at, s.
WRITE_S, LOOK_S = 20.0, 0.002


class _Terminal:

    """A terminal that takes a frame when it is told to: `falls` what the write raises."""

    def __init__(self):
        self.held, self.go, self.falls, self.took = threading.Semaphore(0), threading.Semaphore(0), None, 0

    def emit(self, _console, _prepared):
        self.held.release()
        assert self.go.acquire(timeout=WRITE_S), 'no write was let go'
        falls, self.falls = self.falls, None
        if falls is not None:
            raise falls
        self.took += 1


class Written(Replayed):

    """`tty_out.Writer` on a terminal that takes each frame when told: whole, or not at all."""

    WORDS = {
        'a frame': lambda w: w.put(),
        'the terminal takes it': lambda w: w.taken(None),
        'the terminal is gone': lambda w: w.taken(OSError('told')),
        'the write faults': lambda w: w.taken(ValueError('told')),
        'close': lambda w: w.closed(),
    }
    ONCE = ('close',)
    STANDS = (
        ('a frame is in flight, and nothing writes it', lambda s: not s['busy'] or s['writes']),
    )
    AFTER = {'close': (('closed, and a frame in flight', lambda _was, now, _no: not now['busy'] and not now['writes']),)}
    HOME, REST = ('close',), ('busy', 'writes')

    def fresh(self):
        self.shut()
        self.terminal, self.real = _Terminal(), tty_out.emit_atomic
        tty_out.emit_atomic = self.terminal.emit
        self.writer, self.thread = tty_out.Writer(object()), None

    def shut(self):
        if getattr(self, 'writer', None) is not None:
            self.closed()
            tty_out.emit_atomic = self.real

    def _alive(self):
        return self.thread is not None and self.thread.is_alive()

    def _rests(self):
        """The writer at its next write, or with none in flight."""
        until = time.monotonic() + WRITE_S
        while self.writer.busy() and not self.terminal.held.acquire(timeout=LOOK_S):
            assert self._alive() and time.monotonic() < until, 'the writer neither writes nor ends'

    def put(self):
        """A frame handed over where the writer is free: what refused it. A fault of the frame before is told here, once, in
        this frame's place: taken, as the telling is what the word did."""
        was = self.writer.busy()
        try:
            took = self.writer.put(('a frame',), wait=False)
        except (OSError, ValueError):
            return None
        self.thread = next((t for t in threading.enumerate() if t.name == tty_out.WRITES and t is not self.thread), self.thread)
        if took and not was:
            self._rests()
        return None if took else 'the frame before is not written'

    def taken(self, falls):
        if self.writer.busy():
            self.terminal.falls = falls
            self.terminal.go.release()
            assert self.writer.drain(WRITE_S), 'the frame stayed in flight'

    def closed(self):
        if self.writer.busy():
            self.terminal.go.release()
        self.writer.close()
        if self.thread is not None:
            self.thread.join(WRITE_S)

    def state(self):
        return {'busy': self.writer.busy(), 'writes': self._alive(), 'owed': self.writer.fault is not None}


def test_a_writer_in_every_order(report):
    """A frame handed over, taken, refused by a terminal gone or faulted in the write, and the writer closed, in every order: a
    frame in flight has a thread that writes it. A fault other than the terminal's had ended the thread and left the frame."""
    writer = Written()
    try:
        walk = walked(writer)
    finally:
        writer.shut()
    report.check('a writer told anything in any order has no frame in flight that nothing writes', walk.right, walk.said())


TESTS = (test_a_writer_in_every_order,)
