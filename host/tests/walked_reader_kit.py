"""The host's reader of the board's records walked whole: fed, missed, faulted, stopped."""
import threading
import time

from coaxial.acquire.reader import BufferedReader
from coaxial.errors import NoReplyError
from walked_kit import Replayed, walked

#: How long a read may take on any host, and how often the reader is looked at, s.
READ_S, LOOK_S = 20.0, 0.002
#: The blocks a state tells apart: none, one, more.
MORE = 2


class _Board:

    """The board's records, a read at a time: each read held until it is let go, `falls` what the next one raises."""

    def __init__(self):
        self.held, self.go, self.falls, self.gone = threading.Semaphore(0), threading.Semaphore(0), None, False

    def acquire(self):
        self.held.release()
        assert self.go.acquire(timeout=READ_S), 'no read was let go'
        falls, self.falls = self.falls, None
        if isinstance(falls, Exception):
            raise falls
        return falls or []


class Reader(Replayed):

    """`BufferedReader` on a board that answers when it is told to: a block, nothing, a miss, a fault."""

    WORDS = {
        'start': lambda r: r.begun(),
        'stop': lambda r: r.ended(),
        'a block': lambda r: r.read([{'at': 0}]),
        'an empty read': lambda r: r.read([]),
        'a miss': lambda r: r.read(NoReplyError('told')),
        'a fault': lambda r: r.read(ValueError('told')),
        'take': lambda r: r.reader.take() and None,
    }
    ONCE = ('start', 'stop')
    STANDS = (
        ('failed, and still reading', lambda s: not s['failed'] or not s['reads']),
        ('reads, and says it does not', lambda s: s['reads'] == s['running']),
    )
    AFTER = {'start': (('started, and failed already', lambda _was, now, _no: not now['failed']),),
             'stop': (('stopped, and reads on', lambda _was, now, _no: not now['reads']),)}
    HOME, REST = ('stop',), ('reads', 'running')

    def fresh(self):
        self.shut()
        self.board = _Board()
        self.reader = BufferedReader(self.board.acquire, idle=0.0, max_wait=0.0)

    def shut(self):
        if getattr(self, 'reader', None) is not None:
            self.ended()

    def _rests(self):
        """The reader at its next read, or ended."""
        thread, until = self.reader._thread, time.monotonic() + READ_S
        while thread is not None and thread.is_alive() and not self.board.held.acquire(timeout=LOOK_S):
            assert time.monotonic() < until, 'the reader neither reads nor ends'

    def begun(self):
        was = self.reader.running
        self.reader.start()
        if not was:
            self._rests()

    def ended(self):
        if self.reader.running:
            self.reader._stop.set()
            self.board.go.release()
        self.reader.stop()

    def read(self, said):
        """The read the reader waits in let go with `said`: a block, or what it raises."""
        if self.reader.running:
            self.board.falls = said
            self.board.go.release()
            self._rests()

    def state(self):
        r = self.reader
        return {'reads': r._thread is not None and r._thread.is_alive(), 'running': r.running, 'failed': r.error is not None,
                'queued': min(MORE, len(r)), 'backlog': bool(r.backlog)}


def test_a_reader_in_every_order(report):
    """Started, fed, missed, faulted and stopped in every order: a reader that failed reads no more, one stopped holds no thread,
    and one started again has no fault of the run before."""
    reader = Reader()
    try:
        walk = walked(reader)
    finally:
        reader.shut()
    report.check('a reader told anything in any order reads while it runs and no longer', walk.right, walk.said())


TESTS = (test_a_reader_in_every_order,)
