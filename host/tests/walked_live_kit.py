"""A machine run live walked whole: started, sent to, tripped and stopped in every order."""
import threading
import time

from machine.errors import MachineError
from machine.rig.alarms import Tripped
from machine.rig.live import ENDED, Live
from walked_kit import Replayed, walked

#: How long a pass may take on any host, how often its player is looked at, and a chunk's seconds, s.
PASS_S, LOOK_S, CHUNK_S = 20.0, 0.002, 0.5


class _Loop:

    """The machine's loop, held at each pass until it is let go: `falls` what its next pass raises."""

    pause, bus, _clock = 0.0, None, staticmethod(lambda: 0.0)

    def __init__(self):
        self.held, self.go, self.falls, self.free = threading.Semaphore(0), threading.Semaphore(0), None, 1

    def run(self, _seconds, watch=None):
        if watch is not None:
            watch(self)
        if self.free:                       # the pass `start` waits for
            self.free -= 1
            return
        self.held.release()
        assert self.go.acquire(timeout=PASS_S), 'no pass was let go'
        falls, self.falls = self.falls, None
        if falls is not None:
            raise falls


class _Chunk:

    """A chunk's rows, one pass long."""

    def __init__(self, machine):
        self.machine = machine

    def seconds(self):
        return CHUNK_S

    def play(self, loop, watch=None, trips=True):
        self.machine.moved += 1
        if trips:
            loop.run(CHUNK_S, watch)


class _Alarms:

    """No alarm of its own."""

    log: tuple = ()

    def begin(self):
        return 0

    def check(self, _bus):
        pass


class _Machine:

    """What `Live` asks of a machine: armed and disarmed, and how often it was moved."""

    failsafe = None

    def __init__(self):
        self.loop, self.alarms, self.armed, self.moved = _Loop(), _Alarms(), False, 0

    def arm(self):
        if self.armed:
            raise MachineError('armed already')
        self.armed = True

    def disarm(self):
        self.armed = False


class _Played(Live):

    """`Live`, its chunks a pass each."""

    def _parse(self, text):
        return _Chunk(self.machine)


class Run(Replayed):

    """A live machine told what its writer, its operator and its alarms tell it, and let go a pass at a time."""

    WORDS = {
        'start': lambda r: r.begun(),
        'stop': lambda r: r.ended(),
        'a chunk': lambda r: r.live.send('0.5 knee=5'),
        'half a line': lambda r: '; '.join(r.live.feed('0.5 kn')) or None,
        'a pass': lambda r: r.passed(),
        'a trip': lambda r: r.passed(Tripped('told')),
        'a fault': lambda r: r.passed(MachineError('told')),
    }
    ONCE = ('stop',)
    #: A player and an armed machine: neither without the other.
    SAME = (('plays', 'armed'),)
    STANDS = (
        ('ended, and something is queued', lambda s: s['status'] not in ENDED or not (s['queued'] or s['playing'])),
        ('ended, and still playing', lambda s: (s['status'] in ENDED) != s['plays']),
    )
    AFTER = {'start': (('started, and something waits to be played', lambda _was, now, no: no is not None or not (now['queued'] or now['half'])),)}
    HOME, REST = ('stop',), ('plays', 'armed', 'queued', 'playing')

    def fresh(self):
        self.shut()
        self.machine = _Machine()
        self.live = _Played(self.machine, horizon=2.0 * CHUNK_S)

    def shut(self):
        """The machine before let go to its end."""
        live = getattr(self, 'live', None)
        if live is not None and live._thread is not None:
            self.ended()

    def _rests(self):
        """The thread at its next pass, or ended."""
        thread, until = self.live._thread, time.monotonic() + PASS_S
        while thread is not None and thread.is_alive() and not self.machine.loop.held.acquire(timeout=LOOK_S):
            assert time.monotonic() < until, 'the player neither passes nor ends'

    def begun(self):
        self.machine.loop.free += not self.machine.armed
        try:
            self.live.start()
        except MachineError as why:
            self.machine.loop.free = 0
            return str(why)
        self._rests()
        return None

    def ended(self):
        thread = self.live._thread
        if thread is not None and thread.is_alive():
            self.live._stopping = True
            self.machine.loop.go.release()
        self.live.stop()

    def passed(self, falls=None):
        """One pass let go, `falls` raised in it; none waits for a machine that has ended."""
        thread = self.live._thread
        if thread is not None and thread.is_alive():
            self.machine.loop.falls = falls
            self.machine.loop.go.release()
            self._rests()

    def state(self):
        live = self.live
        return {'status': live.status, 'plays': live._thread is not None and live._thread.is_alive(), 'armed': self.machine.armed,
                'queued': len(live._chunks), 'playing': live._until > 0.0, 'half': bool(live._partial or live._block)}


def test_a_live_machine_in_every_order(report):
    """Started, sent to, tripped, faulted and stopped in every order: what is queued goes with the run it was sent to, and a start
    as it plays is refused and changes nothing. A trip had left its queue, and the next start played it."""
    run = Run()
    try:
        walk = walked(run)
    finally:
        run.shut()
    report.check('a live machine told anything in any order stands as its status says', walk.right, walk.said())


TESTS = (test_a_live_machine_in_every_order,)
