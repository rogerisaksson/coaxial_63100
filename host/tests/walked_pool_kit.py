"""A relay's warm containers walked whole on the kit's own boxes: jobs, batons joining, its end."""
import itertools
import queue
import threading

from tools.dev import focus, linux_pool
from walked_kit import Replayed, walked

#: The relays walked: (a relay's jobs, the batons its pool was laid for - the first begun as the pool is entered).
RELAYS = ((2, 3), (3, 3))
#: How long the kit waits for the pool's threads to stand, s: past it one of them hangs running.
STANDS_S = 20.0


class _Free:

    """The pool's free batons, a queue the kit sees into: what lies in it and how many wait at it."""

    def __init__(self, turn):
        self.turn, self.items, self.waiting = turn, [], 0

    def put(self, item):
        with self.turn:
            self.items.append(item)
            self.turn.notify_all()

    def get(self):
        with self.turn:
            self.waiting += 1
            self.turn.notify_all()
            while not self.items:
                self.turn.wait()
            self.waiting -= 1
            return self.items.pop(0)

    def get_nowait(self):
        with self.turn:
            if not self.items:
                raise queue.Empty
            return self.items.pop(0)


class _Booking:

    """A baton's cores in the ledger: held (`path`) till let go, each letting go counted."""

    def __init__(self, held):
        self.path, self.waited, self.freed = 'held' if held else None, 0.0, 0

    def __exit__(self, *_):
        self.freed += 1


class _Box:

    """A baton's container: a job in it runs till the kit ends it or the container is removed."""

    def __init__(self, name, turn, clock):
        self.name, self.turn, self.clock, self.order = name, turn, clock, 0
        self.running = self.go = self.gone = False

    def exec_run(self, _cmd, **_how):
        with self.turn:
            self.running, self.order = not self.gone, next(self.clock)
            self.turn.notify_all()
            while not (self.go or self.gone):
                self.turn.wait()
            self.running, self.go = False, False
            if self.gone:
                raise RuntimeError('no such container')
            return 0, b'1 passed, 0 failed\n'

    def remove(self, force=False):
        with self.turn:
            self.gone = force
            self.turn.notify_all()


class Pooled(Replayed):

    """`linux_pool.Pool` as a relay uses it, its containers boxes of the kit's own and its ledger a booking each: the
    relay's jobs entering - each a thread, as a relay's baton is -, a job ending, a baton's turn coming in the
    ledger's queue, the relay's end and the pool left."""

    WORDS = {
        'a job enters': lambda p: p.entered(),
        'the job longest in its baton ends': lambda p: p.finished(0),
        'the job latest in its baton ends': lambda p: p.finished(-1),
        "a baton's turn comes": lambda p: p.joined(),
        'the relay ends': lambda p: p.ended(),
        'the pool is left': lambda p: p.left(),
    }
    STANDS = (
        ('every job of the relay entered, and more batons held than its jobs in flight',
         lambda s: s['ended'] or not s['all in'] or s['batons'] <= s['flying']),
        ('a booking let go twice', lambda s: not s['twice']),
        ('a baton let go, and its container or its booking held',
         lambda s: s['ended'] or s['boxes'] == s['held'] == s['batons']),
        ('a job waits for a baton, none runs and none is to come',
         lambda s: s['ended'] or not s['waiting'] or s['running'] or not (s['stop'] or s['all come'])),
        ('the relay ended, and a job of it waits or runs yet', lambda s: not s['ended'] or not s['flying']),
        ('the pool left, and a container or a booking held', lambda s: not s['left'] or not (s['boxes'] or s['held'])),
    )
    AFTER = {word: (('a job ended in its baton, and not answered as passed',
                     lambda was, now, no: no is not None or now['passed'] == was['passed'] + 1),)
             for word in ('the job longest in its baton ends', 'the job latest in its baton ends')}

    def __init__(self, jobs, batons):
        self.jobs, self.batons = jobs, batons
        super().__init__()

    def fresh(self):
        self.over()
        self.turn = turn = threading.Condition()
        self.pool = pool = linux_pool.Pool('linux')
        pool.env, pool.workdir, pool.width, pool._free = {}, '/w', max(self.jobs, self.batons), _Free(turn)
        pool._booked = lambda _idx, _cpus, say=None: self.booked()
        pool._started = lambda idx, _cpus, booking: self.started(idx, booking)
        pool._built.set()
        self.boxes, self.bookings, self.threads, self.answers = [], [], [], {}
        self.flying, self.came, self.is_ended, self.is_left, self.clock = 0, 1, False, False, itertools.count()
        first = self.booked()
        slot = self.started(0, first)
        pool._slots.append(slot)
        pool._free.put(slot[0])
        pool.expect(self.jobs)

    def over(self):
        """The walk's last pool ended and its jobs' threads joined, before another is laid."""
        pool = getattr(self, 'pool', None)
        if pool is not None:
            pool.abort()
            for thread in self.threads:
                thread.join(STANDS_S)

    def booked(self):
        """A baton's booking as the ledger's queue gives it: held, or none where the pool ended first."""
        booking = _Booking(not self.pool._stop.is_set())
        self.bookings.append(booking)
        return booking

    def started(self, idx, booking):
        """A baton's slot as `Pool._started` leaves it: its container made, or all of it let go where the pool ended."""
        box = _Box('r%d' % idx, self.turn, self.clock)
        self.boxes.append(box)
        self.pool._made.append(box)
        if self.pool._stop.is_set():
            self.pool._dropped((box, None, booking))
            raise RuntimeError('the relay ended')
        return box, None, booking, 4, 8

    def settle(self):
        """Every thread of the walk standing: ended, waiting for a baton none is free for, or in its baton's job."""
        def stands():
            free = self.pool._free
            parked = sum(1 for box in self.boxes if box.running and not (box.go or box.gone))
            return not (free.items and free.waiting) and self.flying == free.waiting + parked
        with self.turn:
            if not self.turn.wait_for(stands, STANDS_S):
                raise RuntimeError('a job of the relay hangs running')

    def _run(self, name):
        got = self.pool(focus.Job(name, [name]))
        with self.turn:
            self.answers[name], self.flying = got[1], self.flying - 1
            self.turn.notify_all()

    def entered(self):
        if self.is_ended or len(self.threads) == self.jobs:
            return 'the relay has no job to send in'
        with self.turn:
            self.flying += 1
        self.threads.append(threading.Thread(target=self._run, args=('job %d' % len(self.threads),), daemon=True))
        self.threads[-1].start()
        self.settle()
        return None

    def finished(self, which):
        running = sorted((box for box in self.boxes if box.running and not box.gone), key=lambda box: box.order)
        if self.is_ended or not running:
            return 'no job runs'
        with self.turn:
            running[which].go = True
            self.turn.notify_all()
        self.settle()
        return None

    def joined(self):
        if self.is_left or self.came == self.batons:
            return 'no baton waits its turn'
        self.came += 1
        self.pool._join(self.came - 1, 1 << self.came)
        self.settle()
        return None

    def ended(self):
        if self.is_left:
            return 'the pool is left'
        self.pool.abort()
        self.is_ended = True
        self.settle()
        return None

    def left(self):
        if self.is_left:
            return 'the pool is left'
        self.pool.__exit__(None, None, None)
        self.is_ended = self.is_left = True
        self.settle()
        return None

    def state(self):
        pool, free = self.pool, self.pool._free
        return {'entered': len(self.threads), 'all in': len(self.threads) == self.jobs, 'flying': self.flying,
                'waiting': free.waiting, 'all come': self.came == self.batons,
                'running': sum(1 for box in self.boxes if box.running and not box.gone),
                'batons': len(pool._slots), 'came': self.came, 'stop': pool._stop.is_set(),
                'boxes': sum(1 for box in self.boxes if not box.gone),
                'held': sum(1 for booking in self.bookings if booking.path is not None and not booking.freed),
                'twice': any(booking.freed > 1 for booking in self.bookings),
                'passed': sum(1 for code in self.answers.values() if code == 0),
                'ended': self.is_ended, 'left': self.is_left, '_answers': tuple(sorted(self.answers.items()))}


def test_a_relays_containers_in_every_order(report):
    """A relay's jobs entering its pool of containers, a job ending, a baton's turn coming, the relay's end and the
    pool left, in every order: once every job has entered, no more batons are held than jobs in flight; a baton
    let go is let go whole, its booking once; no job waits for a baton none will bring; the relay's end answers
    every job; and the pool left holds no container and no booking."""
    setattr(linux_pool, 'print', lambda *_said, **_how: None)       # what the pool says of each baton, not the walk's
    try:
        for jobs, batons in RELAYS:
            machine = Pooled(jobs, batons)
            try:
                walk = walked(machine)
            finally:
                machine.over()
            report.check("a relay of %d jobs on %d containers told anything in any order holds no baton past its jobs"
                         % (jobs, batons), walk.right, walk.said())
    finally:
        delattr(linux_pool, 'print')


TESTS = (test_a_relays_containers_in_every_order,)
