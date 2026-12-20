"""A relay's jobs that wait: the next that fits, let in on the machine's ledger.

    waits = Waiting(jobs, ledger, commit)        # `commit`: the relay's jobs weighed (focus._Weighed)
    job, path = waits.take()                     # a baton's next, waited for, its booking's file; None once none is left
    waits.ended(job)                             # its lock and its room free: the next is looked for at once
"""
import os
import threading
import time
from contextlib import suppress

from tools.dev import background
from tools.dev.bookings import POLL_S, Locked, nested, queued, waiting


class Waiting:

    """The `jobs` of one relay that wait (a deque, the longest first) and what the relay runs of them: how many, their
    locks. The relay's tickets in `ledger`: the jobs that wait, since when; its first wide job's cores, since that came.
    A pool's jobs (`pooled`) ask no ledger: its containers are booked there themselves."""

    def __init__(self, jobs, ledger, commit, pooled):
        self.jobs, self.ledger, self.commit, self.pooled = jobs, ledger, commit, pooled
        self.turn = threading.Condition()
        self.running, self.locks, self.booked = 0, set(), 0
        self.asked_at, self.idle_since, self.wide_since = 0.0, 0.0, 0.0
        self.tickets = [os.path.join(ledger, '.wait-%d-%s' % (os.getpid(), kind)) for kind in ('jobs', 'wide')]

    def fits(self, job, room):
        """The job's lock free - an 'alone' job waits for this relay to empty, and holds it - and its
        commit within `room` (None: anything)."""
        if 'alone' in self.locks:
            return False
        if job.lock == 'alone':
            return not self.running
        if job.lock is not None and job.lock in self.locks:
            return False
        return room is None or job.gb <= room

    def take(self):
        """(the next job that fits, its booking); None once none is left. Waits while those left do not, one
        baton asking the ledger a second for all that wait - each baton asking, a relay of 28 held the ledger's
        lock without a gap - and at once when a job of this relay ends: another relay's job may end. The relay's
        first job of more than one core waits its turn among the machine's wide requests (`queued`), and every
        other job leaves their cores free."""
        with self.turn:
            while self.jobs:
                job, path = None, None
                if self.pooled:
                    job = next((j for j in self.jobs if self.fits(j, None)), None)
                    self._let_in(job)
                elif time.monotonic() - self.asked_at >= POLL_S:
                    job, path = self._asked()
                    self.asked_at = self.asked_at if job is not None else time.monotonic()
                if job is not None:
                    return job, path
                self.turn.wait(timeout=POLL_S)
            if not self.pooled:
                self.untold()
            return None

    def ended(self, job):
        """`job` run: its lock free, room where it ran - the ledger asked at once."""
        with self.turn:
            self.running -= 1
            self.locks.discard(job.lock)
            self.asked_at = 0.0
            self.turn.notify_all()

    def again(self, job):
        """`job` first among those that wait, to be run once more."""
        with self.turn:
            self.jobs.appendleft(job)
            self.turn.notify_all()

    def emptied(self):
        """None left to take, whoever waits for one woken."""
        with self.turn:
            self.jobs.clear()
            self.turn.notify_all()

    def untold(self):
        """The relay's tickets gone from the ledger."""
        for path in self.tickets:
            waiting(path, 0)

    def _let_in(self, job):
        """`job`, where there is one, out of those that wait, and counted among what the relay runs."""
        if job is None:
            return
        self.jobs.remove(job)
        self.running += 1
        if job.lock is not None:
            self.locks.add(job.lock)

    def _wide(self):
        """The first job that waits for more than one core, None where none does."""
        return next((j for j in self.jobs if j.cores > 1), None)

    def _asked(self):
        """(the next job the machine has room for, its booking) as the ledger stands, each None where none fits; the
        tickets laid anew."""
        with Locked():
            free = self.commit.free()
            used, owed, running, cores = self.commit.tallied()
            room = None if free is None or not (running or cores) else free - owed - self.commit.reserve()
            width, wide, path = background.widths()[-1], self._wide(), None
            job = self._roomed(room, used, width, wide)
            if job is not None:
                self._let_in(job)
                self.booked += 1
                path = os.path.join(self.ledger, '%d-%d' % (os.getpid(), self.booked))
                with suppress(OSError):
                    self.commit.booked(path, job)
            self._told(job, wide, width)
        return job, path

    def _roomed(self, room, used, width, wide):
        """The first job within `room` GB and within the machine's `width` of cores beside the `used` and what the wide
        requests ahead of it wait for - one wider than the width, the width -; `wide` the relay's first wide one."""
        every, sooner = queued(self.ledger), queued(self.ledger, self.tickets[1], self.wide_since or time.time())
        job = next((j for j in self.jobs if self.fits(j, room)
                    and used + min(j.cores, width) + (sooner if j is wide else every) <= width), None)
        if job is None and not self.running and nested(self.ledger):
            job = next((j for j in self.jobs if self.fits(j, room)), None)
        return job

    def _told(self, job, wide, width):
        """The tickets as `job` was taken, or none was: the jobs that wait, since the relay last took one; its first wide
        job's cores, since that job came first - the next one's turn begins when the first, `wide`, has gone."""
        self.idle_since = 0.0 if job else self.idle_since or time.time()
        waiting(self.tickets[0], 0 if job else len(self.jobs), self.idle_since,
                min((j.gb for j in self.jobs), default=0.0))
        if job is wide:
            self.wide_since = 0.0
        wide = self._wide()
        self.wide_since = (self.wide_since or time.time()) if wide else 0.0
        waiting(self.tickets[1], min(wide.cores, width) if wide else 0, self.wide_since, wide.gb if wide else 0.0)
