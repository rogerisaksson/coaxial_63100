"""A relay's jobs that wait: the next that fits, let in on the machine's ledger.

    waits = Waiting(jobs, ledger, commit, pooled, refused)  # `commit`: the jobs weighed (focus._Weighed)
    job, path = waits.take()                     # a baton's next, waited for, its booking's file; None once none is left
    waits.ended(job)                             # its lock and its room free: the next is looked for at once
"""
import os
import threading
import time
from contextlib import suppress

from tools.dev import background
from tools.dev.bookings import POLL_S, Locked, holders, learned, nested, queued, waiting


class Waiting:

    """The `jobs` of one relay that wait (a deque, the longest first) and what the relay runs of them: how many, their
    locks. The relay's tickets in `ledger`: the jobs that wait, since when; its first wide job's cores, since that came.
    A pool's jobs (`pooled`) ask no ledger: its containers are booked there themselves. A job the machine could never
    let in is handed to `refused` (job, the words why) at once, never run."""

    def __init__(self, jobs, ledger, commit, pooled, refused):
        self.jobs, self.ledger, self.commit, self.pooled, self.refused = jobs, ledger, commit, pooled, refused
        self.turn = threading.Condition()
        self.running, self.locks, self.booked = 0, set(), 0
        self.asked_at, self.idle_since, self.wide_since = 0.0, 0.0, 0.0
        #: What the relay last said it waits for: said again only where that changes (`_say`).
        self.said, self.idle_since_said = None, 0.0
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
            width, path = background.widths()[-1], None
            if self.said is not None:       # waiting: the table read again - a booking set right lets the jobs in
                fresh = learned(list(self.jobs), self.ledger)
                self.jobs.clear()
                self.jobs.extend(fresh)
            self._refuse()
            # Of the jobs as they stand now: one from before the table was read again was none of them, and its own
            # ticket kept the relay's wide job out of a machine with nothing on it.
            wide = self._wide()
            job = self._roomed(room, used, width, wide)
            if job is not None:
                self._let_in(job)
                self.booked += 1
                path = os.path.join(self.ledger, '%d-%d' % (os.getpid(), self.booked))
                with suppress(OSError):
                    self.commit.booked(path, job)
            self._told(job, wide, width)
            self._say(job, room, used, width)
        return job, path

    def _refuse(self):
        """Each job that asks more than the machine could ever free over its reserve (`bookings.ceiling`: 57.9 GB of a
        desk of 63.9 GB of RAM) handed on at once, said why with the numbers: let wait, it would wait for good."""
        most, why = self.commit.ceiling()
        for job in [j for j in self.jobs if most is not None and j.gb > most]:
            self.jobs.remove(job)
            said = ('relay: %s asks %.1f GB, more than the machine could ever free over its reserve: %.1f GB, %s; '
                    'not run' % (job.name, job.gb, most, why))
            print(said, flush=True)
            self.refused(job, said)

    def _roomed(self, room, used, width, wide):
        """The first job within `room` GB and within the machine's `width` of cores beside the `used` and what the wide
        requests ahead of it wait for - one wider than the width, the width -; `wide` the relay's first wide one."""
        every, sooner = queued(self.ledger), queued(self.ledger, self.tickets[1], self.wide_since or time.time())
        job = next((j for j in self.jobs if self.fits(j, room)
                    and used + min(j.cores, width) + (sooner if j is wide else every) <= width), None)
        if job is None and not self.running and nested(self.ledger):
            job = next((j for j in self.jobs if self.fits(j, room)), None)
        return job

    def _say(self, job, room, used, width):
        """What the relay waits for, said as the wait begins and whenever that changes - never on a timer, never left
        unsaid: the least commit a job asks against the room free over the reserve, or the cores, and who holds the
        desk; the wait's end, its seconds."""
        least = min((j.gb for j in self.jobs), default=0.0)
        why = None if job is not None or not self.jobs else (
            ('commit', round(least, 1)) if room is not None and least > room else ('cores', used, width))
        if why == self.said:
            return
        held = '; '.join('relay %d (%s): %d jobs, %.1f GB' % h for h in holders(self.ledger)) or 'no relay'
        if why is None and job is None:
            pass                            # none is left to wait: refused, all of them
        elif why is None:
            print('relay: waited %.0f s, a job let in' % (time.time() - self.idle_since_said), flush=True)
        elif why[0] == 'commit':
            print('relay: %d jobs wait for commit: the least asks %.1f GB, %.1f free over the reserve (%.1f GB); the '
                  'desk held by %s' % (len(self.jobs), least, room, self.commit.reserve(), held), flush=True)
        else:
            print('relay: %d jobs wait for cores: %d of %d taken; the desk held by %s' % (len(self.jobs), used, width,
                                                                                    held), flush=True)
        self.said, self.idle_since_said = why, self.idle_since_said if self.said else time.time()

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
