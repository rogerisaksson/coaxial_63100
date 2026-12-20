"""Machine-wide relay ledger primitives: lock, bookings, wait tickets, tally, and admission."""
import json
import os
import time
from contextlib import suppress

from tools.dev import census
from tools.dev.suites import ROOT

#: A job's commit where a suite names none, and what the host keeps free for the rest, GB: an
#: emulator's Renode 0.6 and its Python 0.3 with OpenBLAS on one thread; eight at once left 1.3
#: of 23.7 GB with no page file, the desktop holding 17.9.
WORKER_GB, RESERVE_GB = 0.9, 2.5
#: What the host keeps free of its commit, a share of its limit: those 2.5 GB kept a host of 23.7 whole, a tenth
#: of it; on a desk of 96 GB the commit no process holds as its own - the drivers', the mapped - swung 5.2 GB in
#: four minutes and a job grew 2.9 GB past its booking, 8.1 GB together: a tenth again. RESERVE_GB itself where
#: the limit is untold.
RESERVE_SHARE = 0.1
#: A relay ends its youngest job where the free commit is under this share of the reserve - what the reserve
#: was kept for has come, and half of it is left - and runs the job again; ended RERUNS times, the job fails: one
#: that takes the machine's commit by itself is not run a third time.
FLOOR_SHARE, RERUNS = 0.5, 2
#: Each job's commit as its last runs measured it, by its name, machine-wide beside the bookings: the file, the
#: runs kept a job, the jobs kept - a tool's sweep names a job a point, and the oldest go.
PEAKS, KEPT, NAMES = '.peaks.json', 5, 4096
#: Every relay's running jobs, machine-wide: a file a job, its commit and its process. A job a
#: relay took is counted against all of them at what it has still to commit - two sessions'
#: relays each sized their batons on the same free commit and the desktop went out of memory
#: (Windows' event 2004, 10.4 GB of 23.7 free before they started).
LEDGER = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~'), 'coaxial_63100', 'relay')
#: How often a relay asks the ledger while its jobs wait, and a booking waiting for room, s.
POLL_S = 1.0
#: Between two tries at a lock another process holds, s.
LOCK_S = 0.02


class Locked:

    """The ledger held by this process alone while a relay measures, decides and books; under `name` another of
    its locks, held apart from the relays' - the emulators' ports' (`tools.emu.probes`). The system lets a lock go
    with its process: none is left held by one that died."""

    def __init__(self, name='.lock'):
        self.name = name

    def __enter__(self):
        os.makedirs(LEDGER, exist_ok=True)
        self.f = open(os.path.join(LEDGER, self.name), 'a+b')
        try:
            if os.name == 'nt':
                import msvcrt
                while True:
                    try:
                        msvcrt.locking(self.f.fileno(), msvcrt.LK_NBLCK, 1)
                        break
                    except OSError:
                        time.sleep(LOCK_S)
            else:
                import fcntl
                fcntl.flock(self.f.fileno(), fcntl.LOCK_EX)
        except BaseException:
            self.f.close()
            raise
        return self

    def __exit__(self, *exc):
        if os.name == 'nt':
            import msvcrt
            with suppress(OSError):
                self.f.seek(0)
                msvcrt.locking(self.f.fileno(), msvcrt.LK_UNLCK, 1)
        self.f.close()


def booked(path, gb, pid=None, owner=None, cores=0):
    """A job in the ledger: `gb` its commit, `pid` its process once started, held while `owner`
    (this relay) lives; `cores` a container's, or a job's past one, counted as so many processes in place of its
    own (tools.dev.ledger); the tree it runs."""
    folder = os.path.dirname(path) or LEDGER
    os.makedirs(folder, exist_ok=True)
    part = os.path.join(folder, '.%s.part' % os.path.basename(path))
    with open(part, 'w', encoding='utf-8') as f:
        json.dump({'relay': owner or os.getpid(), 'gb': gb, 'pid': pid, 'cores': cores, 'tree': str(ROOT.parent)}, f)
    os.replace(part, path)


def reserve_gb(limit=None):
    """What the host keeps free of its commit, GB: RESERVE_SHARE of its limit (`census.commit_gb`; `limit`
    where told) - a constant sized on one host ran another's commit too close."""
    limit = census.commit_gb() if limit is None else limit
    return RESERVE_GB if limit is None else RESERVE_SHARE * limit


def _peaks(ledger):
    with suppress(OSError, ValueError), open(os.path.join(ledger, PEAKS), encoding='utf-8') as f:
        table = json.load(f)
        if isinstance(table, dict):
            return table
    return {}


def peaked(name, gb, ledger=LEDGER):
    """A job's run measured: `gb`, the most its tree held, kept by `name` with its last KEPT runs', the table
    written under the ledger's lock, NAMES jobs at the most."""
    path = os.path.join(ledger, PEAKS)
    with Locked():
        table = _peaks(ledger)
        table[name] = (table.pop(name, []) + [round(float(gb), 3)])[-KEPT:]
        for old in list(table)[:max(0, len(table) - NAMES)]:
            del table[old]
        with suppress(OSError):
            with open(path + '.part', 'w', encoding='utf-8') as f:
                json.dump(table, f)
            os.replace(path + '.part', path)


def learned(jobs, ledger=LEDGER):
    """`jobs` each booked at the most its last runs held (`peaked`), by its name, where that is more than it asks:
    a flat booking let a suite of 3 GB in as 0.3. Never less than it asks - a suite's own booking is what its
    author measured, and a run after the suite grew had held less before it: a learned booking only raises."""
    table = _peaks(ledger)
    return [job._replace(gb=max(job.gb, max(table[job.name]))) if table.get(job.name) else job for job in jobs]


def _weights(watched):
    """{booking: (process, GB held, GB most)} of the bookings `watched`, read off the machine's processes once."""
    snap, weights = census.Snapshot(), {}
    for path in list(watched):
        with suppress(OSError, ValueError, KeyError), open(path, encoding='utf-8') as f:
            pid = json.load(f)['pid']
            weights[path] = (pid,) + ((None, None) if pid is None else snap.held_gb(snap.tree([pid])))
    return weights


def weighed(watched, free, fresh=False, weights=None, reserve=None):
    """A look at a relay's running jobs, `watched` {booking: [job, since, the most its tree held, its process]}:
    each tree's most kept - its processes' own peaks (`census.Snapshot.held_gb`), so a peak between two looks is
    not missed while its process lives -, `weights` {booking: (process, GB held, GB most)} as an ask of the ledger
    read them (`tally`), else read here off the machine's processes once, unless `fresh` (an ask read them within
    its period: no second read of the machine for it); (the booking, the process) of the youngest where the machine's
    free commit `free` is under the floor (FLOOR_SHARE of `reserve`, `reserve_gb` where none is told), else None -
    the job the relay ends for the machine's sake."""
    if weights is None and not fresh:
        weights = _weights(watched)
    for path, (pid, _held, most) in (weights or {}).items():
        row = watched.get(path)
        if row is not None and pid is not None:
            row[2], row[3] = max(row[2], most or 0.0), pid
    live = [path for path, row in list(watched.items()) if row[3] is not None]
    if free is None or not live or free >= FLOOR_SHARE * (reserve_gb() if reserve is None else reserve):
        return None
    young = max(live, key=lambda path: watched[path][1])
    return young, watched[young][3]


def waiting(path, count=0, since=None, gb=0.0):
    """A ticket in the ledger beside the bookings while a relay or a container waits for room - `count` jobs or
    cores and `gb` of commit, waiting since `since` (now where none is told: laid anew at every poll, a ticket read
    0 s for ever) -, gone when `count` is 0: the queue as `tools.dev.ledger.said` lists it (`.wait-<relay>-<name>`)."""
    if not count:
        with suppress(OSError):
            os.remove(path)
        return
    with suppress(OSError):
        with open(path + '.part', 'w', encoding='utf-8') as f:
            json.dump({'relay': os.getpid(), 'count': count, 'since': since or time.time(), 'gb': gb}, f)
        os.replace(path + '.part', path)


def queued(ledger=LEDGER, mine=None, before=None):
    """The cores the machine's wide requests wait for - a relay's job of more than one core, a container: their
    tickets (`waiting`), a relay's count of jobs apart - of owners that live, less the ticket `mine` and, `before`
    given, those waiting since later: what a narrower or a later request leaves free, so a wide one is not passed
    by for ever - every core let go went to the next narrow job that asked."""
    total = 0
    with suppress(OSError):
        for name in os.listdir(ledger):
            path = os.path.join(ledger, name)
            if not name.startswith('.wait-') or name.endswith(('-jobs', '.part')) or path == mine:
                continue
            with suppress(OSError, ValueError, KeyError), open(path, encoding='utf-8') as f:
                held = json.load(f)
                if census.alive(held['relay']) and (before is None or held['since'] < before):
                    total += int(held['count'])
    return total


def tally(ledger=LEDGER, weights=None):
    """(what is taken of the width - every relay's live job processes and the cores booked: a container's, an
    emulator's, a job's sent along, each counted once -; the commit every relay's running jobs have still to
    take, GB; how many run; the cores booked), machine-wide, the machine's processes read once
    (`census.Snapshot`): a job counted at its booking less what its tree holds, a container at its booking; one
    whose relay is gone, dropped. `weights`, where given, takes each job's (process, GB held, GB most) by its
    booking: what this ask read, for the relay that weighs its jobs (`weighed`)."""
    snap = census.Snapshot()
    owed, running, pids, cores, own = 0.0, 0, [], 0, []
    with suppress(OSError):
        for name in os.listdir(ledger):
            if name.startswith('.'):
                continue
            path = os.path.join(ledger, name)
            try:
                with open(path, encoding='utf-8') as f:
                    job = json.load(f)
            except (OSError, ValueError):
                continue
            # Asked live, not off the snapshot: a booking laid after it was read must not pass for dead.
            if not census.alive(job['relay']) or (job['pid'] is not None and not census.alive(job['pid'])):
                with suppress(OSError):
                    os.remove(path)
                continue
            held, most = snap.held_gb(snap.tree([job['pid']])) if job['pid'] is not None else (None, None)
            if weights is not None:
                weights[path] = (job['pid'], held, most)
            owed += max(0.0, job['gb'] - (held or 0.0))
            if job.get('cores'):
                cores += int(job['cores'])
                own += [job['pid']] * (job['pid'] is not None)
                continue
            running += 1
            pids += [job['pid']] * (job['pid'] is not None)
    return len(snap.tree(pids, own)) + running - len(pids) + cores, owed, running, cores


def nested(ledger=LEDGER):
    """Whether this process runs inside a live job booked in `ledger` (a nested relay whose
    parent is blocked waiting on it and already counted in `tally`)."""
    snap = census.Snapshot()
    me, pids = os.getpid(), []
    with suppress(OSError):
        for name in os.listdir(ledger):
            if name.startswith('.'):
                continue
            try:
                with open(os.path.join(ledger, name), encoding='utf-8') as f:
                    job = json.load(f)
            except (OSError, ValueError):
                continue
            if job.get('pid') is not None and census.alive(job['relay']) and census.alive(job['pid']):
                pids.append(job['pid'])
    return me in snap.tree(pids)


def admitted(gb, start, name, busy=None):
    """A process begun outside a relay (`start()`) where the machine's commit holds `gb` over every
    relay's owed and the reserve (`reserve_gb`) and `busy()` is not, booked in the ledger as `name` under its lock
    while it lives: (the process, its booking), or None."""
    with Locked():
        free = census.free_commit_gb()
        if (busy is not None and busy()) or (free is not None and free - tally()[1] - reserve_gb() < gb):
            return None
        proc = start()
        booking = os.path.join(LEDGER, '%s-%d-%d' % (name, os.getpid(), proc.pid))
        with suppress(OSError):
            booked(booking, gb, proc.pid, proc.pid)
        return proc, booking
