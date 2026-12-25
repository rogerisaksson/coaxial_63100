"""Machine-wide relay ledger primitives: lock, bookings, wait tickets, tally, and admission."""
import collections
import json
import math
import os
import time
from contextlib import suppress

from tools.dev import background, census, load, tuned
from tools.dev.suites import ROOT
from tools.dev.tuned import LEDGER

#: A job's commit where a suite names none, and what the host keeps free for the rest, GB: an
#: emulator's Renode 0.6 and its Python 0.3 with OpenBLAS on one thread; eight at once left 1.3
#: of 23.7 GB with no page file, the desktop holding 17.9.
WORKER_GB, RESERVE_GB = 0.9, 2.5
#: What the host keeps free of its commit, a share of its limit: those 2.5 GB kept a host of 23.7 whole, a tenth
#: of it; on a desk of 96 GB the commit no process holds as its own - the drivers', the mapped - swung 5.2 GB in
#: four minutes and a job grew 2.9 GB past its booking, 8.1 GB together: a tenth again. RESERVE_GB itself where
#: the limit is untold.
RESERVE_SHARE = tuned.RESERVE
#: A relay ends its youngest job where the free commit is under this share of the reserve - what the reserve
#: was kept for has come, and half of it is left - and runs the job again; ended RERUNS times, the job fails: one
#: that takes the machine's commit by itself is not run a third time.
FLOOR_SHARE, RERUNS = 0.5, 2
#: Each job's commit as its last runs measured it, by its name, machine-wide beside the bookings: the file, the
#: runs kept a job, the jobs kept - a tool's sweep names a job a point, and the oldest go.
PEAKS, KEPT, NAMES = '.peaks.json', 5, 4096
#: The memory of the container engine's machine, GB, beside the bookings (`engine_told`).
ENGINE = '.engine.json'
#: LEDGER (`tools.dev.tuned`): every relay's running jobs, machine-wide: a file a job, its commit and its process.
#: A job a relay took is counted against all of them at what it may still commit (`owed_gb`) - two sessions'
#: relays each sized their batons on the same free commit and the desktop went out of memory
#: (Windows' event 2004, 10.4 GB of 23.7 free before they started).
#: What a container's booking is named by (`tools.dev.linux_pool`, `linux`, `linux_fresh`): its memory is the engine's.
CONTAINER = 'linux-'
#: How often a relay asks the ledger while its jobs wait, and a booking waiting for room, s.
POLL_S = 1.0
#: The machine's busy threads between this process' asks of the ledger.
_LOAD = load.Load(census.threads())
#: Between two tries at a lock another process holds, s; how long a file of the ledger's is asked to go (`removed`).
LOCK_S, LET_GO_S = 0.02, 10.0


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
    if not _done(os.replace, part, path):
        os.replace(part, path)


def _done(act, *paths):
    """Whether `act` (os.remove, os.replace) of a ledger's `paths` was done, asked again LET_GO_S at the most while
    another reads the file: Windows neither removes nor replaces an open one."""
    until = time.monotonic() + LET_GO_S
    while True:
        try:
            act(*paths)
            return True
        except FileNotFoundError:
            return True
        except OSError:
            if time.monotonic() >= until:
                return False
        time.sleep(LOCK_S)


def removed(path):
    """Whether `path` is gone from the ledger (`_done`): a container's booking or its ticket that stayed, another
    reading it as it ended, held its cores for as long as its relay lived."""
    return _done(os.remove, path)


def reserve_gb(limit=None):
    """What the host keeps free of its commit, GB: RESERVE_SHARE of its limit (`census.commit_gb`; `limit`
    where told), or the share set from outside (`tuned`) - a constant sized on one host ran another's commit too
    close."""
    if limit is not None:
        return RESERVE_SHARE * limit
    limit = census.commit_gb()
    return RESERVE_GB if limit is None else tuned.value(tuned.RESERVE_KEY, RESERVE_SHARE) * limit


def ram_floor_gb():
    """Physical RAM kept free of paging, GB: `background.FLOOR_GB` on a desk, `RESERVE_SHARE` of RAM on a runner."""
    if not background.runner():
        return background.FLOOR_GB
    try:
        import psutil
        return RESERVE_SHARE * (psutil.virtual_memory().total / census.GIB)
    except ImportError:
        return min(RESERVE_GB, 1.0)


def effective_free_gb():
    """Free memory in `reserve_gb()`'s frame, GB: `min(free_commit, free_ram - ram_floor + reserve_gb())` so
    subtracting `owed + reserve_gb()` throttles before commit hits `reserve_gb()` or RAM hits `ram_floor_gb()`."""
    commit, ram = census.free_commit_gb(), census.free_ram_gb()
    ram_as_commit = None if ram is None else ram - ram_floor_gb() + reserve_gb()
    if commit is None:
        return ram_as_commit
    return commit if ram_as_commit is None else min(commit, ram_as_commit)


def ceiling():
    """(the most room the machine could ever give a job over its reserve, GB - `effective_free_gb` with nothing held:
    its commit's limit less the reserve, its RAM less the floor kept of it, the less -, what bounds it, in words);
    (None, '') where neither is told. A job that asks more waits for good: refused at once (`relay_queue`)."""
    limit, ram, told = census.commit_gb(), census.ram_gb(), []
    if limit is not None:
        told.append((limit - reserve_gb(), 'its commit of %.1f GB less the reserve, %.1f' % (limit, reserve_gb())))
    if ram is not None:
        told.append((ram - ram_floor_gb(), 'its RAM of %.1f GB less the floor kept, %.1f' % (ram, ram_floor_gb())))
    return min(told, default=(None, ''))


def owed_gb(growths, young_s=tuned.YOUNG_S):
    """The commit running jobs may still take together, GB, of `growths` [(a job's booking less what it holds, its
    age, s)]: a young job's whole - a relay's first jobs all grow at once -, the older ones' as the root of their
    squares: each peaks in its own time, and what one takes another has let go. The sum held 11.1 GB back where the jobs
    together grew 1.4, 8.3 at the most: 13 cores of 28 at work, 38 GB free. Replayed on 151 jobs' own memory and 28 at
    once, the heavy ones alone and half as big again: the root alone left -8 GB free as they began, this 14.8."""
    young = sum(gb for gb, age in growths if age < young_s)
    return young + math.sqrt(sum(gb * gb for gb, age in growths if age >= young_s))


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
    """`jobs` each booked at the most its last runs held (`peaked`), by its name, where that is more than it asks -
    read again by a relay while it waits (`relay_queue`):
    a flat booking let a suite of 3 GB in as 0.3. Less than it asks where KEPT runs say so: a suite's own booking is
    the whole suite's, and each of its eleven shards took 5.5 GB of the ledger for the one that held it. What the job
    asks of itself is kept (`asks`) and read against each time: a run told wrong and set right lets a waiting job in."""
    table = _peaks(ledger)

    def told(job):
        own, runs = job.gb if job.asks is None else job.asks, table.get(job.name) or [0.0]
        return job._replace(gb=max(runs) if len(runs) >= KEPT else max(own, *runs), asks=own)
    return [told(job) for job in jobs]


def _weights(watched):
    """{booking: (process, GB held)} of the bookings `watched`, read off the machine's processes once."""
    snap, weights = census.Snapshot(), {}
    for path in list(watched):
        with suppress(OSError, ValueError, KeyError), open(path, encoding='utf-8') as f:
            pid = json.load(f)['pid']
            weights[path] = (pid, None if pid is None else snap.held_gb(snap.tree([pid])))
    return weights


def weighed(watched, free, fresh=False, weights=None, reserve=None):
    """A look at a relay's running jobs, `watched` {booking: [job, since, the most its tree was seen to hold, its
    process]}: each tree's most kept - what it holds at each look (`census.Snapshot.held_gb`); what the system counted
    between the looks is told as the job ends (`focus.run`) -, `weights` {booking: (process, GB held)} as an ask of the
    ledger read them (`tally`), else read here off the machine's processes once, unless `fresh` (an ask read them within
    its period: no second read of the machine for it); (the booking, the process) of the youngest where the machine's
    free commit `free` is under the floor (FLOOR_SHARE of `reserve`, `reserve_gb` where none is told), else None -
    the job the relay ends for the machine's sake."""
    if weights is None and not fresh:
        weights = _weights(watched)
    for path, (pid, held) in (weights or {}).items():
        row = watched.get(path)
        if row is not None and pid is not None:
            row[2], row[3] = max(row[2], held or 0.0), pid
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
        removed(path)
        return
    with suppress(OSError):
        with open(path + '.part', 'w', encoding='utf-8') as f:
            json.dump({'relay': os.getpid(), 'count': count, 'since': since or time.time(), 'gb': gb}, f)
        _done(os.replace, path + '.part', path)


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


def _live(ledger, now):
    """Each live booking of `ledger`: (its path, whether it is a container's, the job, its age, s); one whose relay or
    process is gone removed."""
    names = []
    with suppress(OSError):
        names = os.listdir(ledger)
    for name in names:
        path = os.path.join(ledger, name)
        if name.startswith('.'):
            continue
        try:
            with open(path, encoding='utf-8') as f:
                job, age = json.load(f), now - os.fstat(f.fileno()).st_mtime
        except (OSError, ValueError):
            continue
        # Asked live, not off the snapshot: a booking laid after it was read must not pass for dead.
        if not census.alive(job['relay']) or (job['pid'] is not None and not census.alive(job['pid'])):
            with suppress(OSError):
                os.remove(path)
            continue
        yield path, name.partition('-')[2].startswith(CONTAINER), job, age


def holders(ledger=LEDGER):
    """[(relay, its tree's folder, its jobs, GB booked)] of every relay with jobs booked in `ledger`, the most first:
    who holds the desk, as a relay that waits says it."""
    live = [job for _path, _boxed, job, _age in _live(ledger, time.time())]
    jobs = collections.Counter(job['relay'] for job in live)
    gb = {relay: sum(float(job['gb']) for job in live if job['relay'] == relay) for relay in jobs}
    trees = {job['relay']: os.path.basename(job.get('tree', '')) for job in live}
    return sorted(((relay, trees[relay], jobs[relay], gb[relay]) for relay in jobs), key=lambda row: -row[3])


def _held(snap, boxed, job):
    """GB held by what a booking is for: its process' tree, a block's its owner's; None untold - a container's memory
    is the engine's, a job just let in has no process yet."""
    root = job['pid'] or (job['relay'] if job.get('cores') and not boxed else None)
    return None if root is None else snap.held_gb(snap.tree([root]))


def engine_told(gb, ledger=LEDGER):
    """The container engine's machine has `gb` of memory: kept for every ask of the ledger."""
    with suppress(OSError):
        os.makedirs(ledger, exist_ok=True)
        path = os.path.join(ledger, ENGINE)
        with open(path + '.part', 'w', encoding='utf-8') as f:
            json.dump(gb, f)
        os.replace(path + '.part', path)


def _boxed(snap, boxes, ledger):
    """What containers booked at `boxes` GB together may still take: no more than their engine's machine has, less what
    it holds - sixteen booked 40 GB owed 17 over the 23 held by a machine of 27."""
    most = boxes
    with suppress(OSError, ValueError), open(os.path.join(ledger, ENGINE), encoding='utf-8') as f:
        most = min(boxes, float(json.load(f)))
    return max(0.0, most - (snap.held_gb(snap.engine) or 0.0))


def _owed(snap, growths, whole, boxes, ledger):
    """The commit that may still be taken, GB: the jobs' `growths` together (`owed_gb`), the `whole` bookings of those
    with no process yet, the containers' `boxes` (`_boxed`)."""
    return whole + (_boxed(snap, boxes, ledger) if boxes else 0.0) + owed_gb(growths, tuned.value(tuned.YOUNG_KEY, tuned.YOUNG_S, ledger))


def tally(ledger=LEDGER, weights=None, *, within=False):
    """(what is taken of the width - every relay's live job processes and the cores booked: a container's, an
    emulator's, a job's sent along, each counted once; on a desk, past its cores, the threads measured busy
    (`load.taken`), on a runner past a place a job (`load.shared`) -; the commit every relay's running jobs may still
    take together, GB (`owed_gb`); how many run; the cores booked), machine-wide, the machine's processes read once
    (`census.Snapshot`): a job counted at its booking less what its tree holds, a block's (`ledger.reserved`) less what
    its owner's does; the containers' together less what the engine's machine holds, cache it gives them as they ask
    (counted whole, nine held 22.5 GB back while that machine held 17 already); one
    whose relay is gone, dropped. `weights`, where given, takes each job's (process, GB held) by its booking: what
    this ask read, for the relay that weighs its jobs (`weighed`). Asked from `within` a job - a suite's own relay, its
    process the job's or one it started -, that job is owed nothing and is none of those that run: what it may still take
    is what is asked for here. Counted, a suite of 1.5 GB kept 1.3 of it from its own first job, on a machine with
    nothing else on it, for good."""
    snap = census.Snapshot()
    growths, whole, boxes, young, running, pids, cores, own, outer = [], 0.0, 0.0, 0, 0, [], 0, [], 0
    for path, boxed, job, age in _live(ledger, time.time()):
        held = _held(snap, boxed, job)
        if weights is not None:
            weights[path] = (job['pid'], held)
        young += max(1, int(job.get('cores') or 0)) * (age < load.OVER_S)
        if boxed:
            boxes += job['gb']
        elif held is None:
            whole += job['gb']
        else:
            inside = within and job['pid'] is not None and os.getpid() in snap.tree([job['pid']])
            outer += inside
            growths.append((max(0.0, job['gb'] - held) * (not inside), age))
        rooted = [job['pid']] * (job['pid'] is not None)
        if job.get('cores'):
            cores += int(job['cores'])
            own += rooted
            continue
        running += 1
        pids += rooted
    count = len(snap.tree(pids, own)) + running - len(pids) + cores
    if ledger == LEDGER:
        count = (load.shared(count, running + cores, young, _LOAD.busy()) if background.runner() else
                 load.taken(count, young, _LOAD.busy(), background.cores()))
    return count, _owed(snap, growths, whole, boxes, ledger), running - outer, cores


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
        free = effective_free_gb()
        if (busy is not None and busy()) or (free is not None and free - tally()[1] - reserve_gb() < gb):
            return None
        proc = start()
        booking = os.path.join(LEDGER, '%s-%d-%d' % (name, os.getpid(), proc.pid))
        with suppress(OSError):
            booked(booking, gb, proc.pid, proc.pid)
        return proc, booking
