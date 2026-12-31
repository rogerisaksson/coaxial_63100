"""The ledger's commit and width: jobs booked at what their runs held, a reserve, a floor kept."""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
from unittest import mock

#: How long a queue's look at a machine is waited for, s: it asks once a second (`bookings.POLL_S`).
SOON_S = 10.0
#: How long a process whose pipe was closed is given to end, s.
ENDED_S = 60.0
#: A job that writes a mark as it starts and waits; one that holds 300 MB written for three seconds.
MARKED = "import sys, time; open(sys.argv[1], 'a').write('x'); time.sleep(%.1f)"
#: A job that writes a mark as it starts, and waits its first run till it is ended - that long at the most -, its
#: next not at all: a first run of 2.5 s ended of itself on a loaded desk before the relay's watch saw the shortage.
ONCE = ("import os, sys, time; open(sys.argv[1], 'a').write('x'); "
        "time.sleep(%.1f if os.path.getsize(sys.argv[1]) == 1 else 0.0)")
HELD = "import time; held = b'x' * (300 << 20); time.sleep(3.0)"
#: A job that holds 300 MB and lets them go - `kept`, holds them on - then waits on a child holding 300 MB of its own.
#: Off Windows a map of its own, gone as it is closed: macOS' malloc keeps a large block let go, asked to give it up or
#: not, and the system counts it the process's still - 0.6 GB read apart there.
APART = ("import mmap, os, subprocess, sys\nsize = 300 << 20\n"
         "if os.name == 'nt':\n    held = [b'x' * size]\n    go = held.clear\n"
         "else:\n    held = mmap.mmap(-1, size, flags=mmap.MAP_PRIVATE | mmap.MAP_ANON)\n    go = held.close\n"
         "    for at in range(0, size, mmap.PAGESIZE):\n        held[at] = 1\n"
         "if not {kept}:\n    go()\n"
         "subprocess.run([sys.executable, '-c', %r])" % HELD.replace('3.0', '2.5'))


def _check_the_reserve_is_the_hosts(report):
    """The reserve is a share of the host's commit (`bookings.reserve_gb`): 2.5 GB sized on a host of 23.7 GB ran a
    desk of 96 too close - the commit no process holds as its own swung 5.2 GB there."""
    from tools.dev import bookings
    old, desk = bookings.reserve_gb(23.7), bookings.reserve_gb(96.0)
    report.check("the reserve is a share of the host's commit: 2.4 GB of 23.7, 9.6 of 96, its floor half of it",
                 abs(old - 2.37) < 0.01 and abs(desk - 9.6) < 0.01 and bookings.FLOOR_SHARE == 0.5, (old, desk))


def _check_a_job_is_booked_at_what_it_held(report):
    """A job's booking is the most its last runs held (`bookings.peaked`, `learned`) where that is more than it asks,
    less where that many say so: booked flat, a suite of 3 GB was let in as 0.3, a shard of 0.1 as its suite's 5.5."""
    from tools.dev import bookings, focus
    with tempfile.TemporaryDirectory() as folder:
        for gb in (0.2, 3.1, 2.9, 0.4, 0.5, 0.6):
            bookings.peaked('heavy', gb, folder)
        bookings.peaked('light', 0.12, folder)
        for _ in range(bookings.KEPT):
            bookings.peaked('shard', 0.12, folder)
        jobs = [focus.Job('heavy', [], 0.3), focus.Job('light', [], 1.8), focus.Job('shard', [], 5.5), focus.Job('new', [], 0.3)]
        got = [job.gb for job in bookings.learned(jobs, folder)]
        for gb in (0.03, 36.4):
            bookings.peaked('told wrong', gb, folder)
        waits = bookings.learned([focus.Job('told wrong', [], 0.3)], folder)
        with open(os.path.join(folder, bookings.PEAKS), 'w', encoding='utf-8') as f:
            json.dump({'told wrong': [0.03]}, f)
        right = bookings.learned(waits, folder)
    report.check('a job is booked at the most its last five runs held where that is more than it asks, or where all '
                 'five say less; a new one as given', got == [3.1, 1.8, 0.12, 0.3] and bookings.KEPT == 5, got)
    report.check('a job that waits on a run told wrong asks its own again once the run is set right',
                 [job.gb for job in waits + right] == [36.4, 0.3], [job.gb for job in waits + right])


def _ended_unreaped(pid):
    """Waited until the process `pid` has ended, its parent yet to reap it, where the system has no `waitid`: a Mac's
    Python before 3.13, by the kernel's queue. A process ended already is no more there to wait on."""
    import select
    queue = select.kqueue()
    try:
        queue.control([select.kevent(pid, select.KQ_FILTER_PROC, select.KQ_EV_ADD, select.KQ_NOTE_EXIT)], 1, ENDED_S)
    except ProcessLookupError:
        pass
    finally:
        queue.close()


def _listed_still(pid):
    """Whether `census.alive` takes the ended process `pid` for a living one while the system lists its number."""
    import psutil
    from tools.dev import census
    with mock.patch.object(psutil, 'pid_exists', return_value=True):
        return census.alive(pid)


def _check_an_ended_process_lives_no_more(report):
    """`census.alive` of a process that ended and whose parent has not reaped it: its number answers still, and Windows lists that for a quarter of a second more on a busy core."""
    from tools.dev import census
    with subprocess.Popen([sys.executable, '-c', 'import sys; sys.stdin.read()'], stdin=subprocess.PIPE) as child:
        lives = census.alive(child.pid)
        if child.stdin is not None:
            child.stdin.close()
        if sys.platform == 'win32':
            child.wait(ENDED_S)
        elif hasattr(os, 'waitid'):
            os.waitid(os.P_PID, child.pid, os.WEXITED | os.WNOWAIT)
        else:
            _ended_unreaped(child.pid)
        ended = census.alive(child.pid)
        listed = sys.platform == 'win32' and census.CLOCKED and _listed_still(child.pid)
    report.check('a process that has ended lives no more, its parent yet to reap it', lives and not ended, (lives, ended))
    report.check('... nor while Windows still lists its number', not listed, listed)


class _Machine:

    """A machine with `used` of its width taken and no commit to count: what a relay's queue asks of it."""

    def __init__(self, used):
        self.used = used

    def free(self):
        return None

    def tallied(self):
        return self.used, 0.0, 0, 0

    def reserve(self):
        return 0.0

    def ceiling(self):
        return None, ''

    def booked(self, path, job):
        """A job let in: no booking of its own to keep."""


def _check_a_wide_job_waits_no_longer_than_the_machine(report):
    """`relay_queue.Waiting`: a job as wide as the machine, made to wait and the bookings' table read again meanwhile, is
    let in once the machine is free, and the narrow one after it. With that job's own ticket counted as another's, the
    emulator's suite stood 100 minutes on four cores, none of them taken, and would have to its job's end."""
    import collections
    from tools.dev import background, focus, relay_queue
    width, machine, got = background.widths()[-1], _Machine(background.widths()[-1]), []
    with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
        waits = relay_queue.Waiting(collections.deque([focus.Job('wide', [], 0.1, cores=width), focus.Job('narrow', [], 0.1)]),
                                    folder, machine, False, lambda *_told: None)
        taker = threading.Thread(target=lambda: got.extend(waits.take() for _ in range(2)), daemon=True)
        taker.start()
        until = time.monotonic() + SOON_S
        while waits.said is None and time.monotonic() < until:
            time.sleep(0.01)
        made, machine.used = waits.said, 0
        taker.join(SOON_S)
        waits.emptied()
        taker.join(SOON_S)
    names = [taken[0].name for taken in got if taken is not None]
    report.check('a job as wide as the machine, made to wait, is let in once the machine is free, and the next after it',
                 made is not None and names == ['wide', 'narrow'], (made, names))


def _check_a_tree_is_its_own(report):
    """`census.Snapshot.tree`: a process older than the one whose number it names as its parent is another's, and one
    whose start is untold - gone between the walk and the read - vouches for none: a job's process at the number
    wininit.exe names, gone as it was read, took 199 services into the job's tree, 36.4 GB."""
    from tools.dev import census
    snap = census.Snapshot()
    snap.parents = {10: 1, 11: 10, 12: 10, 13: 12, 14: 11, 15: 14, 16: 11, 17: 16}
    snap.kids.clear()
    for pid, parent in snap.parents.items():
        snap.kids[parent].append(pid)
    snap.began = {10: 100.0, 11: 101.0, 12: 50.0, 13: 60.0, 14: None, 15: 20.0, 16: 102.0, 17: 103.0}
    got, gone = snap.tree([10]), snap.tree([14])
    report.check("a number used again brings no one else's processes, nor does one untold: none is weighed with the job",
                 got == {10, 11, 16, 17} and gone == {14} and census.CLOCKED, (got, gone))


def _check_jobs_peak_apart(report):
    """`bookings.owed_gb`: what running jobs may still take together - the young whole, the old as peaks apart."""
    from tools.dev import bookings
    old, young = [(3.0, 60.0), (4.0, 90.0)], [(3.0, 1.0), (4.0, 2.0)]
    got = [bookings.owed_gb(told, 20.0) for told in ([], old, young, old + young)]
    report.check('old jobs owe the root of their squares, young ones their sum, both both', got == [0.0, 5.0, 7.0, 12.0], got)


def _check_containers_share_their_engine(report):
    """`bookings.tally`: what containers may still take is their bookings less what the engine's machine holds."""
    from tools.dev import bookings, census
    read, held = census.Snapshot.held_gb, []
    with tempfile.TemporaryDirectory() as folder:
        for k in range(3):
            bookings.booked(os.path.join(folder, '%d-linux-r%d' % (os.getpid(), k)), 2.5, None, os.getpid(), 2)
        try:
            for gb in (0.0, 5.0, 20.0):
                census.Snapshot.held_gb = lambda self, pids, gb=gb: gb
                held.append(bookings.tally(folder)[1])
            bookings.engine_told(6.0, folder)
            census.Snapshot.held_gb = lambda self, pids: 5.0
            held.append(bookings.tally(folder)[1])
        finally:
            census.Snapshot.held_gb = read
    report.check('three of 2.5 GB owe 7.5 on an empty engine, 2.5 where it holds 5, none where it holds 20; 1 '
                 'where an engine of 6 holds 5', held == [7.5, 2.5, 0.0, 1.0], held)


def _check_a_suites_own_jobs_ask_for_themselves(report):
    """`bookings.tally` asked from within a booked job: what that job may still take is not held from its own jobs."""
    from tools.dev import bookings, focus
    with tempfile.TemporaryDirectory() as folder:
        bookings.booked(os.path.join(folder, '%d-1' % os.getpid()), 500.0, os.getpid())
        seen, own = bookings.tally(folder), bookings.tally(folder, within=True)
        ended = [code for _job, _out, code, _took in focus.relay(
            [focus.Job('its own job', [sys.executable, '-c', 'pass'], 0.1, 60.0, 'its own job')], batons=1, ledger=folder)]
    report.check('a job of 500 GB owes the machine what it does not hold, and its own relay nothing: its job is let in',
                 seen[1] > 400.0 and seen[2] == 1 and own[1:3] == (0.0, 0) and ended == [0], (seen[1:3], own[1:3], ended))


def _check_the_width_is_what_is_busy(report):
    """`tools.dev.load`: the processes counted up to the cores, the threads measured busy past them."""
    from tools.dev import load
    clock, idle = iter((0.0, 1.0, 4.0, 5.0)), iter((0.0, 40.0, 160.0, 160.0))
    told = load.Load(64, lambda: next(idle), lambda: next(clock))
    got = [told.busy() for _ in range(4)]
    report.check('none till a look is old enough, then what was not idle since it', got == [None, None, 24.0, 34.0], got)
    cases = [load.taken(*case) for case in ((20, 5, 60.0, 28), (40, 2, 12.5, 28), (40, 3, 44.2, 28), (40, 3, None, 28))]
    report.check("the cores are the relays' by count whatever is busy; past them, what is busy and the young; unmeasured, the count",
                 cases == [20, 28, 48, 40], cases)
    few = [load.shared(*case) for case in ((6, 2, 0, 2.2), (6, 2, 0, 3.8), (6, 2, 1, 2.2), (3, 2, 0, 4.0), (6, 4, 0, 1.0),
                                           (6, 2, 0, None))]
    report.check("a runner's jobs a place each, their helpers what they are busy with, no more than they are; unmeasured, the count",
                 few == [2, 4, 3, 3, 4, 6], few)


def _check_the_settings_turn(report):
    """`tools.dev.tuned`: set from outside, read at the next ask, held between their limits, all or none, reset."""
    from tools.dev import tuned
    with tempfile.TemporaryDirectory() as folder:
        own = tuned.value(tuned.RESERVE_KEY, tuned.RESERVE, folder)
        wrong = [tuned.put(words, 56, folder) for words in (
            ['width=57'], ['reserve=0.01'], ['young=5', 'speed=9'], ['width=many'])]
        none, right = tuned.held(folder), tuned.put(['width=54', 'reserve=0.08'], 56, folder)
        got = [tuned.value(k, 0, folder) for k in (tuned.WIDTH_KEY, tuned.RESERVE_KEY, tuned.YOUNG_KEY)]
        told = tuned.said(folder)
        tuned.put([tuned.RESET], 56, folder)
        after = tuned.held(folder), tuned.said(folder), os.listdir(folder)
    report.check('past a limit, unknown or no number: refused, nothing set', all(wrong) and none == {}, (wrong, none))
    report.check('set, each read back and said; reset, each its own', own == tuned.RESERVE and right == '' and
                 got == [54, 0.08, 0] and 'width=54' in told and after == ({}, '', []), (got, told, after))


def _check_a_run_is_weighed(report):
    """A relay weighs each job as it runs and keeps its most for its next booking (`focus.relay`)."""
    from tools.dev import bookings, focus
    job = focus.Job('holds its memory', [sys.executable, '-c', HELD], 0.05, 60.0)
    with tempfile.TemporaryDirectory() as folder:
        codes = [code for _job, _out, code, _took in focus.relay([job], batons=1, ledger=folder, free=lambda: 1e3)]
        again = bookings.learned([job], folder)[0].gb
    report.check('a run is weighed as it runs: a job that held 0.3 GB booked 0.05 is booked at what it held',
                 codes == [0] and 0.25 < again < 1.5, (codes, again))


def _check_a_job_is_counted_by_the_system(report):
    """A job's most is what its processes held together as the system counted them (`background.Counted`): 300 MB let
    go before a child takes 300 of its own is one 300 at a time, though each process's own peak, summed, reads 600 -
    and 300 held on beside the child's is the 600 it took."""
    from tools.dev import bookings, focus
    got = []
    for kept in (False, True):
        job = focus.Job('apart' if not kept else 'together', [sys.executable, '-c', APART.format(kept=kept)], 0.05, 60.0)
        with tempfile.TemporaryDirectory() as folder:
            codes = [code for _job, _out, code, _took in focus.relay([job], batons=1, ledger=folder, free=lambda: 1e3)]
            got.append((codes, round(bookings.learned([job], folder)[0].gb, 2)))
    report.check('a job is booked at the most it held at once, as the system counted it: 300 MB twice apart is 0.3 GB, '
                 'together 0.6', [codes for codes, _gb in got] == [[0], [0]] and 0.25 < got[0][1] < 0.45 < got[1][1] < 0.9,
                 got)


def _check_an_ask_never_met_is_refused(report):
    """A job that asks more than the machine could ever free over its reserve (`bookings.ceiling`) is refused at once,
    said why with the numbers, never run: let wait, it waits for good."""
    from tools.dev import bookings, focus
    with tempfile.TemporaryDirectory() as folder:
        mark = os.path.join(folder, '.mark')
        most, _why = bookings.ceiling()
        job = focus.Job('more than any machine', [sys.executable, '-c', MARKED % 0.0, mark], 1e6, 60.0)
        begun = time.monotonic()
        got = list(focus.relay([job], batons=1, ledger=folder))
        took, ran = time.monotonic() - begun, os.path.exists(mark)
    said = got[0][1] if got else ''
    report.check('an ask no machine meets is refused at once and said, with the most it could free, never run',
                 most is not None and len(got) == 1 and got[0][2] == 1 and not ran and took < 30.0
                 and 'asks 1000000.0 GB' in said and ('%.1f GB' % most) in said and 'not run' in said, (said, took, ran))


def _check_the_floor_is_kept(report):
    """The machine short of commit while a relay runs: its youngest job is ended and run again; one ended
    `bookings.RERUNS` times fails and says why - nothing ended a job that took the machine's commit."""
    from tools.dev import bookings, focus
    with tempfile.TemporaryDirectory() as folder:
        mark, twice = os.path.join(folder, '.mark'), os.path.join(folder, '.twice')

        def runs(path):
            return os.path.getsize(path) if os.path.exists(path) else 0
        job = focus.Job('ended once', [sys.executable, '-c', ONCE % 60.0, mark], 0.1, 60.0)
        once = list(focus.relay([job], batons=1, ledger=folder, free=lambda: 0.5 if runs(mark) == 1 else 1e3))
        job = focus.Job('takes the machine', [sys.executable, '-c', MARKED % 30.0, twice], 0.1, 60.0)
        gone = list(focus.relay([job], batons=1, ledger=folder, free=lambda: 0.5 if runs(twice) else 1e3))
        counts = runs(mark), runs(twice)
    report.check('short of commit, the youngest job is ended and run again, to its end',
                 counts[0] == 2 and once[0][2] == 0, (counts[0], once[0][2]))
    report.check('a job ended for the commit its runs over fails and says why, run no more',
                 counts[1] == bookings.RERUNS and gone[0][2] not in (0, None) and 'not run again' in gone[0][1],
                 (counts[1], gone[0][2], gone[0][1][-90:].strip()))


def _check_the_machine_is_read_by_threads_at_once(report):
    """`census.Snapshot` from several threads at once - a relay's watch beside its asks: each call typed the
    library's functions anew, and one thread's read failed on another's types."""
    from tools.dev import census
    faults, reads = [], []

    def read():
        try:
            for _ in range(40):
                reads.append(len(census.Snapshot().parents) > 1)
        except Exception as error:
            faults.append(type(error).__name__)
    threads = [threading.Thread(target=read) for _ in range(8)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(60.0)
    report.check("eight threads read the machine's processes at once, every read whole",
                 not faults and len(reads) == 320 and all(reads), (faults[:3], len(reads)))


def test_the_ledger_holds_the_machines_commit(report):
    """`tools.dev.bookings`, `tools.dev.focus.relay`: no job let in on less commit than it takes or held back for
    more, a reserve of the host's size, and the machine's last commit never a relay's to take."""
    _check_the_reserve_is_the_hosts(report)
    _check_the_machine_is_read_by_threads_at_once(report)
    _check_a_job_is_booked_at_what_it_held(report)
    _check_a_wide_job_waits_no_longer_than_the_machine(report)
    _check_a_tree_is_its_own(report)
    _check_an_ended_process_lives_no_more(report)
    _check_jobs_peak_apart(report)
    _check_containers_share_their_engine(report)
    _check_a_suites_own_jobs_ask_for_themselves(report)
    _check_the_width_is_what_is_busy(report)
    _check_the_settings_turn(report)
    _check_a_run_is_weighed(report)
    _check_a_job_is_counted_by_the_system(report)
    _check_an_ask_never_met_is_refused(report)
    _check_the_floor_is_kept(report)
