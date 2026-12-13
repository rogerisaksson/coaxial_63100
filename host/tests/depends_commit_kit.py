"""The ledger's commit held: a job booked at what its runs held, a reserve of the host's size, a floor kept."""
import os
import sys
import tempfile

#: A job that writes a mark as it starts and waits; one that holds 300 MB written for three seconds.
MARKED = "import sys, time; open(sys.argv[1], 'a').write('x'); time.sleep(%.1f)"
HELD = "import time; held = b'x' * (300 << 20); time.sleep(3.0)"


def _check_the_reserve_is_the_hosts(report):
    """The reserve is a share of the host's commit (`bookings.reserve_gb`): 2.5 GB sized on a host of 23.7 GB ran a
    desk of 96 too close - the commit no process holds as its own swung 5.2 GB there."""
    from tools.dev import bookings
    old, desk = bookings.reserve_gb(23.7), bookings.reserve_gb(96.0)
    report.check("the reserve is a share of the host's commit: 2.4 GB of 23.7, 9.6 of 96, its floor half of it",
                 abs(old - 2.37) < 0.01 and abs(desk - 9.6) < 0.01 and bookings.FLOOR_SHARE == 0.5, (old, desk))


def _check_a_job_is_booked_at_what_it_held(report):
    """A job's booking is the most its last runs held (`bookings.peaked`, `learned`) where that is more than it asks,
    never less: booked flat, a suite of 3 GB was let in as 0.3; a booking its author measured stands."""
    from tools.dev import bookings, focus
    with tempfile.TemporaryDirectory() as folder:
        for gb in (0.2, 3.1, 2.9, 0.4, 0.5, 0.6):
            bookings.peaked('heavy', gb, folder)
        bookings.peaked('light', 0.12, folder)
        jobs = [focus.Job('heavy', [], 0.3), focus.Job('light', [], 1.8), focus.Job('new', [], 0.3)]
        got = [job.gb for job in bookings.learned(jobs, folder)]
    report.check('a job is booked at the most its last five runs held where that is more than it asks, never less; '
                 'a new one as given', got == [3.1, 1.8, 0.3] and bookings.KEPT == 5, got)


def _check_a_run_is_weighed(report):
    """A relay weighs each job as it runs and keeps its most for its next booking (`focus.relay`)."""
    from tools.dev import bookings, focus
    job = focus.Job('holds its memory', [sys.executable, '-c', HELD], 0.05, 60.0)
    with tempfile.TemporaryDirectory() as folder:
        codes = [code for _job, _out, code, _took in focus.relay([job], batons=1, ledger=folder, free=lambda: 1e3)]
        again = bookings.learned([job], folder)[0].gb
    report.check('a run is weighed as it runs: a job that held 0.3 GB booked 0.05 is booked at what it held',
                 codes == [0] and 0.25 < again < 1.5, (codes, again))


def _check_the_floor_is_kept(report):
    """The machine short of commit while a relay runs: its youngest job is ended and run again; one ended
    `bookings.RERUNS` times fails and says why - nothing ended a job that took the machine's commit."""
    from tools.dev import bookings, focus
    with tempfile.TemporaryDirectory() as folder:
        mark, twice = os.path.join(folder, '.mark'), os.path.join(folder, '.twice')

        def runs(path):
            return os.path.getsize(path) if os.path.exists(path) else 0
        job = focus.Job('ended once', [sys.executable, '-c', MARKED % 2.5, mark], 0.1, 60.0)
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
    import threading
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
    _check_a_run_is_weighed(report)
    _check_the_floor_is_kept(report)
