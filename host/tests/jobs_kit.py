"""A job ends every program started in it (`tools.dev.jobs`)."""
import sys
import time

from tools.dev import jobs
from tools.dev.job_limit import bounded

#: How long a program ended with its job may take to be gone, and how often it is asked, s.
ENDED_S, LOOK_S = 10.0, 0.02
#: A program that runs until it is ended.
RUNS = (sys.executable, '-c', 'import time; time.sleep(600)')


def _gone(runs, seconds):
    """Whether each of `runs` ended within `seconds`."""
    until = time.monotonic() + seconds
    while any(run.poll() is None for run in runs) and time.monotonic() < until:
        time.sleep(LOOK_S)
    return [run.poll() is not None for run in runs]


def test_a_job_ends_every_program_it_started(report):
    """Two programs started in one job, the job closed: both are ended, and a job closed again ends nothing more. The
    second program's job took the first's place before, and the first ran on."""
    job, runs = jobs.Job(), []
    try:
        runs += [job.started(RUNS), job.started(RUNS)]
        ran = [run.poll() is None for run in runs]
        job.close()
        gone = _gone(runs, bounded(ENDED_S))
        job.close()
    finally:
        for run in runs:
            if run.poll() is None:
                run.kill()
            run.wait()
    report.check('two programs in one job run, and both end with it', ran == [True, True] and gone == [True, True],
                 (ran, gone))
    report.check('a job closed holds nothing more', job.held == [], job.held)


TESTS = (test_a_job_ends_every_program_it_started,)
