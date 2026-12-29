"""What the relay tells of a suite that crashed or was cut (test_layout)."""


def test_a_crash_names_its_test(r):
    """A suite's crash is told with the test it was in, its traceback's top past the tail kept."""
    from tools.dev.runner import parse
    crash = parse('-- the tour --\n  PASS  x\n\n-- the mount --\n' + 'y' * 2000, 1, 1.0, 300)[4] or ''
    cut = parse('-- a --\ntook 12.5 s: a\n\n-- b --\ntook 270.0 s: b\n\n-- c --\n' + 'z' * 9000, None, 300.0, 300)[4] or ''
    r.check('a suite cut out of time says where it went: each test that had ended, the longest first',
                 cut.splitlines()[1:3] == ['before it: 282 s in 2 tests, the longest b 270.0 s, a 12.5 s', '-- c --'], cut[:160])
    r.check('a crash opens on its test\'s header', crash.splitlines()[0] == '-- the mount --',
            crash[:40])


def test_waits_in_a_row_end_before_the_cut(r):
    """A job's waits that come to nothing, one after another: the first takes what is left till SAY_S before the relay's
    cut, those after it nothing - a second took the last seconds, and the job was cut with the first's words unsaid."""
    import os
    import time
    from unittest import mock

    import psutil
    from tools.dev import job_limit
    aged, waits = time.time() - psutil.Process().create_time(), []
    for left_s in (60.0, -2.0, -8.0):
        with mock.patch.dict(os.environ, {job_limit.LIMIT: str(aged + job_limit.SAY_S + left_s)}):
            waits.append(job_limit.bounded(600.0))
    r.check('a job\'s first wait ends before the relay\'s cut, those after it at once',
            50.0 < waits[0] <= 60.0 and waits[1:] == [0.0, 0.0], waits)
