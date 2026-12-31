"""What the relay tells of a suite that crashed or was cut (test_layout)."""
import sys

#: What is left of a job till it is to say its words, s, as each of three waits begins: room, then past it twice; what
#: each asks for by hand, s; how much later than told a loaded host may begin the first.
LEFT_S, ASKED_S, SLOW_S = (60.0, -2.0, -8.0), 600.0, 10.0
#: A suite that stands in its one test, for longer than any limit here; the limits it is run under, s, each longer than
#: the one it had not begun by.
STANDS_S, LIMITS = 600.0, (9.0, 20.0, 60.0)
STANDS = '''import time
from tools.dev.focus import chosen


def test_it_stands():
    time.sleep(%r)


for test in chosen((test_it_stands,), ()):
    test()
''' % STANDS_S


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
    for left_s in LEFT_S:
        with mock.patch.dict(os.environ, {job_limit.LIMIT: str(aged + job_limit.SAY_S + left_s)}):
            waits.append(job_limit.bounded(ASKED_S))
    r.check('a job\'s first wait ends before the relay\'s cut, those after it at once',
            LEFT_S[0] - SLOW_S < waits[0] <= LEFT_S[0] and not any(waits[1:]), waits)
    with mock.patch.dict(os.environ, {job_limit.LIMIT: ''}):
        measured = job_limit.bounded(SLOW_S), job_limit.bounded(ASKED_S)
        del os.environ[job_limit.LIMIT]
        alone = job_limit.bounded(SLOW_S)
    r.check("a relay that measures cuts none: a wait there may take a suite's most, by hand its own seconds",
            measured == (job_limit.MOST_S, ASKED_S) and alone == SLOW_S, (measured, alone))


def test_a_cut_suite_says_where_it_stood(r):
    """A suite cut at its limit says the line each thread stood at: asked for them as it is cut (`focus.last_words`), on
    Windows - a kill there, with no word - by itself before the cut (`job_limit.stacks_told`)."""
    from tools.dev import focus
    out = code = ''
    for limit in LIMITS:
        job = focus.Job('stands', [sys.executable, '-X', 'utf8', '-c', STANDS], timeout=limit)
        out, code, _took = focus.run(job, focus.environment())
        if 'test_it_stands' in out:
            break
    r.check('a suite cut at its limit says the line it stood at', code is None and 'line 6 in test_it_stands' in out, out[-300:])
