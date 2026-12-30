#!/usr/bin/env python3
"""What CI left red leads the suites that run first (`tools.dev.ci`). A tail read, the tuple laid, the
runner's work told; a job cut at its time says where it was. The machine's ledger - a container's cores, a
suite's ask for its emulator, a wide request's turn - is test_ci_ledger's; a job sent its emulator's cores
test_placed's.

No network: a gate's log tail as its comment holds it, and suites.py's own text. And a run fits the host it
is on (`tools.dev.machine_detector`): a suite's seconds on hosts laid here, this one measured. The gate's
workflow itself, its runner here and its parts are test_workflow's."""
import json
import os
import pathlib
import sys
import tempfile
import time
from contextlib import suppress

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report
from jobs_kit import TESTS as JOBS

#: A gate's log tail as CI's comment on a commit holds it: a suite red on a check, one crashed, the rest green.
TAIL = ('CI offline (3.14) failed. Log tail:\n\n~~~\n'
        'host: a runner, 2 cores, 4 threads, x86_64 Linux; 2.21 kernels a second a baton, 4 at once, 4.11 at 2\n'
        'test_structure.py    2557 passed, 0 failed  41.7s\n'
        'test_wasd.py         22 passed, 1 failed  479.6s\n'
        'test_sight.py        CRASHED exit=3221225477 12.0s\n'
        'test_wasd.py         22 passed, 1 failed  479.6s\n'
        'Total: ~2673  Passed: 2672, Skipped: ~0, Failed: 1, Crashed: 0, (7 of 125 suites ran)\n'
        '  test_wasd.py: no fall and no stumble on the keys from any start (13 spasms)\n~~~\n')


def test_a_log_tail_names_its_red_suites(report):
    """`ci.red`: the suites that failed a check or crashed, in their order, each once; a green tail none."""
    from tools.dev import ci
    report.check('a tail read: the suite red on a check and the one crashed, each once; the green ones not',
                 ci.red(TAIL) == ['test_wasd.py', 'test_sight.py'], ci.red(TAIL))
    report.check('a green tail names none', ci.red('test_structure.py    2557 passed, 0 failed  41.7s\n') == [])


def test_a_tail_tells_the_runner_s_work(report):
    """`ci.measured`: each suite's seconds in a tail by its runner's pace - a crash by the time it ran -, the
    most of two runs, none without a runner's pace, and its runners' batons (their median);
    `ci.told`: the newest run that ended green or red, a cancelled one passed over."""
    from tools.dev import ci
    work = ci.measured(TAIL)
    report.check("a tail's suites by its runner's pace: 41.7 s, 479.6 s and a crash at 12.0 s at 2.21 kernels a second",
                 work == {'test_structure.py': 92.2, 'test_wasd.py': 1059.9, 'test_sight.py': 26.5, 'batons': 4.0}, work)
    other = TAIL + ('host: a runner, 2 cores, 4 threads, x86_64 Linux; 1.00 kernels a second a baton, 4 at once\n'
                    'test_sight.py        CRASHED exit=None 300.1s\n')
    arm = ('host: a runner, 4 cores, 4 threads, aarch64 Linux (aarch64); 4.00 kernels a second a baton, 4 at once\n'
           'relay: the robot drawn once in 50.0 s\ntest_sight.py        5 passed, 0 failed  100.0s\n')
    report.check('each machine its own work: an arm64 one told apart, the reference without it; the drawing the work '
                 'its whole machine stood for it', ci.measured(TAIL + arm) == work and ci.measured(TAIL + arm, 'aarch64 Linux')
                 == {'test_sight.py': 400.0, 'batons': 4.0, 'drawn': 800.0}, ci.measured(TAIL + arm, 'aarch64 Linux'))
    logged = '\n'.join('offline (3.12)\tRun python tools/dev/run_tests.py --offline\t2026-11-11T16:53:34.1360273Z ' + line
                       for line in TAIL.splitlines())
    report.check("a job's whole log (gh run view --log) tells the same as its tail", ci.measured(logged) == work,
                 ci.measured(logged))
    report.check('two runs: the most each told; a tail without a runner\'s pace: nothing',
                 ci.measured(other)['test_sight.py'] == 300.1
                 and ci.measured(TAIL.replace(TAIL.splitlines()[3] + '\n', '')) == {}, ci.measured(other))
    cut = TAIL.splitlines()[3] + ''.join('\ntest_x.py %s 1 passed, %d failed  %ds' % s for s in (
        ('1/3 2/3', 0, 100), ('3/3', 1, 50), ('3/3', 0, 60)))
    report.check('slices summed, or a whole run if more; a red one red',
                 [ci.measured(cut + '\ntest_x.py 1 passed, 0 failed  %ds' % s)['test_x.py'] for s in (100, 200)]
                 == [353.6, 442.0] and ci.red(cut) == ['test_x.py'], ci.measured(cut))
    runs = [{'conclusion': 'cancelled', 'headSha': 'a'}, {'conclusion': 'failure', 'headSha': 'b'},
            {'conclusion': 'success', 'headSha': 'c'}]
    report.check('the newest run that ended green or red, a cancelled one passed over; none of none',
                 (ci.told(runs) or {}).get('headSha') == 'b' and ci.told(runs[:1]) is None, ci.told(runs))
    stopped = ci.told(runs, lambda run: [{'name': 'linux', 'conclusion': 'failure'}] * (run['headSha'] == 'a'))
    report.check('one stopped at its first red reads cancelled, and is told red by its job',
                 stopped == {'conclusion': 'failure', 'headSha': 'a'}, stopped)


#: A cut job's time, s; how long a job is run again while its cut came before it was up, s by hand - in a relay's job
#: what is left of its limit (`job_limit.bounded`): two Python starts, a grandchild's behind its parent's, outlast a
#: cut of 3 s on a loaded desk -; how long a grandchild cut with its job's tree is waited for to be gone, s by hand:
#: its words back, it let its job's pipe go as it ended.
CUT_S, UP_S, GONE_S = 3.0, 60.0, 2.0
#: A job up says so in its mark, a file of the test's (`mark`), once its words are said: its pid, whole or none.
MARKED = "open(%(mark)r + '~', 'w').write(str(os.getpid())); os.replace(%(mark)r + '~', %(mark)r)"
#: A job held past its time; a grandchild in a session of its own that ignores SIGABRT, the job's pipe in hand, held
#: for good; the job that starts it and is held past its time.
HELD = "import os, time; print('-- held --', flush=True); " + MARKED + '; time.sleep(60)'
GRAND = ("import os, signal, threading; signal.signal(signal.SIGABRT, signal.SIG_IGN); print('grand', flush=True); "
         + MARKED + '; threading.Event().wait()')
CHILD = 'import subprocess, sys, time; subprocess.Popen([sys.executable, "-c", %r], start_new_session=True); time.sleep(60)'


def _until(done, wait_s):
    """Whether `done()` came true within `wait_s`, looked at every 20 ms."""
    end = time.monotonic() + wait_s
    while not done():
        if time.monotonic() >= end:
            return False
        time.sleep(0.02)
    return True


def _gone(pid, at):
    """Whether process `pid`, begun by the wall time `at`, has ended: none there or one begun since, or a zombie."""
    import psutil
    try:
        process = psutil.Process(pid)
        return process.create_time() > at or process.status() == psutil.STATUS_ZOMBIE
    except psutil.Error:
        return True


def _cut(name, coded, folder):
    """`focus.run` in the relay's environment (`focus.environment`) on a job of `coded(mark)` cut at CUT_S, its mark in
    `folder`; run again while the cut came before it was up, UP_S at the most (`job_limit.bounded`): (what it printed,
    its code, its seconds, (its marking pid, when it marked) - None, never up at its cut -, its runs)."""
    from tools.dev import focus
    from tools.dev.job_limit import bounded
    end, runs = time.monotonic() + bounded(UP_S), 0
    while True:
        runs += 1
        mark = os.path.join(folder, '%s%d' % (name, runs))
        out, code, took = focus.run(focus.Job(name, [sys.executable, '-c', coded(mark)], timeout=CUT_S),
                                    focus.environment())
        up = (int(pathlib.Path(mark).read_text()), os.path.getmtime(mark)) if os.path.exists(mark) else None
        if up is not None or time.monotonic() >= end:
            return out, code, took, up, runs


def _left(folder):
    """The pids of the processes marked in `folder` still there, each then killed: none outlives the test."""
    import psutil
    left = []
    for name in sorted(n for n in os.listdir(folder) if not n.endswith('~')):
        at = os.path.join(folder, name)
        pid = int(pathlib.Path(at).read_text())
        if not _gone(pid, os.path.getmtime(at)):
            left.append(pid)
            with suppress(psutil.Error):
                psutil.Process(pid).kill()
    return left


def test_where_no_cad_kernel_is_laid_the_relay_says_so(report):
    """`run_tests._drawn` where Python has no kernel to draw the robot with: said so in a line, nothing drawn and no
    traceback told as a fault; the line read by `ci` as no drawing's time."""
    import io
    from contextlib import redirect_stdout
    from tools.dev import ci, run_tests
    said, began = io.StringIO(), time.monotonic()
    with redirect_stdout(said):
        run_tests._drawn('no_such_kernel')
    line, took = said.getvalue().strip(), time.monotonic() - began
    report.check('no CAD kernel: the relay says the robot is not drawn here and why, and tells no fault of it',
                 line.startswith('relay: the robot not drawn here: this Python has no no_such_kernel')
                 and 'fault' not in line and '\n' not in line and ci.DRAWN.match(line) is None and took < 1.0,
                 '%s (%.2f s)' % (line, took))


def test_a_job_cut_at_its_time_says_where_it_was(report):
    """`focus.run` in the relay's environment (`focus.environment`) on a job printing and then held past its
    time: what it printed comes back, not lost in a pipe's buffer - test_sight cut at 300 s on the runner
    said nothing -, on POSIX with its threads' stacks; its code None. The job's tree goes with it: a grandchild in
    a session of its own that ignores SIGABRT, the job's pipe in hand, held the baton its whole life. A run whose
    cut came before the job was up, its words unsaid, is no case of it and is run again (`_cut`)."""
    from tools.dev.job_limit import bounded
    with tempfile.TemporaryDirectory() as folder:
        out, code, took, up, runs = _cut('held', lambda mark: HELD % {'mark': mark}, folder)
        report.check('a job cut at its time: what it printed and its code None, at its time',
                     up is not None and '-- held --' in out and code is None and took < 30.0,
                     '%r %r %.1f s, up at its cut %s, run %d times' % (out[:80], code, took, up is not None, runs))
        report.check('on POSIX its stacks with it', ('most recent call first' in out) == (os.name != 'nt'), out[-200:])
        out, code, took, up, runs = _cut('tree', lambda mark: CHILD % (GRAND % {'mark': mark}), folder)
        gone = up is not None and _until(lambda: _gone(*up), bounded(GONE_S))
        left = _left(folder)
    report.check('a job cut at its time takes its tree with it, its baton free at its time (25 s for 3 before)',
                 up is not None and 'grand' in out and code is None and took < 30.0 and gone,
                 '%r %r %.1f s; its grandchild %s; run %d times; marked processes left and killed: %s'
                 % (out[:80], code, took, 'never up at its cut' if up is None else 'gone' if gone else 'there',
                    runs, left or 'none'))


def test_the_red_suites_lead_those_that_run_first(report):
    """`ci.led` on suites_failed.py's own text: CI's red suites at the head of FAILED_FIRST, the rest after in their
    order, none twice, the text about the tuple untouched; nothing laid where they lead already."""
    import ast
    from tools.dev import ci, suites, suites_failed
    with open(os.path.join(os.path.dirname(os.path.abspath(suites.__file__)), 'suites_failed.py'), encoding='utf-8') as f:
        source = f.read()
    was = list(suites_failed.FAILED_FIRST)
    lead = [was[-1], 'test_never_there.py']
    laid = ci.led(source, lead)
    now = next(ast.literal_eval(node.value) for node in ast.parse(laid).body
               if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'FAILED_FIRST')
    report.check("CI's red suites at the head of FAILED_FIRST, the others after in their order, none twice",
                 list(now) == lead + was[:-1], list(now)[:4])
    cut = lambda text: ci.FIRST.sub('', text)
    report.check('the text about the tuple untouched, its lines no wider than before',
                 cut(laid) == cut(source) and max(map(len, laid.splitlines())) <= max(map(len, source.splitlines())))
    report.check('suites that lead already, or none: the same text',
                 ci.led(source, was[:2]) == source and ci.led(source, []) == source and ci.led('x = 1\n', lead) == 'x = 1\n')


def test_a_suite_s_seconds_are_the_host_s(report):
    """`machine_detector.expected` on hosts laid here - a runner of four cores half as fast, a host twice as
    fast -: the tree's record by the pace it was run at, the table's work where it has none; and this host
    measured at two batons."""
    from tools.dev import machine_detector as m
    seconds, paces, work = {'test_own.py': 100.0, 'test_old.py': 30.0}, {'test_own.py': 8.0}, {'test_far.py': 1600.0,
                                                                                               'test_own.py': 1.0}
    slow, fast = (m.expected(seconds, paces, pace, work) for pace in (4.0, 16.0))
    report.check('run at 8 kernels a second, 100 s: 200 s on a host half as fast, 50 s on one twice as fast',
                 (slow['test_own.py'], fast['test_own.py']) == (200.0, 50.0), (slow['test_own.py'], fast['test_own.py']))
    report.check("a suite the tree has no record of: its work in the table over the host's pace; one with no pace "
                 'kept: as it stands', (slow['test_far.py'], fast['test_far.py'], slow['test_old.py']) == (400.0, 100.0, 30.0),
                 (slow['test_far.py'], fast['test_far.py'], slow['test_old.py']))
    new = m.expected(seconds, paces, 4.0, work, suites=('test_new.py', 'test_own.py'))
    report.check('a suite neither knows: as the heaviest they know till its first whole run, 400 s; one known: its own',
                 (new['test_new.py'], new['test_own.py']) == (400.0, 200.0), (new['test_new.py'], new['test_own.py']))
    here = m.host(2)
    report.check('this host measured: its cores, its threads, a pace at two batons',
                 here['cores'] >= 1 and here['threads'] >= here['cores'] and here['width'] == 2 and here['pace'] > 0.0,
                 m.said(here))


def test_the_gate_s_suites_have_their_work(report):
    """tests/work.json holds a row a suite of the offline gate - the gate a host with no record of its own
    runs, GitHub's runner: one without is planned as the heaviest suite, not as itself (laid from a gate
    stopped at its first red suite, the table had none of eleven). A new suite's row: run it whole, then
    `machine_detector.py --keep`."""
    from tools.dev import machine_detector, suites
    have = {*suites.NEEDS_BOARD, *machine_detector.table()}
    lacking = [name for name in suites.DEFAULT_SUITES if name not in have]
    report.check('every suite of the offline gate has its work in the table', not lacking, lacking)


def test_a_table_laid_keeps_what_was_not_run(report):
    """`machine_detector.keep` on a table and a record laid here: a suite the record has not keeps its row -
    read after the file was opened to be written, a run of eighteen suites left a table of 109 those
    eighteen - and a row is raised, never lowered: a tree's later run is lighter than its first."""
    from tools.dev import machine_detector as m
    record = {'seconds': {'test_own.py': 100.0, 'test_warm.py': 10.0, 'test_old.py': 30.0},
              'paces': {'test_own.py': 8.0, 'test_warm.py': 8.0}}
    with tempfile.TemporaryDirectory() as folder:
        path = pathlib.Path(folder, 'work.json')
        path.write_text(json.dumps({'test_far.py': 1600.0, 'test_own.py': 1.0, 'test_warm.py': 900.0}),
                        encoding='utf-8')
        told, held = m.keep(record, path), m.table(path)
    report.check('a suite run whole: its seconds by its pace; one with no pace: not told',
                 told == {'test_own.py': 800.0, 'test_warm.py': 80.0}, told)
    report.check('the table: the suite not run keeps its row, a heavier run raises one, a lighter run lowers none',
                 held == {'test_far.py': 1600.0, 'test_own.py': 800.0, 'test_warm.py': 900.0}, held)
    with tempfile.TemporaryDirectory() as folder:
        path = pathlib.Path(folder, 'work.json')
        path.write_text(json.dumps(held), encoding='utf-8')
        m.keep({}, path, {'test_far.py': 2000.0, 'test_ci.py': 5.0, 'test_own.py': 10.0})
        ran = m.table(path)
    report.check("what GitHub's runner measured raises a row and lays a new one, lowers none",
                 ran == {'test_far.py': 2000.0, 'test_own.py': 800.0, 'test_warm.py': 900.0, 'test_ci.py': 5.0}, ran)


def test_a_batch_fits_whose_host_it_is(report):
    """`tools.dev.background` and `machine_detector.chosen` on hosts laid here: a CI runner is nobody's desk -
    nothing kept, its cores a width and its every thread another, the one that does most work taken as
    measured; a desk keeps its user a third of its cores, four at most and two at least, and fills four fifths of its
    threads, none of the kept cores'."""
    from tools.dev import background as b, machine_detector as m
    told = [b.runner(e) for e in ({'CI': 'true'}, {'CI': 'True'}, {'CI': '1'}, {}, {'CI': 'false'}, {'CI': ''})]
    report.check("a runner: CI true in a job's environment; a desk: unset, empty or false",
                 told == [True, True, True, False, False, False], told)
    desks = [(b.kept(cores, False), b.widths(cores, 2 * cores, False)) for cores in (2, 4, 8, 12, 32)]
    report.check('a desk keeps its user a third of its cores, four at most, two at least: one of 2, 2 of 4 and of 8, 4 of 12 '
                 'and of 32; its batch four fifths of the threads, or those left', desks == [
                     (1, (2,)), (2, (4,)), (2, (12,)), (4, (16,)), (4, (51,))], desks)
    runners = [(b.kept(cores, True), b.widths(cores, threads, True)) for cores, threads in ((2, 4), (4, 4), (32, 64))]
    report.check('a runner keeps none: its cores a width, its every thread another where it has more',
                 runners == [(0, (2, 4)), (0, (4,)), (0, (32, 64))], runners)
    took = [m.chosen(paces) for paces in ({2: 3.38, 4: 1.95}, {2: 3.38, 4: 1.6}, {2: 3.0, 4: 1.5}, {28: 3.2})]
    report.check('the width that does most work is taken, the narrower where two do the same', took == [4, 2, 2, 28], took)
    here = m.host(1)
    report.check('this host tells whose it is as its environment does',
                 here['runner'] == b.runner() and m.said(here).startswith('host: a %s,' % ('desk', 'runner')[b.runner()]),
                 m.said(here))


def test_past_github_s_rate_limit_a_reader_waits_and_asks_no_more(report):
    """`github.waited`: past a rate limit the wait GitHub asks - its retry-after, its primary limit's reset, else a
    minute -, none for a 403 that refuses a right; `ci.jobs_green` asks GitHub nothing more once it does not answer."""
    import email.message
    import io
    import urllib.error
    from tools.dev import ci, github

    def answer(code, said=b'', **headers):
        """An HTTPError as GitHub's answer `code` gives it, its `headers` and its body `said`."""
        held = email.message.Message()
        for name, value in headers.items():
            held[name.replace('_', '-')] = value
        return urllib.error.HTTPError('https://api.github.com/x', code, 'x', held, io.BytesIO(said))
    waits = [github.waited(answer(403, retry_after='7')), github.waited(answer(429)),
             github.waited(answer(403, x_ratelimit_remaining='0', x_ratelimit_reset='1060'), now_s=1000.0),
             github.waited(answer(403, b'You have exceeded a secondary rate limit')),
             github.waited(answer(403, b'Resource not accessible by integration')), github.waited(answer(404)),
             github.waited(ValueError('x'))]
    report.check("past a rate limit the wait GitHub asks; none for a 403 that refuses, another answer or no answer",
                 waits == [7.0, github.SECONDARY_S, 60.0, github.SECONDARY_S, None, None, None], waits)
    asked = []
    red = [{'headSha': c, 'createdAt': c, 'databaseId': k, 'conclusion': 'failure'} for k, c in enumerate('abc')]

    def gh(*words):
        """gh as GitHub past its limit answers it: the list, then nothing."""
        asked.append(words[:2])
        return red if words[1] == 'list' else None
    report.check('the greens ask GitHub nothing more once it does not answer, and say none could be asked',
                 ci.jobs_green(gh=gh) is None and asked == [('run', 'list'), ('run', 'view')], asked)


ROSTER = (test_a_log_tail_names_its_red_suites, test_a_tail_tells_the_runner_s_work,
          test_where_no_cad_kernel_is_laid_the_relay_says_so,
          test_a_job_cut_at_its_time_says_where_it_was, test_the_red_suites_lead_those_that_run_first,
          test_a_suite_s_seconds_are_the_host_s, test_the_gate_s_suites_have_their_work,
          test_a_table_laid_keeps_what_was_not_run, test_a_batch_fits_whose_host_it_is,
          test_past_github_s_rate_limit_a_reader_waits_and_asks_no_more, *JOBS)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
