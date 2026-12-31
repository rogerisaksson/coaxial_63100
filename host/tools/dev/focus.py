"""A suite's reach and time: the tests a command line names, a watchdog, the relay of batons.

    python -X utf8 tests/test_simulated.py sto gate     # the tests with those words in their names
    python -X utf8 tests/test_emulator.py               # its groups on the relay, a Renode each
    python -X utf8 tests/test_emulator.py board sto     # one group, one test of it

The relay: a baton a physical core and a queue of jobs, the longest first. A baton takes the
next job whose commit fits what is left and whose lock is free, and runs it in a process of its
own; a job ending hands its baton on at once, so no core idles while a job waits, whatever each
takes. `emulator://` starts one Renode a process: jobs side by side are emulators side by side.
A suite that starts one asks for its cores (`suites.asked`): they go along with its job (`run`).
A suite past a slice of the run goes on as shards (`--shard k/n`, `chosen`), side by side.
"""
import collections
import ctypes
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time
from contextlib import suppress

from tools.dev import arithmetic, background, bookings, census, warned
from tools.dev.bookings import (LEDGER, POLL_S, RERUNS, RESERVE_GB, WORKER_GB, Locked, booked, ceiling,
                                effective_free_gb, learned, peaked, reserve_gb, tally, weighed)
from tools.dev.job_limit import LIMIT, SAY_S, stacks_told, told
from tools.dev.relay_queue import Waiting
from tools.dev.suites import ROOT, asked

if os.name == 'nt':
    # No Windows Error Reporting dialog on a child's unhandled exception.
    ctypes.windll.kernel32.SetErrorMode(0x8003)

#: The ledger's queue as the relay's askers read it here: the machine's wide requests, a ticket laid.
queued, waiting = bookings.queued, bookings.waiting

#: A suite's closing line: what it passed and failed, and what it skipped.
TALLY_RE = re.compile(r'^(\d+) passed, (\d+) failed(?:, ~?(\d+) skipped)?$')

#: One job on the relay: its name, its command, its commit (GB), its time (s), its lock -
#: jobs holding the same one never run together (a board's port), 'alone' none beside it -
#: and its cores: its own and, where its suite asked (`suites.asked`), a core a machine of the
#: Renode it starts, sent along with it (`run`); its commit as it asked it, where its booking was learned
#: (`bookings.learned`).
Job = collections.namedtuple('Job', 'name argv gb timeout lock cores asks',
                             defaults=(WORKER_GB, 600.0, None, 1, None))
#: The cores sent along with a job, a mask in its environment: Renode is bound to them where it
#: starts (tools.emu.probes.Cored).
SENT = 'COAXIAL_RENODE'

#: The shard a suite's command line asks for: the k-th of n bins of its tests' work, from 1 (`picked`).
SHARD_RE = re.compile(r'^(\d+)/(\d+)$')
#: A test's seconds, said after it ran (`chosen`): its seconds, its name.
TOOK_RE = re.compile(r'^took ([\d.]+) s: (\w+)$', re.M)


def kill_tree(pid, known=None):
    """The process and every descendant, gone. Windows': by a taskkill in a console of its own - started in one
    that answers no more (`census.console`) the taskkill ended at once. Elsewhere the group by its own id, its
    leader reaped or not, then the live of `known` - its tree read before its leader went (`last_words`), read now
    where none is given - with what they started: a child in a session of its own is no member of the group, and
    an orphan is init's."""
    if os.name == 'nt':
        subprocess.run(['taskkill', '/F', '/T', '/PID', str(pid)], capture_output=True,
                       creationflags=getattr(subprocess, 'CREATE_NO_WINDOW'))
        return
    with suppress(OSError):
        os.killpg(pid, signal.SIGKILL)
    for each in census.Snapshot().tree([pid] if known is None else known):
        with suppress(OSError):
            os.kill(each, signal.SIGKILL)


def last_words(proc):
    """(stdout, stderr) of `proc` out of time, its tree killed: on POSIX each Python process of its
    group says its threads' stacks first (faulthandler on SIGABRT), SAY_S s at the most, its tree read before - a
    grandchild in a session of its own, the job's pipe in hand, held a baton 25 s past a limit of 3."""
    known = None
    if os.name != 'nt':
        known = census.Snapshot().tree([proc.pid])
        with suppress(OSError):
            os.killpg(proc.pid, signal.SIGABRT)
        with suppress(subprocess.TimeoutExpired):
            proc.wait(timeout=SAY_S)
    kill_tree(proc.pid, known)
    try:
        return proc.communicate(timeout=SAY_S)
    except subprocess.TimeoutExpired:
        for pipe in (proc.stdout, proc.stderr, proc.stdin):
            if pipe is not None:
                with suppress(OSError):
                    pipe.close()
        with suppress(OSError, subprocess.TimeoutExpired):
            proc.wait(timeout=2.0)
        return '', ''


def environment():
    """A job's environment: the relay's own, `ROOT` on `PYTHONPATH`, OpenBLAS on one thread and an x86-64's
    arithmetic held to the desk's (`tools.dev.arithmetic`) where not told, every warning shown (`warned.SHOWN`), its output unbuffered and each of its processes saying its threads' stacks on a fatal signal
    - a job cut at its time says where it was: test_sight's 300 s on GitHub's runner said nothing, its
    prints held in a pipe's buffer. No page a suite flies makes a sound of it (`coaxial.audio.speaker`): a relay runs on the
    desk its user listens at."""
    env = dict(os.environ, PYTHONIOENCODING='utf-8', PYTHONPATH=str(ROOT), PYTHONUNBUFFERED='1', PYTHONFAULTHANDLER='1',
               COAXIAL_SOUND='0')
    if env.get('TERM', '').lower() in ('dumb', 'unknown'):
        env['TERM'] = 'xterm-256color'
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
    env.setdefault('PYTHONWARNINGS', warned.SHOWN)
    return {**arithmetic.held(), **env}


def pick(tests, names):
    """The `tests` whose names hold one of `names` - `sto` picks
    test_the_sto_chain_follows_the_pilot - in the suite's order; all for no names. A name no
    test holds exits, listing them."""
    if not names:
        return list(tests)
    words = {test: test.__name__[5:] for test in tests}
    unknown = [name for name in names if not any(name in w for w in words.values())]
    if unknown:
        sys.exit('no test named %s here: %s' % (', '.join(unknown), ', '.join(words.values())))
    return [test for test in tests if any(name in words[test] for name in names)]


def _shard(arg):
    """(k, n) of a `--shard=k/n`."""
    m = SHARD_RE.match(arg.split('=', 1)[1])
    if not m or not 1 <= int(m.group(1)) <= int(m.group(2)):
        sys.exit('--shard k/n, 1 <= k <= n: %s' % arg)
    return int(m.group(1)), int(m.group(2))


def _worded(argv):
    """(the words, the shards (k, n), the `--but` words) of a suite's command line; one that tells no shard exits."""
    words, shards, without, args = [], [], [], list(argv)
    while args:
        arg = args.pop(0)
        if arg == '--shard' and args:
            arg = '--shard=' + args.pop(0)
        if arg.startswith('--shard='):
            shards.append(_shard(arg))
        elif arg.startswith('--but='):
            without.append(arg.split('=', 1)[1])
        else:
            words.append(arg)
    return words, shards, without


def picked(tests, argv, work=None):
    """The `tests` a suite's command line asks for, in the suite's order: those its words name
    (`pick`) less those a `--but=word` names - a suite's rest beside a job of their own -, and of
    them the share each `--shard k/n` gives, one within another: the k-th of n bins of equal work
    (`machine_detector.split`; each test's as the gate's runner measured it, `work` where told), so
    n shards side by side run each test once."""
    words, shards, without = _worded(argv)
    tests = [test for test in pick(tests, words) if not any(word in test.__name__[5:] for word in without)]
    if shards:
        from tools.dev import machine_detector
        weighed = machine_detector.tested(os.path.basename(sys.argv[0])) if work is None else work
        for k, n in shards:
            tests = [tests[at] for at in machine_detector.split([t.__name__[5:] for t in tests], n, weighed)[k - 1]]
    return tests


def chosen(tests, argv):
    """`picked`'s tests, each as its suite runs it, its seconds said after it (TOOK_RE): what the
    gate's runner measures a test's work by (`ci.measured`), its slices cut by (`picked`); where it stands said
    before the relay's cut of it (`job_limit.stacks_told`)."""
    stacks_told()
    for test in picked(tests, argv):
        started = time.perf_counter()
        yield test
        print('took %.1f s: %s' % (time.perf_counter() - started, test.__name__[5:]), flush=True)


def _claimed(cores):
    """[(mask, its hold)] of a job's `cores`: the job's own first, the rest all of them or none."""
    from machine.process import placed
    claims = [placed.claim() for _ in range(max(1, cores))]
    if not all(mask for mask, _held in claims[1:]):
        for _mask, held in claims[1:]:
            placed.free(held)
        del claims[1:]
    return claims


def _begun(proc, job, claims, ledger, procs, aborted):
    """`proc`, the process of `job`, bound to its core, counted among the relay's `procs` - ended where the relay was
    stopped meanwhile - and named in its booking `ledger`, the cores sent with it."""
    from machine.process import placed
    placed.bind(proc.pid, claims[0][0])
    if procs is not None:
        procs.add(proc.pid)
    if aborted is not None and aborted.is_set():
        kill_tree(proc.pid)
    if ledger is not None:
        with suppress(OSError), Locked():
            booked(ledger, job.gb, proc.pid, cores=len(claims) if len(claims) > 1 else 0)


def _heard(proc, job, claims, ledger, procs, aborted):
    """(what `proc` said, its exit code) as it ends, killed with its tree at the job's time: None for a code."""
    try:
        _begun(proc, job, claims, ledger, procs, aborted)
        out, _ = proc.communicate(timeout=job.timeout)
        return out, proc.returncode
    except subprocess.TimeoutExpired:
        return last_words(proc)[0], None
    except BaseException:
        if proc.poll() is None:
            last_words(proc)
        raise
    finally:
        if procs is not None:
            procs.discard(proc.pid)


def run(job, env=None, ledger=None, bench=False, procs=None, aborted=None, measured=None):
    """One job in a process of its own on a core of its own while it runs (`placed.claim`: moved among the batch's
    cores by the system, a job of 28 touched 40 in 5 s, nine moves a second, a tenth less work done), the rest of
    `job.cores` taken with it and sent along (SENT) for the Renode it starts, all of them or none (on its host's
    one core Renode answered late: tools.emu.probes.Cored), stdout and stderr in one, killed with its tree at its
    time, told it (LIMIT): (output, exit code - None out of time -, seconds); `ledger` its booking, its process and
    the cores sent named in it while it runs; `bench`, above normal priority from its start (Windows'); `measured`
    told, as it ends, the most it held with all it began, as the system counted it (`background.Counted`)."""
    from machine.process import placed
    started = time.monotonic()
    group = {'start_new_session': True} if os.name != 'nt' else {}
    if bench and os.name == 'nt':
        group['creationflags'] = getattr(subprocess, 'ABOVE_NORMAL_PRIORITY_CLASS')
    claims = _claimed(job.cores)
    sent = {SENT: '%x' % sum(mask for mask, _held in claims[1:]),
            LIMIT: told(job.timeout)}
    try:
        with background.Counted(job.argv, cwd=str(ROOT), env=dict(os.environ if env is None else env, **sent),
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8',
                                errors='replace', **group) as proc:
            out, code = _heard(proc, job, claims, ledger, procs, aborted)
            most = proc.most_gb()
            if measured is not None and most is not None:
                measured(most)
    finally:
        for _mask, held in claims:
            placed.free(held)
    return out or '', code, time.monotonic() - started


#: A baton that is still at its job as the relay ends is waited for this long, s: its process is killed, the thread a daemon.
RELAY_JOIN_S = 0.5


def _stop_relay(aborted, waits, runner, procs, baton_threads):
    """Wake, drain, clear tickets, and join baton threads when `relay()` exits."""
    aborted.set()
    waits.emptied()
    if runner is None:
        waits.untold()
    elif hasattr(runner, 'abort'):
        runner.abort()
    for pid in list(procs):
        kill_tree(pid)
    for thr in baton_threads:
        thr.join(timeout=RELAY_JOIN_S)


class _Weighed:
    """A relay's jobs held to the machine's commit (`relay`): each booked at what its last runs held (`learned`),
    weighed as it runs - off the read an ask of the ledger makes, a read of its own where none asked within a
    period - and its most, as the system counted it at its end (`run`), kept for its next booking (`peaked`): neither
    let in on less than it takes nor held back for more. Under the floor all the same (`weighed`; `free()`, measured
    unless told), the youngest is ended and run again, RERUNS times at the most - then it fails, told why: no relay
    takes the machine down. A host told (`free`) keeps RESERVE_GB, its limit untold, and no ceiling (`ceiling`)."""

    def __init__(self, waiting, ledger, runner, free, aborted):
        self.ledger, self.free = ledger, effective_free_gb if free is None else free
        self.reserve = reserve_gb if free is None else (lambda: RESERVE_GB)
        self.ceiling = ceiling if free is None else (lambda: (None, ''))
        self.watched, self.short, self.again, self.read_at = {}, set(), collections.Counter(), 0.0
        if runner is not None:
            return
        jobs = learned(waiting, ledger)
        waiting.clear()
        waiting.extend(jobs)
        if self.free() is not None:             # a host that tells its commit: none is weighed elsewhere
            threading.Thread(target=self._watch, args=(aborted,), name='commit watch', daemon=True).start()

    def tallied(self):
        """`tally` of the ledger, this relay's jobs weighed off the same read of the machine."""
        read = {}
        told = tally(self.ledger, read, within=True)
        weighed(self.watched, None, weights=read)
        self.read_at = time.monotonic()
        return told

    def booked(self, path, job):
        """`job` booked at `path`, and weighed from now."""
        booked(path, job.gb, cores=job.cores if job.cores > 1 else 0)
        self.watched[path] = [job, time.monotonic(), 0.0, None]

    def measured(self, path):
        """What the job booked at `path` is told as it ends (`run`): the most the system counted it held, kept with
        the most it was seen holding."""
        def told(gb):
            row = self.watched.get(path)
            if row is not None:
                row[2] = max(row[2], gb)
        return told

    def handed(self, job, path, got, ended, waits):
        """A job's run handed on to `ended`, its most kept; ended for the machine's commit, the job is put first
        among those that wait (`waits`) instead, booked at what it held - or, ended RERUNS times, handed on failed."""
        most = self.watched.pop(path, [job, 0.0, 0.0, None])[2]
        if most:
            peaked(job.name, most, self.ledger)
        if path not in self.short:
            ended.put((job,) + got)
            return
        self.short.discard(path)
        self.again[job.name] += 1
        said = 'relay: %s ended at %.1f GB, the machine short of commit' % (job.name, most)
        if self.again[job.name] < RERUNS:
            sys.stderr.write(said + ': run again\n')
            waits.again(job._replace(gb=max(job.gb, most), asks=max(job.gb, most)))
            return
        ended.put((job, got[0] + '\n%s %d times: not run again\n' % (said, self.again[job.name]), got[1] or 1, got[2]))

    def _watch(self, aborted):
        while not aborted.wait(POLL_S):
            ending = weighed(self.watched, self.free(), time.monotonic() - self.read_at < POLL_S, None,
                             self.reserve())
            if ending is not None and ending[0] not in self.short:
                self.short.add(ending[0])
                kill_tree(ending[1])


def relay(jobs, batons=None, bench=False, ledger=LEDGER, runner=None, free=None):
    """`jobs` from a queue in their order: `batons` - as many as may ever find room (`background.batons`)
    unless told, or a warm container each when `runner` is given (`linux_pool.Pool`) - each taking the first job whose commit and cores fit the ledger
    (`relay_queue.Waiting`: `tally`, `background.widths`) over the reserve, its commit as weighed (`_Weighed`; `free`
    a test's), OpenBLAS on one thread, handing its baton to the next job at once;
    all of it below the pages (`background.lower`), or `bench`, its priority raised on a desk (`placed.BENCH`); `ledger` names a folder for tests. Yields
    `(job, output, exit_code_or_None, seconds)` as each ends, or raises KeyboardInterrupt if the console closes."""
    bench, console = bench and not background.runner() and runner is None, census.console()
    left = collections.deque(jobs)
    count = len(left)
    ended, procs, aborted = queue.Queue(), set(), threading.Event()
    if not bench:
        background.lower()
    env = environment()
    if bench:
        from machine.process.placed import BENCH
        env[BENCH] = '1'
    commit = _Weighed(left, ledger, runner, free, aborted)
    waits = Waiting(left, ledger, commit, runner is not None, lambda job, said: ended.put((job, said, 1, 0.0)))

    def baton():
        while (taken := waits.take()) is not None:
            job, path = taken
            try:
                got = (runner(job) if runner is not None else
                       run(job, env, path, bench, procs, aborted, commit.measured(path)))
            except Exception as exc:
                got = ('%s: %s' % (type(exc).__name__, exc), 1, 0.0)
            finally:
                if path is not None:
                    with suppress(OSError):
                        os.remove(path)
                waits.ended(job)
            commit.handed(job, path, got, ended, waits)

    baton_threads = []
    for _ in range(max(1, min(count, batons or background.batons()))):
        thr = threading.Thread(target=baton, name='baton', daemon=True)
        thr.start()
        baton_threads.append(thr)
    try:
        for _ in range(count):
            got = None
            while got is None:
                with suppress(queue.Empty):
                    got = ended.get(timeout=POLL_S)
                if console and not census.console():
                    raise KeyboardInterrupt("the relay's console is gone: who started the relay stopped it")
            yield got
    finally:
        _stop_relay(aborted, waits, runner, procs, baton_threads)


def _counts(tally):
    """(passed, failed, skipped) of a group's tally line `tally` (TALLY_RE's match), none skipped where it tells
    none."""
    return int(tally.group(1)), int(tally.group(2)), int(tally.group(3) or 0)


def run_groups(path, groups, timeout, batons=None):
    """A suite's `groups` on the relay, `python path group` each, the longest first as given:
    each group's lines as it ends, and one tally over them - its skips summed too -, a group out of time or ending
    without a tally one failure. `timeout`, s: one for all, or a group's own by name. The exit
    code."""
    passed = failed = skipped = 0
    needs = asked(path)
    jobs = [Job(group, [sys.executable, '-X', 'utf8', '-u', str(path), group], WORKER_GB,
                timeout[group] if isinstance(timeout, dict) else timeout, cores=1 + needs.get(group, 0))
            for group in groups]
    for job, out, code, took in relay(jobs, batons):
        lines = out.splitlines()
        tally = next((m for m in (TALLY_RE.match(line.strip()) for line in reversed(lines)) if m),
                     None)
        print('\n== %s, %.0f s ==' % (job.name, took))
        print('\n'.join(line for line in lines if not TALLY_RE.match(line.strip())))
        if code is None or tally is None:
            failed += 1
            print('  FAIL  %s: %s' % (job.name, 'out of time at %.0f s' % job.timeout
                                      if code is None else 'ended without a tally'))
            sys.stdout.flush()
            break
        else:
            ran = _counts(tally)
            passed, failed, skipped = passed + ran[0], failed + ran[1], skipped + ran[2]
        sys.stdout.flush()
        if failed or code != 0:
            break
    print('\n%d passed, %d failed, %d skipped' % (passed, failed, skipped))
    return 1 if failed else 0
