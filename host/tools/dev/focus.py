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
import faulthandler
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time
from contextlib import suppress

from tools.dev import arithmetic, background, census
from tools.dev.bookings import (LEDGER, POLL_S, RERUNS, RESERVE_GB, WORKER_GB, _Locked, booked, learned, nested,
                                peaked, queued, reserve_gb, tally, waiting, weighed)
from tools.dev.suites import ROOT, asked

if os.name == 'nt':
    # No Windows Error Reporting dialog on a child's unhandled exception.
    ctypes.windll.kernel32.SetErrorMode(0x8003)

#: A suite's closing line: what it passed and failed, and what it skipped.
TALLY_RE = re.compile(r'^(\d+) passed, (\d+) failed(?:, ~?(\d+) skipped)?$')

#: One job on the relay: its name, its command, its commit (GB), its time (s), its lock -
#: jobs holding the same one never run together (a board's port), 'alone' none beside it -
#: and its cores: its own and, where its suite asked (`suites.asked`), a core a machine of the
#: Renode it starts, sent along with it (`run`).
Job = collections.namedtuple('Job', 'name argv gb timeout lock cores',
                             defaults=(WORKER_GB, 600.0, None, 1))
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


#: A job out of time: its Python processes' stacks said this long before its tree is killed, s.
SAY_S = 10.0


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
    arithmetic held to the desk's (`tools.dev.arithmetic`) where not told, its output unbuffered and each of its processes saying its threads' stacks on a fatal signal
    - a job cut at its time says where it was: test_sight's 300 s on GitHub's runner said nothing, its
    prints held in a pipe's buffer."""
    env = dict(os.environ, PYTHONIOENCODING='utf-8', PYTHONPATH=str(ROOT), PYTHONUNBUFFERED='1', PYTHONFAULTHANDLER='1')
    if env.get('TERM', '').lower() in ('dumb', 'unknown'):
        env['TERM'] = 'xterm-256color'
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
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


def picked(tests, argv, work=None):
    """The `tests` a suite's command line asks for, in the suite's order: those its words name
    (`pick`) less those a `--but=word` names - a suite's rest beside a job of their own -, and of
    them the share each `--shard k/n` gives, one within another: the k-th of n bins of equal work
    (`machine_detector.split`; each test's as the gate's runner measured it, `work` where told), so
    n shards side by side run each test once."""
    words, shards, without, args = [], [], [], list(argv)
    while args:
        arg = args.pop(0)
        if arg == '--shard' and args:
            arg = '--shard=' + args.pop(0)
        if arg.startswith('--shard='):
            m = SHARD_RE.match(arg.split('=', 1)[1])
            if not m or not 1 <= int(m.group(1)) <= int(m.group(2)):
                sys.exit('--shard k/n, 1 <= k <= n: %s' % arg)
            shards.append((int(m.group(1)), int(m.group(2))))
        elif arg.startswith('--but='):
            without.append(arg.split('=', 1)[1])
        else:
            words.append(arg)
    tests = [test for test in pick(tests, words) if not any(word in test.__name__[5:] for word in without)]
    if shards:
        from tools.dev import machine_detector
        weighed = machine_detector.tested(os.path.basename(sys.argv[0])) if work is None else work
        for k, n in shards:
            tests = [tests[at] for at in machine_detector.split([t.__name__[5:] for t in tests], n, weighed)[k - 1]]
    return tests


def chosen(tests, argv):
    """`picked`'s tests, each as its suite runs it, its seconds said after it (TOOK_RE): what the
    gate's runner measures a test's work by (`ci.measured`), its slices cut by (`picked`)."""
    for test in picked(tests, argv):
        started = time.perf_counter()
        yield test
        print('took %.1f s: %s' % (time.perf_counter() - started, test.__name__[5:]), flush=True)


def watchdog(seconds):
    """Every thread's stack printed and the process gone `seconds` on: a hung suite says where,
    and its emulators go with it (tools.emu.emulator's job object)."""
    faulthandler.dump_traceback_later(seconds, exit=True)


def run(job, env=None, ledger=None, bench=False, procs=None, aborted=None):
    """One job in a process of its own on a core of its own while it runs (`placed.claim`: moved among the batch's
    cores by the system, a job of 28 touched 40 in 5 s, nine moves a second, a tenth less work done), the rest of
    `job.cores` taken with it and sent along (SENT) for the Renode it starts, all of them or none (on its host's
    one core Renode answered late: tools.emu.probes.Cored), stdout and stderr in one, killed with its tree at its
    time: (output, exit code - None out of time -, seconds); `ledger` its booking, its process and the cores
    sent named in it while it runs; `bench`, above normal priority from its start (Windows')."""
    from machine.process import placed
    started = time.monotonic()
    group = {'start_new_session': True} if os.name != 'nt' else {}
    if bench and os.name == 'nt':
        group['creationflags'] = getattr(subprocess, 'ABOVE_NORMAL_PRIORITY_CLASS')
    claims = [placed.claim() for _ in range(max(1, job.cores))]
    if not all(mask for mask, _held in claims[1:]):
        for _mask, held in claims[1:]:
            placed.free(held)
        del claims[1:]
    sent = {SENT: '%x' % sum(mask for mask, _held in claims[1:])}
    out, code = '', 1
    try:
        with subprocess.Popen(job.argv, cwd=str(ROOT), env=dict(os.environ if env is None else env, **sent),
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8',
                              errors='replace', **group) as proc:
            try:
                placed.bind(proc.pid, claims[0][0])
                if procs is not None:
                    procs.add(proc.pid)
                if aborted is not None and aborted.is_set():
                    kill_tree(proc.pid)
                if ledger is not None:
                    with suppress(OSError), _Locked():
                        booked(ledger, job.gb, proc.pid, cores=len(claims) if len(claims) > 1 else 0)
                out, _ = proc.communicate(timeout=job.timeout)
                code = proc.returncode
            except subprocess.TimeoutExpired:
                out, _ = last_words(proc)
                code = None
            except BaseException:
                if proc.poll() is None:
                    last_words(proc)
                raise
            finally:
                if procs is not None:
                    procs.discard(proc.pid)
    finally:
        for _mask, held in claims:
            placed.free(held)
    return out or '', code, time.monotonic() - started


waiting_ticket = waiting
RELAY_JOIN_S = 0.5


def _stop_relay(aborted, turn, waiting_q, runner, tickets, procs, baton_threads):
    """Wake, drain, clear tickets, and join baton threads when `relay()` exits."""
    aborted.set()
    with turn:
        waiting_q.clear()
        turn.notify_all()
    if runner is None:
        for path in tickets:
            waiting_ticket(path, 0)
    elif hasattr(runner, 'abort'):
        runner.abort()
    for pid in list(procs):
        kill_tree(pid)
    for thr in baton_threads:
        thr.join(timeout=RELAY_JOIN_S)


class _Weighed:
    """A relay's jobs held to the machine's commit (`relay`): each booked at what its last runs held (`learned`),
    weighed as it runs - off the read an ask of the ledger makes, a read of its own where none asked within a
    period - and its most kept for its next booking (`peaked`): neither let in on less than it takes nor held back
    for more. Under the floor all the same (`weighed`; `free()`, measured unless told), the youngest is ended and
    run again, RERUNS times at the most - then it fails, told why: no relay takes the machine down. A host told
    (`free`) keeps RESERVE_GB, its limit untold."""

    def __init__(self, waiting, ledger, runner, free, aborted):
        self.ledger, self.free = ledger, census.free_commit_gb if free is None else free
        self.reserve = reserve_gb if free is None else (lambda: RESERVE_GB)
        self.watched, self.short, self.again, self.read_at = {}, set(), collections.Counter(), 0.0
        if runner is None:
            jobs = learned(waiting, ledger)
            waiting.clear()
            waiting.extend(jobs)
            if self.free() is not None:             # a host that tells its commit: none is weighed elsewhere
                threading.Thread(target=self._watch, args=(aborted,), name='commit watch', daemon=True).start()

    def tallied(self):
        """`tally` of the ledger, this relay's jobs weighed off the same read of the machine."""
        read = {}
        told = tally(self.ledger, read)
        weighed(self.watched, None, weights=read)
        self.read_at = time.monotonic()
        return told

    def booked(self, path, job):
        """`job` booked at `path`, and weighed from now."""
        booked(path, job.gb, cores=job.cores if job.cores > 1 else 0)
        self.watched[path] = [job, time.monotonic(), 0.0, None]

    def handed(self, job, path, got, ended, turn, waiting):
        """A job's run handed on to `ended`, its most kept; ended for the machine's commit, the job is put first
        among those `waiting` instead, booked at what it held - or, ended RERUNS times, handed on failed."""
        most = self.watched.pop(path, [job, 0.0, 0.0, None])[2]
        if most:
            peaked(job.name, most, self.ledger)
        if path in self.short:
            self.short.discard(path)
            self.again[job.name] += 1
            said = 'relay: %s ended at %.1f GB, the machine short of commit' % (job.name, most)
            if self.again[job.name] < RERUNS:
                sys.stderr.write(said + ': run again\n')
                with turn:
                    waiting.appendleft(job._replace(gb=max(job.gb, most)))
                    turn.notify_all()
                return
            got = (got[0] + '\n%s %d times: not run again\n' % (said, self.again[job.name]), got[1] or 1, got[2])
        ended.put((job,) + got)

    def _watch(self, aborted):
        while not aborted.wait(POLL_S):
            ending = weighed(self.watched, self.free(), time.monotonic() - self.read_at < POLL_S, None,
                             self.reserve())
            if ending is not None and ending[0] not in self.short:
                self.short.add(ending[0])
                kill_tree(ending[1])


def relay(jobs, batons=None, bench=False, ledger=LEDGER, runner=None, free=None):
    """`jobs` from a queue in their order: `batons` - a physical core each, or a warm container when `runner` is
    given (`linux_pool.Pool`) - each taking the first job whose commit and cores fit the ledger (`tally`,
    `background.widths`) over the reserve, its commit as weighed (`_Weighed`; `free` a test's), OpenBLAS on one
    thread, handing its baton to the next job at once;
    `bench` raises priority on a desk (`placed.BENCH`); `ledger` names a folder for tests. Yields
    `(job, output, exit_code_or_None, seconds)` as each ends, or raises KeyboardInterrupt if the console closes."""
    bench, console = bench and not background.runner() and runner is None, census.console()
    waiting = collections.deque(jobs)
    count = len(waiting)
    held = {'running': 0, 'locks': set(), 'n': 0, 'asked': 0.0, 'idle': 0.0, 'since': 0.0}
    tickets = [os.path.join(ledger, '.wait-%d-%s' % (os.getpid(), kind)) for kind in ('jobs', 'wide')]
    turn = threading.Condition()
    ended = queue.Queue()
    env = environment()
    if bench:
        from machine.process.placed import BENCH
        env[BENCH] = '1'

    def fits(job, room):
        """The job's lock free - an 'alone' job waits for this relay to empty, and holds it - and its
        commit within `room` (None: anything)."""
        if 'alone' in held['locks']:
            return False
        if job.lock == 'alone':
            return not held['running']
        if job.lock is not None and job.lock in held['locks']:
            return False
        return room is None or job.gb <= room

    ticket = waiting_ticket

    def take():
        """(the next job that fits, its booking); None once none is left. Waits while those left do not, one
        baton asking the ledger a second for all that wait - each baton asking, a relay of 28 held the ledger's
        lock without a gap - and at once when a job of this relay ends: another relay's job may end. The relay's
        first job of more than one core waits its turn among the machine's wide requests (`queued`), and every
        other job leaves their cores free."""
        with turn:
            while waiting:
                if runner is not None:
                    job = next((j for j in waiting if fits(j, None)), None)
                    if job is not None:
                        waiting.remove(job)
                        held['running'] += 1
                        if job.lock is not None:
                            held['locks'].add(job.lock)
                        return job, None
                    turn.wait(timeout=POLL_S)
                    continue
                if time.monotonic() - held['asked'] >= POLL_S:
                    with _Locked():
                        free = commit.free()
                        used, owed, running, cores = commit.tallied()
                        room = None if free is None or not (running or cores) else free - owed - commit.reserve()
                        width = background.widths()[-1]
                        wide = next((j for j in waiting if j.cores > 1), None)
                        ahead = queued(ledger), queued(ledger, tickets[1], held['since'] or time.time())
                        # A job's cores within the width beside what is taken and what the wide requests ahead
                        # of it wait for; one wider than the width, the width.
                        job = next((j for j in waiting if fits(j, room)
                                    and used + min(j.cores, width) + ahead[j is wide] <= width), None)
                        if job is None and not held['running'] and nested(ledger):
                            job = next((j for j in waiting if fits(j, room)), None)
                        if job is not None:
                            waiting.remove(job)
                            held['running'] += 1
                            held['n'] += 1
                            if job.lock is not None:
                                held['locks'].add(job.lock)
                            path = os.path.join(ledger, '%d-%d' % (os.getpid(), held['n']))
                            with suppress(OSError):
                                commit.booked(path, job)
                        # The tickets: the jobs that wait, since the relay last took one; its first wide job's
                        # cores, since that job came first - the next one's turn begins when the first has gone.
                        held['idle'] = 0.0 if job else held['idle'] or time.time()
                        ticket(tickets[0], 0 if job else len(waiting), held['idle'],
                               min((j.gb for j in waiting), default=0.0))
                        if job is wide:
                            held['since'] = 0.0
                        wide = next((j for j in waiting if j.cores > 1), None)
                        held['since'] = (held['since'] or time.time()) if wide else 0.0
                        ticket(tickets[1], min(wide.cores, width) if wide else 0, held['since'], wide.gb if wide else 0.0)
                    if job is not None:
                        return job, path
                    held['asked'] = time.monotonic()
                turn.wait(timeout=POLL_S)
            if runner is None:
                for path in tickets:
                    ticket(path, 0)
            return None

    def baton():
        while (taken := take()) is not None:
            job, path = taken
            try:
                got = runner(job) if runner is not None else run(job, env, path, bench, procs, aborted)
            except Exception as exc:
                got = ('%s: %s' % (type(exc).__name__, exc), 1, 0.0)
            finally:
                if path is not None:
                    with suppress(OSError):
                        os.remove(path)
                with turn:
                    held['running'] -= 1
                    held['locks'].discard(job.lock)
                    held['asked'] = 0.0             # room where the job ran: the ledger asked at once
                    turn.notify_all()
            commit.handed(job, path, got, ended, turn, waiting)

    procs = set()
    aborted = threading.Event()
    commit = _Weighed(waiting, ledger, runner, free, aborted)
    baton_threads = []
    for _ in range(max(1, min(count, batons or background.cores()))):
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
        _stop_relay(aborted, turn, waiting, runner, tickets, procs, baton_threads)


def run_groups(path, groups, timeout, batons=None):
    """A suite's `groups` on the relay, `python path group` each, the longest first as given:
    each group's lines as it ends, and one tally over them, a group out of time or ending
    without a tally one failure. `timeout`, s: one for all, or a group's own by name. The exit
    code."""
    passed = failed = 0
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
            passed += int(tally.group(1))
            failed += int(tally.group(2))
        sys.stdout.flush()
        if failed or code != 0:
            break
    print('\n%d passed, %d failed' % (passed, failed))
    return 1 if failed else 0
