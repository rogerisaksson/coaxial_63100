#!/usr/bin/env python3
"""A suite probed on a GitHub runner, probe.yml's: its runs laid, bounded, told as they come, counted.

    python3 tools/dev/probed.py laid RUNNER PROBE JOBS RUNS      # KEY=value lines: probe.yml's side job's outputs
    python -X utf8 tools/dev/probed.py run FILE RUNS WARM COLD --on WORDS [--key KEY --built KEY --meshes KEY]
                                                                          [--trace PATH]

A run is the relay on the suite alone, each of its jobs to its end (RELAY): its output in the log as it comes, a line
at its start and at its end - which run of how many, its tally, its seconds. A run's bound is the relay's own rule
(`job_limit.limited`) of the suite's work on the runner's platform (`spread.PLATFORMS`: its table, at the slowest pace
GitHub gives there often): WARM of what the platform's table holds; COLD, the first run's where no build of the
robot's C was carried (--built) or none of its meshes (--meshes), of the most a whole run from a fresh checkout has
cost (tests/work.json). The seconds a compiler of the run's tree is at work are left out of the bound, so a cold
build is never what stops a run. A run past its bound has every Python interpreter of its tree say its threads'
stacks (`say`), then is ended (`ended`). A run ended so, crashed, cut or red on a check is red; one red run fails the job, the
rate in its notice. The job's own time is the machine's start, its setup's cold start and every run's bound
(`minutes`).
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from contextlib import suppress

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import job_limit, machine_detector, spread  # noqa: E402 - the standard library's alone, as laid
from tools.dev.suites import ROOT  # noqa: E402
from tools.dev.verified import RUN_TESTS, TALLY  # noqa: E402

#: The relay a run is: the suite alone, each of its jobs to its end - the run's bound is the probe's own (`one`).
RELAY = ('--offline', '--measure', '--bare', '--file')
#: The waits a run past its bound is given to say its stacks, SAY_S each: its suites', then its relay's (`ended`).
SAYS = 2
#: What CreateRemoteThread asks of a process's handle: PROCESS_CREATE_THREAD, _VM_OPERATION, _VM_READ, _VM_WRITE
#: and _QUERY_INFORMATION (Windows' processthreadsapi).
ASKED = 0x0002 | 0x0008 | 0x0010 | 0x0020 | 0x0400


def platform(runner):
    """The platform `runner` is GitHub's runner of, the slowest where it is two platforms' (x86-64 Linux's reference
    and its other Python's): a bound holds on the slowest machine that comes there often."""
    held = [each for each in spread.PLATFORMS.values() if each.runner == runner]
    if not held:
        raise SystemExit('::error::probed: %s is the runner of no platform (tools/dev/spread.py)' % runner)
    return min(held, key=lambda each: each.pace)


def bounds(suite, runner):
    """(warm, cold) s a run of `suite` may take on `runner`: the relay's rule of what its platform's table expects of
    it at the platform's pace (`machine_detector.expected`: the heaviest it holds where it holds none of the suite),
    and of the most a whole run from a fresh checkout cost where that is more (tests/work.json)."""
    its = platform(runner)
    warm, fresh = (machine_detector.expected({}, {}, its.pace, machine_detector.table(path), (suite,))[suite]
                   for path in (its.table, machine_detector.PATH))
    return job_limit.limited(suite, warm), job_limit.limited(suite, max(warm, fresh))


def minutes(runner, runs, warm, cold):
    """The job's time, whole minutes: its machine's start and a cold bound more for its setup's own cold start - its
    environment made anew where none is kept, as on a runner image GitHub has just laid -, the first run's cold bound
    and the others' warm, each run with its waits to say its stacks."""
    return math.ceil((platform(runner).start + 2 * cold + (runs - 1) * warm + runs * SAYS * job_limit.SAY_S) / 60.0)


def whole(what, given):
    """`given` as a whole number of one or more, or the job refused, saying why."""
    try:
        n = int(given)
    except ValueError:
        n = 0
    if n < 1:
        raise SystemExit('::error::probe: %s is a whole number of one or more, not %r' % (what, given))
    return n


def laid(runner, probe, jobs, runs):
    """probe.yml's side job's outputs, KEY=value lines: the runner's system, whose job of three runs the probe; a row a
    runner side by side - its machine, the suite and its place among them, what GitHub writes after the job's name -;
    each run's bounds and the job's minutes."""
    n, many = whole('jobs', jobs), whole('runs', runs)
    warm, cold = bounds(probe.split(':')[0], runner)
    rows = [{'runner': runner, 'probe': probe, 'turn': '%d/%d' % (k, n)} for k in range(1, n + 1)]
    return ['system=%s' % platform(runner).system, 'rows=%s' % json.dumps(rows), 'warm=%.1f' % warm,
            'cold=%.1f' % cold, 'minutes=%d' % minutes(runner, many, warm, cold)]


def tree(pid):
    """The process `pid` and every process under it, each parent before its children; none where it has ended."""
    import psutil
    try:
        root = psutil.Process(pid)
        return [root] + root.children(recursive=True)
    except psutil.Error:
        return []


def compilers():
    """The names the robot's C compiler runs under (`compiler.find_cc`: its own and the file it links to), lower case
    and without an extension: a process of one of them in a run's tree is a build at work."""
    from tools.cores.compiler import find_cc
    found = find_cc()
    if not found:
        return set()
    return {os.path.splitext(os.path.basename(path))[0].lower() for path in (found, os.path.realpath(found))}


def named(each):
    """`each`'s name, lower case and without an extension; '' where it has ended."""
    import psutil
    try:
        return os.path.splitext(each.name())[0].lower()
    except psutil.Error:
        return ''


def interpreter(each):
    """Whether `each` is a Python interpreter: on Windows one that maps a python DLL - a venv's python.exe is a launcher
    that starts the interpreter -, elsewhere one that runs as python."""
    import psutil
    if os.name != 'nt':
        return named(each).startswith('python')
    try:
        return any(os.path.basename(m.path).lower().startswith('python3') and m.path.lower().endswith('.dll')
                   for m in each.memory_maps())
    except psutil.Error:
        return False


def say(each):
    """`each`, a Python interpreter, says its threads' stacks (faulthandler, on in every relay's job:
    `focus.environment`): by SIGABRT on POSIX; on Windows, which sends a process no signal, by a thread started at
    address 0 within it, a fault faulthandler's handler tells as SIGABRT's."""
    if os.name != 'nt':
        with suppress(OSError):
            os.kill(each.pid, signal.SIGABRT)
        return
    import ctypes
    kernel32 = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel32.OpenProcess.restype = kernel32.CreateRemoteThread.restype = ctypes.c_void_p
    kernel32.OpenProcess.argtypes = (ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32)
    kernel32.CreateRemoteThread.argtypes = (ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p,
                                            ctypes.c_void_p, ctypes.c_uint32, ctypes.c_void_p)
    kernel32.CloseHandle.argtypes = (ctypes.c_void_p,)
    handle = kernel32.OpenProcess(ASKED, False, each.pid)
    if not handle:
        return
    thread = kernel32.CreateRemoteThread(handle, None, 0, None, None, 0, None)
    if thread:
        kernel32.CloseHandle(thread)
    kernel32.CloseHandle(handle)


def ended(proc):
    """`proc`'s run past its bound, ended: its suites' interpreters say their stacks, the relay given SAY_S to tell
    them; still running, the relay's own says its, SAY_S more; then every process of the tree as it stood is gone."""
    import psutil
    known = tree(proc.pid)
    pythons = [each for each in reversed(known) if interpreter(each)]      # each before its parent
    for group in (pythons[:-1], pythons[-1:]):
        if proc.poll() is None:
            for each in group:
                say(each)
            with suppress(subprocess.TimeoutExpired):
                proc.wait(timeout=job_limit.SAY_S)
    for each in known:
        with suppress(psutil.Error):
            each.kill()


def reads(proc, names):
    """(the clock, whether a compiler of `names` is at work in `proc`'s tree) at `proc`'s start, then as often as a
    relay asks its ledger (POLL_S) till `proc` ends."""
    from tools.dev.bookings import POLL_S
    yield time.monotonic(), False
    while proc.poll() is None:
        with suppress(subprocess.TimeoutExpired):
            proc.wait(timeout=POLL_S)
        yield time.monotonic(), any(named(each) in names for each in tree(proc.pid))


def bounded(read, bound_s):
    """(s a run took, s of them a compiler was at work, whether the rest went past `bound_s`) of `read`, its reads
    (the clock, a compiler at work) from its start: each interval laid to the compiler where the read that ends it
    finds one at work; done at the first read past the bound, or the last."""
    read = iter(read)
    began, _at_work = next(read)
    last, built = began, 0.0
    for now, at_work in read:
        built += now - last if at_work else 0.0
        last = now
        if now - began - built > bound_s:
            return now - began, built, True
    return last - began, built, False


def watched(proc, bound_s, names):
    """(s `proc`'s run took, s of them a compiler of its tree was at work, whether the rest went past `bound_s`), of
    its tree's reads (`reads`) as `bounded` lays them out."""
    return bounded(reads(proc, names), bound_s)


def heard(proc, lines):
    """`proc`'s output, each line into the log as it comes and kept in `lines`, till its pipe ends or is closed."""
    with suppress(ValueError, OSError):
        for line in proc.stdout or ():
            sys.stdout.write(line)
            sys.stdout.flush()
            lines.append(line)


def tally(lines, suite):
    """(passed, failed) of `suite`'s line among the relay's `lines`; None where it has none or crashed."""
    for line in reversed(lines):
        got = TALLY.match(line)
        if got and got.group(1) == suite:
            return (int(got.group(2)), int(got.group(3))) if got.group(2) else None
    return None


def one(argv, bound_s, names, suite):
    """A run of the relay `argv`, its output told as it comes, ended past `bound_s` of what it took without its
    compilers (`names`): (red, what it came to)."""
    from tools.dev import focus
    lines = []
    with subprocess.Popen(argv, cwd=str(ROOT), env=focus.environment(), stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, encoding='utf-8', errors='replace') as proc:
        reader = threading.Thread(target=heard, args=(proc, lines), name='heard', daemon=True)
        reader.start()
        try:
            took, built, past = watched(proc, bound_s, names)
        finally:
            if proc.poll() is None:
                ended(proc)
        reader.join(timeout=job_limit.SAY_S)
    got = tally(lines, suite)
    came = '%d passed, %d failed' % got if got else 'no tally of %s' % suite
    why = ('ended past its bound of %.0f s' % bound_s if past else
           'the relay exited %s' % proc.returncode if proc.returncode else '')
    red = bool(why) or got is None or got[1] > 0
    return red, '%s%s, %.1f s, %.1f s of it compiling' % (came, ', %s' % why if why else '', took, built)


def traced(path, red):
    """The native transport's slow moments a run wrote to `path` (tools/cores/native_trace.py), told under a red run;
    gone before the next."""
    if not path or not os.path.isfile(path):
        return
    if red:
        with open(path, encoding='utf-8', errors='replace') as f:
            print("--- its transport's slow moments\n" + f.read(), flush=True)
    os.remove(path)


def relay(file):
    """The relay's command line for a run of `file` (RELAY), this module's sibling run by this interpreter."""
    return [sys.executable, '-X', 'utf8', os.path.join(os.path.dirname(os.path.abspath(__file__)), RUN_TESTS), *RELAY,
            file]


def build_said(args, carried):
    """The line that tells whether the build was carried, and the bounds that follow."""
    bounded = ('every run bounded at %.0f s' % args.warm if carried else
               'the first run bounded at %.0f s, the rest at %.0f s' % (args.cold, args.warm))
    return "the build %s: the robot's C %s, its meshes %s; %s, a compiler's seconds left out of each" % (
        'carried' if carried else 'is cold', args.built or 'built here, none carried of %s' % args.key,
        args.meshes or 'drawn here, none carried', bounded)


def runs(args, command=relay):
    """The probe's runs of `command`'s line, each told at its start and its end; its notice, and its error where a
    run was red: 1."""
    suite, names = args.file.split(':')[0], compilers()
    carried = bool(args.built and args.meshes)
    print(build_said(args, carried), flush=True)
    reds = 0
    for k in range(1, args.runs + 1):
        bound_s = args.warm if carried or k > 1 else args.cold
        print('run %d of %d: %s, bounded at %.0f s' % (k, args.runs, ' '.join(RELAY + (args.file,)), bound_s),
              flush=True)
        red, came = one(command(args.file), bound_s, names, suite)
        reds += red
        print('run %d of %d%s: %s' % (k, args.runs, ' red' if red else '', came), flush=True)
        traced(args.trace, red)
    said = '%s on %s: %d of %d runs red' % (suite, args.on, reds, args.runs)
    print('::notice::%s' % said, flush=True)
    if reds:
        print('::error::%s' % said, flush=True)
    return 1 if reds else 0


def main(argv=None):
    """`laid` or `run` (the module's docstring)."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    acts = parser.add_subparsers(dest='act', required=True)
    lay = acts.add_parser('laid', help="probe.yml's side job's outputs")
    for word in ('runner', 'probe', 'jobs', 'runs'):
        lay.add_argument(word)
    run = acts.add_parser('run', help='the runs, bounded and told')
    run.add_argument('file', help='the suite (run_tests.py --file), words after a colon its tests')
    run.add_argument('runs', type=int)
    run.add_argument('warm', type=float, help="s a run's bound where the build was carried")
    run.add_argument('cold', type=float, help="s the first run's bound where it was not")
    run.add_argument('--on', required=True, help="the runner's system, processor and target, as the notice says them")
    run.add_argument('--built', default='', help="the carried build's key taken, '' none")
    run.add_argument('--key', default='', help="the carried build's key asked for")
    run.add_argument('--meshes', default='', help="the carried meshes' key taken, '' none")
    run.add_argument('--trace', default='', help='where the native transport writes its slow moments')
    args = parser.parse_args(argv)
    if args.act == 'laid':
        print('\n'.join(laid(args.runner, args.probe, args.jobs, args.runs)))
        return 0
    return runs(args)


if __name__ == '__main__':
    sys.exit(main())
