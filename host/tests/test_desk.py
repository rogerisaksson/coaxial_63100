#!/usr/bin/env python3
"""Processes kept out of the desk's way: the desk's service and the terminal's compile beside a page. The
service (`tools.dev.foreground`): the foregrounds that wake the quieted apps, what a quieted app is set and set back
to; the compile, `terminal.compiling.quiet`."""
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen  # noqa: E402
from gynoid_kit import Report  # noqa: E402


def test_the_foreground_wakes_the_quieted_apps(report):
    """Awake with the app itself in front, a known game, one COAXIAL_GAMES adds, or a window over its whole screen
    that is not the desktop's; quiet behind an editor, the desktop or nothing in front."""
    from tools.dev import foreground as fg
    was = os.environ.get('COAXIAL_GAMES')
    os.environ['COAXIAL_GAMES'] = 'MyRally.exe, other.exe'
    try:
        cases = {('MOZA Pit House.exe', False): True, ('AC2-Win64-Shipping.exe', False): True,
                 ('myrally.exe', False): True, ('Unknown.exe', True): True, ('Code.exe', False): False,
                 ('explorer.exe', True): False, ('', False): False, ('', True): False}
        got = {case: fg.awake(*case) for case in cases}
    finally:
        if was is None:
            os.environ.pop('COAXIAL_GAMES')
        else:
            os.environ['COAXIAL_GAMES'] = was
    woken = [fg.woken(own) for own in (fg.BELOW_NORMAL, fg.IDLE, 0, fg.NORMAL, 0x8000)]
    report.check('the app, a game (known or added) or a whole screen wakes; an editor, the desktop or none quiets; '
                 'woken to its own priority, normal where that was lower (a service replaced may have left it low)',
                 got == cases and woken == [fg.NORMAL, fg.NORMAL, fg.NORMAL, fg.NORMAL, 0x8000],
                 ([case for case in cases if got[case] != cases[case]], woken))


def test_a_quieted_app_is_lowered_and_set_back(report):
    """An app quieted runs below normal, power-throttled, from Windows 11 on with its timer requests ignored; woken, at its
    own priority before (under a relay's job, the job's) with neither - read back off the process."""
    if os.name != 'nt':
        report.skip('a quieted app lowered and set back', "Windows' priority classes and power throttling")
        return
    import ctypes
    from ctypes import wintypes
    import psutil
    from tools.dev import foreground as fg
    child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'])
    try:
        k = fg.kernel()
        k.GetProcessInformation.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
        asked = ctypes.WinDLL('ntdll').NtQueryInformationProcess
        asked.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.ULONG, ctypes.c_void_p]

        def read():
            handle = k.OpenProcess(fg.QUERY_LIMITED, False, child.pid)
            state = fg.Throttling(1, 0, 0)
            if not k.GetProcessInformation(handle, fg.POWER_THROTTLING, ctypes.byref(state), ctypes.sizeof(state)):
                # Windows 10 takes a throttling and tells none (error 87): its kernel does (ProcessPowerThrottlingState)
                asked(handle, 77, ctypes.byref(state), ctypes.sizeof(state), None)
            k.CloseHandle(handle)
            return int(psutil.Process(child.pid).nice()), state.ControlMask, state.StateMask
        mask, eleven = fg.throttles(), sys.getwindowsversion().build >= 22000
        own = fg.priority_of(child.pid)
        quiet = fg.set_state(child.pid, True), read()
        woke = fg.set_state(child.pid, False, own), read()
    finally:
        child.kill()
        child.wait()
    report.check('Windows is asked for the throttling it has: the speed on any, the timer requests from Windows 11 on',
                 mask == fg.EXECUTION_SPEED | fg.IGNORE_TIMER_RESOLUTION * eleven
                 and [fg.throttles(build) for build in (19045, 22000)] == [0x1, 0x5], (mask, eleven))
    report.check('quieted: below normal, throttled, its timer requests ignored where they can be; woken: its own priority, neither',
                 own in (fg.NORMAL, fg.BELOW_NORMAL) and quiet == (True, (fg.BELOW_NORMAL, mask, mask))
                 and woke == (True, (own, mask, 0)), (own, quiet, woke))


def _job_class():
    """The priority class a relay's job holds every process in it at, or None: no job's, or no Windows."""
    if os.name != 'nt':
        return None
    import ctypes
    from tools.dev import background
    held = background.Limits()
    told = ctypes.windll.kernel32.QueryInformationJobObject(None, background.BASIC_LIMITS, ctypes.byref(held),
                                                           ctypes.sizeof(held), None)
    return held.priority if told and held.flags & background.LIMIT_PRIORITY else None


def test_the_compile_builds_on_beside_a_page_at_the_lowest_priority(report):
    """The front page's compile, a page opened, runs on at the lowest priority with every process it started, and
    below normal again at the front page (POSIX: niceness 19, it only goes lower); none running, nothing is set.
    A virtual environment's python on Windows is a launcher that starts the interpreter as its child: two
    processes each python started there, every one of them held to the class."""
    import psutil
    from terminal import compiling
    run = subprocess.Popen([sys.executable, '-c', 'import subprocess, sys, time; '
                            'subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"]); time.sleep(30)'])
    was = compiling.RUN[0]
    try:
        compiling.quiet(True)
        with compiling.LOCK:
            compiling.RUN[0] = run
        import time
        time.sleep(0.5)
        compiling.quiet(True)
        tree = [psutil.Process(run.pid)] + psutil.Process(run.pid).children(recursive=True)
        low = [int(p.nice()) for p in tree]
        compiling.quiet(False)
        back = [int(p.nice()) for p in tree]
    finally:
        with compiling.LOCK:
            compiling.RUN[0] = was
        for proc in psutil.Process(run.pid).children(recursive=True) + [psutil.Process(run.pid)]:
            proc.kill()
        run.wait()                                      # killed: reaped at once, never left behind
    lowest, below = ((psutil.IDLE_PRIORITY_CLASS, psutil.BELOW_NORMAL_PRIORITY_CLASS) if os.name == 'nt'
                     else (19, 19))
    held = _job_class()
    lowest, below = (lowest, below) if held is None else (held, held)
    each = 2 if os.name == 'nt' and getattr(sys, '_base_executable', sys.executable) != sys.executable else 1
    report.check('beside a page the compile and its children at the lowest priority, below normal back at the menu',
                 len(tree) == 2 * each and low == [lowest] * len(tree) and back == [below] * len(tree), (low, back))


def test_a_compile_stopped_under_its_reader(report):
    """Leaving the terminal mid-compile: `compiling.stop` lets the run go and closes what `compiling.read`'s thread still
    reads - the reader ends without a word -; lines that break off under a run no one stopped are told."""
    from types import SimpleNamespace
    from terminal import compiling

    def ended(stopped):
        """The fault `read` ends by where its lines break off, the run let go first where `stopped`."""
        def lines():
            yield 'a line of no step'
            if stopped:
                with compiling.LOCK:
                    compiling.RUN[0] = None
            raise ValueError('I/O operation on closed file')
        run = SimpleNamespace(pid=0, stdout=lines(), poll=lambda: 0, wait=lambda: 0)
        with compiling.LOCK:
            compiling.RUN[0] = run
        try:
            compiling.read(run, [])
        except ValueError as fault:
            return str(fault)
        return None

    was = compiling.RUN[0]
    try:
        told = ended(True), ended(False)
    finally:
        with compiling.LOCK:
            compiling.RUN[0] = was
    report.check("a compile stopped ends its reader with no fault, one no one stopped tells it",
                 told == (None, 'I/O operation on closed file'), told)


ROSTER = (test_the_foreground_wakes_the_quieted_apps, test_a_quieted_app_is_lowered_and_set_back,
          test_the_compile_builds_on_beside_a_page_at_the_lowest_priority, test_a_compile_stopped_under_its_reader)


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
