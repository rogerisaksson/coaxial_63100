#!/usr/bin/env python3
"""Processes kept out of the desk's way: the desk's service and the terminal's compile beside a page. The
service (`tools.dev.foreground`): the foregrounds that wake the quieted apps, what a quieted app is set and set back
to; the terminal's compile above them (`tools.dev.background.above`); what the relay runs and what is guarded (`tools.dev.background.lower`)."""
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from tools.dev.focus import chosen  # noqa: E402
from gynoid_kit import Report  # noqa: E402

#: POSIX's lowest priority: known(shape: nice ends at 19).
LEAST_NICE = 19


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


#: What a process says of itself: its priority, and the processors it may run on.
SAYS = "import psutil; p = psutil.Process(); print('said', int(p.nice()), *(p.cpu_affinity() if hasattr(p, 'cpu_affinity') else ()), flush=True)"


def _heard(code, *words, **told):
    """[(a priority, processors)], a line that says so each, of `code` run on `words` as a process a desk's user began, `told` more."""
    from machine.process import placed
    from tools.dev import background
    hidden = (background.RUNNER, background.STANDS, placed.GIVEN, placed.INTERACTIVE, placed.BENCH)
    env = {**{k: v for k, v in os.environ.items() if k not in hidden}, 'PYTHONPATH': os.path.dirname(HERE), **told}
    done = subprocess.run([sys.executable, '-X', 'utf8', '-c', code, *words], env=env, capture_output=True, text=True, timeout=120)
    rows = [line.split()[1:] for line in done.stdout.splitlines() if line.startswith('said')]
    assert rows and done.returncode == 0, (done.stdout + done.stderr)[-600:]
    return [(int(row[0]), frozenset(int(v) for v in row[1:])) for row in rows]


#: Goes above as the terminal's compile does, asked twice, and starts a process that says itself.
BUILDS = """
import subprocess, sys
from tools.dev import background
background.above(); background.above()
subprocess.run([sys.executable, '-c', sys.argv[1]])
"""


def test_the_terminals_compile_stands_above_and_all_it_starts(report):
    """The compile of the C the terminal's pages wait for (`warmed.started`, `background.above`): above normal on Windows with every process it starts, for a compiler begun
    by one that is above starts at normal of itself; elsewhere as it was begun. One of the relay's stays below; and a compiler a page starts is begun above (`placed.begun`)."""
    import psutil
    from machine.process import placed
    from tools.dev import background
    held = _job_class()                                     # a relay's own job: nothing it starts goes over that
    (own, _all), (first, _on), (last, _off) = _heard(SAYS + BUILDS + SAYS, SAYS)
    over = (psutil.ABOVE_NORMAL_PRIORITY_CLASS if held is None else held) if os.name == 'nt' else own
    report.check("the terminal's compile and what that starts stand above normal", first == last == over, (own, first, last))
    (own, _all), (first, _on), (last, _off) = _heard(SAYS + BUILDS + SAYS, SAYS, **{background.STANDS: 'below'})
    report.check('one of the relay stays as that has it', own == first == last, (own, first, last))
    was = os.environ.pop(placed.INTERACTIVE, None)
    try:
        none = placed.begun()
    finally:
        os.environ.update({placed.INTERACTIVE: was} if was is not None else {})
    report.check('a compiler no page starts is begun as the system has it', none == 0, none)


#: What a process of its own prints that has run a compiler as a build does: which of the tree's packages that brought in.
RUNS = """
import sys
from tools.cores import build
had = set(sys.modules)
build._ran(build.find_cc(), ['--version'], None)
print(sorted(name for name in set(sys.modules) - had if name.split('.')[0] in ('machine', 'coaxial', 'terminal')))
"""


def test_a_build_imports_none_of_the_trees_packages(report):
    """A compiler is run with no import of the tree's packages: on a machine with nothing built the package `machine` builds as it is imported, on threads, and one of those that asked for the
    package waited for the thread that imported it, that waited for the build. A gate's every job stood still for its 45 minutes."""
    said = subprocess.run((sys.executable, '-X', 'utf8', '-c', RUNS), capture_output=True, text=True, timeout=120.0, check=False, cwd=os.path.dirname(HERE))
    report.check("a build brings in none of the tree's packages", said.stdout.strip() == '[]', (said.stdout + said.stderr)[-300:])


#: A process beside a page that builds C where none is kept: a folder of its own.
DRAWS = """
import sys, time
import numpy as np
from tools.cores import bodied, build, under_way
build.OUT, said, tell = sys.argv[1], [], under_way.tell
under_way.tell = lambda many, python: (said.append('%d/%d' % (many, python)), tell(many, python))
def turned(a, b):
    return np.sqrt(a * a + 1.0) * np.cos(b)
part, a = bodied.on_args(turned, 'desk_turned', (0, 1)), np.linspace(0.0, 1.0, 8)
part.wait(a, a)
print('told', *said, flush=True)
under_way.tell(3, 2)
sys.stdin.readline()
"""


def test_a_page_says_while_its_c_is_compiled(report):
    """A page's corner (`compiling.glance`, `ui.rate`): a braille cell turning before what is compiled behind the terminal, and before how many parts of their C the terminal's
    processes build beside it (`under_way`); nothing once they are built, or their process is gone."""
    from machine.process import placed
    from terminal import compiling
    from terminal.ui import rate
    was, corner = os.environ.get(placed.INTERACTIVE), rate.Rate()
    os.environ[placed.INTERACTIVE] = str(os.getpid())
    try:
        still = compiling.glance(0.0)
        with compiling.LOCK:
            compiling.STATE['heliquad'] = [0.1, 'FLYING', 0.0]
        behind = [compiling.glance(1.0 + k / compiling.SPIN_HZ) for k in range(2)]
        compiling.done('heliquad')
        report.check('a cell turns before what is compiled behind it, and nothing is said before',
                     still == '' and all(said[0] in compiling.SPIN and said[1:] == ' COMPILING HELIQUAD' for said in behind) and behind[0][0] != behind[1][0], (still, behind))
        said = ''
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as folder, subprocess.Popen(
                [sys.executable, '-X', 'utf8', '-c', DRAWS, folder], env=dict(os.environ, PYTHONPATH=os.path.dirname(HERE)),
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as run:
            told = run.stdout.readline().split()[1:] if run.stdout else []
            for k in range(100):
                said = said or compiling.glance(10.0 + k)
                time.sleep(0.05 * (not said))
            shown = corner.label(), corner.style_name()
            run.kill()
        report.check('a process tells each part it builds as it begins and as it is built, and that it runs in Python till then', len(told) >= 3 and told[0][0] == '1' and '1/1' in told and told[-1] == '0/0', told)
        report.check('the page beside it says so in its corner', said[1:] == ' COMPILING 3 C PARTS, 2 PARTS IN PYTHON' and 'COMPILING' in shown[0] and shown[1] == 'rate.warn', (said, shown))
        report.check('and no more once that is gone', compiling.glance(200.0) == '', compiling.glance(201.0))
    finally:
        os.environ.pop(placed.INTERACTIVE, None)
        os.environ.update({placed.INTERACTIVE: was} if was is not None else {})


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


#: One says that, has the relay run a job that does, guards itself twice and says it again, and then which processors the batch keeps for the pages.
ASKS = SAYS + """
import os, sys
from tools.dev import background, census, focus
for _job, out, _code, _s in focus.relay([focus.Job('said', [sys.executable, '-c', sys.argv[1]])], 1, ledger=sys.argv[2], free=lambda: 1e3):
    print(out)
background.guarded(); background.guarded()
""" + SAYS + """
print('said', 0, *range(background.kept() * max(1, (os.cpu_count() or 1) // census.physical_cores())))
"""


def test_what_the_relay_runs_and_what_is_guarded_stand_under_the_pages(report):
    """A job of the relay, whoever asked for it, and a tool that is guarded: below normal and off the pages' processors, once however often it is asked; what the
    terminal itself begins is left as it stands."""
    import psutil
    from machine.process import placed
    from tools.dev import background
    with tempfile.TemporaryDirectory() as folder:
        (own, _all), (job, on), (tool, among), (_none, pages) = _heard(ASKS, SAYS, folder)
        below = psutil.BELOW_NORMAL_PRIORITY_CLASS if os.name == 'nt' else min(LEAST_NICE, own + background.NICE)
        report.check("a relay's job runs below normal and off the pages' processors, whoever asked for it", job == below and not on & pages, (own, job, sorted(on & pages)))
        report.check('a guarded tool does too, however often it asks', tool == below and not among & pages, (own, tool, sorted(among & pages)))
        (own, _all), (job, _on), (tool, _among), _pages = _heard(ASKS, SAYS, folder, **{placed.INTERACTIVE: '1'})
        report.check('what the terminal begins is left as it stands', own == job == tool, (own, job, tool))


ROSTER = (test_the_foreground_wakes_the_quieted_apps, test_a_build_imports_none_of_the_trees_packages, test_a_quieted_app_is_lowered_and_set_back,
          test_the_terminals_compile_stands_above_and_all_it_starts, test_a_compile_stopped_under_its_reader,
          test_a_page_says_while_its_c_is_compiled,
          test_what_the_relay_runs_and_what_is_guarded_stand_under_the_pages)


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
