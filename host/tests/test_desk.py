#!/usr/bin/env python3
"""The desk's own service (`tools.dev.foreground`): the foregrounds that wake the quieted apps, and what a quieted
app is set - below normal, power-throttled, its timer requests ignored - and set back to."""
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
    """An app quieted runs below normal, power-throttled with its timer requests ignored; woken, at its own priority
    before (under a relay's job, the job's) with neither - read back off the process."""
    if os.name != 'nt':
        report.skip('a quieted app lowered and set back', "Windows' priority classes and power throttling")
        return
    import ctypes
    from ctypes import wintypes
    import psutil
    from tools.dev import foreground as fg
    child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'])
    try:
        k = fg._kernel()
        k.GetProcessInformation.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]

        def read():
            handle = k.OpenProcess(fg.QUERY_LIMITED, False, child.pid)
            state = fg._Throttling(1, 0, 0)
            k.GetProcessInformation(handle, fg.POWER_THROTTLING, ctypes.byref(state), ctypes.sizeof(state))
            k.CloseHandle(handle)
            return int(psutil.Process(child.pid).nice()), state.ControlMask, state.StateMask
        mask = fg.EXECUTION_SPEED | fg.IGNORE_TIMER_RESOLUTION
        own = fg.priority_of(child.pid)
        quiet = fg.set_state(child.pid, True), read()
        woke = fg.set_state(child.pid, False, own), read()
    finally:
        child.kill()
        child.wait()
    report.check('quieted: below normal, throttled, its timer requests ignored; woken: its own priority, neither',
                 own in (fg.NORMAL, fg.BELOW_NORMAL) and quiet == (True, (fg.BELOW_NORMAL, mask, mask))
                 and woke == (True, (own, mask, 0)), (own, quiet, woke))


ROSTER = (test_the_foreground_wakes_the_quieted_apps, test_a_quieted_app_is_lowered_and_set_back)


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
