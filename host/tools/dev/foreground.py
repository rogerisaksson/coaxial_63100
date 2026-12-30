"""The desk's own service: the wheel's Pit House lowered while neither it nor a game is in front.

    python -X utf8 tools/dev/foreground.py --install    # at every logon (HKCU Run, pythonw), and now
    python -X utf8 tools/dev/foreground.py --status     # what runs, what it set, its last lines (LOG)
    python -X utf8 tools/dev/foreground.py --uninstall  # off at logon, the running one stopped

MOZA Pit House minimized and no game running kept a core busy (0.88-1.20 over two minutes) and woke 9 000-23 000
times a second, its timer resolution held machine-wide (power throttling's IGNORE_TIMER_RESOLUTION set off): what a
page's frames share the machine with. Awake - Pit House itself in front, a known game (GAMES, COAXIAL_GAMES adds) or
a window over its whole screen that is not the desktop -, a quieted app runs as it ran before; else below normal,
power-throttled (EcoQoS) and, from Windows 11 on, its timer requests ignored (`throttles`). Woken by the foreground's change (SetWinEventHook), and
every LOOK_S for an app started since: no polling of its own.
"""
import argparse
import ctypes
import os
import sys
import time
from ctypes import wintypes

#: The apps lowered while idle, by their executable's name (lower case).
QUIETED = frozenset({'moza pit house.exe'})
#: Racing games by their executable's name (lower case); COAXIAL_GAMES adds more, comma-separated.
GAMES = frozenset(name.lower() for name in (
    'iRacingSim64DX11.exe', 'acs.exe', 'AssettoCorsa.exe', 'AC2-Win64-Shipping.exe', 'AssettoCorsaEVO.exe',
    'rFactor2.exe', 'rFactor.exe', 'Le Mans Ultimate.exe', 'AMS2AVX.exe', 'AMS2.exe', 'pCARS2AVX.exe', 'pCARS3.exe',
    'RRRE64.exe', 'F1_23.exe', 'F1_24.exe', 'F1_25.exe', 'dirtrally2.exe', 'WRC.exe', 'BeamNG.drive.x64.exe',
    'ForzaHorizon4.exe', 'ForzaHorizon5.exe', 'forza_steamworks_release_final.exe', 'eurotrucks2.exe',
    'amtrucks.exe', 'GTR2.exe'))
#: The windows' process that is the desktop and the taskbar: over the whole screen, never a game.
SHELL = frozenset({'explorer.exe'})
#: How often a quieted app started since the last change is looked for, s; the log; the Run value; the mutex.
LOOK_S = 30.0
#: Where more games are named; the python without a window.
MORE, WINDOWLESS = 'COAXIAL_GAMES', 'pythonw.exe'
LOG = os.path.join(os.environ.get('LOCALAPPDATA', os.path.expanduser('~')), 'coaxial_63100', 'foreground.log')
RUN_KEY, RUN_NAME = r'Software\Microsoft\Windows\CurrentVersion\Run', 'coaxial foreground'
MUTEX = 'Local\\coaxial_foreground'
#: Windows' priority classes, power throttling's class and masks (PROCESS_POWER_THROTTLING_*), process rights.
NORMAL, BELOW_NORMAL, IDLE = 0x20, 0x4000, 0x40
POWER_THROTTLING, EXECUTION_SPEED, IGNORE_TIMER_RESOLUTION = 4, 0x1, 0x4
#: The first build of Windows that ignores a process's timer requests: Windows 11's.
TIMER_BUILD = 22000
SET_INFORMATION, QUERY_LIMITED = 0x0200, 0x1000
EVENT_SYSTEM_FOREGROUND, OUT_OF_CONTEXT = 0x0003, 0x0000


def games():
    """GAMES and those COAXIAL_GAMES names, lower case."""
    more = os.environ.get(MORE, '')
    return GAMES | frozenset(name.strip().lower() for name in more.split(',') if name.strip())


def awake(front, whole_screen, known=None):
    """Whether the quieted apps run as started: the foreground's executable `front` one of them (its own window in
    front), a game (`known`, `games()` unless told), or a window over its whole screen (`whole_screen`) not the
    desktop's."""
    front = (front or '').lower()
    return front in QUIETED or front in (games() if known is None else known) or (
        whole_screen and front not in SHELL and bool(front))


class Throttling(ctypes.Structure):
    """A process's power throttling asked or lifted: Windows' PROCESS_POWER_THROTTLING_STATE."""

    _fields_ = [('Version', wintypes.ULONG), ('ControlMask', wintypes.ULONG), ('StateMask', wintypes.ULONG)]


def kernel():
    k = ctypes.WinDLL('kernel32', use_last_error=True)
    k.OpenProcess.restype = wintypes.HANDLE
    k.SetProcessInformation.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
    k.SetPriorityClass.argtypes = [wintypes.HANDLE, wintypes.DWORD]
    k.GetPriorityClass.argtypes = [wintypes.HANDLE]
    k.CloseHandle.argtypes = [wintypes.HANDLE]
    return k


def priority_of(pid):
    """Process `pid`'s priority class, 0 where it cannot be read."""
    k = kernel()
    handle = k.OpenProcess(QUERY_LIMITED, False, pid)
    if not handle:
        return 0
    try:
        return int(k.GetPriorityClass(handle))
    finally:
        k.CloseHandle(handle)


def throttles(build=None):
    """The power throttling this Windows has, its masks, `build` its own unless told: a process's speed, and its timer
    requests from TIMER_BUILD on. Asked for both, Windows 10 refused both (error 87): no app was ever throttled there."""
    build = sys.getwindowsversion().build if build is None else build
    return EXECUTION_SPEED | IGNORE_TIMER_RESOLUTION * (build >= TIMER_BUILD)


def set_state(pid, quiet, priority=NORMAL):
    """Process `pid` quieted - below normal, power-throttled as far as this Windows throttles (`throttles`) - or woken:
    `priority` (its own before it was quieted), unthrottled, its timer requests kept. Whether it took it."""
    k = kernel()
    handle = k.OpenProcess(SET_INFORMATION | QUERY_LIMITED, False, pid)
    if not handle:
        return False
    try:
        mask = throttles()
        state = Throttling(1, mask, mask if quiet else 0)
        throttled = k.SetProcessInformation(handle, POWER_THROTTLING, ctypes.byref(state), ctypes.sizeof(state))
        took = k.SetPriorityClass(handle, BELOW_NORMAL if quiet else priority)
        return bool(throttled and took)
    finally:
        k.CloseHandle(handle)


def quieted_pids():
    """{pid: name} of the quieted apps running."""
    import psutil
    return {p.pid: p.info['name'] for p in psutil.process_iter(['name'])
            if (p.info['name'] or '').lower() in QUIETED}


def foreground():
    """(The foreground window's executable name, whether the window covers its whole screen); ('', False) for none."""
    import psutil
    user = ctypes.WinDLL('user32', use_last_error=True)
    user.GetForegroundWindow.restype = wintypes.HWND
    window = user.GetForegroundWindow()
    if not window:
        return '', False
    pid = wintypes.DWORD()
    user.GetWindowThreadProcessId(window, ctypes.byref(pid))
    try:
        name = psutil.Process(pid.value).name()
    except psutil.Error:
        name = ''
    return name, _whole_screen(user, window)


class _MonitorInfo(ctypes.Structure):
    _fields_ = [('cbSize', wintypes.DWORD), ('rcMonitor', wintypes.RECT), ('rcWork', wintypes.RECT),
                ('dwFlags', wintypes.DWORD)]


def _whole_screen(user, window):
    """Whether `window` covers the whole of its screen (full screen or borderless at its size)."""
    rect, info = wintypes.RECT(), _MonitorInfo()
    info.cbSize = ctypes.sizeof(info)
    user.MonitorFromWindow.restype = wintypes.HANDLE
    monitor = user.MonitorFromWindow(window, 2)
    if not (user.GetWindowRect(window, ctypes.byref(rect)) and user.GetMonitorInfoW(monitor, ctypes.byref(info))):
        return False
    screen = info.rcMonitor
    return (rect.left <= screen.left and rect.top <= screen.top and rect.right >= screen.right
            and rect.bottom >= screen.bottom)


def said(line):
    """`line` onto LOG, stamped."""
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'a', encoding='utf-8') as f:
        f.write('%s %s\n' % (time.strftime('%Y-%m-%d %H:%M:%S'), line))


def woken(own):
    """The priority an app is woken to: its own before it was quieted, normal where that was lower or unread - a
    service before this one, replaced, may have left it quieted."""
    return NORMAL if own in (0, BELOW_NORMAL, IDLE) else own


def _running():
    """The service's processes running, wherever started from: an interpreter on a file named as this one and no
    word after it - `--status` and `--install` are not it, nor the launcher that started them."""
    import psutil
    name = os.path.basename(__file__).lower()
    found = []
    for proc in psutil.process_iter(['name', 'cmdline']):
        argv = proc.info['cmdline'] or []
        at = next((k for k, a in enumerate(argv) if k and os.path.basename(a).lower() == name), None)
        if (proc.pid != os.getpid() and at is not None and at == len(argv) - 1
                and (proc.info['name'] or '').lower().startswith('python')):
            found.append(proc)
    return found


class Keeper:
    """What the service set each quieted app to, set again only where the foreground's answer changed or an app
    started since; each app's own priority before it was first quieted, given back as it wakes."""

    def __init__(self):
        self.set, self.own = {}, {}

    def look(self):
        """The foreground read and each quieted app set to its answer where it is not yet."""
        front, whole = foreground()
        quiet = not awake(front, whole)
        running = quieted_pids()
        for pid, name in running.items():
            if self.set.get(pid) == quiet:
                continue
            if quiet and pid not in self.own:
                self.own[pid] = woken(priority_of(pid))
            took = set_state(pid, quiet, self.own.get(pid, NORMAL))
            self.set[pid] = quiet if took else None
            said('%s %s %d (front: %s%s)%s' % ('quieted' if quiet else 'woke', name, pid, front or 'none',
                                                ', whole screen' if whole else '', '' if took else ' - refused'))
        self.set = {pid: v for pid, v in self.set.items() if pid in running}
        self.own = {pid: v for pid, v in self.own.items() if pid in running}


def serve():
    """The service: woken by each foreground change and every LOOK_S, till the session ends; one at a time, in LOG's
    folder whoever started it - a repository's folder its working one was held from removal."""
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    os.chdir(os.path.dirname(LOG))
    k, user = kernel(), ctypes.WinDLL('user32', use_last_error=True)
    k.CreateMutexW.restype = wintypes.HANDLE
    k.CreateMutexW(None, False, MUTEX)
    if ctypes.get_last_error() == 183:          # known(Windows: ERROR_ALREADY_EXISTS): one runs already
        return 0
    keeper = Keeper()
    said('serving (pid %d)' % os.getpid())
    keeper.look()
    hook_type = ctypes.WINFUNCTYPE(None, wintypes.HANDLE, wintypes.DWORD, wintypes.HWND, wintypes.LONG,
                                   wintypes.LONG, wintypes.DWORD, wintypes.DWORD)
    hooked = hook_type(lambda *_args: keeper.look())
    user.SetWinEventHook.restype = wintypes.HANDLE
    user.SetWinEventHook(EVENT_SYSTEM_FOREGROUND, EVENT_SYSTEM_FOREGROUND, None, hooked, 0, 0, OUT_OF_CONTEXT)
    user.SetTimer(None, 0, int(LOOK_S * 1000), None)
    msg = wintypes.MSG()
    while user.GetMessageW(ctypes.byref(msg), None, 0, 0) > 0:
        if msg.message == 0x0113:               # known(Windows: WM_TIMER)
            keeper.look()
        user.DispatchMessageW(ctypes.byref(msg))
    return 0


def _command():
    """The service's command at logon: this file under pythonw, its window none."""
    folder = os.path.dirname(sys.executable)
    pythonw = os.path.join(folder, WINDOWLESS)
    return '"%s" -X utf8 "%s"' % (pythonw if os.path.exists(pythonw) else sys.executable, os.path.abspath(__file__))


def install():
    """At every logon from here on (HKCU Run), and started now in place of one running from anywhere."""
    import subprocess
    import winreg
    with winreg.OpenKey(winreg.HKEY_CURRENT_USER, RUN_KEY, 0, winreg.KEY_SET_VALUE) as key:
        winreg.SetValueEx(key, RUN_NAME, 0, winreg.REG_SZ, _command())
    _stopped()
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    subprocess.Popen(_command(), cwd=os.path.dirname(LOG), close_fds=True,
                     creationflags=subprocess.DETACHED_PROCESS | subprocess.CREATE_NEW_PROCESS_GROUP)
    print('installed: %s\n  log: %s' % (_command(), LOG))
    return 0


def _stopped():
    """Each running service stopped, the apps it quieted woken (normal: what it kept of their own went with it)."""
    for proc in _running():
        proc.kill()
    for pid in quieted_pids():
        set_state(pid, False)


def uninstall():
    """Off at logon, the running service stopped; the quieted apps woken."""
    import winreg
    try:
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, RUN_KEY, 0, winreg.KEY_SET_VALUE) as key:
            winreg.DeleteValue(key, RUN_NAME)
    except OSError:
        pass
    _stopped()
    said('uninstalled')
    print('uninstalled')
    return 0


def status():
    """What runs, the quieted apps' priority, the last lines of the log."""
    import psutil
    running = [p.pid for p in _running()]
    print('service: %s' % ('running, pid %s' % running if running else 'not running'))
    for pid, name in quieted_pids().items():
        nice = psutil.Process(pid).nice()
        print('%s %d: %s' % (name, pid, getattr(nice, 'name', nice)))
    print('front: %s, whole screen %s' % foreground())
    if os.path.exists(LOG):
        with open(LOG, encoding='utf-8') as f:
            print(''.join(f.readlines()[-8:]), end='')
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    for flag in ('install', 'uninstall', 'status', 'once'):
        parser.add_argument('--' + flag, action='store_true')
    args = parser.parse_args(argv)
    if args.install:
        return install()
    if args.uninstall:
        return uninstall()
    if args.status:
        return status()
    if args.once:
        Keeper().look()
        return 0
    return serve()


if __name__ == '__main__':
    sys.exit(main())
