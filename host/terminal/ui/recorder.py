"""A page's recording: rows to a CSV from R to R, a counter on the page while it runs.

    rec = recorder.started('humanoid', HEADER)      # R
    recorder.added(rec, rows)                        # a frame's rows
    recorder.badge(rec)                              # '\u25cf REC \u2839 1 234' while it records
    recorder.corner(rec, width)                      # the same in a drawing's top-right corner
    path = recorder.saved(rec)                       # R again: recordings/humanoid_<time>_<commit>.csv
    with recorder.kept(lambda: recorder.ended(state)):   # the page's loop: a closed console writes it too
        ...
    path = recorder.ended(state)                     # the page's end: one still running written, once
"""
import contextlib
import csv
import math
import os
import signal
import sys
import threading
import time

from coaxial.graphics.callouts import packed
from machine.process import commit, introspect

#: Where a page's recordings go, a CSV from a press to the next (`introspect.RECORDINGS`).
RECORDINGS = introspect.RECORDINGS
#: The counter's wheel: a cell on per row written; its inks in a drawing.
SPIN = '\u280b\u2819\u2839\u2838\u283c\u2834\u2826\u2827\u2807\u280f'
INK, GROUND = (255, 96, 96), (10, 22, 35)
#: Analog tape-deck REC diode pulse rate (Hz), crimson envelope, and dual-spool reel frames.
DIODE_HZ = 1.0
DIODE_LO, DIODE_HI = (142, 34, 38), (255, 72, 72)
TAPE_REELS = ('\u2836\u2836', '\u2827\u2839', '\u281b\u283c', '\u2833\u282e')
#: The tape's reels' steps a second.
REEL_HZ = 5.0
ACTIVE: list = [None]
#: The console's events that end a page with no `finally` of its own (Windows' SetConsoleCtrlHandler): its window
#: closed, its user logged off, the machine shut down - CTRL_CLOSE_EVENT, CTRL_LOGOFF_EVENT, CTRL_SHUTDOWN_EVENT.
CLOSED = (2, 5, 6)
#: A recording taken to be written by one hand alone: R, the page's end and its console's close at once.
_ENDING = threading.Lock()
#: The console handlers held while their pages run: a callback the system holds must live as long.
HELD: list = []


def ended(holder, key='recording', folder=None, stop=None):
    """The recording `holder[key]` still running as its page ends, written once - `stop()` before it, what records
    beside it let go (the robot's loop's own) -, however the page ends (left, Ctrl+C, a fault, its console closed:
    `kept`): its path, None with none running. Left running, R's rows were never written: the page ended without R
    again and its run was lost."""
    with _ENDING:
        rec, holder[key] = holder.get(key), None
    if rec is None:
        return None
    if ACTIVE[0] is rec:
        ACTIVE[0] = None
    if stop is not None:
        with contextlib.suppress(Exception):
            stop()
    return saved(rec, folder)


@contextlib.contextmanager
def kept(write):
    """A page's loop run with `write()` (`ended`'s) called where its console goes with it unended: on Windows its
    window closed, its user logged off or the machine shut down (CLOSED, written in the seconds the system grants
    before it ends the process); on POSIX its terminal hung up or the page terminated (SIGHUP, SIGTERM: the page ends
    through its own `finally`). Let go as the loop ends: a page entered again holds one of its own."""
    if sys.platform == 'win32':
        import ctypes
        from ctypes import wintypes

        @ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.DWORD)
        def closing(event):
            if event in CLOSED:
                with contextlib.suppress(Exception):
                    write()
            return False
        HELD.append(closing)
        ctypes.windll.kernel32.SetConsoleCtrlHandler(closing, True)
        try:
            yield
        finally:
            ctypes.windll.kernel32.SetConsoleCtrlHandler(closing, False)
            HELD.remove(closing)
        return
    if threading.current_thread() is not threading.main_thread():
        yield
        return

    def ending(_signum, _frame):
        raise SystemExit(0)
    was = {sig: signal.signal(sig, ending) for sig in (signal.SIGHUP, signal.SIGTERM)}
    try:
        yield
    finally:
        for sig, handler in was.items():
            signal.signal(sig, handler)


def started(name, header):
    """A recording of rows under `header`, its file named after `name`, when it began and the commit it
    began at (`stamp`, `commit.head` cut to SHORT, none outside a repository: the robot's loop's own recording
    of the same, `watch.recorded`, is named so)."""
    sha = commit.head()
    rec = {'name': name, 'header': list(header), 'rows': [], 'began': time.monotonic(),
           'stamp': time.strftime(name + '_%Y%m%d_%H%M%S') + ('_' + sha[:commit.SHORT] if sha else '')}
    ACTIVE[0] = rec
    return rec


def active():
    """Currently active recording dict, or `None` when idle."""
    return ACTIVE[0]


def tape_label(rec=None, now=None) -> str:
    """Animated dual-spool cassette tape indicator (`◐◑ TAPE 0042`) for the header band."""
    cur = ACTIVE[0] if rec is None else rec
    if cur is None:
        return ''
    n = len(cur['rows'])
    t = time.monotonic() if now is None else float(now)
    reel = TAPE_REELS[(int(t * REEL_HZ) + n) % len(TAPE_REELS)]
    cnt = ('%.1fK' % (n / 1000.0)) if n >= 1000 else ('%04d' % n)
    return '%s TAPE %s' % (reel, cnt)


def added(rec, rows):
    """`rows` written to `rec`, in order."""
    with _ENDING:
        rec['rows'].extend(rows)


def badge(rec):
    """'\u25cf REC', the wheel a cell on per row and the rows written."""
    n = len(rec['rows'])
    return '\u25cf REC %s %s' % (SPIN[n % len(SPIN)], format(n, ',').replace(',', ' '))


def corner(rec, width, now=None):
    """The badge as a drawing's inset cells {(row, column): (code, ink)}, top right; none with no
    recording or under 24 columns. Pulses the REC diode smoothly at `DIODE_HZ`."""
    if rec is None or width < 24:
        return {}
    t = time.monotonic() if now is None else float(now)
    k = round((0.5 + 0.5 * math.sin(math.tau * DIODE_HZ * t)) * 16.0) / 16.0
    diode = tuple(int(lo + (hi - lo) * k) for lo, hi in zip(DIODE_LO, DIODE_HI))
    text, ink, d_ink = ' %s ' % badge(rec), packed(INK, GROUND), packed(diode, GROUND)
    return {(0, width - len(text) + i): (ord(ch), d_ink if ch == '\u25cf' else ink)
            for i, ch in enumerate(text)}


def saved(rec, folder=None):
    """`rec` written to a CSV in `folder` (RECORDINGS): its path."""
    if ACTIVE[0] is rec:
        ACTIVE[0] = None
    with _ENDING:
        rows = list(rec['rows'])
    folder = folder or RECORDINGS
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, rec['stamp'] + '.csv')
    with open(path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(rec['header'])
        writer.writerows(rows)
    return path
