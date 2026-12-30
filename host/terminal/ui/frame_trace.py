"""A page's frames as its clock and its drawing took them, where COAXIAL_FRAME_TRACE names a file.

    frame_trace.told('clock', wall, shown, newest, pace, epoch)   # Playback.at: the frame's instant, the world's
    frame_trace.told('drawing', behind)                    # Ahead.drawn: the calls since the drawing shown was asked

A line each: its kind, time.perf_counter, its values. Nothing is written where the variable names no file - a lookup
a call -, the file opened at its first line and closed as the process ends.
"""
import atexit
import os
import threading
import time
from typing import IO

TRACE = 'COAXIAL_FRAME_TRACE'
_PATH: list[str | None] = [None]
_FILE: list[IO[str] | None] = [None]
_LOCK = threading.Lock()


def closed():
    """The trace's file closed, the process ending."""
    with _LOCK:
        if _FILE[0] is not None:
            _FILE[0].close()
        _PATH[0] = _FILE[0] = None


def _opened(path):
    """The trace's file at `path`, the one before it closed; the last is closed as the process ends."""
    was = _FILE[0]
    if was is None:
        atexit.register(closed)
    else:
        was.close()
    out = _FILE[0] = open(path, 'a', encoding='ascii')
    _PATH[0] = path
    return out


def told(kind, *values):
    """A line of `kind` and `values`, stamped now, into the file COAXIAL_FRAME_TRACE names - none where it names
    none."""
    path = os.environ.get(TRACE)
    if not path:
        return
    with _LOCK:
        held = _FILE[0]
        out = held if held is not None and _PATH[0] == path else _opened(path)
        out.write('%s %.6f %s\n' % (kind, time.perf_counter(), ' '.join('%.6f' % float(v) for v in values)))
        out.flush()
