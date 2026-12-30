"""A library's build claimed by one process of all that want it: its marker made, read and left."""
import os
import socket
import sys
import threading
import time
from contextlib import suppress

from tools.cores.kept_libs import laid

#: How often a waiter looks again for the library another thread of its process builds, and another process, s.
THREAD_POLL_S, PROCESS_POLL_S = 0.05, 0.2

#: How long a build's marker may say nothing and be its maker's still, between its making and its writing, s.
UNWRITTEN_S = 2.0

#: Guards `ACTIVE_MARKERS`: the libraries this process's threads build, each marker by the thread building it.
ACTIVE_LOCK = threading.RLock()
ACTIVE_MARKERS: dict[str, int] = {}


def _forked():
    """In a forked child, whose only thread is the forking one: `ACTIVE_LOCK` free again unless that thread holds
    it, and the markers of the parent's other threads forgotten - their builds waited for by their files, as
    another process's are. Kept, a lock a thread of the parent's held at the fork held the child's first build for
    good, and a marker of one waited on a builder that is not there."""
    if not ACTIVE_LOCK._is_owned():  # pyright: ignore[reportAttributeAccessIssue]
        ACTIVE_LOCK._at_fork_reinit()  # pyright: ignore[reportAttributeAccessIssue]
    own = threading.get_ident()
    for marker in [m for m, builder in ACTIVE_MARKERS.items() if builder != own]:
        del ACTIVE_MARKERS[marker]


if sys.platform != 'win32':
    os.register_at_fork(after_in_child=_forked)


def unmarked(marker):
    """`marker` gone, or left where a waiting process holds it open to read its pid: Windows
    removes no open file (WinError 32 crashed a suite as its library came). One left beside its
    library is read by none; one left by a failed build goes with its process (`claimed`)."""
    with suppress(OSError):
        os.remove(marker)


def _entered(marker):
    """Whether no thread of this process builds `marker`'s library, this one put down as the one that does."""
    with ACTIVE_LOCK:
        free = marker not in ACTIVE_MARKERS
        if free:
            ACTIVE_MARKERS[marker] = threading.get_ident()
    return free


def left_by_us(marker):
    """`marker`'s library built by no thread of this process any more."""
    with ACTIVE_LOCK:
        ACTIVE_MARKERS.pop(marker, None)


def _made(marker, stamp):
    """Whether `marker` is made here, `stamp` in it from its first moment - a file of this thread's own linked to its
    name -, or made and then written where the file system links none; not where another's stands. What else fails is
    raised, this thread off the library's build."""
    tmp = '%s.%d.%d' % (marker, os.getpid(), threading.get_ident())
    try:
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write(stamp)
        try:
            os.link(tmp, marker)
        except (FileExistsError, PermissionError):
            return False
        except OSError:
            fd = os.open(marker, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
            try:
                f = os.fdopen(fd, 'w', encoding='utf-8')
            except BaseException:
                os.close(fd)
                raise
            with f:
                f.write(stamp)
        return True
    except (FileExistsError, PermissionError):
        return False
    except BaseException:
        left_by_us(marker)
        raise
    finally:
        unmarked(tmp)


def _stamped(marker):
    """(the process, its host, when it was written) another's `marker` says, ('', '', 0.0) where none can be read."""
    try:
        written = os.path.getmtime(marker)
        with open(marker, encoding='utf-8') as f:
            pid, _at, host = f.read().partition('@')
    except OSError:
        return '', '', 0.0
    return pid, host, written

#: This host as a marker names it (`claimed`), off its sockets: `platform` asks Windows' WMI for it (layout_wmi_kit).
HOST = socket.gethostname()


def _active(marker):
    """Whether this process holds `marker` as its own."""
    with ACTIVE_LOCK:
        return marker in ACTIVE_MARKERS


def _nobodys(marker, pid, host, written):
    """Whether the process `pid` at `host` that wrote `marker` then builds no longer: this one, none of its threads
    building; another host's, none, or one ended - its writer, not its pid: a killed builder's pid given again to a
    later process held its waiters. One that says nothing yet is its maker's for UNWRITTEN_S."""
    from tools.dev.census import alive_since
    here = host == HOST and pid.isdigit()
    if here and int(pid) == os.getpid() and not _active(marker):
        return True
    if not pid and written > 0.0 and (time.time() - written) < UNWRITTEN_S:
        return False
    return not here or not alive_since(int(pid), written)


def claimed(lib):
    """Whether this process is to build `lib`: its marker made here; else another's built it -
    waited for while that process lives - and False. The marker names its process and its host
    (pid@node): a pid is one host's alone - a container on this tree starts its python as pid 14
    like the last container's, and waited on the marker that one's death left as if its own -,
    so another host's marker, or one naming no process, is nobody's and goes."""
    os.makedirs(os.path.dirname(lib), exist_ok=True)
    marker, stamp = lib + '.building', '%d@%s' % (os.getpid(), HOST)
    while True:
        waits = not _entered(marker)
        if waits and laid(lib):
            return False
        if waits:
            time.sleep(THREAD_POLL_S)
            continue
        made = _made(marker, stamp)
        if made and laid(lib):
            unmarked(marker)
            left_by_us(marker)
            return False
        if made:
            return True
        left_by_us(marker)
        told = _stamped(marker)
        if laid(lib):
            return False
        if _nobodys(marker, *told):
            unmarked(marker)
        time.sleep(PROCESS_POLL_S)
