"""Where the robot's drawn links are kept: by a digest of every file of the tree their drawing read.

Each limb is drawn in a process of its own that hears what it loads and opens (`tools.render.sourced`); the whole
laid of them lists those files for the build, and is kept by what they hold now, with the build's specs and name.
A file of the list changed, a spec, another build: another digest, the links drawn anew and listed anew.
"""
import contextlib
import functools
import json
import os
import socket
import sys
import threading
import time
from typing import Any

from coaxial.graphics import head_coax
from machine.body import mechatronics, stamped

#: The tree's files a build's links were last drawn from, beside the links.
SOURCES_JSON = 'mecha_coax_%s_sources.json'
#: Cross-process build claim marker beside the cached links: prevents sibling processes from unlinking limbs mid-read.
LOCK_NAME = 'mecha_coax_%s.building'
#: Polling intervals (s) for same-process threads, sibling processes, and stale-marker grace window.
THREAD_POLL_S, PROCESS_POLL_S, UNWRITTEN_S = 0.05, 0.2, 2.0
#: How long a marker a sibling is reading is tried to be removed, and how often, s.
RELEASED_S, READ_POLL_S = 2.0, 0.01
#: The array a limb's links carry the files their drawing read in.
_SOURCES = '_sources'
#: Guards `ACTIVE_MARKERS`: markers held by threads of this process.
ACTIVE_LOCK = threading.RLock()
ACTIVE_MARKERS: dict[str, int] = {}


def _forked():
    """Reset inherited lock state in a forked child so sibling markers belong to their own creator."""
    if not ACTIVE_LOCK._is_owned():  # pyright: ignore[reportAttributeAccessIssue]
        ACTIVE_LOCK._at_fork_reinit()  # pyright: ignore[reportAttributeAccessIssue]
    own = threading.get_ident()
    for marker in [m for m, builder in ACTIVE_MARKERS.items() if builder != own]:
        del ACTIVE_MARKERS[marker]


if sys.platform != 'win32':
    os.register_at_fork(after_in_child=_forked)


def listed_at(build=None):
    """Where the files the links of `build` (this one where None) were drawn from are listed."""
    return os.path.join(head_coax.CACHE_DIR, SOURCES_JSON % (build or mechatronics.cache_id()))


def listed(at=None):
    """[source] the links were last drawn from, as their drawing told; none before the first."""
    try:
        with open(at or listed_at(), encoding='utf-8') as f:
            return [str(s) for s in json.load(f)]
    except (OSError, ValueError):
        return []


@functools.lru_cache(maxsize=4)
def _sig(_stamp, build):
    """The digest of the listed files, the build's specs and its name, once a list a process."""
    from tools.render import sourced
    specs = {sourced.named(p) for p in mechatronics.body_sources()}
    return sourced.digest(sorted(set(listed()) | {s for s in specs if s}), build)


def sig():
    """The digest the links are kept by: what every file their drawing read holds now, the build's specs and name - the
    list told by its stat, by its bytes too while that cannot vouch for them (`stamped.signed`)."""
    try:
        stamp: Any = stamped.signed(listed_at(), head_coax.CACHE_DIR)
    except OSError:
        stamp = None
    return _sig(stamp, mechatronics.cache_id())


def whole_at():
    """Where the links are kept, all of them, for these sources."""
    return os.path.join(head_coax.CACHE_DIR, head_coax.MECHA_NPZ % sig())


def limb_at(name):
    """Where the links of the limb `name` stand till the whole is laid: what a process drew for another."""
    return os.path.join(head_coax.CACHE_DIR, head_coax.MECHA_NPZ % ('%s_%s' % (sig(), name)))


def _read(path):
    """(`{key: (corners, triangles, uv, materials)}`, [source]) of the links kept at `path`."""
    from coaxial.model.blocks import numpy as np
    with np.load(path, allow_pickle=False) as data:
        links = {k[:-2]: (data[k], data[k[:-2] + '_t'], data[k[:-2] + '_u'], data[k[:-2] + '_m'])
                 for k in data.files if k.endswith('_c')}
        return links, ([str(s) for s in data[_SOURCES]] if _SOURCES in data.files else [])


@contextlib.contextmanager
def _replacing(path):
    """A file to write beside `path`, laid at `path` whole once written or not at all: a reader meets the old or the new."""
    os.makedirs(head_coax.CACHE_DIR, exist_ok=True)
    tmp = head_coax.WRITTEN_NPZ % (path, os.getpid(), threading.get_ident())
    try:
        yield tmp
        try:
            os.replace(tmp, path)
        except PermissionError:
            if not os.path.isfile(path):
                raise
    finally:
        with contextlib.suppress(OSError):
            if os.path.exists(tmp):
                os.remove(tmp)


def _written(path, got, sources=()):
    """The links `got` kept at `path`, and the files their drawing read where told."""
    from coaxial.model.blocks import numpy as np
    arrays: dict[str, Any] = {k + suf: arr for k, vals in got.items() for suf, arr in zip(('_c', '_t', '_u', '_m'), vals)}
    if sources:
        arrays[_SOURCES] = np.array(sources, dtype=str)
    with _replacing(path) as tmp:
        np.savez(tmp, **arrays)


def _list(sources):
    """The files the links were drawn from, listed for the build."""
    with _replacing(listed_at()) as tmp, open(tmp, 'w', encoding='utf-8', newline='\n') as f:
        json.dump(sources, f, indent=0)


def laid(name, draw):
    """The links `draw()` draws of the limb `name`, kept for the process that lays the whole, with what it read."""
    from tools.render import sourced
    sourced.begin()
    at = limb_at(name)
    _written(at, draw(), sourced.read())


def _unmarked(marker):
    """Remove `marker`, tried again for RELEASED_S while a sibling has it open: Windows removes no open file, and a sibling
    reads whose it is (`_nobodys`) in a moment. Tried once, the mark stood on after its builder had gone."""
    until = time.monotonic() + RELEASED_S
    with contextlib.suppress(OSError):
        while True:
            try:
                return os.remove(marker)
            except PermissionError:
                if time.monotonic() >= until:
                    return None
                time.sleep(READ_POLL_S)


def _entered(marker):
    """Claim `marker` for the calling thread when no other thread in this process holds it."""
    with ACTIVE_LOCK:
        free = marker not in ACTIVE_MARKERS
        if free:
            ACTIVE_MARKERS[marker] = threading.get_ident()
    return free


def _left(marker):
    """Release `marker` from this process's active thread table."""
    with ACTIVE_LOCK:
        ACTIVE_MARKERS.pop(marker, None)


def _made(marker, stamp):
    """Atomically publish `marker` containing `stamp` (`pid@node`), returning False if already claimed."""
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
        _left(marker)
        raise
    finally:
        _unmarked(tmp)


def _active(marker):
    """Whether this process holds `marker` as its own."""
    with ACTIVE_LOCK:
        return marker in ACTIVE_MARKERS


def _nobodys(marker):
    """Whether `marker`'s creator process is gone or stale, clearing abandoned locks after crashes."""
    from tools.dev.census import alive_since
    try:
        written = os.path.getmtime(marker)
        with open(marker, encoding='utf-8') as f:
            pid, _at, host = f.read().partition('@')
    except OSError:
        return False
    here = host == socket.gethostname() and pid.isdigit()
    if here and int(pid) == os.getpid() and not _active(marker):
        return True
    if not pid and written > 0.0 and (time.time() - written) < UNWRITTEN_S:
        return False
    return not here or not alive_since(int(pid), written)


def _claimed(marker):
    """Elect one builder across threads and processes; waiters return False once `whole_at()` exists."""
    os.makedirs(head_coax.CACHE_DIR, exist_ok=True)
    stamp = '%d@%s' % (os.getpid(), socket.gethostname())
    while True:
        if os.path.isfile(whole_at()):
            return False
        if not _entered(marker):
            time.sleep(THREAD_POLL_S)
            continue
        made = _made(marker, stamp)
        if made and os.path.isfile(whole_at()):
            _unmarked(marker)
            _left(marker)
            return False
        if made:
            return True
        _left(marker)
        if os.path.isfile(whole_at()):
            return False
        if _nobodys(marker):
            _unmarked(marker)
        time.sleep(PROCESS_POLL_S)


def whole(names):
    """`{key: (corners, triangles, uv, materials)}` of every limb of `names` in their order, kept whole: one elected
    builder draws missing limbs side by side (`abreast`), writes the source list and whole cache atomically, and cleans
    up limb files before releasing the build lock so concurrent readers never hit missing limb files."""
    from coaxial.graphics import abreast
    path = whole_at()
    if os.path.isfile(path):
        return _read(path)[0]
    marker = os.path.join(head_coax.CACHE_DIR, LOCK_NAME % mechatronics.cache_id())
    if not _claimed(marker):
        return _read(whole_at())[0]
    try:
        path = whole_at()
        if os.path.isfile(path):
            return _read(path)[0]
        at = {name: limb_at(name) for name in names}
        abreast.run({name: head_coax.LIMB_CODE % name for name, p in at.items() if not os.path.isfile(p)})
        got: dict[str, Any] = {}
        sources: set[str] = set()
        for p in at.values():
            links, used = _read(p)
            got.update(links)
            sources.update(used)
        _list(sorted(sources))
        _written(whole_at(), got)
        for p in at.values():
            with contextlib.suppress(OSError):
                os.remove(p)
        return got
    finally:
        _unmarked(marker)
        _left(marker)
