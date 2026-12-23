"""The preload: decimates, the outline's exact index and loops, and the stereotypes, in one pickle.

Built once by a process behind the front page and kept under the user's
local application data, so a view opens in a tenth of a second instead of
parsing the STL and decimating it six times.
"""
import hashlib
import inspect
import os
import pickle
import shutil
import sys
import time

from coaxial.memory import physical
from machine.body import stamped

#: Free memory under which the background build is not started, and
#: free disk under which the pickle is not written.
RAM_FLOOR = 1 << 30
DISK_FLOOR = 100 << 20
#: The bytes of the units a refusal is told in, a "gb" and an "mb".
GIB, MIB = 2**30, 2**20

#: Bundles kept side by side, a file a stamp: one file for the machine's trees had each tree's
#: build leave the others' pages cold - their decimates 1.5 s, the outline 1.0 s, a start's.
KEPT = 6
#: Bounded in-process bundle cache (`final -> (what it holds - stamped.signed -, bundle)`) avoiding duplicate unpickles.
_LOADED_CAP = 4
_LOADED: dict = {}


def named(stamped):
    """The file of the bundle stamped `stamped`."""
    return 'preload-%s.pickle' % hashlib.sha1(repr(stamped).encode()).hexdigest()[:12]


def cache_dir():
    """The preload's directory: under LOCALAPPDATA on Windows, under
    ~/.cache elsewhere - never in the tree."""
    base = os.environ.get('LOCALAPPDATA') or os.path.join(
        os.path.expanduser('~'), '.cache')
    return os.path.join(base, 'coaxial_63100', 'preload')


def stamp(path):
    """What a pickle must match to be trusted: the model's absolute path,
    size and mtime - its bytes' digest too while that stat cannot vouch
    for them (`stamped.signed`) -, and the first twelve hex digits of a
    hash of the mesh, solids, creases and stereotype sources - a decimate
    or a fit that changed in the code makes the file stale.
    """
    from coaxial.graphics import creases, mesh, solids, stereotype
    digest = hashlib.sha1()
    for module in (mesh, solids, creases, stereotype):
        with open(inspect.getfile(module), 'rb') as source:
            digest.update(source.read())
    return (os.path.abspath(path),) + stamped.signed(path) + (digest.hexdigest()[:12],)


def room(where=None):
    """(free memory, free disk) in bytes for the cache directory, None
    where unknown."""
    where = where or cache_dir()
    probe = where
    while not os.path.isdir(probe) and os.path.dirname(probe) != probe:
        probe = os.path.dirname(probe)
    try:
        disk = shutil.disk_usage(probe).free
    except OSError:
        disk = None
    return physical()[1], disk


def refusal(where=None):
    """Why the preload will not build here, in words - or None when the
    host has the room."""
    ram, disk = room(where)
    if ram is not None and ram < RAM_FLOOR:
        return 'skipped: %.1f gb of memory free, under the %.0f gb floor' % (
            ram / GIB, RAM_FLOOR / GIB)
    if disk is not None and disk < DISK_FLOOR:
        return 'skipped: %.0f mb of disk free, under the %.0f mb floor' % (
            disk / MIB, DISK_FLOOR / MIB)
    return None


def build(path, progress=None, where=None):
    """Decimate, index and fit `path`, write the pickle atomically, and
    return its size in bytes.
    """
    from coaxial.graphics import creases, solids, stereotype
    say = progress or (lambda label: None)
    lods = {}
    for divisions in levels():
        lods[divisions] = solids.decimated(path, divisions)
        say('decimate grid %d: %d triangles' % (divisions, len(lods[divisions][1]) // 3))
    exact, loops = creases.outline_source()
    say('outline edges: %d loops' % len(loops))
    prims = stereotype.stereotypes()
    say('stereotypes: %d primitives' % len(prims))
    bundle = {'stamp': stamp(path), 'lods': lods, 'exact': (exact, loops),
              'prims': prims, 'built': time.time()}
    return save(bundle, where)


def levels():
    """The grids a bundle holds: every level of detail and the shadow casters'."""
    from coaxial.graphics import solids
    return tuple(divisions for _zoom, divisions in solids.LODS) + (solids.CASTERS,)


def whole(bundle):
    """Whether `bundle` holds every level `build` writes: one short of the casters is
    rebuilt."""
    return bundle is not None and set(levels()) <= set(bundle.get('lods', ()))


def save(bundle, where=None):
    """Write `bundle` as the pickle, through a temporary name so a reader
    never sees half a file.
    """
    where = where or cache_dir()
    os.makedirs(where, exist_ok=True)
    final = os.path.join(where, named(bundle['stamp']))
    tmp = final + '.%d.tmp' % os.getpid()
    try:
        with open(tmp, 'wb') as out:
            pickle.dump(bundle, out, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(tmp, final)
    except BaseException:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise
    _pruned(where)
    return os.path.getsize(final)


def _pruned(where):
    """The bundles in `where` past the newest KEPT, removed."""
    kept = sorted((os.path.join(where, name) for name in os.listdir(where)
                   if name.startswith('preload') and name.endswith('.pickle')),
                  key=os.path.getmtime, reverse=True)
    for stale in kept[KEPT:]:
        try:
            os.remove(stale)
        except OSError:
            pass


def load(path, where=None):
    """The bundle for `path` when the pickle is there and its stamp
    matches, else None - never an exception: a torn or foreign file is
    just no preload."""
    want = stamp(path)
    final = os.path.join(where or cache_dir(), named(want))
    try:
        sig = stamped.signed(final)
        cached = _LOADED.get(final)
        if cached is not None and cached[0] == sig and cached[1].get('stamp') == want:
            return cached[1]
        with open(final, 'rb') as source:
            bundle = pickle.load(source)
        if bundle.get('stamp') != want:
            return None
        if len(_LOADED) >= _LOADED_CAP:
            _LOADED.pop(next(iter(_LOADED)), None)
        _LOADED[final] = (sig, bundle)
        return bundle
    except (OSError, EOFError, pickle.UnpicklingError, AttributeError,
            ValueError, TypeError, KeyError):
        return None


def main(argv=None):
    """Build the preload for the board's model, a line per step on
    stdout for the front page to print; exit 0 either way."""
    from coaxial.draw import orientation
    path = orientation.MODEL
    why = refusal()
    if why is not None:
        print(why, flush=True)
        return 0
    size = build(path, progress=lambda label: print(label, flush=True))
    print('written: %.1f mb' % (size / MIB), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
