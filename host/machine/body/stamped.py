"""Whether a file's stat vouches for what it holds: stamped by the disk's own clock, before the stat."""
import hashlib
import os
import tempfile

#: The disk's clock at its last stamp, ns.
_AT = [0]


def stamp(folder):
    """The disk's clock now, ns: a file made in `folder` (in the temporary folder where `folder`
    refuses one), as the disk stamps it."""
    try:
        os.makedirs(folder, exist_ok=True)
        with tempfile.TemporaryFile(dir=folder) as f:
            return os.fstat(f.fileno()).st_mtime_ns
    except OSError:
        with tempfile.TemporaryFile() as f:
            return os.fstat(f.fileno()).st_mtime_ns


def settled(paths, folder):
    """(the stats of `paths`, whether they vouch for what the files hold): each written before a
    stamp taken before it was read, so a later write moves its mtime. Rewritten at its size in its
    write's tick, a file keeps its stat: on a runner's 1-2 ms ticks 82 of 240 such rewrites read
    stale. A stamp is made in `folder` only where a file is as new as the last."""
    at = _AT[0]
    stats = tuple(os.stat(p) for p in paths)
    if all(st.st_mtime_ns < at for st in stats):
        return stats, True
    _AT[0] = at = stamp(folder)
    stats = tuple(os.stat(p) for p in paths)
    return stats, all(st.st_mtime_ns < at for st in stats)


def signed(path, folder=None):
    """A key for what `path` holds: its (size, mtime_ns), with its bytes' digest while they cannot vouch.
    Stamped in `folder` (`settled`), the file's own where none is told: two keys alike, two contents alike."""
    (st,), vouched = settled((path,), folder or os.path.dirname(path))
    if vouched:
        return st.st_size, st.st_mtime_ns
    with open(path, 'rb') as f:
        return st.st_size, st.st_mtime_ns, hashlib.sha256(f.read()).hexdigest()
