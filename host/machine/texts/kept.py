"""A pure function's results kept pickled by their key in memory and under `.cache/compiled/texts`."""
import hashlib
import os
import pickle
import sys
import tempfile

from machine.body import stamped

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
CACHE = os.path.join(REPO, '.cache', 'compiled', 'texts')
#: A kept result's file: its tag, the digest of what it was made of.
KEPT = '%s_%s.pkl'
#: The digits of a digest a file is named by.
DIGEST = 16
_FILE_DIGESTS: dict[str, tuple[tuple[int, int], bytes]] = {}


def loaded(kept, key, fn, size=8):
    """`fn(key)` as `kept` ({key: its pickle}, the latest `size`, the latest last) holds it, else
    made and kept: each call its own copy - a pickle's load -; a result of no pickle made each call."""
    blob = kept.pop(key, None)
    if blob is None:
        got = fn(key)
        try:
            kept[key] = pickle.dumps(got, pickle.HIGHEST_PROTOCOL)
        except (pickle.PicklingError, TypeError, AttributeError):
            pass
        while len(kept) > size:
            del kept[next(iter(kept))]
        return got
    kept[key] = blob
    return pickle.loads(blob)


def _file_digest(path: str) -> bytes:
    """Return SHA-256 digest of `path` cached in-process by `(st_mtime_ns, st_size)` once that stat vouches for the
    bytes (`stamped.settled`), read anew till then."""
    ap = os.path.abspath(path)
    (st,), vouched = stamped.settled((ap,), CACHE)
    sig = (st.st_mtime_ns, st.st_size)
    hit = _FILE_DIGESTS.get(ap)
    if hit is not None and hit[0] == sig:
        return hit[1]
    with open(ap, 'rb') as f:
        digest = hashlib.sha256(f.read()).digest()
    if vouched:
        _FILE_DIGESTS[ap] = (sig, digest)
    return digest


def _atomic_write(prefix: str, target: str, data: bytes) -> None:
    os.makedirs(CACHE, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=CACHE, prefix=prefix + '.', suffix='.tmp')
    try:
        try:
            f = os.fdopen(fd, 'wb')
        except BaseException:
            os.close(fd)
            raise
        with f:
            f.write(data)
        os.replace(tmp, target)
    except OSError:
        try:
            os.unlink(tmp)
        except OSError:
            pass
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def _aged(e):
    """(when the entry `e` was written last, ns, its path), or none of it where it is gone."""
    try:
        return [(e.stat().st_mtime_ns, e.path)]
    except OSError:
        return []


def _prune_stats(prefix: str, limit: int = 32) -> None:
    """The newest `limit` of the indices of `prefix` kept, the older gone."""
    try:
        with os.scandir(CACHE) as it:
            entries = [row for e in it if e.name.startswith(prefix) and e.name.endswith('.idx') for row in _aged(e)]
    except OSError:
        return
    for _mt, p in sorted(entries)[:-limit]:
        try:
            os.unlink(p)
        except OSError:
            pass


def _capped(kept, size: int) -> None:
    """The latest `size` of `kept` left."""
    while len(kept) > size:
        del kept[next(iter(kept))]


def _indexed(idx_path: str):
    """The digest the index at `idx_path` names, None where there is none that reads."""
    if not os.path.isfile(idx_path):
        return None
    try:
        with open(idx_path, 'rb') as f:
            raw = f.read().decode('ascii').strip()
    except (OSError, UnicodeDecodeError):
        return None
    return raw if len(raw) == DIGEST else None


def _pickled(target: str):
    """(the bytes at `target`, what they unpickle to), None where there are none or they do not."""
    if not os.path.isfile(target):
        return None
    try:
        with open(target, 'rb') as f:
            blob = f.read()
        return blob, pickle.loads(blob)
    except (OSError, EOFError, pickle.UnpicklingError, AttributeError, ValueError, ImportError):
        return None


def _index(prefix: str, idx_path: str, digest_hex: str) -> None:
    """`digest_hex` written as the index at `idx_path`, the older ones of `prefix` pruned; a cache that cannot be written is
    let be."""
    try:
        _atomic_write(prefix, idx_path, digest_hex.encode('ascii'))
        _prune_stats(prefix)
    except OSError:
        pass


def _made(kept, key, fn, size, tag, *, target, idx_prefix, idx_path, digest_hex):
    """`fn(key)` made, its pickle kept in memory and at `target` with its index; a result of no pickle made each call."""
    got = fn(key)
    try:
        blob = pickle.dumps(got, pickle.HIGHEST_PROTOCOL)
    except (pickle.PicklingError, TypeError, AttributeError):
        return got
    kept[key] = blob
    _capped(kept, size)
    try:
        _atomic_write(tag, target, blob)
    except OSError:
        return got
    if idx_path:
        _index(idx_prefix, idx_path, digest_hex)
    return got


def disk(kept, tag: str, key, files, extra, fn, size: int = 8):
    """`loaded` backed by `.cache/compiled/texts/<tag>_<sha256>.pkl` keyed by `files` and `extra`: the files' stats
    indexed to that digest only where they vouch for the bytes (`stamped.settled`)."""
    blob = kept.pop(key, None)
    if blob is not None:
        kept[key] = blob
        return pickle.loads(blob)
    meta = (sys.version_info[:3], pickle.HIGHEST_PROTOCOL, extra)
    try:
        paths = sorted({os.path.abspath(f) for f in files if f})
        found, vouched = stamped.settled(paths, CACHE)
        stats = [(p, st.st_mtime_ns, getattr(st, 'st_ctime_ns', 0), st.st_size) for p, st in zip(paths, found)]
    except OSError:
        return loaded(kept, key, fn, size)
    stat_sig = hashlib.sha256(repr((meta, stats)).encode('utf-8')).hexdigest()[:DIGEST]
    idx_prefix = tag + '_stat_'
    idx_path = os.path.join(CACHE, '%s%s.idx' % (idx_prefix, stat_sig))
    digest_hex, wrote_idx = _indexed(idx_path), False
    if digest_hex is None:
        h = hashlib.sha256()
        h.update(repr(meta).encode('utf-8'))
        try:
            for p in paths:
                h.update(os.path.basename(p).encode('utf-8') + b'\0' + _file_digest(p))
        except OSError:
            return loaded(kept, key, fn, size)
        digest_hex, wrote_idx = h.hexdigest()[:DIGEST], vouched
    idx_path = idx_path if vouched else ''
    target = os.path.join(CACHE, KEPT % (tag, digest_hex))
    stored = _pickled(target)
    if stored is None:
        return _made(kept, key, fn, size, tag, target=target, idx_prefix=idx_prefix, idx_path=idx_path, digest_hex=digest_hex)
    kept[key], got = stored
    _capped(kept, size)
    if wrote_idx:
        _index(idx_prefix, idx_path, digest_hex)
    return got


ENTRIES: dict = {}


def gym_entries(name: str, default_name: str, compile_fn, extra_files=()):
    """Return cached `[(label, wire, names)]` for `name` from memory or `.cache/compiled/texts`."""
    from machine.body import figure, gait, mechatronics
    from machine.moves import clocked
    from machine.texts import acts, acts_hands, acts_nodes, curves, dsp, kernel, maneuver, ortho, ortho_read, patch
    extras = tuple(extra_files)
    key = (name, mechatronics.ROBOT, figure.SCALE, gait.SIMILAR, extras)
    hit = ENTRIES.get(key)
    if hit is not None:
        return list(pickle.loads(hit))
    lisp_path = os.path.join(os.path.dirname(ortho_read.FILE), name + '.lisp')
    try:
        inc = tuple(ortho_read.sources(lisp_path))
    except (SyntaxError, OSError):
        return list(compile_fn(name))
    motion_lisp = mechatronics.MOTION
    extra = (tuple(dsp.SUITE) + tuple(dsp.KERNEL) + ((motion_lisp,) if os.path.isfile(motion_lisp) else ())
             + (dsp.__file__, kernel.__file__, patch.__file__,
                maneuver.__file__, acts.__file__, acts_hands.__file__, acts_nodes.__file__, curves.__file__, clocked.__file__)
             if name == default_name else ())
    files = inc + extra + extras + mechatronics.body_sources(mechatronics.ROBOT) + (ortho.__file__,)
    return list(disk(ENTRIES, 'entries', key, files, key, lambda k: compile_fn(k[0])))
