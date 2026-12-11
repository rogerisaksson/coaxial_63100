"""The robot's compiled parts held once, taken by a part laid anew in this process or a later one.

    kept.warm(part)                                 # a part laid (`bodied.Compiled`): its kind's libraries kept loading
    kept.store(part, prog, info, specs, lib, cfn)   # a part held: its program and its build, here and on disk
    got = kept.taken(part, args, Bound)             # (program, info, specs, its Bound on `args`), None where none fits
    kept.current(); kept.marked()                   # whether the robot's parts were compiled whole under this stamp

Each laying of the robot's world made its law's parts anew, and each traced and held its program again: 33
traces and 31 holds, 0.23 s of the first second of every errand after the first, and of each process's first. A
program held fits another part of its function, its name, its inputs and its body where that part's arguments pass
its checks (`bodied.Bound.fits`); the robot's body's constants of the same bits (`same`) are taken as another
laying's body's own objects, that body bound anew. Kept on disk beside the libraries (KEPT) under the stamp of
every source a trace reads and the host it was held on (`stamp`): one of them changed, none is taken; a nested
function's, never - its cells were its process's.
"""
import atexit
from concurrent.futures import ThreadPoolExecutor
import contextlib
import copy
import functools
import hashlib
import importlib
import os
import pickle
import struct
import sys
import threading
import time
import types

import numpy as np

from tools import REPO
from tools.cores import build

#: Where held programs are kept between processes: a file a kind, beside the libraries they are built in.
KEPT = os.path.join(build.OUT, 'kept')
#: Persistent `(size, mtime_ns) -> sha1` cache for `stamp()`, with a 2 s racy-clean window for recent writes.
_DIGESTS_FILE = os.path.join(KEPT, 'digests.pkl')
RACY_NS = 2_000_000_000
_DIGESTS_LOADED = [False]
#: The folders whose sources a trace reads - the robot's machine, these cores, the texts its constants are of.
SOURCES = tuple(os.path.join(REPO, 'host', *part) for part in (('machine',), ('tools', 'cores'), ('lisp',)))
#: What a kept file may fail with as it is read - torn, of another numpy's or another code's - read as none.
TORN = (OSError, EOFError, pickle.UnpicklingError, AttributeError, ImportError, TypeError, ValueError, KeyError,
        IndexError)
#: The parts held in this process, by function, name, inputs and body: [(program, info, specs, library, function)],
#: a kept one's library still loading [(program, info, specs, its build's job)].
_HELD: dict = {}
#: The kinds whose kept file was read in this process.
_READ: set = set()
#: In-process content digests keyed by path -> ((size, mtime_ns), sha1_hex) so timestamp-only touches do not restamp.
_DIGESTS: dict = {}
_HELD_LOCK = threading.RLock()
_STAMP_LOCK = threading.Lock()
_SAVER_LOCK = threading.Lock()
_SAVER: list = [None]
_SAVER_CLOSED: list = [False]
_PENDING: list = []
#: What `taken` tells a part not waiting while a kept library of its kind still loads: it asks again at its next call,
#: numpy's meanwhile - waited for, the robot's loop stood 6 to 22 ms at a part laid anew on a shape it met first (its
#: legs' leave at each new count of what bears it, seated), a library its build had lost a compile's whole.
LOADING = object()
#: Tag wrapping a `types.ModuleType` constant (such as `Sky._np`) so programs with module refs persist cleanly.
_MOD_TAG = '__kept_module__'


def _pack_const(val):
    """Replace `types.ModuleType` constants recursively with a picklable `(_MOD_TAG, name)` pair."""
    if isinstance(val, types.ModuleType):
        return (_MOD_TAG, val.__name__)
    if isinstance(val, tuple):
        return tuple(_pack_const(x) for x in val)
    if isinstance(val, list):
        return [_pack_const(x) for x in val]
    return val


def _unpack_const(val):
    """Restore `(_MOD_TAG, name)` pairs recursively back to live `types.ModuleType` objects."""
    if isinstance(val, tuple):
        if len(val) == 2 and val[0] == _MOD_TAG and isinstance(val[1], str):
            return importlib.import_module(val[1])
        return tuple(_unpack_const(x) for x in val)
    if isinstance(val, list):
        return [_unpack_const(x) for x in val]
    return val


def _pack_entry(entry):
    """Return a shallow-copied `(prog, info, specs, src, matmuls)` with module refs packed for pickling."""
    prog, info, specs, src, matmuls = entry
    if prog.consts:
        prog = copy.copy(prog)
        prog.consts = {k: _pack_const(v) for k, v in prog.consts.items()}
    if specs:
        specs = [(s[0], s[1], s[2], _pack_const(s[3])) if s[0] in ('guard', 'pin') else s for s in specs]
    return (prog, info, specs, src, matmuls)


def _unpack_entry(entry):
    """Restore packed module refs inside a persisted `(prog, info, specs, src, matmuls)` entry."""
    prog, info, specs, src, matmuls = entry
    if prog.consts:
        prog.consts = {k: _unpack_const(v) for k, v in prog.consts.items()}
    if specs:
        specs = [(s[0], s[1], s[2], _unpack_const(s[3])) if s[0] in ('guard', 'pin') else s for s in specs]
    return (prog, info, specs, src, matmuls)


def _key(part):
    return part.fn, part.name, tuple(part.inputs), part.body


def _load_digests():
    if _DIGESTS_LOADED[0]:
        return
    _DIGESTS_LOADED[0] = True
    try:
        with open(_DIGESTS_FILE, 'rb') as f:
            saved = pickle.load(f)
        if isinstance(saved, dict):
            for k, v in saved.items():
                _DIGESTS.setdefault(k, v)
    except TORN:
        pass


def _save_digests():
    if len(_DIGESTS) > 2048:
        for k in list(_DIGESTS)[:-1536]:
            del _DIGESTS[k]
    whole = '%s.%d.%d' % (_DIGESTS_FILE, os.getpid(), threading.get_ident())
    try:
        os.makedirs(KEPT, exist_ok=True)
        with open(whole, 'wb') as f:
            pickle.dump(_DIGESTS, f, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(whole, _DIGESTS_FILE)
    except (OSError, pickle.PicklingError):
        with contextlib.suppress(OSError):
            os.remove(whole)


def _drop_pending(fut):
    with _SAVER_LOCK:
        with contextlib.suppress(ValueError):
            _PENDING.remove(fut)


def _close_saver():
    with _SAVER_LOCK:
        _SAVER_CLOSED[0] = True
        pool = _SAVER[0]
        _SAVER[0] = None
        pending = list(_PENDING)
        _PENDING.clear()
    for fut in pending:
        with contextlib.suppress(Exception):
            fut.result()
    if pool is not None:
        pool.shutdown(wait=True)


def _submit_persist(*args):
    with _SAVER_LOCK:
        if _SAVER_CLOSED[0]:
            return None
        _PENDING[:] = [f for f in _PENDING if not f.done()]
        if _SAVER[0] is None:
            _SAVER[0] = ThreadPoolExecutor(max_workers=1, thread_name_prefix='kept-save')
            atexit.register(_close_saver)
        fut = _SAVER[0].submit(_persist, *args)
        _PENDING.append(fut)
    fut.add_done_callback(_drop_pending)
    return fut


def flush(timeout=None):
    """Wait for any background `store(..., async_disk=True)` disk writes to complete."""
    with _SAVER_LOCK:
        pending = list(_PENDING)
    for fut in pending:
        with contextlib.suppress(Exception):
            fut.result(timeout=timeout)


@functools.cache
def stamp():
    """Every source a trace reads - its path, size and time written -, its build (`COAXIAL_ROBOT`) and the host it is
    held on: its Python, numpy, MuJoCo and the instruction sets its libraries are built for (`build._host`), one
    digest; once a process."""
    from importlib import metadata
    from machine.body import mechatronics
    with _STAMP_LOCK:
        _load_digests()
        now_ns, dirty = time.time_ns(), [False]
        out = hashlib.sha1()
        for root in SOURCES:
            _stamped(root, out, now_ns, dirty)
        if dirty[0]:
            _save_digests()
    mj = sys.modules.get('mujoco')
    mj_ver = getattr(mj, '__version__', None) or metadata.version('mujoco')
    out.update(('%s %s %s %s %s' % (sys.version, np.__version__, mj_ver, build._host(),
                                    mechatronics.ROBOT)).encode())
    return out.hexdigest()


def _stamped(at, out, now_ns, dirty):
    """Folder `at`'s sources stamped into `out` by their directory entries' own sizes and times - a stat of each
    path its own was 131 ms of the robot's laying."""
    try:
        with os.scandir(at) as listed:
            found = sorted(listed, key=lambda e: e.name)
    except OSError:
        return
    is_cores = os.path.basename(at) == 'cores' and os.path.basename(os.path.dirname(at)) == 'tools'
    for e in found:
        if e.is_dir(follow_symlinks=False):
            if e.name != '__pycache__':
                _stamped(e.path, out, now_ns, dirty)
        elif e.name.endswith(('.py', '.lisp', '.c', '.h', '.toml')):
            # UX raster/CRT kernels never feed control-law C codegen, so edits there do not restamp laws.
            if is_cores and (e.name == 'raster.c' or e.name == 'raster.py' or e.name.startswith('raster_')):
                continue
            st = e.stat(follow_symlinks=False)
            stat_key = (st.st_size, st.st_mtime_ns)
            cached = _DIGESTS.get(e.path)
            if cached is None or cached[0] != stat_key or now_ns - st.st_mtime_ns <= RACY_NS:
                with open(e.path, 'rb') as f:
                    sha = hashlib.sha1(f.read()).hexdigest()
                if cached is None or cached != (stat_key, sha):
                    dirty[0] = True
                cached = _DIGESTS[e.path] = (stat_key, sha)
            out.update(('%s %d %s\n' % (e.path[len(REPO):], st.st_size, cached[1])).encode())


def _file(part):
    """The kept file of `part`'s kind and build, None for a nested function's or a lambda's."""
    from machine.body import mechatronics
    fn = part.fn
    if '<' in getattr(fn, '__qualname__', '<'):
        return None
    kind = '%s.%s|%s|%s|%s|%s' % (fn.__module__, fn.__qualname__, part.name, tuple(part.inputs), part.body is not None,
                                  mechatronics.ROBOT)
    return os.path.join(KEPT, hashlib.sha1(kind.encode()).hexdigest()[:20] + '.pkl')


def _compiled(machine=None):
    """The file that tells the stamp `machine`'s parts were last compiled whole under (`tools.sim.warmed`): a craft by
    its kind, the robot (None) by its active build."""
    from machine.body import mechatronics
    return os.path.join(KEPT, '%s.compiled' % (machine or mechatronics.ROBOT))


def current(machine=None):
    """Whether `machine`'s parts (the robot's, None) were compiled whole under this stamp: its page's first pass on
    their C."""
    try:
        with open(_compiled(machine), encoding='ascii') as f:
            return f.read().strip() == stamp()
    except (OSError, ValueError):
        return False


def marked(machine=None):
    """This stamp written as the one `machine`'s parts (the robot's, None) were compiled whole under - written whole,
    then put in place."""
    flush()
    path = _compiled(machine)
    whole = '%s.%d.%d' % (path, os.getpid(), threading.get_ident())
    os.makedirs(KEPT, exist_ok=True)
    try:
        with open(whole, 'w', encoding='ascii') as f:
            f.write(stamp())
        os.replace(whole, path)
    except BaseException:
        with contextlib.suppress(OSError):
            os.remove(whole)
        raise


def _kept(path):
    """The programs kept in `path` under this stamp, [] where none or another's."""
    try:
        with open(path, 'rb') as f:
            got = pickle.load(f)
    except TORN:
        return []
    if not isinstance(got, dict) or got.get('stamp') != stamp():
        return []
    try:
        return [_unpack_entry(entry) for entry in got['programs']]
    except TORN:
        return []


def _shape_file(at):
    """The kept shape-index file of a `bodied.Shaped` tuple `at`, None for nested functions."""
    from machine.body import mechatronics
    fn, name, inputs, body = at[0], at[1], at[2], at[3]
    if '<' in getattr(fn, '__qualname__', '<'):
        return None
    kind = '%s.%s|%s|%s|%s|%s|shapes' % (fn.__module__, fn.__qualname__, name, tuple(inputs), body is not None,
                                         mechatronics.ROBOT)
    return os.path.join(KEPT, hashlib.sha1(kind.encode()).hexdigest()[:20] + '.pkl')


def shapes(at):
    """Previously kept input shape keys for `bodied.Shaped` tuple `at` under this stamp."""
    path = _shape_file(at)
    if path is None:
        return ()
    try:
        with open(path, 'rb') as f:
            got = pickle.load(f)
    except TORN:
        return ()
    return tuple(got['keys']) if isinstance(got, dict) and got.get('stamp') == stamp() else ()


def keep_shape(at, key):
    """Record input shape `key` for `bodied.Shaped` tuple `at` under this stamp."""
    path = _shape_file(at)
    if path is None:
        return
    known = list(shapes(at))
    if key in known:
        return
    known.append(key)
    whole = '%s.%d.%d' % (path, os.getpid(), threading.get_ident())
    try:
        os.makedirs(KEPT, exist_ok=True)
        with open(whole, 'wb') as f:
            pickle.dump({'stamp': stamp(), 'keys': known}, f, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(whole, path)
    except (OSError, pickle.PicklingError):
        with contextlib.suppress(OSError):
            os.remove(whole)


def ready(part):
    """Whether `part` holds at least one kept program whose shared library is already loaded."""
    warm(part)
    with _HELD_LOCK:
        held_here = list(_HELD.get(_key(part), ()))
    return bool(held_here) and all(len(entry) != 4 or entry[3]['done'].is_set() for entry in held_here)


def settle(wait_s=2.0):
    """Wait for already-built kept libraries to finish loading into memory before tick 0."""
    from tools.cores import held
    return held.settled_cached(wait_s)


def warm(part):
    """`part`'s kind's kept programs, not yet read here, read and their libraries loading in the builds' thread
    behind the robot's laying: by its first pass they are in memory."""
    from tools.cores import held
    key, path = _key(part), _file(part)
    if path is None:
        return
    with _HELD_LOCK:
        if key in _READ or _HELD.get(key):
            return
        _READ.add(key)
    loaded = [(prog, info, specs, held.building(source, part.name, matmul, info['solves']))
              for prog, info, specs, source, matmul in _kept(path)]
    if loaded:
        with _HELD_LOCK:
            _HELD.setdefault(key, []).extend(loaded)


def _persist(path, name, prog, info, specs, source, matmuls):
    """Write a held program to `path` under the current stamp if its source is not already stored."""
    from tools.cores import emit
    src = emit.c(prog, name)[0] if source is None else source
    programs = _kept(path)
    if any(p[3] == src for p in programs):
        return
    programs.append((prog, info, specs, src, matmuls))
    packed = [_pack_entry(entry) for entry in programs]
    whole = '%s.%d.%d' % (path, os.getpid(), threading.get_ident())
    try:
        os.makedirs(KEPT, exist_ok=True)
        with open(whole, 'wb') as f:
            pickle.dump({'stamp': stamp(), 'programs': packed}, f, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(whole, path)
    except (OSError, TypeError, AttributeError, pickle.PicklingError):
        # a constant pickle cannot carry: held in this process alone
        with contextlib.suppress(OSError):
            os.remove(whole)


def _rebound_specs(specs, args):
    """Rebind value-equal `guard` and `pin` spec entries to `args`'s own objects; None if any differ."""
    out = None
    for idx, spec in enumerate(specs):
        if spec[0] not in ('guard', 'pin'):
            continue
        kind, k, path, val = spec
        try:
            got = args[k]
            for step in path:
                got = got[step]
        except (KeyError, IndexError, TypeError):
            return None
        if got is val:
            continue
        if not same(got, val):
            return None
        if out is None:
            out = list(specs)
        out[idx] = (kind, k, path, got)
    return specs if out is None else out


def _same_entry(prog_a, specs_a, prog_b, specs_b):
    """Whether two held entries carry identical body constants and pin/guard specs."""
    if prog_a.consts.keys() != prog_b.consts.keys() or len(specs_a) != len(specs_b):
        return False
    if not all(same(prog_a.consts[k], prog_b.consts[k]) for k in prog_a.consts):
        return False
    for a, b in zip(specs_a, specs_b):
        if a[0] != b[0] or a[1:3] != b[1:3]:
            return False
        if a[0] in ('guard', 'pin') and not same(a[3], b[3]):
            return False
        if a[0] not in ('guard', 'pin', 'array') and a[3:] != b[3:]:
            return False
    return True


def store(part, prog, info, specs, lib, cfn, async_disk=False, source=None):
    """Part `part`'s program and its build held: here, and on disk under this stamp - written whole, then put in
    place, as another process may write it too; a source kept already, not again. With `async_disk`, disk
    persistence and stamping run on a background thread so a paced loop never stalls."""
    from tools.cores import held
    entry = (prog, info, specs, lib, cfn)
    with _HELD_LOCK:
        bucket = _HELD.setdefault(_key(part), [])
        for k, existing in enumerate(bucket):
            if len(existing) == 5 and _same_entry(existing[0], existing[2], prog, specs):
                bucket[k] = entry
                break
        else:
            bucket.append(entry)
    path = _file(part)
    if path is None:
        return
    matmuls = held.matmuls(prog)
    if async_disk:
        _submit_persist(path, part.name, prog, info, specs, source, matmuls)
        return
    flush()
    _persist(path, part.name, prog, info, specs, source, matmuls)


def taken(part, args, bound, waited=True):
    """(program, info, specs, a `bound` - `bodied.Bound` - of its build on `args`) of a program held for `part`'s
    kind that `args` fit - its body's constants and equal-value guards rebound to `args`'s own objects, a kept one's
    library waited for where it still loads, or LOADING where not `waited` -; None where none fits."""
    warm(part)
    key = _key(part)
    with _HELD_LOCK:
        held_here = list(_HELD.get(key, ()))
    if not waited and any(len(entry) == 4 and not entry[3]['done'].is_set() for entry in held_here):
        return LOADING
    for k, entry in enumerate(held_here):
        if len(entry) == 4:
            prog, info, specs, job = entry
            job['done'].wait()
            if 'why' in job:
                continue
            entry = (prog, info, specs) + tuple(job['lib'])
            with _HELD_LOCK:
                bucket = _HELD.get(key)
                if bucket is not None and k < len(bucket) and len(bucket[k]) == 4 and bucket[k][3] is job:
                    bucket[k] = entry
        prog, info, specs, lib, cfn = entry
        if part.body is not None:
            b = args[part.body]
            if not all(same(getattr(b, name, None), v) for name, v in prog.consts.items()):
                continue
            prog = copy.copy(prog)
            prog.consts = {name: getattr(b, name) for name in prog.consts}
        rebound = _rebound_specs(specs, args)
        if rebound is None:
            continue
        c = bound(lib, cfn, prog, info, rebound, part.body, part.sources)
        if part.body is not None:
            try:
                c.bind(args[part.body])
            except TypeError:
                # a body of other shapes (`trace.Untraced`: a 46-dof body's mass matrix, the program a 47's): not it
                continue
        if c.fits(args) is not None:
            return prog, info, rebound, c
    return None


def same(a, b):
    """Whether two constants of a trace are the same: one object, arrays or NumPy scalars of one type, shape and bits,
    numbers or words of one type and value, sequences of one type whose items are."""
    if a is b:
        return True
    if isinstance(a, np.ndarray) and isinstance(b, np.ndarray):
        return a.dtype == b.dtype and a.shape == b.shape and a.tobytes() == b.tobytes()
    if isinstance(a, np.generic) and isinstance(b, np.generic):
        return a.dtype == b.dtype and a.tobytes() == b.tobytes()
    if type(a) is not type(b):
        return False
    if isinstance(a, (list, tuple)):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    if isinstance(a, float):
        return struct.pack('=d', a) == struct.pack('=d', b)
    return isinstance(a, (int, str, bool)) and a == b
