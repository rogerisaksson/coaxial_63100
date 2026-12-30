"""The robot's compiled parts held once, taken by a part laid anew in this process or a later one.

    kept.warm(part)                                 # a part laid (`bodied.Compiled`): its kind's libraries kept loading
    kept.store(part, prog, info, specs, lib, cfn)   # a part held: its program and its build, here and on disk
    got = kept.taken(part, args, Bound)             # (program, info, specs, its Bound on `args`), None where none fits
    kept.current(); kept.marked()                   # whether the robot's parts were compiled whole under this stamp
    kept.told({'DIP_M': 0.0})                       # a run's own numbers in the law's modules: its parts apart from the sources'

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
import shutil
import struct
import sys
import threading
import types

import numpy as np

from tools import REPO
from tools.cores import build

#: Where held programs are kept between processes: a file a kind, beside the libraries they are built in.
KEPT = os.path.join(build.OUT, 'kept')
#: The folder of KEPT this run's parts are in: KEPT itself, or its own numbers' (`told`), so many of those kept at the most.
_OWN, OWN_KEPT = [''], 8
#: Persistent `(size, mtime_ns) -> sha1` cache for `stamp()`: a file's kept once its stat vouched (`stamped.settled`).
_DIGESTS_FILE = os.path.join(KEPT, 'digests.pkl')
#: The first of the frames' kernels and their binding, as all `raster_`'s after them: no law is generated of these.
RASTER_C, RASTER_PY = 'raster.c', 'raster.py'
_DIGESTS_LOADED = [False]
#: The folders whose sources a trace reads - the robot's machine, these cores, the texts its constants are of.
SOURCES = tuple(os.path.join(REPO, 'host', *part) for part in (('machine',), ('tools', 'cores'), ('lisp',)))
#: What a kept file may fail with as it is read - torn, of another numpy's or another code's - read as none.
TORN = (OSError, EOFError, pickle.UnpicklingError, AttributeError, ImportError, TypeError, ValueError, KeyError,
        IndexError)
#: The parts held in this process, by function, name, inputs and body: [(program, info, specs, library, function)],
#: a kept one's library still loading [(program, info, specs, its build's job)].
HELD: dict = {}
#: The kinds whose kept file was read in this process.
_READ: set = set()
#: In-process content digests keyed by path -> (size, mtime_ns, sha1_hex) so timestamp-only touches do not restamp.
_DIGESTS: dict = {}
HELD_LOCK = threading.RLock()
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


class Pickler(pickle.Pickler):
    """Pickle programs whose traced constants reference live `types.ModuleType` objects (e.g. `Sky._np`)."""

    def persistent_id(self, obj):
        return (_MOD_TAG, obj.__name__) if isinstance(obj, types.ModuleType) else None


class Unpickler(pickle.Unpickler):
    """Restore pickled `(_MOD_TAG, name)` persistent IDs back to live `types.ModuleType` objects."""

    def persistent_load(self, pid):
        if isinstance(pid, tuple) and len(pid) == 2 and pid[0] == _MOD_TAG and isinstance(pid[1], str):
            return importlib.import_module(pid[1])
        raise pickle.UnpicklingError('unknown persistent id %r' % (pid,))


def part_key(part):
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
        fut = _SAVER[0].submit(persist, *args)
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
    held on: its Python, numpy, MuJoCo and the instruction sets its libraries are built for (`build.host`), one
    digest; once a process."""
    from importlib import metadata
    from machine.body import mechatronics
    with _STAMP_LOCK:
        _load_digests()
        dirty, out = [False], hashlib.sha1()
        for root in SOURCES:
            _stamped(root, out, dirty)
        if dirty[0]:
            _save_digests()
    mj = sys.modules.get('mujoco')
    mj_ver = getattr(mj, '__version__', None) or metadata.version('mujoco')
    out.update(('%s %s %s %s %s' % (sys.version, np.__version__, mj_ver, build.host(),
                                    mechatronics.ROBOT)).encode())
    return out.hexdigest()


def _digested(e, dirty):
    """The file of the directory entry `e`'s size and digest, read anew where its size or its time moved, kept - and
    `dirty` marked - where its stat vouched for what it read (`stamped.settled`)."""
    from machine.body import stamped
    st = e.stat(follow_symlinks=False)
    cached = _DIGESTS.get(e.path)
    if cached is not None and cached[:2] == (st.st_size, st.st_mtime_ns):
        return cached[0], cached[2]
    (st,), vouched = stamped.settled((e.path,), KEPT)
    with open(e.path, 'rb') as f:
        sha = hashlib.sha1(f.read()).hexdigest()
    if vouched:
        _DIGESTS[e.path], dirty[0] = (st.st_size, st.st_mtime_ns, sha), True
    return st.st_size, sha


def _stamped(at, out, dirty):
    """Folder `at`'s sources stamped into `out` by their directory entries' own sizes and times - a stat of each
    path its own was 131 ms of the robot's laying."""
    try:
        with os.scandir(at) as listed:
            found = sorted(listed, key=lambda e: e.name)
    except OSError:
        return
    is_cores = os.path.basename(at) == 'cores' and os.path.basename(os.path.dirname(at)) == 'tools'
    for e in found:
        folder = e.is_dir(follow_symlinks=False)
        # UX raster/CRT kernels never feed control-law C codegen, so edits there do not restamp laws.
        drawn = is_cores and (e.name == RASTER_C or e.name == RASTER_PY or e.name.startswith('raster_'))
        if folder and e.name != '__pycache__':
            _stamped(e.path, out, dirty)
        elif not folder and not drawn and e.name.endswith(('.py', '.lisp', '.c', '.h', '.toml')):
            out.update(('%s %d %s\n' % ((e.path[len(REPO):],) + _digested(e, dirty))).encode())


def told(numbers):
    """This run's own `numbers` ({name: value}, {} none) in the law's modules, said before its law is traced: its parts are kept
    in a folder theirs, and taken from there alone. The stamp is the sources', and a number set as a run began was no part of
    it: eight specs of a sweep all walked on the one law kept, alike to the last digit, and a law traced under such a number
    was taken for the sources' own."""
    _OWN[0] = os.path.join('own', hashlib.sha1(repr(sorted(numbers.items())).encode()).hexdigest()[:12]) if numbers else ''
    if numbers:
        os.makedirs(os.path.join(KEPT, _OWN[0]), exist_ok=True)
        with os.scandir(os.path.join(KEPT, 'own')) as listed:
            old = sorted((e for e in listed if e.is_dir()), key=lambda e: e.stat().st_mtime, reverse=True)[OWN_KEPT:]
        for e in old:
            shutil.rmtree(e.path, ignore_errors=True)


def folder():
    """The folder this run's parts are kept in and taken from."""
    return os.path.join(KEPT, _OWN[0])


def _file(part):
    """The kept file of `part`'s kind and build, None for a nested function's or a lambda's."""
    from machine.body import mechatronics
    fn = part.fn
    if '<' in getattr(fn, '__qualname__', '<'):
        return None
    kind = '%s.%s|%s|%s|%s|%s' % (fn.__module__, fn.__qualname__, part.name, tuple(part.inputs), part.body is not None,
                                  mechatronics.ROBOT)
    return os.path.join(folder(), hashlib.sha1(kind.encode()).hexdigest()[:20] + '.pkl')


def _compiled(machine=None):
    """The file that tells the stamp `machine`'s parts were last compiled whole under (`tools.sim.warmed`): a craft by
    its kind, the robot (None) by its active build."""
    from machine.body import mechatronics
    return os.path.join(folder(), '%s.compiled' % (machine or mechatronics.ROBOT))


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
    os.makedirs(os.path.dirname(path), exist_ok=True)
    try:
        with open(whole, 'w', encoding='ascii') as f:
            f.write(stamp())
        os.replace(whole, path)
    except BaseException:
        with contextlib.suppress(OSError):
            os.remove(whole)
        raise


def kept(path):
    """The programs kept in `path` under this stamp, [] where none or another's."""
    try:
        with open(path, 'rb') as f:
            got = Unpickler(f).load()
    except TORN:
        return []
    return list(got['programs']) if isinstance(got, dict) and got.get('stamp') == stamp() else []


def shape_file(at):
    """The kept shape-index file of a `bodied.Shaped` tuple `at`, None for nested functions."""
    from machine.body import mechatronics
    fn, name, inputs, body = at[0], at[1], at[2], at[3]
    if '<' in getattr(fn, '__qualname__', '<'):
        return None
    kind = '%s.%s|%s|%s|%s|%s|shapes' % (fn.__module__, fn.__qualname__, name, tuple(inputs), body is not None,
                                         mechatronics.ROBOT)
    return os.path.join(folder(), hashlib.sha1(kind.encode()).hexdigest()[:20] + '.pkl')


def shapes(at):
    """Previously kept input shape keys for `bodied.Shaped` tuple `at` under this stamp."""
    path = shape_file(at)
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
    path = shape_file(at)
    if path is None:
        return
    known = list(shapes(at))
    if key in known:
        return
    known.append(key)
    whole = '%s.%d.%d' % (path, os.getpid(), threading.get_ident())
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(whole, 'wb') as f:
            pickle.dump({'stamp': stamp(), 'keys': known}, f, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(whole, path)
    except (OSError, pickle.PicklingError):
        with contextlib.suppress(OSError):
            os.remove(whole)


def ready(part):
    """Whether `part` holds at least one kept program whose shared library is already loaded."""
    warm(part)
    with HELD_LOCK:
        held_here = list(HELD.get(part_key(part), ()))
    return bool(held_here) and all(len(entry) != 4 or entry[3]['done'].is_set() for entry in held_here)


def settle(wait_s=2.0):
    """Wait for already-built kept libraries to finish loading into memory before tick 0."""
    from tools.cores import held
    return held.settled_cached(wait_s)


def warm(part):
    """`part`'s kind's kept programs, not yet read here, read and their libraries loading in the builds' thread
    behind the robot's laying: by its first pass they are in memory."""
    from tools.cores import held
    key, path = part_key(part), _file(part)
    if path is None:
        return
    with HELD_LOCK:
        if key in _READ or HELD.get(key):
            return
        _READ.add(key)
    loaded = [(prog, info, specs, held.building(source, part.name, matmul, info['solves']))
              for prog, info, specs, source, matmul in kept(path)]
    if loaded:
        with HELD_LOCK:
            HELD.setdefault(key, []).extend(loaded)


def persist(path, name, prog, info, specs, source, matmuls):
    """Write a held program to `path` under the current stamp if its source is not already stored."""
    from tools.cores import emit
    src = emit.c(prog, name)[0] if source is None else source
    programs = kept(path)
    if any(p[3] == src for p in programs):
        return
    programs.append((prog, info, specs, src, matmuls))
    whole = '%s.%d.%d' % (path, os.getpid(), threading.get_ident())
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(whole, 'wb') as f:
            Pickler(f, protocol=pickle.HIGHEST_PROTOCOL).dump({'stamp': stamp(), 'programs': programs})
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


def store(part, prog, info, specs, lib, cfn, async_disk=False, *, source=None):
    """Part `part`'s program and its build held: here, and on disk under this stamp - written whole, then put in
    place, as another process may write it too; a source kept already, not again. With `async_disk`, disk
    persistence and stamping run on a background thread so a paced loop never stalls."""
    from tools.cores import held
    entry = (prog, info, specs, lib, cfn)
    with HELD_LOCK:
        bucket = HELD.setdefault(part_key(part), [])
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
    persist(path, part.name, prog, info, specs, source, matmuls)


def _loaded(key, k, entry):
    """The held `entry`, `k`th of `key`'s: a kept one's library waited for and laid in its place; None where it failed."""
    if len(entry) != 4:
        return entry
    job = entry[3]
    job['done'].wait()
    if 'why' in job:
        return None
    entry = entry[:3] + tuple(job['lib'])
    with HELD_LOCK:
        bucket = HELD.get(key)
        if bucket is not None and k < len(bucket) and len(bucket[k]) == 4 and bucket[k][3] is job:
            bucket[k] = entry
    return entry


def _rebodied(prog, body):
    """`prog` on another laying's `body`, its constants the body's own objects; None where one of them is another."""
    if not all(same(getattr(body, name, None), v) for name, v in prog.consts.items()):
        return None
    prog = copy.copy(prog)
    prog.consts = {name: getattr(body, name) for name in prog.consts}
    return prog


def taken(part, args, bound, waited=True):
    """(program, info, specs, a `bound` - `bodied.Bound` - of its build on `args`) of a program held for `part`'s
    kind that `args` fit - its body's constants and equal-value guards rebound to `args`'s own objects, a kept one's
    library waited for where it still loads, or LOADING where not `waited` -; None where none fits."""
    warm(part)
    key = part_key(part)
    with HELD_LOCK:
        held_here = list(HELD.get(key, ()))
    if not waited and any(len(entry) == 4 and not entry[3]['done'].is_set() for entry in held_here):
        return LOADING
    for k, entry in enumerate(held_here):
        entry = _loaded(key, k, entry)
        if entry is None:
            continue
        prog, info, specs, lib, cfn = entry
        prog = prog if part.body is None else _rebodied(prog, args[part.body])
        if prog is None:
            continue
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


def _same_items(a, b):
    """Whether two sequences, or two dicts, of one type hold the same constants (`same`)."""
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(same(a[k], b[k]) for k in a)
    return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))


def same(a, b):
    """Whether two constants of a trace are the same: one object, arrays or NumPy scalars of one type, shape and bits,
    numbers or words of one type and value, sequences of one type whose items are."""
    if a is b:
        return True
    for kind in (np.ndarray, np.generic):
        if isinstance(a, kind) and isinstance(b, kind):
            return a.dtype == b.dtype and a.shape == b.shape and a.tobytes() == b.tobytes()
    if type(a) is not type(b):
        return False
    if isinstance(a, (list, tuple, dict)):
        return _same_items(a, b)
    if hasattr(a, '__dict__') and not isinstance(a, types.ModuleType) and type(a).__module__ != 'builtins':
        return same(vars(a), vars(b))
    if isinstance(a, float):
        return struct.pack('=d', a) == struct.pack('=d', b)
    return isinstance(a, (int, str, bool)) and a == b
