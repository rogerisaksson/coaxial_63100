"""The robot's numpy compiled to C and held bit for bit against numpy's own run of it.

Traced on the robot's arrays (`trace`), written in C (`emit`), built once a source - a long program's sources side
by side -; held on the arrays it was traced on, then on fresh ones.

    fn_c = held.compiled(fn, args, inputs, 'name')        # fn_c(*arrays at `inputs`) its C
    fn_c = held.batched(fn, args, inputs, 'regressor')    # the same over any number of states
    fn_c = held.batched(fn, args, inputs, 'regressor', made_of=(module, lay))   # found again untraced
    fn_c = bodied.on_body(wbc.sense, 'sense')             # fn(b, *arrays) on the robot's body (`bodied`)
"""
import atexit
from concurrent.futures import ThreadPoolExecutor
import ctypes
import functools
import hashlib
import json
import os
import threading
import time
from typing import Any

import numpy as np

from machine.carried import carrying
from tools import REPO
from tools.cores import build, emit, framed, kept_libs, layout, orders, trace, trace_mj, trace_np, trace_reduce, under_way
from tools.cores.wbc_sources import FLAGS, INCLUDES

#: A program's source by its name and its digest; a long program's part k beside it (`framed.PART`).
SOURCE, PART_SOURCE = '%s_%s.c', '%s_%s_%d.c'
#: Beside it: a batched build's note (name, key), whether its program has a product of numpy's among what it keeps.
NOTE = '%s_%s.laid.json'
#: Generated C as the robot's chain's library is built, at -O3: a loop nest a statement, numpy's arithmetic
#: the same at every level (ISO C contracts nothing), the regressor 8.0 -> 5.95 ms at 400 states.
GENERATED = FLAGS + ('-O3',)
#: The states a batched build is traced and held on, at most: numpy's orders read and its bits held
#: at as many, one state's program the same at any number (a first build 1.42 GB at 400).
STATES = 64
#: numpy's matmul in C (`wbc_matmul`) and the robot's own kernels it hands an own wbc_blas_t to (`wbc_fx_matmul`),
#: built beside a program that has a product or a solve of either.
BLAS_C = (os.path.join(REPO, 'wbc', 'src', 'wbc_blas.c'), os.path.join(REPO, 'wbc', 'src', 'wbc_fixed.c'))
#: The robot's libm's reduction past 2^22 (wbc_libm.c's lm_reduce_far, its arrays' runs left out), built beside a
#: program that calls its sin, cos or tan (FAR); the rest of the libm a program inlines from its header.
LIBM_C, FAR, FAR_ONLY = os.path.join(REPO, 'wbc', 'src', 'wbc_libm.c'), ('wbc_sin(', 'wbc_cos(', 'wbc_tan('), '-DWBC_LIBM_FAR_ONLY'
#: The builds of this process by their source's digest, WIDTH threads building them in turn.
BUILDING: dict[Any, dict[str, Any]] = {}
_LOCK = threading.Lock()
_QUEUE: list = []
#: The threads building now; at most WIDTH: one beside the robot's loop, a warm's as many as it is given (`widened`).
_RUNNING, WIDTH = [0], [1]
_LOADERS: list = [None]


def _close_loaders():
    with _LOCK:
        pool = _LOADERS[0]
        _LOADERS[0] = None
    if pool is not None:
        pool.shutdown(wait=False, cancel_futures=True)


def _loaders():
    with _LOCK:
        if _LOADERS[0] is None:
            _LOADERS[0] = ThreadPoolExecutor(max_workers=4, thread_name_prefix='held-load')
            atexit.register(_close_loaders)
        return _LOADERS[0]


def _key(source):
    """A program's digest, hex: its source's, or a long program's sources' each in turn (`emit.c`)."""
    if isinstance(source, str):
        return hashlib.sha1(source.encode()).hexdigest()
    h = hashlib.sha1()
    for text in source:
        h.update(text.encode() + b'\0')
    return h.hexdigest()


def _made_of(source, name, matmul):
    """(the program's texts, their files in gen/, every source of its library - numpy's matmul where it has one, the
    libm's far reduction where it calls its sin, cos or tan -, the library's name, its flags): a long program's
    driver first, its parts after (`PART_SOURCE`)."""
    texts, key = ((source,) if isinstance(source, str) else tuple(source)), _key(source)[:12]
    folder = os.path.join(build.OUT, 'gen')
    paths = [os.path.join(folder, SOURCE % (name, key))] + [
        os.path.join(folder, PART_SOURCE % (name, key, k)) for k in range(len(texts) - 1)]
    far = any(call in text for text in texts for call in FAR)
    return (texts, paths, paths + (list(BLAS_C) if matmul else []) + ([LIBM_C] if far else []), '%s_%s' % (name, key),
            GENERATED + ((FAR_ONLY,) if far else ()))


def _reads(path, text):
    """Whether the file at `path` stands and holds `text`: one a machine's dead stop left full of zeros does not (`kept_libs.lay`)."""
    try:
        with open(path, 'rb') as f:
            return f.read() == text.encode()
    except OSError:
        return False


def cached_path(source, name, matmul):
    """Existing built library path for `(source, name, matmul)` if already on disk, else `None`: keyed as `built`'s
    builds key it (`build.library_path`), a flag's path as the file system tells paths apart. None where a source does not read
    as its text: the library of one full of zeros holds no function, and failed to load at every start."""
    texts, paths, sources, lib_name, extra = _made_of(source, name, matmul)
    if not all(_reads(path, text) for text, path in zip(texts, paths)):
        return None
    try:
        lib = build.library_path(sources, INCLUDES, lib_name, extra)
    except OSError:     # a source not yet written
        return None
    return lib if kept_libs.laid(lib) else None


class Parted(AssertionError):

    """The robot's C and its numpy apart: what was compiled is not its own."""


def digest(*parts):
    """A key of what a build is made of: strings, bytes, arrays, modules' sources, nested."""
    h = hashlib.sha1()

    def feed(x):
        if isinstance(x, (list, tuple)):
            for y in x:
                feed(y)
        elif isinstance(x, dict):
            for k in sorted(x):
                feed(k)
                feed(x[k])
        elif isinstance(x, np.ndarray):
            h.update(str((x.dtype, x.shape)).encode())
            h.update(np.ascontiguousarray(x).tobytes())
        elif hasattr(x, '__file__'):
            with open(x.__file__, 'rb') as f:
                h.update(f.read())
        else:
            h.update(repr(x).encode())
    feed(parts)
    for module in (trace, trace_np, trace_mj, trace_reduce, emit, framed, layout, orders):
        feed(module)
    with open(__file__, 'rb') as f:
        h.update(f.read())
    features = getattr(getattr(getattr(np, '_core', None), '_multiarray_umath', None), '__cpu_features__', {})
    feed((np.__version__, sorted(k for k, on in features.items() if on), GENERATED))
    return h.hexdigest()[:16]


def _laid(tmp, path):
    """`tmp` put at `path`, a name its bytes give: where another process laid the same first and a compiler reads it,
    Windows refuses the move and what is there is kept - raised, it left a law's part in numpy and its suite red."""
    try:
        kept_libs.lay(tmp, path)
    except PermissionError:
        if not os.path.exists(path):
            raise
        let_go(tmp)


def built(source, name, matmul):
    """The library of `source` built once, its path: the C kept beside the builds, numpy's matmul
    built with it where it has one and the libm's far reduction where it calls its sin, cos or tan, named by its source - a
    process builds any number at once. A long program's sources (`emit.c`) are compiled side by side (`build.build`)."""
    texts, paths, sources, lib_name, extra = _made_of(source, name, matmul)
    os.makedirs(os.path.dirname(paths[0]), exist_ok=True)
    for text, path in zip(texts, paths):
        if _reads(path, text):
            continue
        tmp = '%s.%d.%d' % (path, os.getpid(), threading.get_ident())
        try:
            with open(tmp, 'w', encoding='utf-8', newline='\n') as f:
                f.write(text)
            _laid(tmp, path)
        except BaseException:
            let_go(tmp)
            raise
    return build.cached(sources, INCLUDES, lib_name, extra)[0]


def loaded(path, name, batch=False, solves=False):
    """(the library at `path`, its `name` typed: [long n, ]in, out, w, ext, blas, model, data, call -
    an int where it `solves`, 1 where numpy raises LinAlgError)."""
    lib = ctypes.CDLL(path)
    fn = getattr(lib, name)
    fn.restype = ctypes.c_int if solves else None
    fn.argtypes = ([ctypes.c_long] if batch else []) + [ctypes.c_void_p] * 8
    return lib, fn


def building(source, name, matmul, solves=False):
    """The build of `source` under way or done, {'done': its Event, 'lib': (the library, its function)
    or 'why'}: cached libraries on disk load across `_LOADERS`, while new sources compile on `WIDTH` threads."""
    key = _key(source)
    with _LOCK:
        job = BUILDING.get(key)
        if job is not None:
            return job
        job = BUILDING[key] = {'done': threading.Event(), 'cached': False}
        ready = cached_path(source, name, matmul)
        if ready is None:
            _QUEUE.append((job, source, name, matmul, solves))
            _started()
        else:
            job['cached'] = True
    if ready is None:
        _told()
        return job

    def _load():
        try:
            job['lib'] = loaded(ready, name, solves=solves)
        except OSError:
            with _LOCK:
                job['cached'] = False
                _QUEUE.append((job, source, name, matmul, solves))
                _started()
            return
        except Exception as e:
            job['why'] = e
        job['done'].set()
        _told()                             # what ran in Python while this was loading runs in it no more

    try:
        _loaders().submit(_load)
    except Exception:  # no loader to be had (its thread refused, its pool shut): the builds' queue loads it
        with _LOCK:
            job['cached'] = False
            _QUEUE.append((job, source, name, matmul, solves))
            _started()
    return job


def settled_cached(wait_s=2.0):
    """Wait for already-built cached libraries queued so far without blocking on fresh GCC builds."""
    with _LOCK:
        jobs = [job for job in BUILDING.values() if job.get('cached') and not job['done'].is_set()]
    deadline = time.monotonic() + wait_s
    for job in jobs:
        if not job['done'].wait(max(0.0, deadline - time.monotonic())):
            return False
    return True


def settled(wait_s=None):
    """Every build queued in this process so far waited for, `wait_s` s each at most: whether all are done."""
    return all(job['done'].wait(wait_s) for job in list(BUILDING.values()))


def widened(width):
    """This process's builds `width` at once from now, those queued too: a warm's (`tools.sim.warmed`), each
    gcc's process on a core of the host's - one at a time, the 37 of a pull took the robot 16 minutes."""
    with _LOCK:
        WIDTH[0] = max(1, int(width))
        _started()


def _started():
    """A thread more for the queue while fewer than WIDTH build (under `_LOCK`). One the host will not start (its
    threads spent, the interpreter ending) builds nothing: with none building, each build queued is told done, that
    fault its `why` - left queued, its waiters waited on an Event never set."""
    while _RUNNING[0] < min(WIDTH[0], len(_QUEUE)):
        _RUNNING[0] += 1
        try:
            threading.Thread(target=_builds, name='held builds', daemon=True).start()
        except Exception as e:  # Thread.start's own: the thread never began
            _RUNNING[0] -= 1
            if not _RUNNING[0]:
                for job, *_rest in _QUEUE:
                    job['why'] = e
                    job['done'].set()
                _QUEUE.clear()
            return


#: What counts the parts this process has met that run in Python now (`bodied`), None before the first.
_PYTHON: list = [None]


def _told():
    """The terminal this process is of told how many builds it has queued and under way."""
    with _LOCK:
        many = sum(not job['cached'] and not job['done'].is_set() for job in BUILDING.values())
    under_way.tell(many, _PYTHON[0]() if _PYTHON[0] is not None else 0)


def in_python(counted):
    """How many of the parts this process has met run in Python now is another, `counted` says: its terminal told, now and as each build lands."""
    _PYTHON[0] = counted
    _told()


def unbuilt():
    """This process's builds asked and not yet done: each's {'done': ...} to wait on."""
    with _LOCK:
        return [job for job in BUILDING.values() if not job['done'].is_set()]


def _builds():
    """This process's builds, a thread's one after another while any are queued - the glue's extension first
    (`quick`), so a part held is called through it and no build of it waits in the robot's loop. A build's fault
    of any kind is its job's `why` and its job told done: a fault this thread did not take (a symbol missing,
    an AttributeError) ended it, left that build's waiters and every build after it waiting for good."""
    from tools.cores import quick
    fault = None
    try:
        quick.module()
    except Exception as e:  # the glue's build stopped by what is none of a compiler's: each queued told so, none left waiting
        fault = e
    while True:
        with _LOCK:
            if not _QUEUE:
                _RUNNING[0] -= 1
                return
            job, source, name, matmul, solves = _QUEUE.pop(0)
        try:
            if fault is not None:
                raise fault
            job['lib'] = loaded(built(source, name, matmul), name, solves=solves)
        except Exception as e:  # the build's numpy runs on; its why told
            job['why'] = e
        finally:
            job['done'].set()
            _told()


def matmuls(prog):
    """Whether `prog` has a product or a solve, numpy's or the robot's own: wbc_blas.c and wbc_fixed.c built beside it,
    numpy's table passed."""
    return any(st.kind in ('matmul', 'solve') for st in prog.statements)


def numpys(prog):
    """Whether `prog` has a product or a solve of numpy's own - one not marked 'fixed', numpy's `a @ b` or linalg
    traced -: the library it is laid with numpy's OpenBLAS (`laid`), its python's bits."""
    return any(st.kind in ('matmul', 'solve') and st.args[-1:] != ('fixed',) for st in prog.statements)


@functools.lru_cache(maxsize=None)
def blas():
    """The robot's own kernels laid once (`motion.own_blas`), the hand ports' products and solves'."""
    from tools.cores import motion
    return motion.own_blas()


def laid(numpy):
    """The wbc_blas_t a build runs on: numpy's own OpenBLAS where its program has a product of numpy's (`numpys`), as
    its python computes it; else the robot's own (`blas`) - numpy's library bound by none of the robot's parts."""
    if not numpy:
        return blas()
    from tools.cores import motion
    return motion.numpy_blas()


def compiled(fn, args, inputs, name, fresh=2, seed=1):
    """`fn(*args)` compiled for the arrays at `inputs` (`bodied.on_args`), built and held now on the
    traced arrays and `fresh` draws: a callable of those arrays returning fn's own result, its C's -
    Parted where any element differs."""
    from tools.cores import bodied
    inputs = list(inputs)
    fn_c = bodied.on_args(fn, name, inputs, fresh, seed)
    c = fn_c.wait(*args)

    def run(*arrays):
        full = list(args)
        for k, a in zip(inputs, arrays):
            full[k] = a
        return fn_c(*full)
    return carrying(run, lib=c.lib, prog=c.prog)


def _states(fn, args, inputs, name, seed):
    """(`args` of STATES states at the most, one state's program, each einsum's order): the program traced at one state,
    the orders at as many drawn at random - Parted where the two are not one program."""
    one, args = list(args), list(args)
    for k in inputs:
        one[k] = np.ascontiguousarray(args[k][:1], dtype=float)
        args[k] = np.ascontiguousarray(args[k][:STATES], dtype=float)
    prog, _ = trace.traced(fn, one, inputs)
    rng, drawn = np.random.default_rng(seed + 1), list(args)
    for k in inputs:
        drawn[k] = rng.normal(size=args[k].shape)
    many, _ = trace.traced(fn, drawn, inputs)
    kinds, all_kinds = ([(st.kind, st.args[0] if st.kind == 'einsum' else None) for st in p.statements] for p in (prog, many))
    if kinds != all_kinds:
        raise Parted('%s: one state\'s program is not each of many states\'' % name)
    return args, prog, [orders.ordered(st) for st in many.statements if st.kind == 'einsum']


def _noted(note, what):
    """`what` written to the file `note` whole, nothing left beside it where it is not."""
    tmp = '%s.%d.%d' % (note, os.getpid(), threading.get_ident())
    try:
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(what, f)
        _laid(tmp, note)
    except BaseException:
        let_go(tmp)
        raise


def let_go(*paths):
    """Each of the files `paths` gone, those there."""
    for path in paths:
        try:
            os.remove(path)
        except OSError:
            pass


def batched(fn, args, inputs, name, fresh=2, seed=1, made_of=None):
    """`fn(*args)` compiled as one state's program run over any number: the arrays at `inputs` each
    a state along their first axis, fn's outputs too; traced at one state for its program and at as
    many states drawn at random for numpy's orders - an order is numpy's algorithm, states alike
    leave it untold -, held against numpy's own run at the states given and on `fresh` draws.
    `made_of` what fn's arithmetic is made of beyond its arrays' shapes (its modules, its constants):
    a build kept under it is loaded again untraced. The run returns fn's outputs, a tuple."""
    inputs = list(inputs)
    rest = [tuple(np.shape(args[k])[1:]) for k in inputs]
    note = None if made_of is None else _note(name, made_of, rest)
    run = None if note is None else found(name, made_of, rest)
    if run is not None:
        return run
    args, prog, found_ = _states(fn, args, inputs, name, seed)
    source, info = emit.c(prog, name, found_, batch=True)
    made, matmul, numpy = built(source, name, matmuls(prog)), matmuls(prog), numpys(prog)
    outs = [tuple(r.shape[1:]) for r in prog.outs]
    run = _batched_run(made, name, rest, outs, info['doubles'], matmul, numpy)
    shapes = [np.shape(args[k]) for k in inputs]
    held(run, fn, args, inputs, shapes, fresh, seed, name=name, prog=prog, flat=True)
    run.source, run.info, run.prog = source, info, prog
    if note is not None:
        _noted(note, {'lib': made, 'ins': rest, 'outs': outs, 'doubles': info['doubles'], 'matmul': matmul,
                      'numpy': numpy})
    return run


def _note(name, made_of, rest):
    return os.path.join(build.OUT, 'gen', NOTE % (name, digest(made_of, [tuple(r) for r in rest])))


def kept(name, made_of, rest):
    """What was kept of a batched build under `made_of` for states of `rest`: its note, None where none
    is - a note whose 'lib' is None a build this host could not make."""
    note = _note(name, made_of, rest)
    if not os.path.exists(note):
        return None
    with open(note, encoding='utf-8') as f:
        info = json.load(f)
    return info if info.get('lib') is None or os.path.exists(info['lib']) else None


def refused(name, made_of, rest, why):
    """A build this host cannot make kept as such: not tried again for the same arithmetic."""
    note = _note(name, made_of, rest)
    os.makedirs(os.path.dirname(note), exist_ok=True)
    _noted(note, {'lib': None, 'why': str(why)})


def found(name, made_of, rest):
    """A batched build kept under `made_of` for states of `rest`, loaded untraced; None where none is."""
    kept_ = kept(name, made_of, rest)
    if kept_ is None or kept_['lib'] is None or not os.path.exists(kept_['lib']):
        return None
    return _batched_run(kept_['lib'], name, [tuple(r) for r in kept_['ins']], [tuple(r) for r in kept_['outs']],
                        kept_['doubles'], kept_['matmul'], kept_['numpy'])


_held_tls = threading.local()


def _batched_run(path, name, rest, outs, doubles, matmul, numpy):
    """A batched build's callable: its states' arrays in, fn's outputs over as many states out, a tuple
    of views of one block."""
    lib, cfn = loaded(path, name, batch=True)
    need = max(1, doubles)
    lapack = ctypes.addressof(laid(numpy)) if matmul else None
    spans, total = layout.blocks(outs)

    def run(*arrays):
        work = getattr(_held_tls, 'work', None)
        if work is None or len(work) < need:
            work = _held_tls.work = np.zeros(need)
        ins = [np.ascontiguousarray(a, dtype=float) for a in arrays]
        n = len(ins[0])
        if [a.shape for a in ins] != [(n,) + tuple(r) for r in rest]:
            raise ValueError('%s takes states of %s, given %s' % (name, rest, [a.shape for a in ins]))
        block, flat = np.concatenate([a.ravel() for a in ins]), np.empty(max(1, n * total))
        cfn(n, block.ctypes.data, flat.ctypes.data, work.ctypes.data, None, lapack, None, None, None)
        return tuple(flat[n * a:n * b].reshape((n,) + tuple(r)) for (a, b), r in zip(spans, outs))
    return carrying(run, lib=lib)


def held(run, fn, args, inputs, shapes, fresh, seed, *, name, prog, flat=False):
    """`run` held bit for bit against `fn` on the traced arrays and `fresh` draws of new ones: each of
    its result's arrays (`flat`: run's own a tuple of them) - Parted where any element differs."""
    rng = np.random.default_rng(seed)
    draws = [[args[k] for k in inputs]] + [[rng.normal(size=s) for s in shapes] for _ in range(fresh)]
    for d, arrays in enumerate(draws):
        full = list(args)
        for k, a in zip(inputs, arrays):
            full[k] = a
        want = trace.leaves_of(prog.shape, fn(*full))
        got = run(*arrays)
        alike(want, dict(enumerate(got)) if flat else trace.leaves_of(prog.shape, got), name,
              'its traced arrays' if d == 0 else 'fresh arrays %d' % d)


def alike(want, got, name, on):
    """Parted where an array of `got` is not its of `want` bit for bit."""
    for k in sorted(want):
        g, w_ = np.ascontiguousarray(got[k], dtype=float), np.ascontiguousarray(want[k], dtype=float)
        if g.shape != w_.shape:
            raise Parted('%s output %d on %s: %s, numpy\'s %s' % (name, k, on, g.shape, w_.shape))
        if not orders.same(g, w_):
            apart_ = g.view(np.int64) != w_.view(np.int64)
            raise Parted('%s output %d on %s: %d of %d elements apart, the first at %s' % (
                name, k, on, int(apart_.sum()), apart_.size, np.unravel_index(int(np.argmax(apart_)), apart_.shape)))
