"""The robot's numpy compiled on its memory: numpy's own until its C is built and held, then the C.

A function of the robot's arrays, and of its body with its MuJoCo traced (`trace_mj`): each array it is given an
extern, read and written in its own memory - a dict's float arrays too, an entry of it rebound written back into
the array there; a number it is given traced; what else it is given or reads of the body a constant of the trace,
the same objects or it stays numpy's.

    sense = bodied.on_body(wbc.sense, 'sense')               # the body first, the arrays at (1, 2)
    felt = bodied.on_args(grip.felt, 'felt', (0, 1, 2, 3))   # the rest of its arguments constants
    ringed = bodied.on_shapes(fn, 'ringed', (0, 1))          # a Compiled a shape at (0, 1)
    s = sense(b, qpos, qvel)                                 # wbc.sense(b, qpos, qvel), bit for bit

At its first call traced on copies - the body's a twin of it - and written in C; built in a thread, gcc's
process its work; at the first call after, held bit for bit on copies at that call's arguments and fresh draws,
its result and every argument after; then the C. Not held, it stays numpy's own, said once on stderr. A part laid
anew takes one held (`kept`).
"""
import sys
import threading
import time
import weakref
from typing import Any, NamedTuple

import numpy as np

from tools.cores import arguments, emit, held, kept, quick, trace, trace_mj
from tools.cores.bound import Bound

#: A trace or a hold no sooner than SPREAD_S after the last, any part's, s: nine traced in the law's first pass
#: held it 47.6 ms.
SPREAD_S = 0.005
_LAST = [0.0]
#: This process's parts while they live: what a warm counts (`met`); how many were made, each's place among them.
_MADE: Any = weakref.WeakSet()
_COUNT = [0]
#: Those of them that were called and ran numpy's own, on no C yet (`held.in_python`).
_PYTHONS: Any = weakref.WeakSet()
_PYTHONS_LOCK = threading.Lock()
#: Whether a part on numpy's own keeps what it was last called with (`hold_met`): a warm-up's.
KEEPS = [False]


def on_body(fn, name, inputs=(1, 2), fresh=2, seed=1, body=0):
    """`fn(..., b, ...)`, the body at `body`, the arrays at `inputs` (Compiled)."""
    return Compiled(fn, name, inputs, body, fresh, seed)


def on_args(fn, name, inputs, fresh=2, seed=1, sources=None):
    """`fn(...)` of the arrays, numbers and dicts of arrays at `inputs` (Compiled); `sources` {an
    argument: the Compiled whose last result it is, where it is}."""
    return Compiled(fn, name, inputs, None, fresh, seed, sources)


def _in_python():
    """How many of this process's parts run in Python now: not one that was called as its kept library loaded and has that since, for its next call is that's."""
    with _PYTHONS_LOCK:
        ran = list(_PYTHONS)
    return sum(not (part.stage is UNASKED and kept.ready(part)) for part in ran)


def _runs(part, in_python):
    """`part` runs `in_python` from now on, or on its C: the terminal told."""
    with _PYTHONS_LOCK:
        (_PYTHONS.add if in_python else _PYTHONS.discard)(part)
    held.in_python(_in_python)


def made():
    """How many parts this process has made: a `met` from here counts those made after."""
    return _COUNT[0]


def parts(since=0):
    """This process's parts made since the `since`-th (`made`), those that live yet."""
    return sorted((part for part in list(_MADE) if part.order >= since), key=lambda part: part.order)


def pythons(afresh=False):
    """This process's parts that ran numpy's own; told `afresh`, those called from now on alone."""
    ran = sorted(_PYTHONS, key=lambda part: part.order)
    if afresh:
        _PYTHONS.clear()
    return ran


def hold_met():
    """Every part that was called and is on no C yet, built and held on what it was last called with (KEEPS)."""
    for part in parts():
        if part.c is None and part.why is None and part.asked is not None:
            part.through(*part.asked)


def met(since=0):
    """(held, numpy's, under way) of this process's parts made since the `since`-th (`made`) and called so far: their
    C held, staying numpy's (`why`), traced or taken and not yet either - a part never called is none of them."""
    held_, numpy_, under = 0, 0, 0
    for part in parts(since):
        if part.c is not None:
            held_ += 1
        elif part.why is not None:
            numpy_ += 1
        elif part.stage is not UNASKED:
            under += 1
    return held_, numpy_, under


class Traced(NamedTuple):

    """A part's trace: its program, what its C came to (`emit.c`), the body's twin it was traced on, None once its C is
    held, how its arguments are read, and its build (`held.building`), None for one off the store."""

    prog: Any
    info: Any
    twin: Any
    specs: Any
    job: Any


#: How far a part has come (`Compiled.stage`) with no trace of its own: the store not asked for it yet; to be traced, asked
#: in vain or let go.
UNASKED, UNTRACED = 'unasked', 'untraced'
#: A compiled part's base: its call in C, its runner's result or its `slow` (`quick.based`).
_PART: Any = quick.based()


class Compiled(_PART):

    """`fn` compiled on the robot's memory, numpy's own till its C is held - called through its base's call (its
    Bound's runner where it fits, `slow` else)."""

    def __init__(self, fn, name, inputs, body, fresh, seed, sources=None):
        self.fn, self.name, self.inputs, self.body, self.fresh, self.seed = fn, name, list(inputs), body, fresh, seed
        self.sources = sources or {}
        #: How far it has come: UNASKED, UNTRACED, its trace (Traced), or why it stays numpy's; and its C, once that is
        #: held (quick_part.c calls it). Laid together, by `stands` alone.
        self.stage: Any = UNASKED
        self.c: Bound | None = None
        self._source: str | tuple[str, ...] | None = None
        self.asked: list | None = None
        self.order, _COUNT[0] = _COUNT[0], _COUNT[0] + 1
        _MADE.add(self)
        kept.warm(self)

    def stands(self, stage, c=None):
        """The part at `stage` from now on, `c` its C where that is held."""
        self.stage, self.c = stage, c
        if c is not None:
            self.asked = None
        if c is not None and self in _PYTHONS:
            _runs(self, False)

    def _numpys(self, args):
        """A call run by numpy's own, its page told from the first on."""
        if self.c is None and self not in _PYTHONS:
            _runs(self, True)
        if KEEPS[0]:
            self.asked = [arguments.copy_in(arg, None, True) if k in self.inputs else arg for k, arg in enumerate(args)]
        return self.fn(*args)

    @property
    def made(self):
        """(program, info, twin, specs) of its trace, None with none."""
        return tuple(self.stage[:4]) if isinstance(self.stage, Traced) else None

    @property
    def job(self):
        """The build of its trace, None with none."""
        return self.stage.job if isinstance(self.stage, Traced) else None

    @property
    def why(self):
        """Why it stays numpy's, None where nothing says it does."""
        return self.stage if isinstance(self.stage, Exception) else None

    @property
    def last(self):
        """(its C's last result, the address of the block it lies in), None before the C."""
        return None if self.c is None else self.c.last

    def slow(self, *args, paced=True):
        """A part's call its runner has nothing for (none, or `args` not as traced): its glue on its C where `args`
        fit, numpy's else - traced, built and held as it goes."""
        c = self.c
        kept = None if c is None else c.fits(args)
        if kept is None and self.why is None:
            try:
                self._advance(args, paced)
            except (trace.Untraced, held.Parted, RuntimeError, OSError) as e:
                self.stands(e)
                print('%s stays numpy: %s' % (self.name, e), file=sys.stderr)
            c = self.c
            kept = None if c is None else c.fits(args)
        return self._numpys(args) if c is None or kept is None else c(args)

    def through(self, *args):
        """Built and held at `args` now, or numpy's for good."""
        self(*args, paced=False)
        if self.job is not None:
            self.job['done'].wait()
        self(*args, paced=False)

    def wait(self, *args):
        """Built and held at `args` now: its C (Bound), or why it stays numpy raised."""
        self.through(*args)
        if self.why is not None:
            raise self.why
        if self.c is None:
            raise trace.Untraced("%s: its constants not the body's" % self.name)
        return self.c

    def _first_traced(self, args, paced, due):
        """The core off the store where that has it, else traced where a trace is due."""
        if self._taken(args, paced):
            return
        if due:
            self._trace(args)
            _LAST[0] = time.perf_counter()
        return

    def _taken_in(self, job, made, args, paced):
        """The compiled core bound and held on these arguments, its trace let go and its program kept."""
        (prog, info, twin, specs), (lib, cfn) = made, job['lib']
        c = Bound(lib, cfn, prog, info, specs, self.body, self.sources)
        self._hold(c, args, twin)
        _LAST[0] = time.perf_counter()
        self.stands(Traced(prog, info, None, specs, job), c)
        for e in prog.externs:
            e.root = None
        kept.store(self, prog, info, specs, lib, cfn, async_disk=paced, source=self._source)
        return c

    def _let_go(self):
        """The program let go, its body's constants another's now: traced anew at the next call."""
        self.stands(UNTRACED)
        self._source = None

    def _built(self, made, args, paced, due):
        """The core built aside of what was `made`, taken in once it is `due`; None till then. What broke its building raised."""
        job = self.job or {}
        if not job['done'].is_set():
            return None
        if 'why' in job:
            raise job['why']
        return self._taken_in(job, made, args, paced) if due else None

    def _advance(self, args, paced):
        due, made = time.perf_counter() - _LAST[0] >= SPREAD_S or not paced, self.made
        if made is None:
            return self._first_traced(args, paced, due)
        c = self.c if self.c is not None else self._built(made, args, paced, due)
        if c is None:
            return
        b = None if self.body is None else args[self.body]
        if self.body is not None and any(getattr(b, k, None) is not v for k, v in made[0].consts.items()):
            self._let_go()
            return
        if self.body is not None:
            c.bind(b)
        if c.fits(args) is None:
            raise trace.Untraced('%s given what it was not traced on' % self.name)

    def _taken(self, args, paced=True):
        """Whether a held program fits `args`, asked at its first call alone (each call: 34 Bounds built for none) -
        and at each call after while a kept library of its kind still loads where `paced` (`kept.LOADING`): numpy's
        meanwhile, the robot's loop not held for it."""
        if self.stage is not UNASKED:
            return False
        got = kept.taken(self, args, Bound, waited=not paced)
        if got is kept.LOADING:
            return True
        self.stands(UNTRACED)
        if got is not None:
            self.taken_up(got)
        return got is not None

    def taken_up(self, got):
        """The kept program `got` (`kept.taken`) the part's, its C held."""
        prog, info, specs, c = got
        self.stands(Traced(prog, info, None, specs, None), c)

    def _trace(self, args):
        """Traced on copies - the body's a twin -, written in C, its build begun."""
        given, twin, specs = list(args), None, []
        if self.body is not None:
            twin = given[self.body] = trace_mj.twin(args[self.body])

        def wrap(prog, got):
            got = list(got)
            if twin is not None:
                got[self.body] = trace_mj.Body(prog, twin)
            for k in self.inputs:
                got[k] = arguments.tree_in(prog, k, (), args[k], specs, True)
            return got
        prog, _got = trace.traced(self.fn, given, (), wrap=wrap,
                                  after=lambda prog, got: arguments.rebound(prog, got, specs))
        specs.extend(('guard', k, (), args[k]) for k in range(len(args)) if k not in self.inputs and k != self.body)
        source, info = emit.c(prog, self.name)
        for st in prog.statements:
            st.value = None
        self._source = source
        self.stands(Traced(prog, info, twin, specs, held.building(source, self.name, held.matmuls(prog), info['solves'])))

    def _hold(self, c, args, twin):
        """`c` held bit for bit against `fn` on copies, at the call's arguments then `fresh` draws: its
        result, the body's externs and every argument after - a draw numpy finds singular Parted, the call's own
        numpy's LinAlgError."""
        rng = np.random.default_rng(self.seed)
        if twin is not None:
            c.bind(twin)
        for d in range(1 + self.fresh):
            ours = [arguments.copy_in(args[k], rng if d else None, True) for k in self.inputs]
            theirs = [arguments.copy_in(x, None, True) for x in ours]
            mine, other = list(args), list(args)
            if twin is not None:
                mine[self.body] = other[self.body] = twin
                trace_mj.copy_state(twin, args[self.body])
            for k, x, y in zip(self.inputs, ours, theirs):
                mine[k], other[k] = x, y
            want = self._asked(mine, d)
            want_body = {} if twin is None else {i: a.copy() for i, a in enumerate(c.kept)}
            if twin is not None:
                trace_mj.copy_state(twin, args[self.body])
            kept = c.fits(other)
            if kept is None:
                raise held.Parted('%s: its own copies do not fit it' % self.name)
            on = 'its copies of %s' % ("the call's arguments" if d == 0 else 'fresh draws %d' % d)
            held.alike(trace.leaves_of(c.prog.shape, want), trace.leaves_of(c.prog.shape, c(other)), self.name, on)
            held.alike(dict(enumerate(arguments.leaves_in(ours))), dict(enumerate(arguments.leaves_in(theirs))),
                       self.name + "'s arguments", on)
            if twin is not None:
                held.alike(want_body, dict(enumerate(c.kept)), self.name + "'s body", on)


    def _asked(self, args, d):
        """fn's own result on `args`, the call's where `d` is 0: what numpy finds singular raised there, a draw's Parted."""
        with np.errstate(all='ignore'):
            try:
                return self.fn(*args)
            except np.linalg.LinAlgError as e:
                if not d:
                    raise
                raise held.Parted('%s: numpy singular on fresh draws %d' % (self.name, d)) from e


def on_shapes(fn, name, inputs, fresh=2, seed=1, sources=None, body=None):
    """`fn(...)` as `on_args` (`on_body` with `body`), a Compiled a shape of the arrays at `inputs`
    (Shaped): each traced, built and held on its own."""
    return Shaped((fn, name, list(inputs), body, fresh, seed, sources))


_NDA = np.ndarray


class Shaped(dict):

    """A Compiled by its inputs' shapes, named by them; `part` the one called last, its C and its last."""

    c, last, why = (property(lambda self, k=k: getattr(self.part, k, None)) for k in ('c', 'last', 'why'))

    def __init__(self, at):
        super().__init__()
        self.at, self.part = at, None
        self._inputs = tuple(at[2])
        for key in kept.shapes(at):
            self._ensure(key)

    def __call__(self, *args, paced=True):
        key = tuple([args[k].shape if type(args[k]) is _NDA else (args[k].shape if hasattr(args[k], 'shape') else ())
                     for k in self._inputs])
        part = self.part = self.get(key) or self._part(args)
        return part(*args) if paced else part(*args, paced=False)

    def wait(self, *args):
        """Built and held at `args`' shapes now: their C (Bound), or why it stays numpy raised."""
        return self._part(args).wait(*args)

    def _ensure(self, key):
        if key not in self:
            fn, name, inputs, body, fresh, seed, sources = self.at
            shapes = '_'.join('x'.join(map(str, s)) or 's' for s in key)
            self[key] = Compiled(fn, '%s_%s' % (name, shapes), inputs, body, fresh, seed, sources)
        return self[key]

    def _part(self, args):
        key = tuple([args[k].shape if type(args[k]) is _NDA else (args[k].shape if hasattr(args[k], 'shape') else ())
                     for k in self._inputs])
        if key not in self:
            kept.keep_shape(self.at, key)
        self.part = self._ensure(key)
        return self.part
