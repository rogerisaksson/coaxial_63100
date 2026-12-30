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
import ctypes
import sys
import time
import weakref
from typing import Any

import numpy as np

from tools.cores import arguments, emit, glue, held, kept, layout, quick, trace, trace_mj
from tools.cores.glue import F64

address = quick.addressing()

#: A trace or a hold no sooner than SPREAD_S after the last, any part's, s: nine traced in the law's first pass
#: held it 47.6 ms.
SPREAD_S = 0.005
_LAST = [0.0]
#: This process's parts while they live: what a warm counts (`met`); how many were made, each's place among them.
_MADE: Any = weakref.WeakSet()
_COUNT = [0]


def on_body(fn, name, inputs=(1, 2), fresh=2, seed=1, body=0):
    """`fn(..., b, ...)`, the body at `body`, the arrays at `inputs` (Compiled)."""
    return Compiled(fn, name, inputs, body, fresh, seed)


def on_args(fn, name, inputs, fresh=2, seed=1, sources=None):
    """`fn(...)` of the arrays, numbers and dicts of arrays at `inputs` (Compiled); `sources` {an
    argument: the Compiled whose last result it is, where it is}."""
    return Compiled(fn, name, inputs, None, fresh, seed, sources)


def made():
    """How many parts this process has made: a `met` from here counts those made after."""
    return _COUNT[0]


def met(since=0):
    """(held, numpy's, under way) of this process's parts made since the `since`-th (`made`) and called so far: their
    C held, staying numpy's (`why`), traced or taken and not yet either - a part never called is none of them."""
    held_, numpy_, under = 0, 0, 0
    for part in list(_MADE):
        if part.order < since:
            continue
        if part.c is not None:
            held_ += 1
        elif part.why is not None:
            numpy_ += 1
        elif part.looked or part.made is not None:
            under += 1
    return held_, numpy_, under


#: A compiled part's base: its call in C, its runner's result or its `slow` (`quick.based`).
_PART: Any = quick.based()


class Compiled(_PART):

    """`fn` compiled on the robot's memory, numpy's own till its C is held - called through its base's call (its
    Bound's runner where it fits, `slow` else)."""

    def __init__(self, fn, name, inputs, body, fresh, seed, sources=None):
        self.fn, self.name, self.inputs, self.body, self.fresh, self.seed = fn, name, list(inputs), body, fresh, seed
        self.sources = sources or {}
        self.made: tuple | None = None
        self.job: dict | None = None
        self.c: Bound | None = None
        self.why: Exception | None = None
        self._source: str | tuple[str, ...] | None = None
        self.looked = False
        self.order, _COUNT[0] = _COUNT[0], _COUNT[0] + 1
        _MADE.add(self)
        kept.warm(self)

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
                self.why, self.c = e, None
                print('%s stays numpy: %s' % (self.name, e), file=sys.stderr)
            c = self.c
            kept = None if c is None else c.fits(args)
        return self.fn(*args) if c is None or kept is None else c(args)

    def wait(self, *args):
        """Built and held at `args` now: its C (Bound), or why it stays numpy raised."""
        self(*args, paced=False)
        if self.job is not None:
            self.job['done'].wait()
        self(*args, paced=False)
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
        self.c, _LAST[0] = c, time.perf_counter()
        for e in prog.externs:
            e.root = None
        self.made = (prog, info, None, specs)
        kept.store(self, prog, info, specs, lib, cfn, async_disk=paced, source=self._source)
        return c

    def _let_go(self):
        """The program let go, its body's constants another's now: traced anew at the next call."""
        self.made = self.job = self.c = self._source = None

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
        if self.looked:
            return False
        got = kept.taken(self, args, Bound, waited=not paced)
        if got is kept.LOADING:
            return True
        self.looked = True
        if isinstance(got, tuple):
            prog, info, specs, self.c = got
            self.made = (prog, info, None, specs)
        return got is not None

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
        self.made, self.job = (prog, info, twin, specs), held.building(source, self.name, held.matmuls(prog), info['solves'])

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


def _lined(n):
    """`n` doubles laid once, their first on a 64-byte line: no load of them split over two lines."""
    raw = np.empty(n + 8)
    skip = (-raw.ctypes.data % 64) // 8
    return raw[skip:skip + n]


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


def _extern_args(prog, specs):
    """[(its extern's place, its argument, its path there, whether it is written, its shape)] of the arrays of `specs`."""
    index = {e.name: i for i, e in enumerate(prog.externs)}
    written = {b.id for st in prog.statements for b in layout.writes(st)}
    return [(index[s[3]], s[1], s[2], s[4].buffer.id in written, s[4].shape) for s in specs if s[0] == 'array']


def _placed_outs(prog, specs, spans):
    """[(from, to in the block, its shape, its type, the argument it is the whole of or None)] of each output."""
    whole = {s[4].buffer.id: s[1:3] for s in specs if s[0] == 'array'}
    return [(a, b, r.shape, r.buffer.dtype, whole.get(r.buffer.id) if glue.whole(r) else None)
            for (a, b), r in zip(spans, prog.outs)]


def _owns(args, scalars):
    """(an array of its own for each of `args` not written - a number's of `scalars`, its place there -, None for the
    rest; where each is, 0 where none)."""
    own = [None if written else (scalars[j:j + 1].reshape(()) if not shape else np.empty(shape))
           for j, (_i, _k, _p, written, shape) in enumerate(args)]
    return own, [0 if a is None else address(a) for a in own]


class Bound:

    """A build's C on the robot's memory: its workspace laid once; the body's externs, model's, data's and MuJoCo's
    addresses where bound; its arguments' addressed at each call; fn's result laid back of its output blocks, two
    laid once on 64-byte lines and written in turn - a result read a call on, or handed back as the next call's
    argument, is never written under - called and read through `quick` where it is built. A fresh block a call was
    36.8 KB of new memory each law pass, written cold."""

    def __init__(self, lib, cfn, prog, info, specs=(), body=None, sources=None):
        self.lib, self.cfn, self.prog, self.at, self.sources = lib, cfn, prog, body, sources or {}
        self.call, self.block_at = quick.caller(cfn) or cfn, quick.addressing()
        self.consts = list(prog.consts.items())
        self.args = _extern_args(prog, specs)
        self.pins = [s[1:] for s in specs if s[0] in ('pin', 'guard')]
        self.checks = [s for s in specs if s[0] in ('has', 'keys', 'length')]
        self.sourced: dict = {}
        self.todo: dict = {}
        self.matched: tuple = ()
        self.table = (ctypes.c_void_p * max(1, len(prog.externs)))()
        self.words = np.frombuffer(self.table, dtype=np.uint64)
        spans, self.total = info['outs']
        self.spans = [a for a, _b in spans]
        self.blocks = tuple(_lined(self.total) for _ in range(2)) if self.total else ()
        # its turn shared with its runner's C (`quick.runner`): either way a result is not written under a call on
        self.block_ats, self.turns = tuple(address(b) for b in self.blocks), np.zeros(1, np.int64)
        self.outs = _placed_outs(prog, specs, spans)
        self.made = glue.maker(prog.shape, self.outs)
        self.work = np.empty(max(1, info['doubles']))
        self.lapack = ctypes.addressof(held.laid(held.numpys(prog))) if held.matmuls(prog) else None
        self.funcs = (ctypes.c_void_p * max(1, len(prog.calls)))(*trace_mj.functions(prog))
        self.body, self.kept, self.model, self.data = None, [], None, None
        self.last: tuple | None = None
        self.seen: list = [None] * len(self.args)
        self.scalar_buf = np.empty(max(1, len(self.args)))
        self.scalars = memoryview(self.scalar_buf).cast('B').cast('d')
        self.own, self.own_at = _owns(self.args, self.scalar_buf)
        for j, (i, _k, _p, written, _shape) in enumerate(self.args):
            if not written:
                self.words[i] = self.own_at[j]
        self.all_args = [(j,) + e for j, e in enumerate(self.args)]
        self.fixed = (self.work.ctypes.data, ctypes.addressof(self.table), self.lapack, None, None,
                      ctypes.addressof(self.funcs))
        self.head, self.walks = glue.head(self), {}
        self.walk = glue.walk(self, self.all_args)
        self.runner = quick.runner(self, np.linalg.LinAlgError)

    def bind(self, b):
        """The body `b` addressed - its externs, its model, its data."""
        arrays, self.model, self.data = trace_mj.bound(self.prog, b)
        for i, arr in arrays:
            self.words[i] = arr.ctypes.data
        self.kept, self.body = [arr for _i, arr in arrays], b
        self.fixed = self.fixed[:3] + (self.model, self.data) + self.fixed[5:]
        self.runner = quick.runner(self, np.linalg.LinAlgError)

    def fits(self, args):
        """The arrays converted for this call, its arguments' externs addressed; None where `args` are
        not as traced - the body not the one bound, a constant not the same, an array not its shape:
        its checks and its leaves' walk written out for this build (`glue.head`, `glue.walk`)."""
        if not self.head(args):
            return None
        walk = self._walked(args) if self.sources else self.walk
        return self.seen if walk(args) else None

    def _walked(self, args):
        """The walk over the leaves `_sourced` leaves for `args`, written out once a set of sources."""
        todo = self._sourced(args)
        walk = self.walks.get(self.matched)
        if walk is None:
            walk = self.walks[self.matched] = glue.walk(self, todo)
        return walk

    def _number_laid(self, written, shape, a, j, seen, words, i):
        """A number in its own word: False where the core writes there or was traced on an array."""
        if written or shape:
            return False
        self.scalars[j] = a
        if seen[j] is not None:
            seen[j] = None
            words[i] = self.own_at[j]
        return True

    def _copied_in(self, j, a, shape, seen, words, i):
        """A leaf of another kind copied into the core's own array: False where it has none of that shape."""
        own = self.own[j]
        if own is None or np.shape(a) != shape:
            return False
        own[...] = a
        seen[j] = None
        words[i] = self.own_at[j]
        return True

    def leaf(self, j, a):
        """Leaf `j`'s `a` laid off the walk's quick path: a float a scalar of its own, an array of
        another layout copied into its own; False where it does not fit."""
        _j, i, _k, _path, written, shape = self.all_args[j]
        seen, words = self.seen, self.words
        if type(a) is float:
            return self._number_laid(written, shape, a, j, seen, words, i)
        if a is seen[j] and a.shape == shape:
            return True
        if type(a) is not np.ndarray or (a.dtype is not F64 and a.dtype != F64) or not a.flags.c_contiguous:
            return self._copied_in(j, a, shape, seen, words, i)
        if a.shape != shape:
            return False
        seen[j] = a
        words[i] = address(a)
        return True

    def _sourced(self, args):
        """The arguments' externs another part's last result holds, addressed off its block in one
        write each; the entries of `self.args` left, with their places."""
        matched = ()
        for k, source in self.sources.items():
            last = source.last
            if last is None or args[k] is not last[0]:
                continue
            laid = self.sourced.get(k)
            if laid is None or laid[0] is not source.c:
                laid = self.sourced[k] = (source.c,) + self._laid(k, source.c)
                self.todo.clear()
                self.walks.clear()
            self.words[laid[2]] = last[1] + laid[3]
            matched += (k,)
        if matched != self.matched:
            for k in set(matched) ^ set(self.matched):
                for j in self.sourced[k][1]:
                    self.seen[j] = None
            self.matched = matched
        todo = self.todo.get(matched)
        if todo is None:
            done = set().union(*[self.sourced[k][1] for k in matched])
            todo = self.todo[matched] = [(j,) + e for j, e in enumerate(self.args) if j not in done]
        return todo

    def _laid(self, k, c):
        """(the places in `self.args`, their extern slots, their offsets in bytes) of argument `k`'s
        leaves `c`'s result lays."""
        places, slots, offs = [], [], []
        for j, (i, at, path, written, _shape) in enumerate(self.args):
            if at != k or written:
                continue
            try:
                start = c.place(path)
            except (KeyError, IndexError, TypeError):
                continue
            places.append(j)
            slots.append(i)
            offs.append(8 * start)
        return set(places), np.array(slots, dtype=np.intp), np.array(offs, dtype=np.uint64)

    def __call__(self, args):
        bare = not self.total
        if bare and self.call(None, None, *self.fixed):
            raise np.linalg.LinAlgError('Singular matrix')
        if bare:
            self.last = (None, None)
            return None
        turn = int(self.turns[0])
        flat, at = self.blocks[turn], self.block_ats[turn]
        self.turns[0] = 1 - turn
        if self.call(None, at, *self.fixed):
            raise np.linalg.LinAlgError('Singular matrix')
        got = self.made(flat, args)
        self.last = (got, at)
        return got

    def place(self, path):
        """Where in its output block the leaf at `path` (keys and indices into fn's result) starts."""
        node = self.prog.shape
        for key in path:
            kind, body = node
            node = dict(body)[key] if kind == 'dict' else body[key]
        if node[0] != 'leaf':
            raise KeyError(path)
        return self.spans[node[1]]
