"""A build's C bound on the robot's memory: its externs addressed, its call, its result laid back.

    c = bound.Bound(lib, cfn, prog, info, specs, body)    # a build's (`held.building`), its workspace laid once
    c.bind(b)                                             # the body's externs addressed in `b`'s memory
    c.fits(args), c(*args)                                # whether a call's arguments are as traced; the call
"""
import ctypes

import numpy as np

from tools.cores import glue, held, layout, quick, trace_mj
from tools.cores.glue import F64

address = quick.addressing()


def _lined(n):
    """`n` doubles laid once, their first on a 64-byte line: no load of them split over two lines."""
    raw = np.empty(n + 8)
    skip = (-raw.ctypes.data % 64) // 8
    return raw[skip:skip + n]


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
