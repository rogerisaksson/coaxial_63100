"""The robot's numpy traced on its own arrays: each operation numpy's own result, at its layout.

A statement over dense buffers and their affine views, what `tools.cores.emit` writes in C and
`tools.cores.held` holds bit for bit.

    prog, got = trace.traced(fn, args, inputs=(1, 2))    # fn(*args), the arrays at `inputs` traced
    prog.statements, prog.buffers, prog.ins, prog.outs, prog.externs

A statement: 'fill' a buffer laid by np.zeros; 'ew' an elementwise tree (IEEE per element, any loop
order the same); 'reduce' a sum, min or max in numpy's own order; 'einsum' a contraction, its order
numpy's to be found (`orders.ordered`); 'matmul' numpy's a @ b, its BLAS's in C (`wbc_matmul`);
'solve' linalg's solve or inv, numpy's dgesv (`wbc_solve`); 'gather' and 'scatter' a copy through
index tables; 'mj' a MuJoCo function on the robot's model and data (`trace_mj`), an extern's memory theirs.
numpy's functions: `trace_np`. A branch, a float, a write into a plain array on the robot's state or an
array's method not held cannot be traced and raises: what is compiled is a function of its arrays
alone.
"""
import inspect
import threading

import numpy as np

#: The ufuncs an elementwise tree takes, by numpy's name; power's own (`trace_np.power`).
UFUNCS = ('add', 'subtract', 'multiply', 'divide', 'negative', 'positive', 'sign', 'copysign', 'remainder',
          'rint', 'maximum', 'minimum', 'sqrt', 'absolute', 'square', 'reciprocal', 'sin', 'cos', 'tan', 'arcsin',
          'arccos', 'arctan', 'arctan2', 'exp', 'log', 'hypot', 'floor', 'ceil', 'greater', 'greater_equal', 'less',
          'less_equal', 'equal', 'not_equal', 'logical_and', 'logical_or', 'logical_not', 'isnan', 'invert')
#: Those whose `reduce` is traced (`trace_np.reduced`).
REDUCED = ('add', 'multiply', 'minimum', 'maximum')
#: Files whose frames are the tracer's, not the robot's code's (`hide`).
_HERE = {__file__}


def hide(path):
    """`path`'s frames the tracer's own: a statement placed at the line of the robot's code that called it."""
    _HERE.add(path)


class Untraced(TypeError):

    """What the robot's code did to a traced array that a program of its arrays alone cannot hold."""


class Buffer:

    """A dense allocation: `root` numpy's own array over it, `role` 'in', 'zeros', 'temp' or 'extern'
    (memory another's, `name`d, addressed at call time)."""

    def __init__(self, k, root, role):
        self.id, self.role, self.root, self.name = k, role, root if role in ('in', 'extern') else None, None
        lo = root.__array_interface__['data'][0] + sum(min(s, 0) * (n - 1) for s, n in zip(root.strides, root.shape))
        self.start, self.size, self.dtype, self.shape = lo, root.size, root.dtype, root.shape


class Ref:

    """An affine view of a buffer: element `offset` and `strides`, `shape`."""

    def __init__(self, buffer, offset, strides, shape):
        self.buffer, self.offset, self.strides, self.shape = buffer, offset, tuple(strides), tuple(shape)

    def addresses(self):
        """Each element's address in its buffer, an int array of `shape`."""
        out = np.full(self.shape, self.offset, dtype=np.int64)
        for d, (n, s) in enumerate(zip(self.shape, self.strides)):
            out += (np.arange(n, dtype=np.int64) * s).reshape((1,) * d + (n,) + (1,) * (len(self.shape) - d - 1))
        return out

    def broadcast(self, shape):
        """This view broadcast to `shape` as numpy broadcasts: a new axis or a 1 strides 0."""
        lead = len(shape) - len(self.shape)
        strides = [0] * lead + [0 if n == 1 and m != 1 else s for n, m, s in zip(self.shape, shape[lead:],
                                                                               self.strides)]
        return Ref(self.buffer, self.offset, strides, shape)


class Statement:

    """One operation: `kind`, the view it writes `out` (None for 'mj'), its `args`, numpy's values
    after it `value`, where in the robot's code it stood `where`."""

    def __init__(self, kind, out, args, value, where):
        self.kind, self.out, self.args, self.value, self.where = kind, out, args, value, where


class Program:

    """The robot's function as statements over buffers: its inputs and its outputs (Refs), its externs; its
    result's `shape` (`unflatten`); the MuJoCo functions it `calls` (name, parameters); the `consts`
    a wrap read by name, the objects the trace holds the same."""

    def __init__(self):
        self.buffers, self.statements, self.ins, self.outs, self.externs = [], [], [], [], []
        self.shape: tuple = ('leaf', 0)
        self.calls: list = []
        self.consts: dict = {}

    def buffer(self, root, role):
        b = Buffer(len(self.buffers), root, role)
        self.buffers.append(b)
        return b

    def extern(self, name, arr):
        """A Traced view of `arr`, memory another's (MuJoCo's, the robot's body's), named: one buffer a
        name."""
        for b in self.externs:
            if b.name == name:
                return Traced(self, b, b.root)
        b = self.buffer(arr, 'extern')
        b.name = name
        self.externs.append(b)
        return Traced(self, b, arr)

    def ref(self, buffer, view):
        """`view` (numpy's, over `buffer.root`) as an affine Ref."""
        size = view.dtype.itemsize
        off, rem = divmod(view.__array_interface__['data'][0] - buffer.start, size)
        if rem or any(s % size for s in view.strides):
            raise Untraced('a view off its elements')
        return Ref(buffer, off, [s // size for s in view.strides], view.shape)

    def add(self, kind, out, args, value=None):
        kept = None if value is None else np.array(value, copy=True)
        self.statements.append(Statement(kind, out, args, kept, where()))


def where():
    """file:line of the frame in the robot's code nearest this statement."""
    f = inspect.currentframe()                  # this one and its caller are here's, passed over below
    while f is not None and (f.f_code.co_filename in _HERE or 'numpy' in f.f_code.co_filename):
        f = f.f_back
    return '%s:%d' % (f.f_code.co_filename, f.f_lineno) if f is not None else '?'


def owner(a):
    while isinstance(a.base, np.ndarray):
        a = a.base
    return a


def _binary(uf):
    """(a op b, b op a) of a numpy ufunc, `a` traced."""
    return (lambda self, other: uf(self, other)), (lambda self, other: uf(other, self))


def _inplace(uf):
    """a op= b: the ufunc into `a`."""
    def done(self, other):
        uf(self, other, out=self)
        return self
    return done


def _np(name):
    """`trace_np`'s `name`: it imports this module."""
    from tools.cores import trace_np
    return getattr(trace_np, name)


class Traced:

    """An array of the robot's state: numpy's own value (`view`, over its buffer's root) and the program
    that writes it."""

    __array_priority__ = 1000

    def __init__(self, prog, buffer, view):
        self.prog, self.buffer, self.view = prog, buffer, view

    shape = property(lambda self: self.view.shape)
    ndim = property(lambda self: self.view.ndim)
    size = property(lambda self: self.view.size)
    dtype = property(lambda self: self.view.dtype)
    T = property(lambda self: self.transpose())

    def ref(self):
        return self.prog.ref(self.buffer, self.view)

    def __len__(self):
        return len(self.view)

    def __iter__(self):
        return (self[k] for k in range(len(self)))

    def __bool__(self):
        raise Untraced('a branch on the robot\'s state at %s' % where())

    def __float__(self):
        raise Untraced('a float of the robot\'s state at %s' % where())

    __int__ = __index__ = __float__

    def __array__(self, dtype=None, copy=None):
        raise Untraced('its state written into a plain array at %s' % where())

    def __repr__(self):
        return 'Traced(%s)' % (self.shape,)

    def __getattr__(self, name):
        """An array's attribute or method not held here: Untraced, the robot's part numpy's own - a
        protocol's dunder probe AttributeError, as of any object."""
        if name.startswith('__') and name.endswith('__'):
            raise AttributeError(name)
        raise Untraced('.%s of the robot\'s state at %s' % (name, where()))

    def _view(self, view):
        if owner(view) is not owner(self.view):
            raise Untraced('a view that is a copy')
        return Traced(self.prog, self.buffer, view)

    def transpose(self, *axes):
        return self._view(self.view.transpose(*axes))

    def reshape(self, *shape):
        got = self.view.reshape(*shape)
        if owner(got) is owner(self.view):
            return self._view(got)
        raise Untraced('a reshape numpy copies at %s' % where())

    def ravel(self, order='C'):
        if order != 'C':
            raise Untraced('a %r ravel at %s' % (order, where()))
        return self.reshape(-1)

    def __getitem__(self, key):
        _static(key)
        got = self.view[key]
        if not isinstance(got, np.ndarray):
            got = self.view[key + (Ellipsis,) if isinstance(key, tuple) else (key, Ellipsis)]
        if owner(got) is owner(self.view):
            return Traced(self.prog, self.buffer, got)
        return _gathered(self.prog, self, key)

    def __setitem__(self, key, value):
        _static(key)
        if isinstance(value, (tuple, list)) and any(isinstance(v, Traced) for v in _flat(value)):
            for k, v in enumerate(value):
                self[_sub(key, k, self.view)] = v
            return
        target = _indexed(self, key)
        shape = target.shape
        if isinstance(value, Traced):
            if value.buffer is self.buffer:
                held = value.ref()
                if isinstance(target, Ref) and (held.offset, held.strides, held.shape) == (
                        target.offset, target.strides, target.shape):
                    return
                raise Untraced('a write from the array it writes at %s' % where())
            self.view[key] = value.view
            self.prog.add('scatter', Ref(self.buffer, 0, (), ()), (target, value.buffer, value.ref().broadcast(shape)))
        else:
            self.view[key] = value
            const = np.array(np.broadcast_to(np.asarray(value, dtype=self.dtype), shape))
            self.prog.add('scatter', Ref(self.buffer, 0, (), ()), (target, None, const))

    __add__, __radd__ = _binary(np.add)
    __sub__, __rsub__ = _binary(np.subtract)
    __mul__, __rmul__ = _binary(np.multiply)
    __truediv__, __rtruediv__ = _binary(np.divide)
    __mod__, __rmod__ = _binary(np.remainder)
    __gt__, __lt__ = _binary(np.greater)[0], _binary(np.less)[0]
    __ge__, __le__ = _binary(np.greater_equal)[0], _binary(np.less_equal)[0]
    __eq__, __ne__ = _binary(np.equal)[0], _binary(np.not_equal)[0]
    __hash__ = object.__hash__
    __and__, __or__ = _binary(np.logical_and)[0], _binary(np.logical_or)[0]
    __iadd__, __isub__ = _inplace(np.add), _inplace(np.subtract)
    __imul__, __itruediv__ = _inplace(np.multiply), _inplace(np.divide)

    def __neg__(self):
        return np.negative(self)

    def __invert__(self):
        return np.invert(self)

    def sum(self, axis=None, keepdims=False):
        from tools.cores import trace_np
        return trace_np.reduced(self.prog, 'add', self, axis, None, keepdims)

    def mean(self, axis=None, keepdims=False):
        from tools.cores import trace_np
        return trace_np.mean(self.prog, self, axis, keepdims)

    def min(self, axis=None, keepdims=False, initial=None):
        from tools.cores import trace_np
        return trace_np.reduced(self.prog, 'minimum', self, axis, initial, keepdims)

    def max(self, axis=None, keepdims=False, initial=None):
        from tools.cores import trace_np
        return trace_np.reduced(self.prog, 'maximum', self, axis, initial, keepdims)

    def prod(self, axis=None, keepdims=False):
        from tools.cores import trace_np
        return trace_np.reduced(self.prog, 'multiply', self, axis, None, keepdims)

    def any(self, *a, **k):
        return _np('truth')(self, 'maximum', *a, **k)

    def all(self, *a, **k):
        return _np('truth')(self, 'minimum', *a, **k)

    def astype(self, *a, **k):
        return _np('astype')(self, *a, **k)

    def __abs__(self):
        return np.absolute(self)

    __matmul__, __rmatmul__ = _binary(np.matmul)

    def copy(self):
        """A copy, C-ordered, in a buffer of its own."""
        got = np.array(self.view, copy=True)
        out = Traced(self.prog, self.prog.buffer(got, 'temp'), got)
        self.prog.add('ew', out.ref(), ('positive', ('ref', self.ref())))
        return out

    def _power(self, other, out):
        """numpy's `**` (number.c's fast_scalar_power), `out` its in place: of a float array an int's
        2 its square, -1 its reciprocal, a float's 0.5 its sqrt; else np.power (`trace_np.power`)."""
        fast = None
        if self.dtype == np.float64 and type(other) in (int, float):
            fast = {(int, 2): np.square, (int, -1): np.reciprocal, (float, 0.5): np.sqrt}.get((type(other), other))
        return np.power(self, other, **out) if fast is None else fast(self, **out)

    def __pow__(self, other):
        return self._power(other, {})

    def __ipow__(self, other):
        return self._power(other, {'out': self})

    def __rpow__(self, other):
        return np.power(other, self)

    def own(self, name, *inputs):
        """`machine.libm`'s `name` of `inputs`, this among them (`trace_np.own`)."""
        return _np('own')(self.prog, name, *inputs)

    def __array_ufunc__(self, ufunc, method, *inputs, **kwargs):
        from tools.cores import trace_np
        if ufunc is np.matmul and method == '__call__' and not kwargs:
            return trace_np.matmul(self.prog, *inputs)
        if ufunc is np.power and method == '__call__' and not set(kwargs) - {'out'}:
            return trace_np.power(self.prog, *inputs, out=kwargs.get('out'))
        if method == 'reduce' and ufunc.__name__ in REDUCED and not set(kwargs) - {'axis', 'keepdims', 'initial'}:
            return trace_np.reduced(self.prog, ufunc.__name__, inputs[0], kwargs.get('axis', 0),
                                    kwargs.get('initial'), kwargs.get('keepdims', False))
        if method != '__call__' or ufunc.__name__ not in UFUNCS or set(kwargs) - {'out'}:
            raise Untraced('np.%s.%s at %s' % (ufunc.__name__, method, where()))
        if ufunc.__name__ == 'invert':
            _of_truths(inputs)
        return traced_ufunc(self.prog, ufunc, inputs, kwargs.get('out'))

    def __array_function__(self, func, types, args, kwargs):
        from tools.cores.trace_np import FUNCTIONS
        rule = FUNCTIONS.get(func.__name__)
        if rule is None:
            raise Untraced('np.%s at %s' % (func.__name__, where()))
        return rule(self.prog, *args, **kwargs)


def _of_truths(inputs):
    """`~`'s `inputs` refused where one traced is no array of truths."""
    if any(isinstance(x, Traced) and x.dtype != bool for x in inputs):
        raise Untraced('~ of a float at %s' % where())


def _flat(value):
    for v in value:
        if isinstance(v, (tuple, list)):
            yield from _flat(v)
        else:
            yield v


def _static(key):
    for k in (key if isinstance(key, tuple) else (key,)):
        if isinstance(k, Traced):
            raise Untraced('an index of the robot\'s state at %s' % where())


def _sub(key, k, view):
    """`key` narrowed to its first axis's `k`th: a[key][k] as a key of a."""
    probe = np.arange(view.size).reshape(view.shape)[key]
    return np.unravel_index(probe[k], view.shape) if probe[k].ndim == 0 else _ix(probe[k], view.shape)


def _ix(flat, shape):
    return tuple(np.asarray(i) for i in np.unravel_index(flat, shape))


def _basic(k):
    return k is None or k is Ellipsis or isinstance(k, (slice, int, np.integer))


def _indexed(src, key):
    """The elements `src[key]` names in its buffer: a Ref where `key` is basic, else an int table of
    their addresses - the basic part applied first, the table no larger than what it names."""
    key = key if isinstance(key, tuple) else (key,)
    if all(_basic(k) for k in key):
        return src.prog.ref(src.buffer, src.view[key + (Ellipsis,) if Ellipsis not in key else key])
    if any(isinstance(k, (int, np.integer)) for k in key):
        return src.ref().addresses()[key]
    part = src.view[tuple(k if _basic(k) else slice(None) for k in key)]
    rest = tuple(k if k is Ellipsis else slice(None) if _basic(k) else np.asarray(k) for k in key)
    return src.prog.ref(src.buffer, part).addresses()[rest]


def _gathered(prog, src, key):
    """A copy numpy makes of `src[key]`: its new buffer, laid as numpy lays it, the addresses it reads."""
    got = src.view[key]
    buf = prog.buffer(owner(got), 'temp')
    out = Traced(prog, buf, got)
    table = _indexed(src, key)
    prog.add('gather', out.ref(), (src.buffer, table if isinstance(table, Ref) else np.asarray(table)))
    return out


def operand(prog, x, shape):
    """An elementwise operand: ('ref', Ref broadcast to `shape`), ('const', its array, its strides
    broadcast to `shape`) or ('scalar', x)."""
    if isinstance(x, Traced):
        return ('ref', x.ref().broadcast(shape))
    if isinstance(x, np.ndarray) and x.ndim:
        arr = np.ascontiguousarray(x, dtype=float)
        return ('const', arr, tuple(s // arr.itemsize for s in np.broadcast_to(arr, shape).strides))
    return ('scalar', float(x))


def traced_ufunc(prog, ufunc, inputs, out, node=None):
    """numpy's `ufunc` of `inputs` (into `out`): an 'ew' statement, its tree `node` of the operands
    (the ufunc of them)."""
    concrete = [x.view if isinstance(x, Traced) else x for x in inputs]
    if out is not None:
        target = out[0] if isinstance(out, tuple) else out
        if not isinstance(target, Traced):
            raise Untraced('its state written into a plain array at %s' % where())
        ufunc(*concrete, out=target.view)
        got, result = target.view, target
    else:
        got = ufunc(*concrete)
        if not isinstance(got, np.ndarray):
            got = np.array(got)
        buf = prog.buffer(owner(got), 'temp')
        result = Traced(prog, buf, got)
    operands = tuple(operand(prog, x, got.shape) for x in inputs)
    prog.add('ew', result.ref(), (ufunc.__name__,) + operands if node is None else node(*operands))
    return result


def _zeros(prog, _real, shape, dtype=float):
    root = np.zeros(shape, dtype=dtype)
    buf = prog.buffer(root, 'zeros')
    result = Traced(prog, buf, root)
    prog.add('fill', result.ref(), (0,))
    return result


def _holds(x):
    return isinstance(x, Traced) or (isinstance(x, (list, tuple)) and any(_holds(v) for v in x))


def _array(prog, real, copy, obj, dtype=None, **kw):
    """np.array or np.asarray of a nested list holding the robot's arrays: numpy's own value, laid first as it
    is, each of the robot's own then copied to its place; of one of the robot's own, it (asarray) or its
    copy."""
    if not _holds(obj):
        return real(obj, dtype, **kw)
    if isinstance(obj, Traced) and dtype in (None, float, np.float64) and not kw:
        return obj.copy() if copy else obj
    robot_own = []

    def concrete(x, tagged):
        if isinstance(x, Traced):
            robot_own.append(x)
            return np.full(x.shape, len(robot_own)) if tagged else x.view
        if isinstance(x, (list, tuple)):
            return [concrete(v, tagged) for v in x]
        return np.zeros(np.shape(x), dtype=int) if tagged else x
    got = real(concrete(obj, False), dtype, **kw)
    if got.dtype.kind not in 'fb':
        raise Untraced('np.array of %s at %s' % (got.dtype, where()))
    robot_own.clear()
    tags = real(concrete(obj, True))
    result = Traced(prog, prog.buffer(got, 'temp'), got)
    at = result.ref().addresses()
    prog.add('scatter', Ref(result.buffer, 0, (), ()), (at[tags == 0], None, np.array(got[tags == 0], dtype=float)))
    for k, x in enumerate(robot_own):
        prog.add('scatter', Ref(result.buffer, 0, (), ()), (at[tags == k + 1].reshape(x.shape), x.buffer, x.ref()))
    return result


#: numpy's array makers the robot's code lays a traced buffer with, called from its code.
MAKERS = {'zeros': _zeros, 'array': lambda prog, real, *a, **k: _array(prog, real, True, *a, **k),
          'asarray': lambda prog, real, *a, **k: _array(prog, real, False, *a, **k),
          'full': lambda prog, real, *a, **k: _np('full')(prog, real, *a, **k),
          'full_like': lambda prog, real, *a, **k: _np('full_like')(prog, real, *a, **k)}
#: One trace at a time: numpy's makers patched by one alone.
_ONE = threading.Lock()


def _flatten(tree, leaves, seen):
    """A nested dict, list or tuple's shape: its Traced leaves appended to `leaves` in order, one
    returned twice one leaf."""
    if isinstance(tree, Traced):
        if id(tree) not in seen:
            seen[id(tree)] = len(leaves)
            leaves.append(tree)
        return ('leaf', seen[id(tree)])
    if isinstance(tree, dict):
        return ('dict', [(k, _flatten(v, leaves, seen)) for k, v in tree.items()])
    if isinstance(tree, (list, tuple)):
        return ('list' if isinstance(tree, list) else 'tuple', [_flatten(v, leaves, seen) for v in tree])
    if isinstance(tree, np.ndarray) or isinstance(tree, (float, int, bool, str, type(None))):
        return ('const', tree)
    raise Untraced('an output of %s' % type(tree).__name__)


def leaves_of(shape, tree, out=None):
    """{leaf: array} of `tree`, fn's own result, at `shape`'s leaves; Untraced where it is not shaped so."""
    out = {} if out is None else out
    kind, body = shape
    if kind == 'leaf':
        out[body] = tree
    elif kind == 'dict':
        if not isinstance(tree, dict) or set(tree) != {k for k, _v in body}:
            raise Untraced('a result not of the keys traced')
        for k, v in body:
            leaves_of(v, tree[k], out)
    elif kind in ('list', 'tuple'):
        if not isinstance(tree, (list, tuple)) or len(tree) != len(body):
            raise Untraced('a result not of the length traced')
        for v, t in zip(body, tree):
            leaves_of(v, t, out)
    return out


def traced(fn, args, inputs, kwargs=None, wrap=None, after=None):
    """(the Program, fn's own result) of `fn(*args, **kwargs)`, the arrays at `inputs` traced: numpy's
    makers patched for the robot's code's own calls in this thread while it runs - another thread's, numpy's.
    `wrap(prog, args)` the arguments as traced, `after(prog, args)` once fn has run."""
    prog = Program()
    args = list(args)
    for k in inputs:
        root = np.ascontiguousarray(args[k], dtype=float)
        buf = prog.buffer(root.copy(), 'in')
        args[k] = Traced(prog, buf, buf.root)
        prog.ins.append(buf)
    if wrap is not None:
        args = wrap(prog, args)
    with _ONE:
        kept = {name: getattr(np, name) for name in MAKERS}
        tracing = threading.get_ident()

        def maker(name):
            real = kept[name]

            def made(*a, **k):
                up = inspect.currentframe()
                up = up.f_back if up is not None else None
                caller = up.f_code.co_filename if up is not None else ''
                if threading.get_ident() != tracing or 'numpy' in caller or caller in _HERE:
                    return real(*a, **k)
                return MAKERS[name](prog, real, *a, **k)
            return made
        try:
            for name in MAKERS:
                setattr(np, name, maker(name))
            got = fn(*args, **(kwargs or {}))
            if after is not None:
                after(prog, args)
        finally:
            for name, real in kept.items():
                setattr(np, name, real)
    leaves = []
    prog.shape = _flatten(got, leaves, {})
    prog.outs = [leaf.ref() for leaf in leaves]
    return prog, got
