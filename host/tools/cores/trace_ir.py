"""Core IR primitives (`Buffer`, `Ref`, `Statement`, `Untraced`) for `tools.cores.trace`."""
import inspect

import numpy as np

#: Files whose frames are the tracer's, not the robot's code's (`hide`).
HERE = {__file__}


def hide(path):
    """`path`'s frames the tracer's own: a statement placed at the line of the robot's code that called it."""
    HERE.add(path)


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


def where():
    """file:line of the frame in the robot's code nearest this statement."""
    f = inspect.currentframe()                  # this one and its caller are here's, passed over below
    while f is not None and (f.f_code.co_filename in HERE or 'numpy' in f.f_code.co_filename):
        f = f.f_back
    return '%s:%d' % (f.f_code.co_filename, f.f_lineno) if f is not None else '?'


def owner(a):
    while isinstance(a.base, np.ndarray):
        a = a.base
    return a
