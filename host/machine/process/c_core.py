"""A C11 microkernel compiled on the host, called as the Python function it stands for.

    core = c_core.CompiledCCore(name, hook, lib, entry, ('f64*', 'len:0'), 'f64', warnings, spec=row)
    got = core(x)                    # x's buffer, its length; the C's double
"""
import ctypes
from typing import Any

from machine.errors import MachineError

#: What an argument's descriptor says: an array's pointer, a double's and an int's value, and a length or a size told of
#: another argument; what a return's says of none, or of an argument given back.
ARRAYS, DOUBLES, INTS = ('f64*', 'ptr', 'i32*'), ('f64', 'double'), ('i32', 'int')
TOLD, GIVEN_BACK = ('len:', 'size:'), ('arg:', 'inplace:')


class CompiledCCore:

    """Callable wrapper around a host-compiled C11 shared-library microkernel."""

    def __init__(self, name: str, hook: str | None, lib_path: str, entry: str,
                 arg_specs: tuple[str, ...], returns: Any, warnings: list[str], *, spec: dict[str, Any]):
        self.name, self.hook, self.lib_path, self.entry = name, hook, lib_path, entry
        self.arg_specs, self.returns, self.warnings, self.spec = arg_specs, returns, warnings, dict(spec)
        self.lib = ctypes.CDLL(lib_path)
        try:
            self.cfn = getattr(self.lib, entry)
        except AttributeError as exc:
            raise MachineError('C core %s: symbol %r missing in %s' % (name, entry, lib_path)) from exc
        c_args = [self._arg_type(token) for token in arg_specs]
        self.cfn.restype, self._out_specs = self._returned()
        self.cfn.argtypes = c_args + [ctypes.c_void_p] * len(self._out_specs)

    def _arg_type(self, token: str) -> Any:
        """The C type of the argument descriptor `token` says."""
        if token in ARRAYS:
            return ctypes.c_void_p
        if token in DOUBLES:
            return ctypes.c_double
        if token in INTS or token.startswith(TOLD):
            return ctypes.c_int
        raise MachineError('C core %s: unsupported arg descriptor %r' % (self.name, token))

    def _returned(self) -> tuple[Any, tuple[tuple[tuple[int, ...], Any], ...]]:
        """(the C's return type, the shape and the dtype of each array it writes its answer to) as `returns` says."""
        import numpy as np
        returns = self.returns
        if returns in (None, 'none') or (isinstance(returns, str) and returns.startswith(GIVEN_BACK)):
            return None, ()
        if returns in DOUBLES:
            return ctypes.c_double, ()
        if returns in INTS:
            return ctypes.c_int, ()
        rows = [returns] if isinstance(returns, dict) and 'shape' in returns else returns
        if not isinstance(rows, (list, tuple)):
            raise MachineError('C core %s: unsupported return descriptor %r' % (self.name, returns))
        return None, tuple((tuple(int(d) for d in r['shape']), np.dtype(r.get('dtype', 'float64'))) for r in rows)

    def _laid(self, args):
        """(the C's arguments for `args`, the arrays they point into, [(an argument, its copy)] to be written back)."""
        import numpy as np
        c_vals, keep_alive, writeback = [], [], []
        pos = 0
        for token in self.arg_specs:
            if token.startswith('len:'):
                c_vals.append(int(len(args[int(token.split(':', 1)[1])])))
                continue
            if token.startswith('size:'):
                c_vals.append(int(np.asarray(args[int(token.split(':', 1)[1])]).size))
                continue
            val = args[pos]
            pos += 1
            if token in ARRAYS:
                dt = np.int32 if token == 'i32*' else np.float64
                arr = val if (isinstance(val, np.ndarray) and val.dtype == dt
                              and val.flags.c_contiguous) else np.ascontiguousarray(val, dtype=dt)
                if arr is not val and isinstance(val, np.ndarray) and val.flags.writeable:
                    writeback.append((val, arr))
                keep_alive.append(arr)
                c_vals.append(arr.ctypes.data)
            else:
                c_vals.append(float(val) if token in DOUBLES else int(val))
        return c_vals, keep_alive, writeback

    def __call__(self, *args):
        import numpy as np
        c_vals, _keep_alive, writeback = self._laid(args)
        outs = [np.empty(shape, dtype=dt) for shape, dt in self._out_specs]
        for out in outs:
            c_vals.append(out.ctypes.data)
        res = self.cfn(*c_vals)
        for orig, copy_arr in writeback:
            np.copyto(orig, copy_arr)
        if self._out_specs:
            return outs[0] if len(outs) == 1 else tuple(outs)
        if isinstance(self.returns, str) and self.returns.startswith(GIVEN_BACK):
            return args[int(self.returns.split(':', 1)[1])]
        if self.returns in DOUBLES:
            return float(res)
        if self.returns in INTS:
            return int(res)
        return None
