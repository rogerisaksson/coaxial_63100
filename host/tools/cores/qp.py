"""machine.stack.qp.solve in C (wbc_qp.c), its QR and its sums: bit for bit on an exact host.

    x, held, u = qp.solve(H, g, A, b, warm=(), most=None)   # machine.stack.qp.solve's tuple; x None where none meets it
    Q, R = qp.qr(a)                                         # wbc_qr: machine.stack.qp.householder's bits, every machine's
    s = qp.npsum(a)                                         # wbc_np.h's npsum: numpy's pairwise sum of a run
"""
import ctypes
import functools

import numpy as np

from tools.cores import held, wbc

_d, _i, _vp = ctypes.c_double, ctypes.c_int, ctypes.c_void_p
_F64, _I32 = np.float64, np.int32
_ZERO_1 = np.zeros(1, dtype=_F64)
_ZERO_I32 = np.zeros(1, dtype=_I32)
_EMPTY_F64 = np.zeros(0, dtype=_F64)
_NACT = ctypes.c_int(0)
_NACT_REF = ctypes.byref(_NACT)
_SCRATCH = [np.zeros(128, dtype=_I32), np.zeros(128, dtype=_F64)]


@functools.lru_cache(maxsize=None)
def _typed():
    """The solve typed and its BLAS dispatch address."""
    lib = wbc.library()
    lib.wbh_qp_solve.argtypes = [_vp] * 5 + [_i, _i, _vp, _i, _i, _vp, _vp, _vp, _vp]
    lib.wbh_qp_solve.restype = _i
    return lib.wbh_qp_solve, ctypes.addressof(held.blas())


def solve(H, g, A, b, warm=(), most=None):
    """(x, the rows held, their multipliers) minimising 1/2 x'Hx + g'x with A x <= b, as `machine.stack.qp.solve`
    returns them (x None where none meets it); LinAlgError where numpy would raise."""
    if type(g) is not np.ndarray or g.dtype != _F64 or not g.flags.c_contiguous or g.ndim != 1:
        g = np.ascontiguousarray(g, _F64).reshape(-1)
    if type(b) is not np.ndarray or b.dtype != _F64 or not b.flags.c_contiguous or b.ndim != 1:
        b = np.ascontiguousarray(b, _F64).reshape(-1)
    n, m = len(g), len(b)
    if type(H) is not np.ndarray or H.dtype != _F64 or not H.flags.c_contiguous or H.shape != (n, n):
        H = np.ascontiguousarray(H, _F64).reshape(n, n)
    if m:
        if type(A) is not np.ndarray or A.dtype != _F64 or not A.flags.c_contiguous or A.shape != (m, n):
            A = np.ascontiguousarray(A, _F64).reshape(m, n)
        b_use = b
    else:
        A = np.zeros((1, n), dtype=_F64)
        b_use = _ZERO_1
    nwarm = len(warm)
    rows = np.ascontiguousarray(list(warm), _I32) if nwarm else _ZERO_I32
    need = n + m + 1
    if need <= 4096:
        if len(_SCRATCH[0]) < need:
            _SCRATCH[0] = np.zeros(need, dtype=_I32)
            _SCRATCH[1] = np.zeros(need, dtype=_F64)
        act, u = _SCRATCH[0], _SCRATCH[1]
    else:
        act, u = np.zeros(need, dtype=_I32), np.zeros(need, dtype=_F64)
    x = np.zeros(n, dtype=_F64)
    _NACT.value = 0
    fn, blas_at = _typed()
    ptr = wbc.pointer
    got = fn(blas_at, ptr(H), ptr(g), ptr(A), ptr(b_use), n, m, ptr(rows, _I32), nwarm, int(most or 0),
             ptr(x), ptr(act, _I32), _NACT_REF, ptr(u))
    if got == 2:
        raise np.linalg.LinAlgError('wbc_qp_solve: numpy would raise')
    if got == 1:
        return None, (), _EMPTY_F64.copy()
    k = _NACT.value
    return x, tuple(act[:k].tolist()), u[:k].copy()


@functools.lru_cache(maxsize=None)
def _harness():
    """The QR and the sum typed."""
    lib = wbc.library()
    lib.wbh_qr.argtypes = [_vp, _vp, _i, _i, _vp, _vp]
    lib.wbh_qr.restype = _i
    lib.wbh_npsum.argtypes = [_vp, _i]
    lib.wbh_npsum.restype = _d
    return lib


def qr(a):
    """(Q, R) of `a` (m, q), q <= m, by wbc_qr - the robot's own Householder in numpy's qr(a, 'complete')'s shapes -;
    None where it fails."""
    a = np.ascontiguousarray(a, float)
    m, q = a.shape
    Q, R = np.zeros((m, m)), np.zeros((m, q))
    got = _harness().wbh_qr(ctypes.addressof(held.blas()), wbc.address(a), m, q, wbc.address(Q), wbc.address(R))
    return None if got else (Q, R)


def npsum(a):
    """numpy's pairwise sum of the run `a`, in C (wbc_np.h's npsum)."""
    a = np.ascontiguousarray(a, float).reshape(-1)
    return float(_harness().wbh_npsum(wbc.address(a if a.size else np.zeros(1)), int(a.size)))
