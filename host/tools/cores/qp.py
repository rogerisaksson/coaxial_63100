"""machine.stack.qp.solve in C (wbc_qp.c), its QR and its sums: bit for bit on every machine.

    x, held, u = qp.solve(H, g, A, b, warm=(), most=None)   # machine.stack.qp.solve's tuple; x None where none meets it
    Q, R = qp.qr(a)                                         # wbc_qr: machine.stack.qp.householder's bits, every machine's
    s = qp.npsum(a)                                         # wbc_np.h's npsum: numpy's pairwise sum of a run
"""
import ctypes
import functools
import threading
from typing import Any

import numpy as np

from tools.cores import held, wbc

#: How a solve ends short of its answer (wbc_qp.h): what is asked cannot be met, or numpy would raise.
UNMET, FAILED = 1, 2

_d, _i, _vp = ctypes.c_double, ctypes.c_int, ctypes.c_void_p
_F64, _I32 = np.float64, np.int32
_ZERO_1 = np.zeros(1, dtype=_F64)
_ZERO_I32 = np.zeros(1, dtype=_I32)
_EMPTY_F64 = np.zeros(0, dtype=_F64)
_qp_tls = threading.local()


@functools.lru_cache(maxsize=None)
def _typed():
    """The solve typed, its workspace count, and its BLAS dispatch address."""
    lib = wbc.library()
    lib.wbh_qp_work_len.argtypes = []
    lib.wbh_qp_work_len.restype = _i
    lib.wbh_qp_solve.argtypes = [_vp] * 5 + [_i, _i, _vp, _i, _i, _vp, _vp, _vp, _vp, _vp]
    lib.wbh_qp_solve.restype = _i
    return lib.wbh_qp_solve, int(lib.wbh_qp_work_len()), ctypes.addressof(held.blas())


def _run(a):
    """`a` as doubles in one run, itself where it is."""
    return a if type(a) is np.ndarray and a.dtype == _F64 and a.flags.c_contiguous and a.ndim == 1 else (
        np.ascontiguousarray(a, _F64).reshape(-1))


def _rows(a, shape):
    """`a` as doubles in C's order, `shape` its rows and columns, itself where it is."""
    return a if type(a) is np.ndarray and a.dtype == _F64 and a.flags.c_contiguous and a.shape == shape else (
        np.ascontiguousarray(a, _F64).reshape(shape))


def _state(work_len: int, need: int) -> list[Any]:
    """This thread's [how many rows act, its address, the rows, their multipliers, the workspace], the rows' room `need`."""
    state: list[Any] | None = getattr(_qp_tls, 'state', None)
    if state is None:
        nact = ctypes.c_int(0)
        state = _qp_tls.state = [nact, ctypes.byref(nact), np.zeros(128, dtype=_I32), np.zeros(128, dtype=_F64),
                                 np.empty(work_len, dtype=_F64)]
    if len(state[2]) < need <= 4096:
        state[2], state[3] = np.zeros(need, dtype=_I32), np.zeros(need, dtype=_F64)
    return state if need <= 4096 else [*state[:2], np.zeros(need, dtype=_I32), np.zeros(need, dtype=_F64), state[4]]


def solve(H, g, A, b, warm=(), most=None):
    """(x, the rows held, their multipliers) minimising 1/2 x'Hx + g'x with A x <= b, as `machine.stack.qp.solve`
    returns them (x None where none meets it); LinAlgError where numpy would raise."""
    g, b = _run(g), _run(b)
    n, m = len(g), len(b)
    h_rows = _rows(H, (n, n))
    a_rows, b_use = (_rows(A, (m, n)), b) if m else (np.zeros((1, n), dtype=_F64), _ZERO_1)
    nwarm = len(warm)
    rows = np.ascontiguousarray(list(warm), _I32) if nwarm else _ZERO_I32
    fn, work_len, blas_at = _typed()
    nact, nact_ref, act, u, work = _state(work_len, n + m + 1)
    x = np.zeros(n, dtype=_F64)
    nact.value = 0
    ptr = wbc.pointer
    got = fn(blas_at, ptr(h_rows), ptr(g), ptr(a_rows), ptr(b_use), n, m, ptr(rows, _I32), nwarm, int(most or 0),
             ptr(x), ptr(act, _I32), nact_ref, ptr(u), ptr(work))
    if got == FAILED:
        raise np.linalg.LinAlgError('wbc_qp_solve: numpy would raise')
    if got == UNMET:
        return None, (), _EMPTY_F64.copy()
    k = nact.value
    return x, tuple(act[:k].tolist()), u[:k].copy()


@functools.lru_cache(maxsize=None)
def _harness():
    """The QR and the sum typed."""
    lib = wbc.library()
    lib.wbh_qr_work_len.argtypes = []
    lib.wbh_qr_work_len.restype = _i
    lib.wbh_qr.argtypes = [_vp, _vp, _i, _i, _vp, _vp, _vp, _i]
    lib.wbh_qr.restype = _i
    lib.wbh_npsum.argtypes = [_vp, _i]
    lib.wbh_npsum.restype = _d
    return lib, int(lib.wbh_qr_work_len())


def qr(a):
    """(Q, R) of `a` (m, q), q <= m, by wbc_qr - the robot's own Householder in numpy's qr(a, 'complete')'s shapes -;
    None where it fails."""
    a = np.ascontiguousarray(a, float)
    m, q = a.shape
    Q, R = np.zeros((m, m)), np.zeros((m, q))
    lib, nwork = _harness()
    qr_work = getattr(_qp_tls, 'qr_work', None)
    need = max(nwork, m * q + m + q)
    if qr_work is None or len(qr_work) < need:
        qr_work = np.empty(need, dtype=_F64)
        _qp_tls.qr_work = qr_work
    got = lib.wbh_qr(ctypes.addressof(held.blas()), wbc.address(a), m, q, wbc.address(Q), wbc.address(R),
                     wbc.address(qr_work), len(qr_work))
    return None if got else (Q, R)


def npsum(a):
    """numpy's pairwise sum of the run `a`, in C (wbc_np.h's npsum)."""
    a = np.ascontiguousarray(a, float).reshape(-1)
    buf = a if a.size else _ZERO_1
    lib, _nwork = _harness()
    return float(lib.wbh_npsum(wbc.address(buf), int(a.size)))
