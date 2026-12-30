"""The robot's own products and solves in numpy, wbc_fixed.h's twin: every machine's bits.

    from machine import blas_twin
    c = blas_twin.mm(a, b)   # dot, norm, solve, inv, cholesky, einsum: numpy's names and shapes

What holds the C (wbc_fixed.c, and tools/cores/blas_quick.c's einsum) to its bits (test_platform) and what
`machine.blas` falls back on where no compiler builds its extension. numpy's own products are its OpenBLAS's, whose kernels part their last bits between machines - Windows'
build and Linux's on one processor, x86-64's and arm64's - and its einsum sums in its processor's lanes, fused on an
Arm. Here each sum is from zero, its terms in their index's order, each product rounded then added: numpy's
elementwise operations alone, no fused multiply-add anywhere. A solve is LU with partial pivoting - the first largest
magnitude a column's pivot, rows swapped whole, each multiplier a quotient - then the substitution back; a Cholesky a
column at a time: the C's step for step.
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

#: numpy's own error where a solve finds no answer.
LinAlgError = np.linalg.LinAlgError


def _given(x):
    return np.asarray(x, dtype=np.float64)


def mm(a, b):
    """numpy's a @ b - a vector a row or a column, a stack broadcast as numpy broadcasts it -, each output the sum
    from zero of its terms in turn: a float of two vectors."""
    a, b = _given(a), _given(b)
    if not a.ndim or not b.ndim:
        raise ValueError('matmul: an operand of no dimension')
    row, col = a.ndim == 1, b.ndim == 1
    A, B = (a[None, :] if row else a), (b[:, None] if col else b)
    if A.shape[-1] != B.shape[-2]:
        raise ValueError('matmul: %s and %s do not meet' % (a.shape, b.shape))
    acc = np.zeros(np.broadcast_shapes(A.shape[:-2], B.shape[:-2]) + (A.shape[-2], B.shape[-1]))
    for k in range(A.shape[-1]):
        acc = acc + A[..., :, k:k + 1] * B[..., k:k + 1, :]
    acc = acc[..., 0, :] if row else acc
    acc = acc[..., 0] if col else acc
    return acc if acc.ndim else np.float64(acc)


def dot(a, b):
    """x @ y of two vectors (`mm`), a float."""
    return mm(a, b)


def norm(x):
    """np.linalg.norm(x) of no axis: the square root of the flattened x's dot with itself."""
    r = _given(x).ravel()
    return np.sqrt(mm(r, r))


def _pivot(column):
    """The pivot's place down a column: the first whose magnitude passes every one above it (a nan never does)."""
    at, big = 0, abs(float(column[0]))
    for i in range(1, len(column)):
        v = abs(float(column[i]))
        if v > big:
            at, big = i, v
    return at, big


def _gesv(a, b):
    """x of a x = b by LU with partial pivoting (b None the identity: the inverse); LinAlgError at a pivot of zero."""
    a = _given(a)
    if a.ndim != 2 or a.shape[0] != a.shape[1]:
        raise LinAlgError('a solve of a %s matrix: a square one alone' % (a.shape,))
    n = a.shape[0]
    lu = np.array(a, dtype=np.float64, order='C', copy=True)
    given = None if b is None else _given(b)
    if given is not None and (given.ndim not in (1, 2) or given.shape[0] != n):
        raise ValueError('solve: a %s matrix and a right side %s' % (a.shape, given.shape))
    vector = given is not None and given.ndim == 1
    x = np.eye(n) if given is None else np.array(given.reshape(n, -1), dtype=np.float64, order='C', copy=True)
    for k in range(n):
        at, big = _pivot(lu[k:, k])
        if big == 0.0:
            raise LinAlgError('Singular matrix')
        q = k + at
        if q != k:
            lu[[k, q]], x[[k, q]] = lu[[q, k]], x[[q, k]]
        f = lu[k + 1:, k] / lu[k, k]
        lu[k + 1:, k + 1:] = lu[k + 1:, k + 1:] - f[:, None] * lu[k, k + 1:]
        x[k + 1:] = x[k + 1:] - f[:, None] * x[k]
    for k in range(n - 1, -1, -1):
        x[k] = x[k] / lu[k, k]
        x[:k] = x[:k] - lu[:k, k][:, None] * x[k]
    return x[:, 0] if vector else x


def solve(a, b):
    """np.linalg.solve(a, b) of a square a and b (n,) or (n, k)."""
    return _gesv(a, b)


def inv(a):
    """np.linalg.inv(a): a's solve against the identity."""
    return _gesv(a, None)


def cholesky(a):
    """np.linalg.cholesky(a): the lower factor of a's lower triangle, zeros above; LinAlgError at a pivot not
    positive."""
    a = _given(a)
    if a.ndim != 2 or a.shape[0] != a.shape[1]:
        raise LinAlgError('a Cholesky of a %s matrix: a square one alone' % (a.shape,))
    x = np.tril(a)
    for k in range(len(x)):
        d = float(x[k, k])
        if not d > 0.0:
            raise LinAlgError('Matrix is not positive definite')
        x[k, k] = np.sqrt(x[k, k])
        x[k + 1:, k] = x[k + 1:, k] / x[k, k]
        col = x[k + 1:, k]
        x[k + 1:, k + 1:] = x[k + 1:, k + 1:] - np.tril(col[:, None] * col[None, :])
    return x


def summed_letters(spec):
    """(each operand's letters, the output's, the letters summed in the order they first stand) of an einsum."""
    ins, out = spec.replace(' ', '').split('->')
    ops = ins.split(',')
    summed = []
    for x in ''.join(ops):
        if x not in out and x not in summed:
            summed.append(x)
    if not summed or any(len(set(o)) != len(o) for o in ops):
        raise ValueError('einsum %r: a letter summed, none repeated in an operand' % spec)
    return ops, out, ''.join(summed)


def einsum(spec, *operands):
    """np.einsum of whole letters: each output's terms - its operands' products, left to right - in the order of the
    summed letters as they first stand, the last fastest, summed from zero in turn."""
    ops, out, summed = summed_letters(spec)
    full, sizes = out + summed, {}
    laid = [_given(x) for x in operands]
    for lets, x in zip(ops, laid):
        for letter, size in zip(lets, x.shape):
            sizes[letter] = size
    factors = [np.transpose(x, [lets.index(c) for c in full if c in lets]).reshape([sizes[c] if c in lets else 1 for c in full])
               for lets, x in zip(ops, laid)]
    terms = factors[0]
    for f in factors[1:]:
        terms = terms * f
    shape, inner = tuple(sizes[c] for c in out), tuple(sizes[c] for c in summed)
    terms = np.broadcast_to(terms, shape + inner).reshape(shape + (int(np.prod(inner)),))
    acc = np.zeros(shape)
    for k in range(terms.shape[-1]):
        acc = acc + terms[..., k]
    return acc


#: The most sweeps `eigh` makes; numpy's float64 resolution, `lstsq`'s default share of the largest pivot by it; the
#: largest tangent argument a rotation squares (the square of 1.3e154 overflows: past it half its reciprocal).
SWEEPS, EPS, THETA_BIG = 64, float(np.finfo(np.float64).eps), 1e150


def _reflect(a, k, tau, x, j0):
    """Reflector k of `a` (its column below row k, 1 at k) on `x`'s columns from j0, in place: each column's sum
    along it - its row k and the rest's pairwise sum, each column's products a contiguous run - times tau, taken
    down it."""
    v = np.ascontiguousarray(a[k + 1:, k])
    c = tau * (x[k, j0:] + np.sum(np.ascontiguousarray((v[:, None] * x[k + 1:, j0:]).T), axis=1))
    x[k, j0:] -= c
    x[k + 1:, j0:] -= v[:, None] * c[None, :]


def _factored(a):
    """(af, taus, perm) of a (m, n) copied: its columns pivoted - at each step the remaining one of the largest sum of
    squares (the first of equals, a nan the first) swapped in, the sums laid anew - and its reflectors below the
    diagonal as LAPACK's dlarfg lays them."""
    af = np.array(a, dtype=np.float64, order='C', copy=True)
    m, n = af.shape
    perm, taus = np.arange(n), np.zeros(min(m, n))
    for k in range(min(m, n)):
        tail = af[k:, k:]
        j = k + int(np.argmax(np.sum(np.ascontiguousarray((tail * tail).T), axis=1)))
        if j != k:
            af[:, [k, j]], perm[[k, j]] = af[:, [j, k]], perm[[j, k]]
        alpha, rest = float(af[k, k]), np.ascontiguousarray(af[k + 1:, k])
        xnorm2 = float(np.sum(rest * rest))
        if xnorm2 != 0.0:
            beta = -math.copysign(math.sqrt(alpha * alpha + xnorm2), alpha)
            taus[k] = (beta - alpha) / beta
            af[k, k], af[k + 1:, k] = beta, rest * (1.0 / (alpha - beta))
            _reflect(af, k, taus[k], af, k + 1)
    return af, taus, perm


def qrp(a):
    """(q, r, perm) of a (m, n): a[:, perm] = q r, q (m, m) orthogonal, r (m, n) upper, its diagonal's magnitudes
    falling (`_factored`), q the identity each reflector taken to from the last. numpy's elementwise operations and
    its pairwise sums alone - wbc_fx_qrp's bits, no LAPACK."""
    a = _given(a)
    if a.ndim != 2:
        raise LinAlgError('a pivoted QR of a %d-d array: a matrix alone' % a.ndim)
    af, taus, perm = _factored(a)
    q = np.eye(len(af))
    for k in range(len(taus) - 1, -1, -1):
        if taus[k] != 0.0:
            _reflect(af, k, taus[k], q, k)
    return q, np.triu(af), perm


def _rows(a, rcond, floor):
    """(q, r, perm, rank) of a (m, n): its rows through a pivoted QR of a' (`qrp`), the pivots past `rcond` (numpy's
    lstsq's eps max(m, n) where None) of the largest - or of `floor` where that is larger - its rank."""
    if a.ndim != 2:
        raise LinAlgError('a least squares of a %d-d array: a matrix alone' % a.ndim)
    q, r, perm = qrp(a.T)
    pivots = np.abs(np.diagonal(r))
    biggest = float(pivots[0]) if len(pivots) else 0.0
    cut = (EPS * max(a.shape) if rcond is None else rcond) * max(floor, biggest)
    return q, r, perm, int(np.sum(pivots > cut))


def null(a, rcond=None, floor=0.0) -> np.ndarray:
    """An orthonormal basis of a's null space, columns: q's past a's rank (`_rows`), wbc_fx_null's."""
    q, _r, _perm, rank = _rows(_given(a), rcond, floor)
    return q[:, rank:]


def _back(r, y):
    """x of r x = y, r (k, k) upper with no zero on its diagonal, y (k, p): each row from the last, its known terms
    summed from zero in turn."""
    x = np.zeros_like(y)
    for i in range(len(r) - 1, -1, -1):
        known = np.zeros(y.shape[1])
        for j in range(i + 1, len(r)):
            known = known + r[i, j] * x[j]
        x[i] = (y[i] - known) / r[i, i]
    return x


def lstsq(a, b, rcond=None, floor=0.0) -> tuple[np.ndarray, int, np.ndarray]:
    """(x, rank, null) of a (m, n): x the least-norm least squares of a x = b (b (m,) or (m, p)), a's rank and an
    orthonormal basis of its null space, columns (`_rows`): x in its rows' span, the pivots kept solved by a second
    pivoted QR whose reflectors are taken to b in turn - wbc_fx_lstsq's bits."""
    a = _given(a)
    q, r, perm, rank = _rows(a, rcond, floor)
    m, n = a.shape
    given = _given(b)
    if given.ndim not in (1, 2) or given.shape[0] != m:
        raise ValueError('lstsq: a %s matrix and a right side %s' % (a.shape, given.shape))
    rhs = np.array(given.reshape(m, -1)[perm], dtype=np.float64, order='C')
    x = np.zeros((n, rhs.shape[1]))
    if not rank:
        return (x[:, 0] if given.ndim == 1 else x), rank, q[:, rank:]
    lf, taus, p2 = _factored(r[:rank].T)
    for k in range(rank):
        if taus[k] != 0.0:
            _reflect(lf, k, taus[k], rhs, 0)
    w = np.zeros((rank, rhs.shape[1]))
    w[p2] = _back(lf[:rank, :rank], rhs[:rank])
    x = np.asarray(mm(q[:, :rank], w))
    return (x[:, 0] if given.ndim == 1 else x), rank, q[:, rank:]


def pinv(a, rcond=1e-15):
    """np.linalg.pinv(a) of a (m, n): the least-norm least squares of a against the identity (`lstsq`), the pivots
    past `rcond` of the largest kept - numpy's own default."""
    return lstsq(a, np.eye(len(_given(a))), rcond)[0]


def _turn(x, p, q, c, sn, rows):
    """Columns p and q of `x` turned by (c, sn) - its rows where `rows` -: each element's two products, rounded,
    then their difference or sum."""
    if rows:
        sp, sq = x[p, :].copy(), x[q, :].copy()
        x[p, :], x[q, :] = c * sp - sn * sq, sn * sp + c * sq
    else:
        sp, sq = x[:, p].copy(), x[:, q].copy()
        x[:, p], x[:, q] = c * sp - sn * sq, sn * sp + c * sq


def _sweep(s, v):
    """One sweep of `s` and its vectors `v`: each pair turned whose element is not negligible against its two on the
    diagonal, then set zero; whether any was turned."""
    turned, n = False, len(s)
    for p in range(n - 1):
        for q in range(p + 1, n):
            apq = float(s[p, q])
            if apq != 0.0 and abs(apq) > EPS * math.sqrt(abs(float(s[p, p]) * float(s[q, q]))):
                theta = (float(s[q, q]) - float(s[p, p])) / (2.0 * apq)
                t = (math.copysign(1.0, theta) / (abs(theta) + math.sqrt(theta * theta + 1.0))
                     if abs(theta) < THETA_BIG else 0.5 / theta)
                c = 1.0 / math.sqrt(t * t + 1.0)
                turned = True
                _turn(s, p, q, c, t * c, False)
                _turn(s, p, q, c, t * c, True)
                _turn(v, p, q, c, t * c, False)
            s[p, q] = s[q, p] = 0.0
    return turned


def eigh(a):
    """np.linalg.eigh(a): (w, v) of a finite symmetric a, its lower triangle read - w rising, v's columns their
    vectors, each's first element of its largest magnitude positive. Cyclic Jacobi, a sweep at a time until one
    turns nothing (`_sweep`), the order a stable sort's - wbc_fx_eigh's bits."""
    a = _given(a)
    if a.ndim != 2 or a.shape[0] != a.shape[1]:
        raise LinAlgError('an eigh of a %s matrix: a square one alone' % (a.shape,))
    n = len(a)
    s, v = np.tril(a) + np.tril(a, -1).T, np.eye(n)
    for _sweep_k in range(SWEEPS):
        if not _sweep(s, v):
            break
    w = np.diagonal(s).copy()
    order = np.argsort(w, kind='stable')
    w, v = w[order], v[:, order]
    lead = v[np.argmax(np.abs(v), axis=0), np.arange(n)]
    return w, v * np.where(lead < 0.0, -1.0, 1.0)
