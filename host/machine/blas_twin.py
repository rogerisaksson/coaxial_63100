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
