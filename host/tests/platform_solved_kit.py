"""The robot's own linalg for test_platform: what is left on numpy's library, its least squares.

The robot's code's calls on numpy's library counted by package (`tools.cores.blas_calls`) against what is laid
(platform_laid.NUMPY_PRODUCTS); its pivoted QR, least squares, pseudo-inverse and symmetric eigensystem
(`machine.blas`: wbc_solved.c, its twin's bits) against LAPACK's on seeded shapes, their bits one digest; and its
pairwise sum and its stack's QR beside numpy's sum and their twin."""
import numpy as np

from machine import blas, sown
from platform_laid import NUMPY_PRODUCTS
from tools.cores import blas_calls


def numpys_own_blas_is_called_no_more(report):
    """The robot's code's products, solves and numpy.linalg calls on numpy's own OpenBLAS (`tools.cores.blas_calls`:
    `@`, np.dot, np.einsum, every numpy.linalg function, an array's dot), by package, and its cores laid on numpy's
    library: none where the code has moved to its own, no more than laid where it has not yet - a new one is
    written with `machine.blas`."""
    found = blas_calls.counted()
    left = blas_calls.totals(found)
    over = ['%s %d, laid %d: %s' % (where, n, NUMPY_PRODUCTS.get(where, 0), ', '.join(sorted(found[where])[:6]))
            for where, n in sorted(left.items()) if n > NUMPY_PRODUCTS.get(where, 0)]
    report.check("no product, solve or linalg call on numpy's OpenBLAS but those laid", not over,
                 '; '.join(over[:3]) or '%d left in %s' % (sum(left.values()), ', '.join(sorted(left))))
    under = ['%s %d of %d' % (where, left.get(where, 0), n) for where, n in sorted(NUMPY_PRODUCTS.items())
             if left.get(where, 0) < n]
    report.check('what is laid is what is left: a call that moved is taken off', not under, '; '.join(under) or 'each as laid')


def least_squares_and_eigensystems(report, rng):
    """The robot's own pivoted QR, least squares, pseudo-inverse and symmetric eigensystem (`machine.blas`, its twin's):
    on seeded shapes to 9 by 9, a dependent row among them, each within a few units of numpy's LAPACK - the same
    rank, its null space annihilated and orthonormal, the eigenvalues rising: their outputs, for the digest."""
    out, worst, ranks = [], 0.0, 0
    for k in range(240):
        m, n = 1 + k % 9, 1 + (k // 9) % 9
        a = sown.uniform(rng, -1.0, 1.0, (m, n))
        if k % 3 == 0 and m > 1:
            a[-1] = 2.0 * a[0]
        b = sown.uniform(rng, -1.0, 1.0, m)
        x, rank, null = blas.lstsq(a, b)
        q, r, perm = blas.qrp(a)
        s = sown.uniform(rng, -1.0, 1.0, (n, n))
        w, v = blas.eigh(s + s.T)
        p = blas.pinv(a)
        ranks += int(rank != np.linalg.matrix_rank(a))
        worst = max(worst, float(np.abs(x - np.linalg.lstsq(a, b, rcond=None)[0]).max()),
                    float(np.abs(p - np.linalg.pinv(a)).max()) / max(1.0, float(np.abs(p).max())),
                    float(np.abs(w - np.linalg.eigvalsh(s + s.T)).max()), float(np.abs(q @ r - a[:, perm]).max()),
                    float(np.abs(a @ null).max()) if null.size else 0.0,
                    float(np.abs(null.T @ null - np.eye(null.shape[1])).max()) if null.size else 0.0,
                    float(np.abs((s + s.T) @ v - v * w).max()))
        out += [x.ravel(), q.ravel(), r.ravel(), perm.astype(float), p.ravel(), w, v.ravel()]
    report.check("the robot's least squares, QR, pseudo-inverse and eigensystem are LAPACK's within 1e-12, every rank",
                 worst < 1e-12 and ranks == 0, 'worst %.1e, %d ranks apart' % (worst, ranks))
    return out


def sums_and_qr(report, rng):
    """The robot's pairwise sum (npsum) beside numpy's at every length to 1100, a run and a row of a block; its QR
    (wbc_qr) beside its twin (machine.stack.qp.householder) on every shape to 24 by 24 and on a zero, a repeated and a
    scaled column: the same bits, Q orthogonal and QR its matrix within 8 m units; their outputs, for the digest."""
    from machine.stack import qp as twin
    from tools.cores import qp
    runs = [sown.uniform(rng, -1.0, 1.0, n) * sown.uniform(rng, 0.5, 2.0) for n in range(1101)]
    block = np.ascontiguousarray(sown.uniform(rng, -1.0, 1.0, (9, 300)))
    apart = sum(qp.npsum(r) != float(np.sum(r)) for r in runs) + int(np.sum(np.array([qp.npsum(row) for row in block])
                                                                         != np.sum(block, axis=1)))
    report.check("the robot's pairwise sum is numpy's: every length to 1100 and a block's rows", apart == 0,
                 '%d apart' % apart)
    shapes = [sown.uniform(rng, -1.0, 1.0, (m, q)) for m in range(1, 25) for q in range(1, m + 1)]
    edge = sown.uniform(rng, -1.0, 1.0, (12, 6))
    edge[:, 1], edge[:, 3], edge[:, 4], edge[:, 5] = 0.0, edge[:, 2], edge[:, 4] * 1e150, edge[:, 5] * 1e-150
    out, unlike, worst = [], 0, 0.0
    for a in shapes + [edge]:
        got, (tq, tr) = qp.qr(a), twin.householder(a)
        if got is None:
            unlike += 1
            continue
        cq, cr = got
        unlike += int(not (np.array_equal(cq.view(np.uint64), tq.view(np.uint64)) and np.array_equal(cr.view(np.uint64), tr.view(np.uint64))))
        m, scale = a.shape[0], float(np.abs(a).max())
        worst = max(worst, float(np.abs(cq.T @ cq - np.eye(m)).max()) / (m * 2.0 ** -52),
                    float(np.abs((cq @ cr - a) / np.maximum(np.abs(a).max(axis=0), 1e-300)).max()) / (m * 2.0 ** -52) if scale else 0.0)
        out += [cq.ravel(), cr.ravel()]
    report.check("the robot's QR in C is its twin's bits on %d shapes, Q orthogonal and QR its matrix within 8 m units"
                 % (len(shapes) + 1), unlike == 0 and worst <= 8.0, '%d unlike, worst %.2f m units' % (unlike, worst))
    return out + [np.array([qp.npsum(r) for r in runs])]
