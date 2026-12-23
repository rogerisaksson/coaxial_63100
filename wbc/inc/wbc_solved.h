/** wbc_solved.h - the robot's own least squares and eigensystems (wbc_solved.c): one set of bits everywhere.

    A pivoted Householder QR, a null space, the least-norm least squares, a pseudo-inverse and a symmetric
    eigensystem in numpy.linalg's shapes, each sum numpy's pairwise one of a contiguous run (npsum) or a product's
    from zero in turn (wbc_fx_matmul): no LAPACK, no contraction - machine.blas_twin's step for step. Portable C11, the
    host's alone, no allocation. */
#ifndef WBC_SOLVED_H
#define WBC_SOLVED_H

#include "wbc_blas.h"

/** The doubles `wbc_fx_qrp` of an (m, n) matrix works in. */
int wbc_fx_qrp_work(int m, int n);

/** a (m, n) view's pivoted QR: a[:, perm] = q r, q (m, m) and r (m, n) C-ordered, r upper with its diagonal's
    magnitudes falling - at each step the remaining column of the largest sum of squares (the first of equals, a nan
    the first) swapped in, a reflector as LAPACK's dlarfg lays it, each sum numpy's pairwise (npsum). `work`
    wbc_fx_qrp_work(m, n) doubles. */
void wbc_fx_qrp(wbc_view_t a, int m, int n, double *q, double *r, int *perm, double *work);

/** The doubles `wbc_fx_lstsq` of an (m, n) matrix and p right sides works in (`wbc_fx_null` too, p 0), beside its m
    + min(m, n) ints. */
int wbc_fx_lstsq_work(int m, int n, int p);

/** a (m, n) view's rows through the pivoted QR of its transpose: its rank - the pivots past `rcond` of the largest
    (eps max(m, n) where `rcond` is negative, numpy's lstsq's), or of `floor` where that is larger - and an
    orthonormal basis of its null space, `null` (n, n - rank) C-ordered. `work` wbc_fx_lstsq_work(m, n, 0) doubles,
    `iwork` m ints. */
int wbc_fx_null(wbc_view_t a, int m, int n, double rcond, double floor_, double *null, double *work, int *iwork);

/** The least-norm least squares x (n, p) C-ordered of a (m, n) x = b (m, p), b's `at` NULL the identity (a
    pseudo-inverse), and a's null space as `wbc_fx_null` lays it: x in a's rows' span, the pivots kept solved by a
    second pivoted QR whose reflectors are taken to b in turn: a's rank. `work` wbc_fx_lstsq_work(m, n, p) doubles,
    `iwork` m + min(m, n) ints. */
int wbc_fx_lstsq(wbc_view_t a, wbc_view_t b, int m, int n, int p, double rcond, double floor_, double *x, double *null,
                 double *work, int *iwork);

/** The doubles `wbc_fx_eigh` of an (n, n) matrix works in. */
int wbc_fx_eigh_work(int n);

/** numpy.linalg.eigh of a (n, n) view's lower triangle: w (n) rising, v (n, n) C-ordered its vectors in columns, each
    column's first element of the largest magnitude positive. Cyclic Jacobi - each pair (p, q) in turn a sweep at a
    time, its rotation's tangent of its elements, until a sweep finds every element off the diagonal negligible
    against its two on it; a finite a. `work` wbc_fx_eigh_work(n) doubles. */
void wbc_fx_eigh(wbc_view_t a, int n, double *w, double *v, double *work);

#endif
