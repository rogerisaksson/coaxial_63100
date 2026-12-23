/** wbc_fixed.h - the robot's own products and solves in one fixed order (wbc_fixed.c): one set of bits everywhere.

    Each sum is from zero, its terms in their index's order, each product rounded and then added: no sum is split
    across vector lanes, so the lanes of any vector unit - AVX2's, AVX-512's, NEON's, SVE2's, SME2's - run across
    outputs and give the scalar loop's bits. A solve is LU with partial pivoting, unblocked, a Cholesky unblocked:
    each element's updates in turn. Nothing contracted and no other order anywhere: every operation is one of IEEE
    754's own, as the numpy twin (machine.blas_twin) computes it. Portable C11, the host's alone. */
#ifndef WBC_FIXED_H
#define WBC_FIXED_H

#include "wbc_blas.h"

/** The robot's own kernels as the cores take them: a wbc_blas_t with `own` set and no routine of numpy's, its
    einsums in the order of a sum from zero (tools.cores.orders.ORDERS's 'seq'). */
extern const wbc_blas_t wbc_blas_own;

/** The sum from zero of a[k sa] b[k sb], k in turn. */
double wbc_fx_dot(const double *a, ptrdiff_t sa, const double *b, ptrdiff_t sb, int n);

/** a (m, n) @ b (n, p), views at any strides, into o at its strides (o_m, o_p) - a vector's missing one 0: each
    output the sum `wbc_fx_dot` lays down its row of a and its column of b. o overlaps neither. */
void wbc_fx_matmul(wbc_view_t a, wbc_view_t b, double *o, ptrdiff_t o_m, ptrdiff_t o_p, int m, int n, int p);

/** linalg.solve(a, b) of a (n, n) and b (n, nrhs) views - b's `at` NULL its identity, linalg.inv(a) - into x (n,
    nrhs) C-ordered: LU of a copy with partial pivoting (the first largest magnitude a column's pivot, rows swapped
    whole), each multiplier a quotient, then the substitution back: 0, or 1 where a pivot is exactly zero (numpy's
    LinAlgError; x nan). `work` n n doubles. */
int wbc_fx_solve(wbc_view_t a, wbc_view_t b, int n, int nrhs, double *x, double *work);

/** linalg.cholesky(a) of a (n, n) view's lower triangle into x (n, n) C-ordered, zeros above: a column at a time, its
    pivot's square root, the column below divided by it, the rest less each product in turn: 0, or 1 where a pivot is
    not positive (numpy's LinAlgError; x nan). `work` n doubles. */
int wbc_fx_potrf(wbc_view_t a, int n, double *x, double *work);

#endif
