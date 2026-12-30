/** blas_quick.h - what blas_quick.c's calls and blas_solved.c's share (tools.cores.blas_quick): numpy's ndarray as
 * this interpreter laid it, a float64 array C takes, Python's way with what it takes not. The host's alone. */
#ifndef BLAS_QUICK_H
#define BLAS_QUICK_H

#define PY_SSIZE_T_CLEAN
#include <Python.h>
#define NPY_NO_DEPRECATED_API NPY_2_0_API_VERSION
#define PY_ARRAY_UNIQUE_SYMBOL blas_quick_ARRAY_API
#include <numpy/arrayobject.h>

#include "quick_abi.h"
#include "wbc_blas.h"

/** `x` as C takes it: a float64 ndarray itself of one or two dimensions, each stride whole elements, its view into
 * *v (a vector's along s0, its s1 0) and its dimensions into d: 1 or 2, else 0. */
int bq_taken(PyObject *x, wbc_view_t *v, npy_intp d[2]);

/* What `bq_taken` answers for a matrix: its dimensions; a vector one, none where `x` is not as C takes it. */
#define BQ_MATRIX 2

/** A new float64 array of `nd` dimensions `dims`, or NULL. */
PyArrayObject *bq_made(int nd, npy_intp *dims);

/** `name` of all `n` args Python's way (`laid`'s other), or NULL with its error. */
PyObject *bq_elsewhere(const char *name, PyObject *const *args, Py_ssize_t n);

/** blas_solved.c's calls - the pivoted QR, the null space, the least squares, the pseudo-inverse, the eigensystem -
 * and the table's end. */
#define BQ_SOLVED 6
extern PyMethodDef bq_solved[BQ_SOLVED];

#endif
