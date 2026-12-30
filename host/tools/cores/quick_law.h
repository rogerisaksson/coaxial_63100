/** quick_law.h - the law's glue's array reads and copies (quick_law.c, quick_held.c). The host's alone. */
#ifndef QUICK_LAW_H
#define QUICK_LAW_H

#include "quick.h"

/* An array's doubles read in place: in C's order and aligned, one test of its flags. */
#define QUICK_LAID (NPY_ARRAY_C_CONTIGUOUS | NPY_ARRAY_ALIGNED)

/* `o`'s doubles in place, `min_size` of them at least, where it is a native ndarray of doubles whose flags hold all of
 * `laid`; NULL where not. */
static inline double *quick_f64_at(PyObject *o, Py_ssize_t min_size, int laid)
{
  const int                   array = (o != NULL) && (quick_ndarray != NULL) && (Py_TYPE(o) == quick_ndarray);
  const PyArrayObject_fields *f = (array != 0) ? quick_arr_fields(o) : NULL;
  const int                   whole = (f != NULL) && ((f->flags & laid) == laid) && (f->descr->type_num == (int)NPY_DOUBLE)
                    && PyArray_ISNBO(f->descr->byteorder);
  const int                   nd = (whole != 0) ? f->nd : 0;
  npy_intp                    sz = 1;

  for (int d = 0; d < nd; d++)
  {
    sz *= f->dimensions[d];
  }
  return ((whole != 0) && (sz >= min_size)) ? quick_arr_f64(quick_as_arr(o)) : NULL;
}

/* quick_cf64's and quick_wf64's reads, inlined where they are read. */
static inline const double *quick_cf64_at(PyObject *o, Py_ssize_t min_size)
{
  return quick_f64_at(o, min_size, QUICK_LAID);
}

static inline double *quick_wf64_at(PyObject *o, Py_ssize_t min_size)
{
  return quick_f64_at(o, min_size, QUICK_LAID | NPY_ARRAY_WRITEABLE);
}

/* `n` doubles of `src` copied into a new 1-D array, `r` by `c` of them into a new 2-D one; NULL on an error. */
PyObject *quick_f64_copy(const double *src, npy_intp n);
PyObject *quick_f64_copy2(const double *src, npy_intp r, npy_intp c);

#endif
