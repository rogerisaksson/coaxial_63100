/** quick_abi.h - centralized CPython and NumPy C-API typed pointer conversions for quick*.c.
 * Keeps CPython/NumPy ABI casts (MISRA 11.3-11.6) in one audited header instead of scattering
 * raw casts across every quick*.c translation unit. Host-only. */
#ifndef QUICK_ABI_H
#define QUICK_ABI_H

#include <stdint.h>

static inline PyArrayObject *quick_as_arr(PyObject *o)
{
  return (PyArrayObject *)o;
}

static inline const PyArrayObject_fields *quick_arr_fields(const PyObject *o)
{
  return (const PyArrayObject_fields *)o;
}

static inline PyObject *quick_as_obj(void *o)
{
  return (PyObject *)o;
}

static inline PyTypeObject *quick_as_type(PyObject *o)
{
  return (PyTypeObject *)o;
}

static inline PyArray_Descr *quick_as_descr(PyObject *o)
{
  return (PyArray_Descr *)o;
}

static inline double *quick_arr_f64(PyArrayObject *a)
{
  return (double *)PyArray_DATA(a);
}

static inline const double *quick_arr_cf64(PyArrayObject *a)
{
  return (const double *)PyArray_DATA(a);
}

static inline int64_t *quick_arr_i64(PyArrayObject *a)
{
  return (int64_t *)PyArray_DATA(a);
}

static inline npy_intp *quick_arr_intp(PyArrayObject *a)
{
  return (npy_intp *)PyArray_DATA(a);
}

static inline npy_bool *quick_arr_bool(PyArrayObject *a)
{
  return (npy_bool *)PyArray_DATA(a);
}

static inline void *quick_from_addr(uint64_t addr)
{
  return (void *)(uintptr_t)addr;
}

static inline double *quick_f64_from_addr(uint64_t addr)
{
  return (double *)(uintptr_t)addr;
}

static inline void *quick_unconst_f64(const double *p)
{
  return (void *)(uintptr_t)p;
}

#endif
