/** quick.c - the robot's compiled parts' glue as an extension of this interpreter (tools.cores.quick):
 * a part's leaves walked and laid in its table, its C called, an array's data read - a call each. The host's
 * alone, against CPython's and numpy's headers: an array's layout read, none of numpy's arithmetic. None, True and
 * False are immortal (3.12 on): a result takes them as Py_RETURN_NONE does. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>
#include <string.h>

PyTypeObject    *quick_ndarray;
PyArray_Descr   *quick_f64;
static PyObject *py_pointer;
static PyObject *ty_f64;
static PyObject *ty_i32;
static PyObject *ty_bool;
#define ndarray quick_ndarray
#define f64 quick_f64

PyObject *quick_laid(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if ((n == 2) && (PyType_Check(args[0]) != 0) && (PyArray_DescrCheck(args[1]) != 0))
  {
    Py_XDECREF(ndarray);
    Py_XDECREF(f64);
    ndarray = quick_as_type(Py_NewRef(args[0]));
    f64 = quick_as_descr(Py_NewRef(args[1]));
    out = Py_None;
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "laid(numpy.ndarray, numpy's float64)");
  }
  return out;
}

PyObject *quick_laid_pointer(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if (n == 4)
  {
    Py_XSETREF(py_pointer, Py_NewRef(args[0]));
    Py_XSETREF(ty_f64, Py_NewRef(args[1]));
    Py_XSETREF(ty_i32, Py_NewRef(args[2]));
    Py_XSETREF(ty_bool, Py_NewRef(args[3]));
    out = Py_None;
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "laid_pointer(fallback, float64, int32, bool_)");
  }
  return out;
}

PyObject *quick_data(PyObject *self, PyObject *a)
{
  PyObject *out = NULL;

  (void)self;
  if ((ndarray != NULL) && (PyObject_TypeCheck(a, ndarray) != 0))
  {
    out = PyLong_FromVoidPtr(quick_arr_fields(a)->data);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "data(an ndarray)");
  }
  return out;
}

void quick_walk_release(const walk_t *w)
{
  if ((w != NULL) && (w->held != NULL))
  {
    for (Py_ssize_t r = 0; r < w->n; r++)
    {
      Py_CLEAR(w->held[r]);
    }
  }
}

static void dropped(PyObject *capsule)
{
  walk_t *w = PyCapsule_GetPointer(capsule, "quick.walk");

  if (w != NULL)
  {
    quick_walk_release(w);
    PyMem_Free(w->held);
    Py_XDECREF(w->keys);
    PyMem_Free(w->rows);
    PyMem_Free(w);
  }
}

/* The walk in a capsule that lets it go, its rows copied, its keys held; NULL where memory ran out. */
static PyObject *walk_laid(PyObject *keys, const int64_t *rows, Py_ssize_t count, uint64_t *words, double *scalars,
                           const uint64_t *own_at)
{
  const size_t slots = (size_t)((count > 0) ? count : 1);
  walk_t      *w = PyMem_Calloc(1, sizeof *w);
  PyObject    *capsule = NULL;

  if (w != NULL)
  {
    w->rows = PyMem_Malloc(slots * WIDTH * sizeof *w->rows);
    w->held = PyMem_Calloc(slots, sizeof *w->held);
  }
  if ((w != NULL) && (w->rows != NULL) && (w->held != NULL))
  {
    if (count > 0)
    {
      (void)memcpy(w->rows, rows, (size_t)count * WIDTH * sizeof *w->rows);
    }
    w->n = count;
    w->keys = Py_NewRef(keys);
    w->words = words;
    w->scalars = scalars;
    w->own_at = own_at;
    capsule = PyCapsule_New(w, "quick.walk", dropped);
    if (capsule == NULL)
    {
      Py_DECREF(w->keys);
      PyMem_Free(w->held);
      PyMem_Free(w->rows);
      PyMem_Free(w);
    }
  }
  else
  {
    if (w != NULL)
    {
      PyMem_Free(w->rows);
      PyMem_Free(w->held);
      PyMem_Free(w);
    }
    capsule = PyErr_NoMemory();
  }
  return capsule;
}

/* A walk's row within its keys, table, places and MAXD. */
static bool row_held(const int64_t *row, Py_ssize_t nkeys, Py_ssize_t nwords, Py_ssize_t nscalars, Py_ssize_t nplaces)
{
  return !((row[ARG] < 0) || (row[KEY] < 0) || (row[DEPTH] < 0) || (row[DEPTH] > (nkeys - row[KEY]))
           || (row[SLOT] < 0) || (row[SLOT] >= nwords) || (row[PLACE] < 0) || (row[PLACE] >= nplaces)
           || (row[ND] > MAXD) || ((row[SCALAR] != 0) && (row[PLACE] >= nscalars)));
}

PyObject *quick_context(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *capsule = NULL;

  (void)self;
  if ((n == 9) && (PyTuple_Check(args[2]) != 0))
  {
    const int64_t   *rows = PyLong_AsVoidPtr(args[0]);
    const Py_ssize_t count = PyLong_AsSsize_t(args[1]);
    uint64_t        *words = PyLong_AsVoidPtr(args[3]);
    double          *scalars = PyLong_AsVoidPtr(args[4]);
    const uint64_t  *own_at = PyLong_AsVoidPtr(args[5]);
    const Py_ssize_t nwords = PyLong_AsSsize_t(args[6]);
    const Py_ssize_t nscalars = PyLong_AsSsize_t(args[7]);
    const Py_ssize_t nplaces = PyLong_AsSsize_t(args[8]);
    const Py_ssize_t nkeys = PyTuple_GET_SIZE(args[2]);
    const bool       counted = (count == 0) || ((count > 0) && (rows != NULL));
    bool             held = counted && (PyErr_Occurred() == NULL);

    /* Each row held to what it indexes, once here: the walk reads its keys, table, scalars and blocks unchecked. */
    for (Py_ssize_t r = 0; held && (r < count); r++)
    {
      const int64_t *row = &rows[r * WIDTH];
      held = row_held(row, nkeys, nwords, nscalars, nplaces);
    }
    if (PyErr_Occurred() != NULL)
    {
      /* its exception stands */
    }
    else if (!counted)
    {
      PyErr_SetString(PyExc_ValueError, "context: a walk's rows, n of them");
    }
    else if (!held)
    {
      PyErr_SetString(PyExc_ValueError, "context: a row past its keys, its table, its places or MAXD");
    }
    else
    {
      capsule = walk_laid(args[2], rows, count, words, scalars, own_at);
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "context(rows, n, keys, words, scalars, own_at, nwords, nscalars, nplaces)");
  }
  return capsule;
}

/* `a` as a list of `n` floats into `own`: 1 where laid, 0 else. */
static int owned_list(double *own, Py_ssize_t n, PyObject *a)
{
  int  laid_in = 0;
  bool floats = PyList_GET_SIZE(a) == n;

  for (Py_ssize_t i = 0; floats && (i < n); i++)
  {
    floats = PyFloat_Check(PyList_GET_ITEM(a, i)) != 0;
  }
  if (floats)
  {
    for (Py_ssize_t i = 0; i < n; i++)
    {
      own[i] = PyFloat_AS_DOUBLE(PyList_GET_ITEM(a, i));
    }
    laid_in = 1;
  }
  return laid_in;
}

/* `a` as a 1-d bool or integer ndarray of `n` into `own`: 1 where laid, 0 else. */
static int owned_array(double *own, npy_intp n, PyObject *a)
{
  const PyArrayObject_fields *f = quick_arr_fields(a);
  int                         laid_in = 0;

  if ((Py_TYPE(a) != ndarray) || (f->nd != 1) || (f->dimensions[0] != n)
      || ((f->flags & NPY_ARRAY_C_CONTIGUOUS) == 0) || ((f->flags & NPY_ARRAY_ALIGNED) == 0)
      || !PyArray_ISNBO(f->descr->byteorder))
  {
    return 0; /* misra-deviation(15.5): gcc leaves conversion loops scalar without this early exit */
  }
  switch (f->descr->type_num)
  {
    case NPY_BOOL:
      for (npy_intp i = 0; i < n; i++)
      {
        own[i] = (((const npy_bool *)f->data)[i] != 0U) ? 1.0 : 0.0;
      }
      laid_in = 1;
      break;
    case NPY_INT64:
      for (npy_intp i = 0; i < n; i++)
      {
        own[i] = (double)((const npy_int64 *)f->data)[i];
      }
      laid_in = 1;
      break;
    case NPY_INT32:
      for (npy_intp i = 0; i < n; i++)
      {
        own[i] = (double)((const npy_int32 *)f->data)[i];
      }
      laid_in = 1;
      break;
    default:
      break;
  }
  return laid_in;
}

/* Leaf `row`'s flat `n` own doubles at `Bound.own`, a list of floats or 1-d bool/int array: 1 laid, 0 else. */
static int owned(const walk_t *w, const int64_t *row, PyObject *a)
{
  double *own = quick_f64_from_addr(w->own_at[row[PLACE]]);
  int     laid_in = 0;

  if ((own != NULL) && (row[ND] == 1))
  {
    laid_in = (PyList_CheckExact(a) != 0) ? owned_list(own, row[DIMS], a) : owned_array(own, row[DIMS], a);
  }
  return laid_in;
}

/* Leaf `row`'s `a` laid where it is a float of its own (Python's or numpy's), a float64 array of its shape in C's order
 * - numpy's float64 or an equal descriptor of its own, as an unpickled or a ctypes view's array has -, or what its own
 * block takes (`owned`); else 0, the leaf Python's (`Bound.leaf`). */
static int laid_leaf(const walk_t *w, const int64_t *row, PyObject *a)
{
  int done = 0;

  if ((row[SCALAR] != 0) && (PyFloat_Check(a) != 0))
  {
    w->scalars[row[PLACE]] = PyFloat_AS_DOUBLE(a);
    w->words[row[SLOT]] = w->own_at[row[PLACE]];
    done = 1;
  }
  else if (row[ND] >= 0)
  {
    const PyArrayObject_fields *f = quick_arr_fields(a);
    if ((Py_TYPE(a) != ndarray)
        || ((f->descr != f64) && !((f->descr->type_num == (int)NPY_DOUBLE) && PyArray_ISNBO(f->descr->byteorder))))
    {
      if (owned(w, row, a) != 0)
      {
        w->words[row[SLOT]] = w->own_at[row[PLACE]];
        done = 1;
      }
    }
    else if ((f->nd == row[ND]) && ((f->flags & NPY_ARRAY_C_CONTIGUOUS) != 0))
    {
      bool shaped = true;
      for (int d = 0; d < f->nd; d++)
      {
        if (f->dimensions[d] != row[DIMS + d])
        {
          shaped = false;
          break;
        }
      }
      if (shaped)
      {
        w->words[row[SLOT]] = (uint64_t)(uintptr_t)f->data;
        done = 1;
      }
    }
    else
    {
      /* Python's */
    }
  }
  else
  {
    /* Python's always */
  }
  return done;
}

PyObject *quick_walk(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if ((n == 3) && ((PyTuple_Check(args[0]) != 0) || (PyList_Check(args[0]) != 0)))
  {
    const walk_t    *w = PyCapsule_GetPointer(args[1], "quick.walk");
    const Py_ssize_t start = PyLong_AsSsize_t(args[2]);
    if ((w != NULL) && (start >= 0))
    {
      out = PyLong_FromSsize_t(quick_walked(w, args[0], start));
    }
    else if ((w == NULL) || (PyErr_Occurred() != NULL))
    {
      /* its exception stands */
    }
    else
    {
      PyErr_SetString(PyExc_ValueError, "walk: negative start");
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "walk(args - a tuple or a list -, context, start)");
  }
  return out;
}

/* Why a walk's step found nothing, its exception cleared: -1 a path not there, -2 another error. */
static Py_ssize_t why_missed(void)
{
  const bool missing = (PyErr_ExceptionMatches(PyExc_KeyError) != 0)
                       || (PyErr_ExceptionMatches(PyExc_IndexError) != 0)
                       || (PyErr_ExceptionMatches(PyExc_TypeError) != 0);

  PyErr_Clear();
  return missing ? -1 : -2;
}

/* Walk `row`'s `DEPTH` keys on `start`, returning leaf object (`*owned_a` holds new ref if any), NULL on stop (`*why`). */
static PyObject *walk_step(const walk_t *w, const int64_t *row, PyObject *start, PyObject **owned_a, Py_ssize_t *why)
{
  PyObject *a = start;

  for (int64_t p = 0; p < row[DEPTH]; p++)
  {
    PyObject *key = PyTuple_GET_ITEM(w->keys, row[KEY] + p);
    PyObject *x = NULL;

    if (PyDict_CheckExact(a) != 0)
    {
      x = PyDict_GetItemWithError(a, key);
      if (x == NULL)
      {
        const bool err = PyErr_Occurred() != NULL;

        Py_XDECREF(*owned_a);
        *owned_a = NULL;
        *why = err ? why_missed() : -1;
      }
    }
    else
    {
      x = PyObject_GetItem(a, key);
      Py_XDECREF(*owned_a);
      *owned_a = x;
      *why = (x == NULL) ? why_missed() : 0;
    }
    if (x == NULL)
    {
      a = NULL;
      break;
    }
    a = x;
  }
  return a;
}

/* Lay leaf `r`: true to continue, false to stop with `*out` (-1 miss, -2 error, `r` Python's leaf). */
static bool walk_row(const walk_t *w, Py_ssize_t r, PyObject *given, int listed, Py_ssize_t *out)
{
  const int64_t   *row = &w->rows[r * WIDTH];
  const Py_ssize_t size = (listed != 0) ? PyList_GET_SIZE(given) : PyTuple_GET_SIZE(given);
  bool             keep = false;

  if ((row[ARG] >= 0) && (row[ARG] < size))
  {
    PyObject  *a = (listed != 0) ? PyList_GET_ITEM(given, row[ARG]) : PyTuple_GET_ITEM(given, row[ARG]);
    PyObject  *owned_a = NULL;
    Py_ssize_t why = 0;

    a = walk_step(w, row, a, &owned_a, &why);
    if ((a != NULL) && (why == 0))
    {
      const int done = laid_leaf(w, row, a);

      if ((done != 0) && (owned_a != NULL) && (w->held != NULL))
      {
        Py_XSETREF(w->held[r], owned_a);
      }
      else
      {
        Py_XDECREF(owned_a);
      }
      keep = done != 0;
      *out = (done == 0) ? r : *out;
    }
    else
    {
      *out = why;
    }
  }
  return keep;
}

Py_ssize_t quick_walked(const walk_t *w, PyObject *given, Py_ssize_t start)
{
  const int  listed = PyList_Check(given);
  bool       walking = start >= 0;
  Py_ssize_t out = -1;

  for (Py_ssize_t r = start; walking && (r < w->n); r++)
  {
    walking = walk_row(w, r, given, listed, &out);
  }
  if (walking)
  {
    out = w->n;
  }
  return out;
}

PyObject *quick_call(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if (n == 10)
  {
    void *p[10];
    for (Py_ssize_t k = 0; k < n; k++)
    {
      p[k] = (args[k] == Py_None) ? NULL : PyLong_AsVoidPtr(args[k]);
    }
    if (PyErr_Occurred() == NULL)
    {
      if (p[0] != NULL)
      {
        int r = 0;
        Py_BEGIN_ALLOW_THREADS
        if (p[1] != NULL)
        {
          r = ((part_i)(uintptr_t)p[0])(p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9]);
        }
        else
        {
          ((part_v)(uintptr_t)p[0])(p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9]);
        }
        Py_END_ALLOW_THREADS
        out = PyLong_FromLong(r);
      }
      else
      {
        PyErr_SetString(PyExc_ValueError, "call: no function");
      }
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "call(fn, solves, eight pointers)");
  }
  return out;
}

/* pointer(a[, dtype]): `tools.cores.wbc.pointer` directly in C (fast path for float64, int32, bool_). */
PyObject *quick_fast_pointer(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if ((n >= 1) && (n <= 2))
  {
    PyObject                   *obj = args[0];
    const PyArrayObject_fields *f = quick_arr_fields(obj);
    bool                        fast = false;
    if ((ndarray != NULL) && (Py_TYPE(obj) == ndarray) && ((f->flags & NPY_ARRAY_C_CONTIGUOUS) != 0))
    {
      if ((n == 1) || (args[1] == ty_f64))
      {
        fast = (f->descr == f64) || ((f->descr->type_num == (int)NPY_DOUBLE) && PyArray_ISNBO(f->descr->byteorder));
      }
      else if (args[1] == ty_i32)
      {
        fast = (f->descr->type_num == (int)NPY_INT32) && PyArray_ISNBO(f->descr->byteorder);
      }
      else if (args[1] == ty_bool)
      {
        fast = f->descr->type_num == (int)NPY_BOOL;
      }
      else
      {
        /* another dtype: the fallback's */
      }
    }
    if (fast)
    {
      out = PyLong_FromVoidPtr(f->data);
    }
    else if (py_pointer != NULL)
    {
      out = (n == 1) ? PyObject_CallOneArg(py_pointer, obj)
                     : PyObject_CallFunctionObjArgs(py_pointer, obj, args[1], NULL);
    }
    else
    {
      PyErr_SetString(PyExc_ValueError, "pointer: fallback not registered");
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "pointer(a[, dtype])");
  }
  return out;
}
