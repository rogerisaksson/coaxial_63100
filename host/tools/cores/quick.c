/** quick.c - the robot's compiled parts' glue as an extension of this interpreter (tools.cores.quick):
 * a part's leaves walked and laid in its table, its C called, an array's data read - a call each. The host's
 * alone, against CPython's and numpy's headers: an array's layout read, none of numpy's arithmetic. None, True and
 * False are immortal (3.12 on): a result takes them as Py_RETURN_NONE does. */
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

static PyObject *laid(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if ((n == 2) && (PyType_Check(args[0]) != 0) && (PyArray_DescrCheck(args[1]) != 0))
  {
    Py_XDECREF(ndarray);
    Py_XDECREF(f64);
    ndarray = (PyTypeObject *)Py_NewRef(args[0]);
    f64 = (PyArray_Descr *)Py_NewRef(args[1]);
    out = Py_None;
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "laid(numpy.ndarray, numpy's float64)");
  }
  return out;
}

static PyObject *laid_pointer(PyObject *self, PyObject *const *args, Py_ssize_t n)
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

static PyObject *data(PyObject *self, PyObject *a)
{
  PyObject *out = NULL;

  (void)self;
  if ((ndarray != NULL) && (PyObject_TypeCheck(a, ndarray) != 0))
  {
    out = PyLong_FromVoidPtr(((PyArrayObject_fields *)a)->data);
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

static PyObject *context(PyObject *self, PyObject *const *args, Py_ssize_t n)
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
      held = !((row[ARG] < 0) || (row[KEY] < 0) || (row[DEPTH] < 0) || (row[DEPTH] > (nkeys - row[KEY]))
               || (row[SLOT] < 0) || (row[SLOT] >= nwords) || (row[PLACE] < 0) || (row[PLACE] >= nplaces)
               || (row[ND] > MAXD) || ((row[SCALAR] != 0) && (row[PLACE] >= nscalars)));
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

/* Leaf `row`'s flat `n` own doubles at its own block (`Bound.own`), a list of floats or a 1-d bool or integer array
 * cast in as numpy's `own[...] = a` casts it; 0 where it has none or `a` is not one of them. */
static int owned(const walk_t *w, const int64_t *row, PyObject *a)
{
  double                     *own = (double *)(uintptr_t)w->own_at[row[PLACE]];
  const PyArrayObject_fields *f = (const PyArrayObject_fields *)a;
  int                         laid_in = 0;

  if ((own == NULL) || (row[ND] != 1))
  {
    /* none of its own */
  }
  else if (PyList_CheckExact(a) != 0)
  {
    bool floats = PyList_GET_SIZE(a) == row[DIMS];
    for (Py_ssize_t i = 0; floats && (i < row[DIMS]); i++)
    {
      floats = PyFloat_Check(PyList_GET_ITEM(a, i)) != 0;
    }
    if (floats)
    {
      for (Py_ssize_t i = 0; i < row[DIMS]; i++)
      {
        own[i] = PyFloat_AS_DOUBLE(PyList_GET_ITEM(a, i));
      }
      laid_in = 1;
    }
  }
  else if ((Py_TYPE(a) != ndarray) || (f->nd != 1) || (f->dimensions[0] != row[DIMS])
           || ((f->flags & NPY_ARRAY_C_CONTIGUOUS) == 0) || ((f->flags & NPY_ARRAY_ALIGNED) == 0)
           || !PyArray_ISNBO(f->descr->byteorder))
  {
    return 0; /* an early exit: gcc's predictor holds the casts below hot, their loops vectorised, behind one */
  }
  else
  {
    switch (f->descr->type_num)
    {
      case NPY_BOOL:
        for (npy_intp i = 0; i < row[DIMS]; i++)
        {
          own[i] = (((const npy_bool *)f->data)[i] != 0U) ? 1.0 : 0.0;
        }
        laid_in = 1;
        break;
      case NPY_INT64:
        for (npy_intp i = 0; i < row[DIMS]; i++)
        {
          own[i] = (double)((const npy_int64 *)f->data)[i];
        }
        laid_in = 1;
        break;
      case NPY_INT32:
        for (npy_intp i = 0; i < row[DIMS]; i++)
        {
          own[i] = (double)((const npy_int32 *)f->data)[i];
        }
        laid_in = 1;
        break;
      default:
        break;
    }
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
    const PyArrayObject_fields *f = (const PyArrayObject_fields *)a;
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

static PyObject *walk(PyObject *self, PyObject *const *args, Py_ssize_t n)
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

Py_ssize_t quick_walked(const walk_t *w, PyObject *given, Py_ssize_t start)
{
  const int  listed = PyList_Check(given);
  bool       walking = start >= 0;
  Py_ssize_t out = -1;

  for (Py_ssize_t r = start; walking && (r < w->n); r++)
  {
    const int64_t   *row = &w->rows[r * WIDTH];
    const Py_ssize_t size = (listed != 0) ? PyList_GET_SIZE(given) : PyTuple_GET_SIZE(given);
    if ((row[ARG] >= 0) && (row[ARG] < size))
    {
      PyObject  *a = (listed != 0) ? PyList_GET_ITEM(given, row[ARG]) : PyTuple_GET_ITEM(given, row[ARG]);
      PyObject  *owned_a = NULL;
      Py_ssize_t why = 0;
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
            Py_XDECREF(owned_a);
            owned_a = NULL;
            why = err ? why_missed() : -1;
          }
        }
        else
        {
          x = PyObject_GetItem(a, key);
          Py_XDECREF(owned_a);
          owned_a = x;
          why = (x == NULL) ? why_missed() : 0;
        }
        if (x == NULL)
        {
          break;
        }
        a = x;
      }
      if (why == 0)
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
        if (done == 0)
        {
          out = r;
          walking = false;
        }
      }
      else
      {
        out = why;
        walking = false;
      }
    }
    else
    {
      walking = false;
    }
  }
  if (walking)
  {
    out = w->n;
  }
  return out;
}

static PyObject *call(PyObject *self, PyObject *const *args, Py_ssize_t n)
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
static PyObject *fast_pointer(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if ((n >= 1) && (n <= 2))
  {
    PyObject                   *obj = args[0];
    const PyArrayObject_fields *f = (const PyArrayObject_fields *)obj;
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

/* pointed(a, type_num): `a`'s first element's address where it is an ndarray in C's order, native, of that type
 * number - a laid struct's pointer, `tools.cores.wbc.pointer`'s check and read at once -; else None. */
static PyObject *pointed(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if (n == 2)
  {
    const long num = PyLong_AsLong(args[1]);
    if ((num != -1) || (PyErr_Occurred() == NULL))
    {
      out = Py_None;
      if (PyArray_Check(args[0]) != 0)
      {
        PyArrayObject *a = (PyArrayObject *)args[0];
        if (PyArray_IS_C_CONTIGUOUS(a) && PyArray_ISNOTSWAPPED(a) && (PyArray_DESCR(a)->type_num == num))
        {
          out = PyLong_FromVoidPtr(PyArray_DATA(a));
        }
      }
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "pointed(a, type_num)");
  }
  return out;
}

/* row_put(rows, idx, y, tau, ny, ntau): copy contiguous float64 `y` and `tau` into `rows[idx]`. */
static PyObject *row_put(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = Py_False;

  (void)self;
  if ((n == 6) && (ndarray != NULL))
  {
    const Py_ssize_t idx = PyLong_AsSsize_t(args[1]);
    const Py_ssize_t ny = PyLong_AsSsize_t(args[4]);
    const Py_ssize_t ntau = PyLong_AsSsize_t(args[5]);
    const PyArrayObject_fields *r = (const PyArrayObject_fields *)args[0];
    const PyArrayObject_fields *y = (const PyArrayObject_fields *)args[2];
    const PyArrayObject_fields *t = (const PyArrayObject_fields *)args[3];
    if ((PyErr_Occurred() != NULL) || (idx < 0) || (ny < 0) || (ntau < 0))
    {
      PyErr_Clear();
    }
    else if ((Py_TYPE(args[0]) == ndarray) && (Py_TYPE(args[2]) == ndarray) && (Py_TYPE(args[3]) == ndarray)
             && ((r->flags & NPY_ARRAY_C_CONTIGUOUS) != 0) && ((r->flags & NPY_ARRAY_WRITEABLE) != 0)
             && ((y->flags & NPY_ARRAY_C_CONTIGUOUS) != 0) && ((t->flags & NPY_ARRAY_C_CONTIGUOUS) != 0)
             && (r->descr->type_num == (int)NPY_DOUBLE) && (y->descr->type_num == (int)NPY_DOUBLE)
             && (t->descr->type_num == (int)NPY_DOUBLE) && PyArray_ISNBO(r->descr->byteorder)
             && PyArray_ISNBO(y->descr->byteorder) && PyArray_ISNBO(t->descr->byteorder) && (r->nd == 2)
             && (idx < r->dimensions[0]) && (ny <= r->dimensions[1]) && (ntau == (r->dimensions[1] - ny))
             && (y->nd == 1) && (y->dimensions[0] == ny) && (t->nd == 1) && (t->dimensions[0] == ntau))
    {
      char *dst = &r->data[(size_t)idx * (size_t)r->dimensions[1] * sizeof(double)];
      if (ny > 0)
      {
        (void)memmove(dst, y->data, (size_t)ny * sizeof(double));
      }
      if (ntau > 0)
      {
        (void)memmove(&dst[(size_t)ny * sizeof(double)], t->data, (size_t)ntau * sizeof(double));
      }
      out = Py_True;
    }
    else
    {
      /* not three such arrays: Python's */
    }
  }
  return out;
}

PyMODINIT_FUNC PyInit__quick(void);

PyMODINIT_FUNC PyInit__quick(void)
{
  static PyMethodDef methods[] = {
    {"laid", (PyCFunction)(void (*)(void))laid, METH_FASTCALL, "laid(numpy.ndarray, its float64): what a leaf is."},
    {"laid_pointer", (PyCFunction)(void (*)(void))laid_pointer, METH_FASTCALL,
     "laid_pointer(fallback, float64, int32, bool_): register fast pointer types and error fallback."},
    {"pointer", (PyCFunction)(void (*)(void))fast_pointer, METH_FASTCALL,
     "pointer(a[, dtype]): native C-ordered ndarray address, raising ValueError via fallback otherwise."},
    {"data", data, METH_O, "data(a): an ndarray's first element's address."},
    {"pointed", (PyCFunction)(void (*)(void))pointed, METH_FASTCALL,
     "pointed(a, type_num): its address where it is a native C-ordered ndarray of that type, else None."},
    {"row_put", (PyCFunction)(void (*)(void))row_put, METH_FASTCALL,
     "row_put(rows, idx, y, tau, ny, ntau): copy y and tau into rows[idx] where all three are C-contiguous float64."},
    {"context", (PyCFunction)(void (*)(void))context, METH_FASTCALL,
     "context(rows, n, keys, words, scalars, own_at, nwords, nscalars, nplaces): a walk laid once, its rows held."},
    {"walk", (PyCFunction)(void (*)(void))walk, METH_FASTCALL,
     "walk(args, context, start): n all laid, -1 a path not there, -2 another error, else the leaf Python lays."},
    {"call", (PyCFunction)(void (*)(void))call, METH_FASTCALL,
     "call(fn, solves, eight pointers): fn's int - 0 where it returns none -, the interpreter let go."},
    {"runner", (PyCFunction)(void (*)(void))quick_runner, METH_FASTCALL,
     "runner(...): a part's call laid once - its head, walk, C and result (quick_run.c)."},
    {"run", (PyCFunction)(void (*)(void))quick_run, METH_FASTCALL,
     "run(runner, args): the part's result, or its miss or slow where args are not as traced."},
    {"stepper", (PyCFunction)(void (*)(void))quick_stepper, METH_FASTCALL,
     "stepper(k, step, offsets, most, pointed, npointed, mu, keys, miss, singular): a step's call laid once."},
    {"step", (PyCFunction)(void (*)(void))quick_step, METH_FASTCALL,
     "step(stepper, k, b, s, ask): the step's answer (quick_step.c), or its miss."},
    {"missing", (PyCFunction)(void (*)(void))quick_missing, METH_FASTCALL,
     "missing(miss, slow): what a part's runner gives back where it misses, held for Part's calls (quick_part.c)."},
    {"given_ctx", (PyCFunction)(void (*)(void))quick_given_ctx, METH_FASTCALL,
     "given_ctx(offsets, reclined_rad, miss): modal.given layout laid once."},
    {"given", (PyCFunction)(void (*)(void))quick_given, METH_FASTCALL,
     "given(ctx, ...): modal.given in CPython C-API."},
    {"shielded", (PyCFunction)(void (*)(void))quick_shielded, METH_FASTCALL,
     "shielded(...): schema.shielded fast path in CPython C-API."},
    {"beside_fill", (PyCFunction)(void (*)(void))quick_beside_fill, METH_FASTCALL,
     "beside_fill(...): observer beside + _sense_mid gather in C."},
    {"held", (PyCFunction)(void (*)(void))quick_held, METH_FASTCALL,
     "held(...): emancipation.held fast path in C."},
    {"drives", (PyCFunction)(void (*)(void))quick_drives, METH_FASTCALL,
     "drives(...): motion.drives direct C call + dict sync."},
    {"told", (PyCFunction)(void (*)(void))quick_told, METH_FASTCALL,
     "told(...): motion._told array copies in C."},
    {"seat_f", (PyCFunction)(void (*)(void))quick_seat_f, METH_FASTCALL,
     "seat_f(contacts, borne, out): sum seat corner forces into out in C."},
    {"post", (PyCFunction)(void (*)(void))quick_post, METH_FASTCALL,
     "post(...): worker 1 kHz paired + averaged + drawn in one C call."},
    {"stalest", (PyCFunction)(void (*)(void))quick_stalest, METH_FASTCALL,
     "stalest(fn_ptr, passes): edge.held SIL bus stalest check in C."},
    {"field_due", (PyCFunction)(void (*)(void))quick_field_due, METH_FASTCALL,
     "field_due(tab, c_col, a_col, lo, hi, miss): field.due scan in C."},
    {"twist_step", (PyCFunction)(void (*)(void))quick_twist_step, METH_FASTCALL,
     "twist_step(...): se2.step_physical_twist + wbh_twist_step in C."},
    {"touch_step", (PyCFunction)(void (*)(void))quick_touch_step, METH_FASTCALL,
     "touch_step(...): touch.step + wbh_touch_step in C."},
    {"waits_backs", (PyCFunction)(void (*)(void))quick_waits_backs, METH_FASTCALL,
     "waits_backs(...): waits.backs + wbh_wait_backs in C."},
    {"surety", (PyCFunction)(void (*)(void))quick_surety, METH_FASTCALL,
     "surety(...): motion.surety + wbh_imp_surety in C."},
    {"em_step", (PyCFunction)(void (*)(void))quick_em_step, METH_FASTCALL,
     "em_step(...): emancipation.step in CPython C-API."},
    {"em_opened", (PyCFunction)(void (*)(void))quick_em_opened, METH_FASTCALL,
     "em_opened(...): emancipation.opened in CPython C-API."},
    {"somatic_asked", (PyCFunction)(void (*)(void))quick_somatic_asked, METH_FASTCALL,
     "somatic_asked(...): somatic.asked in CPython C-API."},
    {"unpack_overlay", (PyCFunction)(void (*)(void))quick_unpack_overlay, METH_FASTCALL,
     "unpack_overlay(dict, ov_r, ov_c, ov_ch, ov_k): unpack overlay dict straight into SoA buffers."},
    {"tty_lay", (PyCFunction)(void (*)(void))quick_tty_lay, METH_FASTCALL,
     "tty_lay(rows, width, bands, bounds, slots, sids, styles, spinner, glyph, key, ok, mark): a frame's cells."},
    {"tty_row", quick_tty_row, METH_O,
     "tty_row(line): a rendered line's (segments, text, backgrounds), its cells one each; None where it is not."},
    {"tty_runs", (PyCFunction)(void (*)(void))quick_tty_runs, METH_FASTCALL,
     "tty_runs(rows, row_off, r_at, r_end, r_key, segment, key_styles, style_for_key): a laid drawing's segments."},
    {"crt_scan", (PyCFunction)(void (*)(void))quick_crt_scan, METH_FASTCALL,
     "crt_scan(rows, free, stride, prof, nxt, max_trail, want_halo, width, cache, helps): a frame's trail and halo."},
    {NULL, NULL, 0, NULL}};
  static struct PyModuleDef quick = {PyModuleDef_HEAD_INIT, "_quick",
                                     "The robot's compiled parts' glue (tools.cores.quick).", -1,
                                     methods, NULL, NULL, NULL, NULL};
  PyObject                 *m = NULL;

  import_array();
  m = PyModule_Create(&quick);
  if ((m != NULL)
      && ((quick_part_ready(m) < 0) || (quick_run_ready() < 0) || (quick_law_ready() < 0) || (quick_tty_ready() < 0)
          || (quick_crt_ready() < 0)))
  {
    Py_CLEAR(m);
  }
  return m;
}
