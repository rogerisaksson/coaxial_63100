/** quick_run.c - a compiled part's call in one C call (tools.cores.quick's runner): its head's checks (glue.head),
 * its leaves' walk (quick.c's) - a leaf of another layout handed to its Bound's `leaf` -, its C, and its result's
 * views of its output block (glue.maker), its Bound's `last` set; its miss, or its slow where Python's walk must
 * say why. No float is touched but a bool one's `!= 0.0`: the same objects Python's glue makes. The host's alone. */
#define NO_IMPORT_ARRAY
#include "quick_run_path.h"
#include <numpy/arrayscalars.h>

#include <string.h>

/* Whether two arrays are contiguous, of one type and in the machine's byte order. */
static bool alike(const PyArrayObject_fields *fa, const PyArrayObject_fields *fv)
{
  return ((fa->flags & NPY_ARRAY_C_CONTIGUOUS) != 0) && ((fv->flags & NPY_ARRAY_C_CONTIGUOUS) != 0)
         && (fa->descr->type_num == fv->descr->type_num) && PyArray_ISNBO(fa->descr->byteorder)
         && PyArray_ISNBO(fv->descr->byteorder);
}

/* Whether two arrays of one type and shape, `size` numbers each, hold the same: 1, 0 not, -1 a type not read here. */
static int same_numbers(const PyArrayObject_fields *fa, const PyArrayObject_fields *fv, npy_intp size)
{
  const unsigned char *ba = (const unsigned char *)fa->data;
  const unsigned char *bv = (const unsigned char *)fv->data;
  int                  eq = 1;

  switch (fa->descr->type_num)
  {
    case NPY_DOUBLE:
    {
      const double *da = quick_fields_cf64(fa);
      const double *dv = quick_fields_cf64(fv);

      for (npy_intp i = 0; (eq == 1) && (i < size); i++)
      {
        eq = (da[i] != dv[i]) ? 0 : 1;
      }
      break;
    }
    case NPY_INT64:
      eq = (memcmp(ba, bv, (size_t)size * sizeof(npy_int64)) == 0) ? 1 : 0;
      break;
    case NPY_INT32:
      eq = (memcmp(ba, bv, (size_t)size * sizeof(npy_int32)) == 0) ? 1 : 0;
      break;
    case NPY_BOOL:
      eq = (memcmp(ba, bv, (size_t)size * sizeof(npy_bool)) == 0) ? 1 : 0;
      break;
    default:
      eq = -1;
      break;
  }
  return eq;
}

/* Two arrays of one type: 1 equal in shape and numbers, 0 not, -1 a type not read here. */
static int alike_equal(const PyArrayObject_fields *fa, const PyArrayObject_fields *fv)
{
  npy_intp size = 1;
  bool     shaped = fa->nd == fv->nd;

  for (int d = 0; shaped && (d < fa->nd); d++)
  {
    shaped = fa->dimensions[d] == fv->dimensions[d];
    size *= fa->dimensions[d];
  }
  return (shaped && (size != 0)) ? same_numbers(fa, fv, size) : (shaped ? 1 : 0);
}

/* Pure-C fast path for np.array_equal on native C-contiguous same-dtype ndarrays: 1 equal, 0 differ, -1 fallback. */
static int fast_array_equal(PyObject *a, PyObject *v)
{
  const PyArrayObject_fields *fa = quick_arr_fields(a);
  const PyArrayObject_fields *fv = quick_arr_fields(v);
  const bool native = (quick_ndarray != NULL) && (Py_TYPE(a) == quick_ndarray) && (Py_TYPE(v) == quick_ndarray);

  return (native && alike(fa, fv)) ? alike_equal(fa, fv) : -1;
}

/* As a test of glue.head ends: 1 as traced on, 0 not where `differ` says so or its try takes the error, -1 else. */
static int traced(int differ)
{
  int fits = (differ == 0) ? 1 : 0;

  if ((differ < 0) && !caught())
  {
    fits = -1;
  }
  return fits;
}

/* Constant `i` of the body as traced: 1, 0 not, -1 an error not its try's. */
static int const_traced(const run_t *r, Py_ssize_t i)
{
  PyObject *pair = PyTuple_GET_ITEM(r->consts, i);
  PyObject *got = PyObject_GetAttr(r->body, PyTuple_GET_ITEM(pair, 0));
  int       differ = -1;

  if (got != NULL)
  {
    differ = (got == PyTuple_GET_ITEM(pair, 1)) ? 0 : 1;
    Py_DECREF(got);
  }
  return traced(differ);
}

/* The body's place and its constants as traced (glue.head): 1, 0 not, -1 an error not its try's. */
static int bodied(const run_t *r, PyObject *args)
{
  int fits = 1;

  if (r->body_at >= 0)
  {
    fits = ((r->body_at < PyTuple_GET_SIZE(args)) && (PyTuple_GET_ITEM(args, r->body_at) == r->body)) ? 1 : 0;
    for (Py_ssize_t i = 0; (fits == 1) && (i < PyTuple_GET_SIZE(r->consts)); i++)
    {
      fits = const_traced(r, i);
    }
  }
  return fits;
}

/* np.array_equal asked itself: 1 where two arrays differ, 0 alike, -1 its error set. */
static inline int asked_unequal(const run_t *r, PyObject *a, PyObject *v)
{
  PyObject *e = PyObject_CallFunctionObjArgs(r->array_equal, a, v, NULL);
  int differ = -1;

  if (e != NULL)
  {
    differ = (PyObject_IsTrue(e) == 0) ? 1 : 0;
    Py_DECREF(e);
  }
  return differ;
}

/* Whether two arrays differ as np.array_equal tells, asked itself where the fast path cannot: 1, 0 alike, -1 its error
 * set. */
static inline int unequal(const run_t *r, PyObject *a, PyObject *v)
{
  const int eq = fast_array_equal(a, v);
  int       differ = (eq == 0) ? 1 : 0;

  if (eq < 0)
  {
    differ = asked_unequal(r, a, v);
  }
  return differ;
}

/* Whether `a`, let go here, is another than `pin` has: 1, 0 the same, -1 an error set. */
static int pin_differs(PyObject *a, PyObject *v, PyObject *pin, const run_t *r)
{
  int differ = (a == v) ? 0 : 1;

  if ((a != v) && (PyTuple_GET_ITEM(pin, 3) == Py_True))
  {
    differ = unequal(r, a, v);
  }
  else if ((a != v) && (Py_TYPE(a) == Py_TYPE(v)))
  {
    differ = PyObject_RichCompareBool(a, v, Py_NE);
  }
  else
  {
    /* the very object pinned, or one of another type */
  }
  Py_DECREF(a);
  return differ;
}

/* The pins as traced (glue.head): 1, 0 not, -1 an error not its try's. */
static int pinned(const run_t *r, PyObject *args)
{
  int fits = 1;

  for (Py_ssize_t i = 0; (fits == 1) && (i < PyTuple_GET_SIZE(r->pins)); i++)
  {
    PyObject        *pin = PyTuple_GET_ITEM(r->pins, i);
    PyObject        *v = PyTuple_GET_ITEM(pin, 2);
    const Py_ssize_t slot = PyLong_AsSsize_t(PyTuple_GET_ITEM(pin, 0));
    PyObject        *a = (PyErr_Occurred() == NULL) ? reached(args, slot, PyTuple_GET_ITEM(pin, 1)) : NULL;
    int              differ = -1;

    if (a != NULL)
    {
      differ = pin_differs(a, v, pin, r);
    }
    fits = traced(differ);
  }
  return fits;
}

/* Whether `a`, let go here, is another than `check` has it: 1, 0 as traced, -1 an error set. */
static int check_differs(long kind, PyObject *a, PyObject *x, PyObject *check)
{
  int differ = -1;

  if (kind == HAS)
  {
    const int in = PySequence_Contains(a, x);
    const int want = (in >= 0) ? PyObject_IsTrue(PyTuple_GET_ITEM(check, 4)) : -1;

    differ = ((in < 0) || (want < 0)) ? -1 : ((in != want) ? 1 : 0);
  }
  else if (kind == KEYS)
  {
    PyObject *keys = PySequence_Tuple(a);

    differ = (keys == NULL) ? -1 : PyObject_RichCompareBool(keys, x, Py_NE);
    Py_XDECREF(keys);
  }
  else
  {
    const Py_ssize_t len = PyObject_Length(a);
    const Py_ssize_t want = (len >= 0) ? PyLong_AsSsize_t(x) : -1;

    differ = ((len < 0) || ((want == -1) && (PyErr_Occurred() != NULL))) ? -1 : ((len != want) ? 1 : 0);
  }
  Py_DECREF(a);
  return differ;
}

/* The checks as traced (glue.head: a key there or not, keys in order, a length): 1, 0 not, -1 an error not its try's. */
static int checked(const run_t *r, PyObject *args)
{
  int fits = 1;

  for (Py_ssize_t i = 0; (fits == 1) && (i < PyTuple_GET_SIZE(r->checks)); i++)
  {
    PyObject        *check = PyTuple_GET_ITEM(r->checks, i);
    PyObject        *x = PyTuple_GET_ITEM(check, 3);
    const long       kind = PyLong_AsLong(PyTuple_GET_ITEM(check, 0));
    const Py_ssize_t slot = (PyErr_Occurred() == NULL) ? PyLong_AsSsize_t(PyTuple_GET_ITEM(check, 1)) : -1;
    PyObject        *a = (PyErr_Occurred() == NULL) ? reached(args, slot, PyTuple_GET_ITEM(check, 2)) : NULL;
    int              differ = -1;

    if (a != NULL)
    {
      differ = check_differs(kind, a, x, check);
    }
    fits = traced(differ);
  }
  return fits;
}

/* Whether `args` are as traced (glue.head): 1, 0 not, -1 an error not its try's. */
static int headed(const run_t *r, PyObject *args)
{
  int fits = bodied(r, args);

  if (fits == 1)
  {
    fits = pinned(r, args);
  }
  if (fits == 1)
  {
    fits = checked(r, args);
  }
  return fits;
}

/* The Bound's `leaf` asked to lay `a`, let go here: WALKING on where it does, 0 the miss, -1 an error not its
   try's. */
static int leaf_asked(const run_t *r, PyObject *place, PyObject *a)
{
  int fits = -1;
  PyObject *ok = PyObject_CallFunctionObjArgs(r->leaf, PyTuple_GET_ITEM(place, 0), a, NULL);

  Py_DECREF(a);
  if (ok != NULL)
  {
    fits = PyObject_IsTrue(ok);
    Py_DECREF(ok);
    fits = (fits > 0) ? WALKING : fits;
  }
  else
  {
    fits = caught() ? 0 : -1;
  }
  return fits;
}

/* Leaf `got` of another layout laid: WALKING on, 0 the miss, -1 an error not its try's. */
static int leaf_laid(const run_t *r, Py_ssize_t got, PyObject *args)
{
  PyObject *place = PyTuple_GET_ITEM(r->places, got);
  PyObject *a = reached(args, PyLong_AsSsize_t(PyTuple_GET_ITEM(place, 1)), PyTuple_GET_ITEM(place, 2));
  int fits = -1;

  if (a == NULL)
  {
    fits = caught() ? 0 : -1;
  }
  else if (PyList_SetItem(r->seen, PyLong_AsSsize_t(PyTuple_GET_ITEM(place, 0)), Py_NewRef(Py_None)) < 0)
  {
    Py_DECREF(a);
  }
  else
  {
    fits = leaf_asked(r, place, a);
  }
  return fits;
}

/* The leaves seen all let go of, the walk gone amiss: the slow, or BROKE. */
static int seen_let_go(const run_t *r)
{
  int fits = SLOWS;

  for (Py_ssize_t j = 0; (fits == SLOWS) && (j < PyList_GET_SIZE(r->seen)); j++)
  {
    fits = (PyList_SetItem(r->seen, j, Py_NewRef(Py_None)) < 0) ? BROKE : SLOWS;
  }
  return fits;
}

/* What the walk `w` comes to that stopped at `got`: its end, the miss (-1), amiss (under it), or a leaf of another layout,
   laid by the Bound's `leaf`. */
static int walk_stopped(const run_t *r, const walk_t *w, PyObject *args, Py_ssize_t got)
{
  int fits = MISSES;

  if (got == w->n)
  {
    fits = FITS;
  }
  else if (got < -1)
  {
    fits = seen_let_go(r);
  }
  else if (got >= 0)
  {
    fits = leaf_laid(r, got, args);
  }
  else
  {
    /* The miss. */
  }
  return fits;
}

/* The walk (quick.walker's) from its first leaf to where it stops for good (`walk_stopped`). */
static int walked(const run_t *r, PyObject *args)
{
  const walk_t *w = quick_capsule_walk(r->walk);
  int           fits = (w != NULL) ? WALKING : BROKE;
  Py_ssize_t    at = 0;

  while (fits == WALKING)
  {
    const Py_ssize_t got = quick_walked(w, args, at);

    fits = walk_stopped(r, w, args, got);
    at = got + 1;
  }
  return fits;
}

/* The runner's walk `w` taken on `given`, and the part called where all is as traced. */
static PyObject *run_walked(run_t *r, PyObject *given, const walk_t *w)
{
  PyObject *got = NULL;
  int fits = headed(r, given);

  if (fits == FITS)
  {
    fits = walked(r, given);
  }
  if (fits == FITS)
  {
    got = quick_run_called(r, w, given);
  }
  else
  {
    quick_walk_release(w);
    r->busy = 0;
    got = (fits < 0) ? NULL : Py_NewRef((fits == SLOWS) ? r->slow : r->miss);
  }
  return got;
}

/* A runner not busy run on `given`: the result, its miss or its slow, or NULL with an error. */
static PyObject *run_free(run_t *r, PyObject *given)
{
  PyObject *got = NULL;
  const walk_t *w;

  r->busy = 1;
  w = quick_capsule_walk(r->walk);
  if (w != NULL)
  {
    got = run_walked(r, given, w);
  }
  else
  {
    r->busy = 0;
  }
  return got;
}

PyObject *quick_run_direct(PyObject *runner, PyObject *given)
{
  run_t    *r = quick_as_runner(runner)->r;
  PyObject *got = NULL;

  if ((r->bound != NULL) && (r->busy == 0))
  {
    got = run_free(r, given);
  }
  else if (r->bound == NULL)
  {
    PyErr_SetString(PyExc_ReferenceError, "run: a runner the collector cleared");
  }
  else
  {
    got = Py_NewRef(r->miss);
  }
  return got;
}

PyObject *quick_run(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *got = NULL;

  (void)self;
  if ((n == 2) && (quick_is_runner(args[0]) != 0) && PyTuple_Check(args[1]))
  {
    got = quick_run_direct(args[0], args[1]);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "run(runner, args - a tuple -)");
  }
  return got;
}
