/** quick_run.c - a compiled part's call in one C call (tools.cores.quick's runner): its head's checks (glue.head),
 * its leaves' walk (quick.c's) - a leaf of another layout handed to its Bound's `leaf` -, its C, and its result's
 * views of its output block (glue.maker), its Bound's `last` set; its miss, or its slow where Python's walk must
 * say why. No float is touched but a bool one's `!= 0.0`: the same objects Python's glue makes. The host's alone. */
#define NO_IMPORT_ARRAY
#include "quick_run.h"
#include <numpy/arrayscalars.h>

#include <string.h>

/* Each object field of `r`, in one table: visited, cleared and let go alike. */
static void fields(run_t *r, PyObject **at[FIELDS])
{
  PyObject **all[FIELDS] = {&r->bound, &r->body, &r->consts, &r->pins, &r->checks, &r->array_equal, &r->walk,
                            &r->seen, &r->leaf, &r->places, &r->shape, &r->turns, &r->blocks[0], &r->blocks[1],
                            &r->singular, &r->miss, &r->slow, &r->last_name};

  (void)memcpy(at, all, sizeof(all));
}

static int traversed(PyObject *self, visitproc visit, void *arg)
{
  run_t *r = ((runner_t *)self)->r;

  if (r != NULL)
  {
    PyObject **at[FIELDS];

    fields(r, at);
    for (int k = 0; k < FIELDS; k++)
    {
      Py_VISIT(*at[k]);
    }
    for (Py_ssize_t k = 0; (r->leaves != NULL) && (k < r->nleaves); k++)
    {
      Py_VISIT(r->leaves[k].path);
    }
    for (Py_ssize_t k = 0; (r->made != NULL) && (k < r->nleaves); k++)
    {
      Py_VISIT(r->made[k]);
    }
  }
  return 0;
}

static int cleared(PyObject *self)
{
  run_t *r = ((runner_t *)self)->r;

  if (r != NULL)
  {
    PyObject **at[FIELDS];

    fields(r, at);
    for (int k = 0; k < FIELDS; k++)
    {
      Py_CLEAR(*at[k]);
    }
    for (Py_ssize_t k = 0; (r->leaves != NULL) && (k < r->nleaves); k++)
    {
      Py_CLEAR(r->leaves[k].path);
    }
    for (Py_ssize_t k = 0; (r->made != NULL) && (k < r->nleaves); k++)
    {
      Py_CLEAR(r->made[k]);
    }
  }
  return 0;
}

static void dropped(PyObject *self)
{
  run_t *r = ((runner_t *)self)->r;

  PyObject_GC_UnTrack(self);
  (void)cleared(self);
  if (r != NULL)
  {
    PyMem_Free(r->leaves);
    PyMem_Free(r->made);
    PyMem_Free(r);
  }
  Py_TYPE(self)->tp_free(self);
}

static PyObject *runner_call(PyObject *self, PyObject *args, PyObject *kwargs)
{
  PyObject *got = NULL;

  if (((kwargs == NULL) || (PyDict_GET_SIZE(kwargs) == 0)) && (PyTuple_GET_SIZE(args) == 1)
      && PyTuple_Check(PyTuple_GET_ITEM(args, 0)))
  {
    got = quick_run_direct(self, PyTuple_GET_ITEM(args, 0));
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "Runner(args - a tuple -)");
  }
  return got;
}

static PyTypeObject runner_type = {
  PyVarObject_HEAD_INIT(NULL, 0)
  .tp_name = "_quick.Runner",
  .tp_basicsize = sizeof(runner_t),
  .tp_dealloc = dropped,
  .tp_call = runner_call,
  .tp_flags = Py_TPFLAGS_DEFAULT | Py_TPFLAGS_HAVE_GC,
  .tp_doc = "A part's call laid once (runner): what the runner holds walked by the collector.",
  .tp_traverse = traversed,
  .tp_clear = cleared,
  .tp_free = PyObject_GC_Del,
};

int quick_is_runner(PyObject *obj)
{
  return Py_IS_TYPE(obj, &runner_type);
}

int quick_run_ready(void)
{
  return PyType_Ready(&runner_type);
}

/* Whether the exception set is one glue.head's try takes as not traced (KeyError, IndexError, TypeError): cleared. */
static bool caught(void)
{
  const bool is = (PyErr_ExceptionMatches(PyExc_KeyError) != 0) || (PyErr_ExceptionMatches(PyExc_IndexError) != 0)
                  || (PyErr_ExceptionMatches(PyExc_TypeError) != 0);

  if (is)
  {
    PyErr_Clear();
  }
  return is;
}

/* args[k][p0][p1]...: a new reference, or NULL with an exception set. */
static PyObject *reached(PyObject *args, Py_ssize_t k, PyObject *path)
{
  PyObject *got = NULL;

  if ((k >= 0) && (k < PyTuple_GET_SIZE(args)))
  {
    PyObject        *a = PyTuple_GET_ITEM(args, k);
    PyObject        *owned_a = NULL;
    const Py_ssize_t depth = PyTuple_GET_SIZE(path);
    bool             ok = true;

    for (Py_ssize_t p = 0; ok && (p < depth); p++)
    {
      PyObject *key = PyTuple_GET_ITEM(path, p);

      if (PyDict_CheckExact(a) != 0)
      {
        a = PyDict_GetItemWithError(a, key);
        if (a == NULL)
        {
          Py_XDECREF(owned_a);
          if (PyErr_Occurred() == NULL)
          {
            PyErr_SetObject(PyExc_KeyError, key);
          }
        }
      }
      else
      {
        a = PyObject_GetItem(a, key);
        Py_XDECREF(owned_a);
        owned_a = a;
      }
      ok = a != NULL;
    }
    if (ok && (owned_a == NULL))
    {
      got = Py_NewRef(a);
    }
    else if (ok)
    {
      if (a != owned_a)
      {
        Py_INCREF(a);
        Py_DECREF(owned_a);
      }
      got = a;
    }
    else
    {
      /* the path's error is set */
    }
  }
  else
  {
    PyErr_SetString(PyExc_IndexError, "tuple index out of range");
  }
  return got;
}

/* Pure-C fast path for np.array_equal on native C-contiguous same-dtype ndarrays: 1 equal, 0 differ, -1 fallback. */
static int fast_array_equal(PyObject *a, PyObject *v)
{
  const PyArrayObject_fields *fa = (const PyArrayObject_fields *)a;
  const PyArrayObject_fields *fv = (const PyArrayObject_fields *)v;
  int                         eq = -1;

  if ((quick_ndarray != NULL) && (Py_TYPE(a) == quick_ndarray) && (Py_TYPE(v) == quick_ndarray)
      && ((fa->flags & NPY_ARRAY_C_CONTIGUOUS) != 0) && ((fv->flags & NPY_ARRAY_C_CONTIGUOUS) != 0)
      && (fa->descr->type_num == fv->descr->type_num) && PyArray_ISNBO(fa->descr->byteorder)
      && PyArray_ISNBO(fv->descr->byteorder))
  {
    const unsigned char *ba = (const unsigned char *)fa->data;
    const unsigned char *bv = (const unsigned char *)fv->data;
    npy_intp             size = 1;

    eq = (fa->nd == fv->nd) ? 1 : 0;
    for (int d = 0; (eq == 1) && (d < fa->nd); d++)
    {
      if (fa->dimensions[d] == fv->dimensions[d])
      {
        size *= fa->dimensions[d];
      }
      else
      {
        eq = 0;
      }
    }
    if ((eq == 1) && (size != 0))
    {
      switch (fa->descr->type_num)
      {
        case NPY_DOUBLE:
        {
          const double *da = (const double *)fa->data;
          const double *dv = (const double *)fv->data;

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
    }
  }
  return eq;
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

/* The body's place and its constants as traced (glue.head): 1, 0 not, -1 an error not its try's. */
static int bodied(const run_t *r, PyObject *args)
{
  int fits = 1;

  if (r->body_at >= 0)
  {
    fits = ((r->body_at < PyTuple_GET_SIZE(args)) && (PyTuple_GET_ITEM(args, r->body_at) == r->body)) ? 1 : 0;
    for (Py_ssize_t i = 0; (fits == 1) && (i < PyTuple_GET_SIZE(r->consts)); i++)
    {
      PyObject *pair = PyTuple_GET_ITEM(r->consts, i);
      PyObject *got = PyObject_GetAttr(r->body, PyTuple_GET_ITEM(pair, 0));
      int       differ = -1;

      if (got != NULL)
      {
        differ = (got == PyTuple_GET_ITEM(pair, 1)) ? 0 : 1;
        Py_DECREF(got);
      }
      fits = traced(differ);
    }
  }
  return fits;
}

/* The pins as traced (glue.head): 1, 0 not, -1 an error not its try's. */
static int pinned(const run_t *r, PyObject *args)
{
  int fits = 1;

  for (Py_ssize_t i = 0; (fits == 1) && (i < PyTuple_GET_SIZE(r->pins)); i++)
  {
    PyObject *pin = PyTuple_GET_ITEM(r->pins, i);
    PyObject *v = PyTuple_GET_ITEM(pin, 2);
    PyObject *a = reached(args, PyLong_AsSsize_t(PyTuple_GET_ITEM(pin, 0)), PyTuple_GET_ITEM(pin, 1));
    int       differ = -1;

    if (a != NULL)
    {
      differ = (a == v) ? 0 : 1;
      if ((a != v) && (PyTuple_GET_ITEM(pin, 3) == Py_True))
      {
        const int eq = fast_array_equal(a, v);

        differ = (eq == 0) ? 1 : 0;
        if (eq < 0)
        {
          PyObject *e = PyObject_CallFunctionObjArgs(r->array_equal, a, v, NULL);

          differ = -1;
          if (e != NULL)
          {
            differ = (PyObject_IsTrue(e) == 0) ? 1 : 0;
            Py_DECREF(e);
          }
        }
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
    }
    fits = traced(differ);
  }
  return fits;
}

/* The checks as traced (glue.head: a key there or not, keys in order, a length): 1, 0 not, -1 an error not its try's. */
static int checked(const run_t *r, PyObject *args)
{
  int fits = 1;

  for (Py_ssize_t i = 0; (fits == 1) && (i < PyTuple_GET_SIZE(r->checks)); i++)
  {
    PyObject  *check = PyTuple_GET_ITEM(r->checks, i);
    PyObject  *x = PyTuple_GET_ITEM(check, 3);
    const long kind = PyLong_AsLong(PyTuple_GET_ITEM(check, 0));
    PyObject  *a = reached(args, PyLong_AsSsize_t(PyTuple_GET_ITEM(check, 1)), PyTuple_GET_ITEM(check, 2));
    int        differ = -1;

    if (a != NULL)
    {
      if (kind == HAS)
      {
        const int in = PySequence_Contains(a, x);
        const int want = PyObject_IsTrue(PyTuple_GET_ITEM(check, 4));

        differ = (in != want) ? 1 : 0;
        if ((in < 0) || (want < 0))
        {
          differ = -1;
        }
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

        differ = -1;
        if (len >= 0)
        {
          differ = (len != PyLong_AsSsize_t(x)) ? 1 : 0;
        }
      }
      Py_DECREF(a);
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

/* The walk (quick.walker's), a leaf of another layout laid by the Bound's `leaf`: 1, 0 the miss, 2 the slow, -1. */
static int walked(const run_t *r, PyObject *args)
{
  const walk_t *w = PyCapsule_GetPointer(r->walk, "quick.walk");
  int           fits = (w != NULL) ? WALKING : -1;
  Py_ssize_t    at = 0;

  while (fits == WALKING)
  {
    const Py_ssize_t got = quick_walked(w, args, at);

    if (got == w->n)
    {
      fits = 1;
    }
    else if (got == -1)
    {
      fits = 0;
    }
    else if (got < -1)
    {
      fits = 2;
      for (Py_ssize_t j = 0; (fits == 2) && (j < PyList_GET_SIZE(r->seen)); j++)
      {
        fits = (PyList_SetItem(r->seen, j, Py_NewRef(Py_None)) < 0) ? -1 : 2;
      }
    }
    else
    {
      PyObject *place = PyTuple_GET_ITEM(r->places, got);
      PyObject *a = reached(args, PyLong_AsSsize_t(PyTuple_GET_ITEM(place, 1)), PyTuple_GET_ITEM(place, 2));

      fits = -1;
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
      }
      at = got + 1;
    }
  }
  return fits;
}

/* Leaf `k` of the result (glue.maker's l<k>), made: a new reference. */
static PyObject *made(const run_t *r, Py_ssize_t k, PyObject *flat, PyObject *args)
{
  leaf_t   *l = &r->leaves[k];
  PyObject *v = NULL;

  if (l->kind == GIVEN)
  {
    v = reached(args, l->k, l->path);
  }
  else if (flat == NULL)
  {
    PyErr_SetString(PyExc_RuntimeError, "runner: output block missing");
  }
  else
  {
    double *at = &((double *)PyArray_DATA((PyArrayObject *)flat))[l->a];

    if (l->kind == NUMBER)
    {
      v = PyArray_Scalar(at, quick_f64, flat);
    }
    else if (l->kind == BOOL)
    {
      v = Py_NewRef((at[0] != 0.0) ? PyArrayScalar_True : PyArrayScalar_False);
    }
    else if (l->kind == BOOLS)
    {
      v = PyArray_SimpleNew(l->nd, l->dims, NPY_BOOL);
      if (v != NULL)
      {
        npy_bool *o = PyArray_DATA((PyArrayObject *)v);

        for (npy_intp i = 0; i < PyArray_SIZE((PyArrayObject *)v); i++)
        {
          o[i] = (at[i] != 0.0) ? NPY_TRUE : NPY_FALSE;
        }
      }
    }
    else
    {
      Py_INCREF(quick_f64);
      v = PyArray_NewFromDescr(&PyArray_Type, quick_f64, l->nd, l->dims, NULL, at, NPY_ARRAY_CARRAY, NULL);
      if (v != NULL)
      {
        if (PyArray_SetBaseObject((PyArrayObject *)v, Py_NewRef(flat)) < 0)
        {
          Py_DECREF(v);
          v = NULL;
        }
      }
    }
  }
  return v;
}

/* Leaf `k`: made once a call, the same object wherever the result holds it - a new reference. */
static PyObject *leaf_of(const run_t *r, Py_ssize_t k, PyObject *flat, PyObject *args)
{
  if (r->made[k] == NULL)
  {
    r->made[k] = made(r, k, flat, args);
  }
  return Py_XNewRef(r->made[k]);
}

/* The result's tree at `node` (glue.maker's `code`): a new reference. */
static PyObject *built(const run_t *r, PyObject *node, PyObject *flat, PyObject *args)
{
  const long kind = PyLong_AsLong(PyTuple_GET_ITEM(node, 0));
  PyObject  *body = PyTuple_GET_ITEM(node, 1);
  PyObject  *got;

  if (kind == LEAF)
  {
    got = leaf_of(r, PyLong_AsSsize_t(body), flat, args);
  }
  else if (kind == CONST)
  {
    got = Py_NewRef(body);
  }
  else
  {
    const Py_ssize_t n = PyTuple_GET_SIZE(body);

    got = (kind == DICT) ? PyDict_New() : ((kind == LIST) ? PyList_New(n) : PyTuple_New(n));
    for (Py_ssize_t i = 0; (got != NULL) && (i < n); i++)
    {
      PyObject *item = PyTuple_GET_ITEM(body, i);
      PyObject *v = built(r, (kind == DICT) ? PyTuple_GET_ITEM(item, 1) : item, flat, args);

      if ((v == NULL) || ((kind == DICT) && (PyDict_SetItem(got, PyTuple_GET_ITEM(item, 0), v) < 0)))
      {
        Py_XDECREF(v);
        Py_DECREF(got);
        got = NULL;
      }
      else if (kind == DICT)
      {
        Py_DECREF(v);
      }
      else if (kind == LIST)
      {
        PyList_SET_ITEM(got, i, v);
      }
      else
      {
        PyTuple_SET_ITEM(got, i, v);
      }
    }
  }
  return got;
}

static void *pointer(PyObject *x)
{
  return (x == Py_None) ? NULL : PyLong_AsVoidPtr(x);
}

/* The runner's two output blocks, writeable C-contiguous float64 of `total` doubles: false, an error set, where not. */
static bool blocked(run_t *r, PyObject *blocks)
{
  bool ok = true;

  for (int k = 0; ok && (k < 2) && (k < PyTuple_GET_SIZE(blocks)); k++)
  {
    PyObject      *blk = PyTuple_GET_ITEM(blocks, k);
    PyArrayObject *a = (PyArrayObject *)blk;

    ok = PyArray_Check(blk) && PyArray_IS_C_CONTIGUOUS(a) && PyArray_ISWRITEABLE(a) && (PyArray_TYPE(a) == (int)NPY_DOUBLE);
    if (ok)
    {
      r->blocks[k] = Py_NewRef(blk);
      r->block_at[k] = PyArray_DATA(a);
    }
    else
    {
      PyErr_SetString(PyExc_TypeError, "runner: blocks must be writeable C-contiguous float64 ndarrays");
    }
  }
  if (ok && ((r->total < 0) || ((r->total > 0) && ((r->blocks[0] == NULL) || (r->blocks[1] == NULL)
                                                    || (PyArray_SIZE((PyArrayObject *)r->blocks[0]) < r->total)
                                                    || (PyArray_SIZE((PyArrayObject *)r->blocks[1]) < r->total)))))
  {
    PyErr_SetString(PyExc_ValueError, "runner: block smaller than its total doubles");
    ok = false;
  }
  return ok;
}

/* The runner's leaves laid from their specs: 1, 0 with an error set, -1 out of memory (told once it is let go). */
static int leaved(run_t *r, PyObject *leaves)
{
  int laid = 0;

  r->nleaves = PyTuple_GET_SIZE(leaves);
  r->leaves = PyMem_Calloc((size_t)((r->nleaves > 0) ? r->nleaves : 1), sizeof(*r->leaves));
  r->made = PyMem_Calloc((size_t)((r->nleaves > 0) ? r->nleaves : 1), sizeof(*r->made));
  if ((r->leaves == NULL) || (r->made == NULL))
  {
    laid = -1;
  }
  else if ((r->last_name != NULL) && (PyErr_Occurred() == NULL))
  {
    laid = 1;
    for (Py_ssize_t k = 0; (laid == 1) && (k < r->nleaves); k++)
    {
      PyObject *spec = PyTuple_GET_ITEM(leaves, k);
      PyObject *dims = PyTuple_GET_ITEM(spec, 3);
      leaf_t   *l = &r->leaves[k];
      npy_intp  span = 1; /* the leaf's doubles on the block, -1 where a length is negative */

      l->kind = (int)PyLong_AsLong(PyTuple_GET_ITEM(spec, 0));
      l->a = PyLong_AsSsize_t(PyTuple_GET_ITEM(spec, 1));
      l->k = PyLong_AsSsize_t(PyTuple_GET_ITEM(spec, 2));
      l->nd = (int)PyTuple_GET_SIZE(dims);
      l->path = Py_NewRef(PyTuple_GET_ITEM(spec, 4));
      if (l->nd > MAXD)
      {
        PyErr_SetString(PyExc_ValueError, "runner: a leaf of more dimensions than MAXD");
        laid = 0;
      }
      for (int d = 0; (laid == 1) && (d < l->nd); d++)
      {
        l->dims[d] = (npy_intp)PyLong_AsSsize_t(PyTuple_GET_ITEM(dims, d));
        span = ((span < 0) || (l->dims[d] < 0)) ? -1 : (span * l->dims[d]);
      }
      if ((laid == 1) && (l->kind != GIVEN) && ((l->a < 0) || (span < 0) || (span > (r->total - l->a))))
      {
        PyErr_SetString(PyExc_ValueError, "runner: a leaf past its output block");
        laid = 0;
      }
    }
    laid = ((laid == 1) && (PyErr_Occurred() == NULL)) ? 1 : 0;
  }
  else
  {
    /* an argument's error is set */
  }
  return laid;
}

PyObject *quick_runner(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyArrayObject *turns = (n == ARGS) ? (PyArrayObject *)args[TURNS] : NULL;
  PyObject      *runner = NULL;

  (void)self;
  if ((n == ARGS) && PyTuple_Check(args[FIXED]) && (PyTuple_GET_SIZE(args[FIXED]) == 6) && PyTuple_Check(args[BLOCKS])
      && PyTuple_Check(args[LEAVES]) && PyArray_Check(args[TURNS]) && (PyArray_TYPE(turns) == (int)NPY_INT64)
      && PyArray_IS_C_CONTIGUOUS(turns) && PyArray_ISWRITEABLE(turns) && (PyArray_SIZE(turns) >= 1))
  {
    run_t *r = PyMem_Calloc(1, sizeof(*r));

    if (r == NULL)
    {
      runner = PyErr_NoMemory();
    }
    else
    {
      runner_t *laid = PyObject_GC_New(runner_t, &runner_type);

      if (laid != NULL)
      {
        int whole;

        laid->r = r;
        runner = (PyObject *)laid;
        PyObject_GC_Track(runner);
        r->bound = Py_NewRef(args[BOUND]);
        r->body = Py_NewRef(args[BODY]);
        r->consts = Py_NewRef(args[CONSTS]);
        r->pins = Py_NewRef(args[PINS]);
        r->checks = Py_NewRef(args[CHECKS]);
        r->array_equal = Py_NewRef(args[ARRAY_EQUAL]);
        r->walk = Py_NewRef(args[WALK]);
        r->seen = Py_NewRef(args[SEEN]);
        r->leaf = Py_NewRef(args[LEAF_FN]);
        r->places = Py_NewRef(args[PLACES]);
        r->shape = Py_NewRef(args[SHAPE]);
        r->turns = Py_NewRef(args[TURNS]);
        r->singular = Py_NewRef(args[SINGULAR]);
        r->miss = Py_NewRef(args[MISS]);
        r->slow = Py_NewRef(args[SLOW]);
        r->last_name = PyUnicode_InternFromString("last");
        r->body_at = PyLong_AsSsize_t(args[BODY_AT]);
        r->fn = PyLong_AsVoidPtr(args[FN]);
        r->returns = PyObject_IsTrue(args[RETURNS]);
        r->total = PyLong_AsSsize_t(args[TOTAL]);
        r->turn = (int64_t *)PyArray_DATA(turns);
        for (int k = 0; k < 6; k++)
        {
          r->fixed[k] = pointer(PyTuple_GET_ITEM(args[FIXED], k));
        }
        whole = blocked(r, args[BLOCKS]) ? leaved(r, args[LEAVES]) : 0;
        if (whole != 1)
        {
          Py_DECREF(runner);
          runner = (whole < 0) ? PyErr_NoMemory() : NULL;
        }
      }
      else
      {
        PyMem_Free(r);
      }
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "runner(bound, body, body_at, consts, pins, checks, array_equal, walk, seen, "
                                     "leaf, places, fn, returns, fixed, blocks, turns, total, leaves, shape, singular, "
                                     "miss, slow)");
  }
  return runner;
}

/* The part's C called on its block, its result made, its Bound's `last` set: the result, or NULL with an error. */
static PyObject *called(run_t *r, const walk_t *w, PyObject *given)
{
  PyObject *flat = NULL;
  void     *at = NULL;
  int       bad = 0;
  PyObject *got = NULL;

  if (r->total != 0)
  {
    const int64_t turn = (*r->turn == 1) ? 1 : 0;

    *r->turn = 1 - turn;
    flat = r->blocks[turn];
    at = r->block_at[turn];
  }
  Py_BEGIN_ALLOW_THREADS
  if (r->returns != 0)
  {
    bad = ((part_i)(uintptr_t)r->fn)(NULL, at, r->fixed[0], r->fixed[1], r->fixed[2], r->fixed[3], r->fixed[4],
                                     r->fixed[5]);
  }
  else
  {
    ((part_v)(uintptr_t)r->fn)(NULL, at, r->fixed[0], r->fixed[1], r->fixed[2], r->fixed[3], r->fixed[4], r->fixed[5]);
  }
  Py_END_ALLOW_THREADS
  quick_walk_release(w);
  if (bad == 0)
  {
    got = (r->total != 0) ? built(r, r->shape, flat, given) : Py_NewRef(Py_None);
    for (Py_ssize_t k = 0; k < r->nleaves; k++)
    {
      Py_CLEAR(r->made[k]);
    }
    if (got != NULL)
    {
      PyObject *last = (r->total != 0) ? Py_BuildValue("(ON)", got, PyLong_FromVoidPtr(at))
                                       : Py_BuildValue("(OO)", Py_None, Py_None);

      if ((last != NULL) && (PyObject_SetAttr(r->bound, r->last_name, last) >= 0))
      {
        Py_DECREF(last);
      }
      else
      {
        Py_XDECREF(last);
        Py_DECREF(got);
        got = NULL;
      }
    }
    r->busy = 0;
  }
  else
  {
    r->busy = 0;
    PyErr_SetString(r->singular, "Singular matrix");
  }
  return got;
}

PyObject *quick_run_direct(PyObject *runner, PyObject *given)
{
  run_t    *r = ((runner_t *)runner)->r;
  PyObject *got = NULL;

  if ((r->bound != NULL) && (r->busy == 0))
  {
    const walk_t *w;

    r->busy = 1;
    w = PyCapsule_GetPointer(r->walk, "quick.walk");
    if (w != NULL)
    {
      int fits = headed(r, given);

      if (fits == 1)
      {
        fits = walked(r, given);
      }
      if (fits == 1)
      {
        got = called(r, w, given);
      }
      else
      {
        quick_walk_release(w);
        r->busy = 0;
        got = (fits < 0) ? NULL : Py_NewRef((fits == 2) ? r->slow : r->miss);
      }
    }
    else
    {
      r->busy = 0;
    }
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
  if ((n == 2) && Py_IS_TYPE(args[0], &runner_type) && PyTuple_Check(args[1]))
  {
    got = quick_run_direct(args[0], args[1]);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "run(runner, args - a tuple -)");
  }
  return got;
}
