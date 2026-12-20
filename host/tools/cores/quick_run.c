/** quick_run.c - a compiled part's call in one C call (tools.cores.quick's runner): its head's checks (glue.head),
 * its leaves' walk (quick.c's) - a leaf of another layout handed to its Bound's `leaf` -, its C, and its result's
 * views of its output block (glue.maker), its Bound's `last` set; its miss, or its slow where Python's walk must
 * say why. No float is touched but a bool one's `!= 0.0`: the same objects Python's glue makes. The host's alone. */
#define NO_IMPORT_ARRAY
#include "quick_run.h"
#include <numpy/arrayscalars.h>

#include <string.h>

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

/* a[key], a step of a path: a dict's item borrowed, any other's taken into `owned` and what that held let go; NULL with
 * an exception set, `owned` let go. */
static inline PyObject *stepped(PyObject *a, PyObject *key, PyObject **owned)
{
  PyObject *got;

  if (PyDict_CheckExact(a) != 0)
  {
    got = PyDict_GetItemWithError(a, key);
    if (got == NULL)
    {
      Py_XDECREF(*owned);
      if (PyErr_Occurred() == NULL)
      {
        PyErr_SetObject(PyExc_KeyError, key);
      }
    }
  }
  else
  {
    got = PyObject_GetItem(a, key);
    Py_XDECREF(*owned);
    *owned = got;
  }
  return got;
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
      a = stepped(a, PyTuple_GET_ITEM(path, p), &owned_a);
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

/* Whether two arrays are contiguous, of one type and in the machine's byte order. */
static bool alike(const PyArrayObject_fields *fa, const PyArrayObject_fields *fv)
{
  return ((fa->flags & NPY_ARRAY_C_CONTIGUOUS) != 0) && ((fv->flags & NPY_ARRAY_C_CONTIGUOUS) != 0)
         && (fa->descr->type_num == fv->descr->type_num) && PyArray_ISNBO(fa->descr->byteorder)
         && PyArray_ISNBO(fv->descr->byteorder);
}

/* Pure-C fast path for np.array_equal on native C-contiguous same-dtype ndarrays: 1 equal, 0 differ, -1 fallback. */
static int fast_array_equal(PyObject *a, PyObject *v)
{
  const PyArrayObject_fields *fa = (const PyArrayObject_fields *)a;
  const PyArrayObject_fields *fv = (const PyArrayObject_fields *)v;
  int                         eq = -1;

  if ((quick_ndarray != NULL) && (Py_TYPE(a) == quick_ndarray) && (Py_TYPE(v) == quick_ndarray) && alike(fa, fv))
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

/* Whether two arrays differ as np.array_equal tells, asked itself where the fast path cannot: 1, 0 alike, -1 its error
 * set. */
static inline int unequal(const run_t *r, PyObject *a, PyObject *v)
{
  const int eq = fast_array_equal(a, v);
  int       differ = (eq == 0) ? 1 : 0;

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
  return differ;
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

/* Ensure room for one more open container frame on `r`'s stack: false on OOM (error set). */
static bool frame_room(run_t *r)
{
  bool ok = r->nframes < r->cap_frames;

  if (!ok)
  {
    const Py_ssize_t next = (r->cap_frames > 0) ? (2 * r->cap_frames) : 16;
    frame_t         *grown = (frame_t *)PyMem_Realloc(r->frames, (size_t)next * sizeof(*grown));

    if (grown != NULL)
    {
      r->frames = grown;
      r->cap_frames = next;
      ok = true;
    }
    else
    {
      (void)PyErr_NoMemory();
    }
  }
  return ok;
}

/* Push one non-empty container `node` onto `r`'s build stack (`*pushed` true), or return a finished leaf/const/empty
 * container (`*pushed` false, NULL on error). */
static PyObject *built_push(run_t *r, PyObject *node, PyObject *flat, PyObject *args, bool *pushed)
{
  const long kind = PyLong_AsLong(PyTuple_GET_ITEM(node, 0));
  PyObject  *body = PyTuple_GET_ITEM(node, 1);
  PyObject  *got = NULL;

  *pushed = false;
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
    PyObject        *box = (kind == DICT) ? PyDict_New() : ((kind == LIST) ? PyList_New(n) : PyTuple_New(n));

    if ((box != NULL) && (n == 0))
    {
      got = box;
    }
    else if ((box != NULL) && frame_room(r))
    {
      r->frames[r->nframes].container = box;
      r->frames[r->nframes].body = body;
      r->frames[r->nframes].idx = 0;
      r->frames[r->nframes].n = n;
      r->frames[r->nframes].kind = (int)kind;
      r->nframes += 1;
      *pushed = true;
    }
    else
    {
      Py_XDECREF(box);
    }
  }
  return got;
}

/* Attach completed child `val` (reference taken) into `top`'s container and advance its index; false on error. */
static bool built_attach(frame_t *top, PyObject *val)
{
  bool ok = true;

  if (top->kind == DICT)
  {
    PyObject *item = PyTuple_GET_ITEM(top->body, top->idx);

    ok = PyDict_SetItem(top->container, PyTuple_GET_ITEM(item, 0), val) >= 0;
    Py_DECREF(val);
  }
  else if (top->kind == LIST)
  {
    PyList_SET_ITEM(top->container, top->idx, val);
  }
  else
  {
    PyTuple_SET_ITEM(top->container, top->idx, val);
  }
  top->idx += 1;
  return ok;
}

/* The result's tree at `node` (glue.maker's `code`), built iteratively on `r->frames`: a new reference, NULL on
 * error. */
static PyObject *built(run_t *r, PyObject *node, PyObject *flat, PyObject *args)
{
  bool      pushed = false;
  PyObject *val = built_push(r, node, flat, args, &pushed);
  bool      fail = !pushed && (val == NULL);

  while (!fail && (r->nframes > 0))
  {
    frame_t *top = &r->frames[r->nframes - 1];

    if (val != NULL)
    {
      fail = !built_attach(top, val);
      val = NULL;
    }
    if (!fail && (top->idx < top->n))
    {
      PyObject *item = PyTuple_GET_ITEM(top->body, top->idx);
      PyObject *child = (top->kind == DICT) ? PyTuple_GET_ITEM(item, 1) : item;

      val = built_push(r, child, flat, args, &pushed);
      fail = !pushed && (val == NULL);
    }
    else if (!fail)
    {
      val = top->container;
      r->nframes -= 1;
    }
    else
    {
      /* error path unwinds open frames below */
    }
  }
  if (fail)
  {
    Py_XDECREF(val);
    val = NULL;
    while (r->nframes > 0)
    {
      r->nframes -= 1;
      Py_DECREF(r->frames[r->nframes].container);
    }
  }
  return val;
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
