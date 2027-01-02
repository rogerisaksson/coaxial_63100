/** quick_runner.c - a compiled part's runner laid (tools.cores.quick's runner): its arguments read once into it, its
 * objects visited, cleared and let go by the collector; its call is quick_run.c's. The host's alone. */
#define NO_IMPORT_ARRAY
#include "quick_run.h"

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
  run_t *r = quick_as_runner(self)->r;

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
    for (Py_ssize_t k = 0; (r->frames != NULL) && (k < r->nframes); k++)
    {
      Py_VISIT(r->frames[k].container);
    }
  }
  return 0;
}

static int cleared(PyObject *self)
{
  run_t *r = quick_as_runner(self)->r;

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
    for (Py_ssize_t k = 0; (r->frames != NULL) && (k < r->nframes); k++)
    {
      Py_CLEAR(r->frames[k].container);
    }
    r->nframes = 0;
  }
  return 0;
}

static void dropped(PyObject *self)
{
  run_t *r = quick_as_runner(self)->r;

  PyObject_GC_UnTrack(self);
  (void)cleared(self);
  if (r != NULL)
  {
    PyMem_Free(r->leaves);
    PyMem_Free(r->made);
    PyMem_Free(r->frames);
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
    PyArrayObject *a = quick_as_arr(blk);

    ok = PyArray_Check(blk) && PyArray_IS_C_CONTIGUOUS(a) && PyArray_ISWRITEABLE(a)
         && (PyArray_TYPE(a) == (int)NPY_DOUBLE);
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
                                                    || (PyArray_SIZE(quick_as_arr(r->blocks[0])) < r->total)
                                                    || (PyArray_SIZE(quick_as_arr(r->blocks[1])) < r->total)))))
  {
    PyErr_SetString(PyExc_ValueError, "runner: block smaller than its total doubles");
    ok = false;
  }
  return ok;
}

/* Whether a leaf the runner fills spans past its output block. */
static bool past_block(const run_t *r, const leaf_t *l, npy_intp span)
{
  return (l->kind != GIVEN) && ((l->a < 0) || (span < 0) || (span > (r->total - l->a)));
}

/* Leaf `k` laid from its spec, held within its output block: 1, 0 with an error set. */
static int leaf_laid(PyObject *leaves, Py_ssize_t k, run_t *r)
{
  int       laid = 1;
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
    const bool over = (l->dims[d] > 0) && (span > (PY_SSIZE_T_MAX / l->dims[d]));

    span = ((span < 0) || (l->dims[d] < 0) || over) ? -1 : (span * l->dims[d]);
  }
  if ((laid == 1) && past_block(r, l, span))
  {
    PyErr_SetString(PyExc_ValueError, "runner: a leaf past its output block");
    laid = 0;
  }
  return laid;
}

/* The runner's leaves laid from their specs: 1, 0 with an error set, -1 out of memory (told once it is let go). */
static int leaved(run_t *r, PyObject *leaves)
{
  int laid = 0;

  r->nleaves = PyTuple_GET_SIZE(leaves);
  r->leaves = quick_calloc_leaves((size_t)((r->nleaves > 0) ? r->nleaves : 1), sizeof(*r->leaves));
  r->made = quick_calloc_objs((size_t)((r->nleaves > 0) ? r->nleaves : 1));
  if ((r->leaves == NULL) || (r->made == NULL))
  {
    laid = -1;
  }
  else if ((r->last_name != NULL) && (PyErr_Occurred() == NULL))
  {
    laid = 1;
    for (Py_ssize_t k = 0; (laid == 1) && (k < r->nleaves); k++)
    {
      laid = leaf_laid(leaves, k, r);
    }
    laid = ((laid == 1) && (PyErr_Occurred() == NULL)) ? 1 : 0;
  }
  else
  {
    /* an argument's error is set */
  }
  return laid;
}

/* The runner's objects and numbers laid from runner(...)'s arguments `args` (quick.runner's), `turns` its turn's. */
static void runner_laid(run_t *r, PyObject *const *args, PyArrayObject *turns)
{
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
  r->body_at = PyLong_AsSsize_t(args[BODY_AT]);
  r->fn = PyLong_AsVoidPtr(args[FN]);
  r->returns = PyObject_IsTrue(args[RETURNS]);
  r->total = PyLong_AsSsize_t(args[TOTAL]);
  r->turn = quick_arr_i64(turns);
  for (int k = 0; k < 6; k++)
  {
    r->fixed[k] = pointer(PyTuple_GET_ITEM(args[FIXED], k));
  }
  r->last_name = PyUnicode_InternFromString("last");
}

/* The runner `laid`, tracked, on its run `r` as the arguments lay it: NULL, all of it let go, with an error. */
static PyObject *runner_filled(runner_t *laid, run_t *r, PyObject *const *args, PyArrayObject *turns)
{
  int whole;

  laid->r = r;
  PyObject *runner = quick_as_obj(laid);

  PyObject_GC_Track(runner);
  runner_laid(r, args, turns);
  whole = ((r->last_name != NULL) && blocked(r, args[BLOCKS])) ? leaved(r, args[LEAVES]) : 0;
  if (whole != 1)
  {
    Py_DECREF(runner);
    runner = (whole < 0) ? PyErr_NoMemory() : NULL;
  }
  return runner;
}

/* A runner of the run `r`: NULL, `r` let go, with an error. */
static PyObject *runner_made(run_t *r, PyObject *const *args, PyArrayObject *turns)
{
  PyObject *runner = NULL;
  runner_t *laid = PyObject_GC_New(runner_t, &runner_type);

  if (laid != NULL)
  {
    runner = runner_filled(laid, r, args, turns);
  }
  else
  {
    PyMem_Free(r);
  }
  return runner;
}

/* A runner of the arguments: NULL with an error. */
static PyObject *runner_new(PyObject *const *args, PyArrayObject *turns)
{
  PyObject *runner = NULL;
  run_t *r = quick_calloc_run(sizeof(*r));

  if (r == NULL)
  {
    runner = PyErr_NoMemory();
  }
  else
  {
    runner = runner_made(r, args, turns);
  }
  return runner;
}

PyObject *quick_runner(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyArrayObject *turns = (n == ARGS) ? quick_as_arr(args[TURNS]) : NULL;
  PyObject      *runner = NULL;

  (void)self;
  if ((n == ARGS) && PyTuple_Check(args[FIXED]) && (PyTuple_GET_SIZE(args[FIXED]) == 6) && PyTuple_Check(args[BLOCKS])
      && PyTuple_Check(args[LEAVES]) && PyArray_Check(args[TURNS]) && (PyArray_TYPE(turns) == (int)NPY_INT64)
      && PyArray_IS_C_CONTIGUOUS(turns) && PyArray_ISWRITEABLE(turns) && (PyArray_SIZE(turns) >= 1))
  {
    runner = runner_new(args, turns);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "runner(bound, body, body_at, consts, pins, checks, array_equal, walk, seen, "
                                     "leaf, places, fn, returns, fixed, blocks, turns, total, leaves, shape, singular, "
                                     "miss, slow)");
  }
  return runner;
}
