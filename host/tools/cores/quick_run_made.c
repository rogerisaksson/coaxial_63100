/** quick_run_made.c - a compiled part's result (quick_run.c): its C called, each leaf a view of its output block or a scalar of its
 * own (glue.maker), the containers they stand in, its Bound's `last` set. The host's alone. */
#define NO_IMPORT_ARRAY
#include "quick_run_path.h"
#include <numpy/arrayscalars.h>

#include <string.h>

#define FRAMES_FIRST 16   /* the open containers' room at first: doubled where it is full */

/* A leaf's booleans, an array of its own of the numbers at `at`: a new reference, or NULL with an error. */
static PyObject *bools_made(leaf_t *l, double *at)
{
  PyObject *v = PyArray_SimpleNew(l->nd, l->dims, NPY_BOOL);

  if (v != NULL)
  {
    npy_bool *o = quick_arr_bool(quick_as_arr(v));

    for (npy_intp i = 0; i < PyArray_SIZE(quick_as_arr(v)); i++)
    {
      o[i] = (at[i] != 0.0) ? NPY_TRUE : NPY_FALSE;
    }
  }
  return v;
}

/* A leaf's array on the block's own numbers at `at`, `flat` held by it: a new reference, or NULL with an error. */
static PyObject *viewed(leaf_t *l, double *at, PyObject *flat)
{
  Py_INCREF(quick_f64);
  PyObject *v = PyArray_NewFromDescr(&PyArray_Type, quick_f64, l->nd, l->dims, NULL, at, NPY_ARRAY_CARRAY, NULL);

  if ((v != NULL) && (PyArray_SetBaseObject(quick_as_arr(v), Py_NewRef(flat)) < 0))
  {
    Py_DECREF(v);
    v = NULL;
  }
  return v;
}

/* A leaf made of its place in the block `flat`, by its kind: a new reference, or NULL with an error. */
static PyObject *made_of(PyObject *flat, leaf_t *l)
{
  PyObject *v = NULL;
  double *at = &(quick_arr_f64(quick_as_arr(flat)))[l->a];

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
    v = bools_made(l, at);
  }
  else
  {
    v = viewed(l, at, flat);
  }
  return v;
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
    v = made_of(flat, l);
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

/* The open containers' room doubled: false on OOM (error set). */
static bool frames_grown(run_t *r)
{
  const Py_ssize_t next = (r->cap_frames > 0) ? (2 * r->cap_frames) : FRAMES_FIRST;
  frame_t         *grown = quick_realloc_frames(r->frames, (size_t)next, sizeof(*grown));
  const bool       ok = grown != NULL;

  if (ok)
  {
    r->frames = grown;
    r->cap_frames = next;
  }
  else
  {
    (void)PyErr_NoMemory();
  }
  return ok;
}

/* Ensure room for one more open container frame on `r`'s stack: false on OOM (error set). */
static bool frame_room(run_t *r)
{
  return (r->nframes < r->cap_frames) || frames_grown(r);
}

/* A container made for `body` and pushed (`*pushed` true), or, empty, returned finished; NULL and nothing pushed on
   an error. */
static PyObject *box_pushed(PyObject *body, long kind, run_t *r, bool *pushed)
{
  PyObject *got = NULL;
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
  return got;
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
    got = box_pushed(body, kind, r, pushed);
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

/* The result kept as its Bound's `last` with its block's address: `got`, or NULL with an error, it let go. */
static PyObject *last_told(run_t *r, void *at, PyObject *got)
{
  PyObject  *last = (r->total != 0) ? Py_BuildValue("(ON)", got, PyLong_FromVoidPtr(at))
                                    : Py_BuildValue("(OO)", Py_None, Py_None);
  const bool kept = (last != NULL) && (PyObject_SetAttr(r->bound, r->last_name, last) >= 0);

  Py_XDECREF(last);
  if (!kept)
  {
    Py_DECREF(got);
  }
  return kept ? got : NULL;
}

/* The part's C called on its block, its result made, its Bound's `last` set: the result, or NULL with an error. */
PyObject *quick_run_called(run_t *r, const walk_t *w, PyObject *given)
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
    bad = quick_call_part_i(r->fn, NULL, at, r->fixed[0], r->fixed[1], r->fixed[2], r->fixed[3], r->fixed[4],
                            r->fixed[5]);
  }
  else
  {
    quick_call_part_v(r->fn, NULL, at, r->fixed[0], r->fixed[1], r->fixed[2], r->fixed[3], r->fixed[4], r->fixed[5]);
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
    got = (got != NULL) ? last_told(r, at, got) : NULL;
    r->busy = 0;
  }
  else
  {
    r->busy = 0;
    PyErr_SetString(r->singular, "Singular matrix");
  }
  return got;
}
