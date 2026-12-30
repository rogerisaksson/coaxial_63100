/** quick_part.c - a compiled part called from C (`Part`, tools.cores.bodied.Compiled's base): its Bound's runner's
 * result where its C is held and its arguments are as traced, its Python (`slow`) else - no frame of Python between
 * a call and its runner. The host's alone. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>
#include <stddef.h>

/* A part: its Bound, None before its C (`c`). */
typedef struct quick_part_s
{
  PyObject_HEAD
  PyObject *c;
} part_t;

/* What a runner gives back where a call's arguments are not as traced and where Python's walk must say why (quick.MISS,
 * quick.SLOW, held by `missing`); the names a call reads. */
static PyObject *miss;
static PyObject *slow;
static PyObject *runner_name;
static PyObject *slow_name;

PyObject *quick_missing(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if (n == 2)
  {
    Py_XSETREF(miss, Py_NewRef(args[0]));
    Py_XSETREF(slow, Py_NewRef(args[1]));
    out = Py_None;
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "missing(miss, slow)");
  }
  return out;
}

/* The runner of `c` run on `args`, its result in `*told`, NULL there with an error: false where there is none or it
   misses. */
static bool run_of(PyObject *c, PyObject *args, PyObject **told)
{
  PyObject *got = NULL;

  Py_INCREF(c);
  PyObject  *run = PyObject_GetAttr(c, runner_name);
  const bool runs = (run != NULL) && (run != Py_None);

  Py_DECREF(c);
  if (runs)
  {
    got = (quick_is_runner(run) != 0) ? quick_run_direct(run, args) : PyObject_CallOneArg(run, args);
  }
  const bool misses = (got != NULL) && ((got == miss) || (got == slow));
  const bool ran = !misses && (run != Py_None);

  Py_XDECREF(run);
  if (misses)
  {
    Py_CLEAR(got);
  }
  *told = got;
  return ran;
}

/* The part's `slow` called on the arguments as given. */
static PyObject *called_slowly(PyObject *self, PyObject *args, PyObject *kwargs)
{
  PyObject *fn = PyObject_GetAttr(self, slow_name);
  PyObject *got = (fn != NULL) ? PyObject_Call(fn, args, kwargs) : NULL;

  Py_XDECREF(fn);
  return got;
}

/* A call: its runner's result, unless it has none or the runner misses - then its `slow`, its arguments as given. */
static PyObject *called(PyObject *self, PyObject *args, PyObject *kwargs)
{
  PyObject  *c = quick_as_part(self)->c;
  const bool plain = (c != NULL) && (c != Py_None) && (miss != NULL)
                     && ((kwargs == NULL) || (PyDict_GET_SIZE(kwargs) == 0));
  PyObject  *told = NULL;
  const bool ran = plain ? run_of(c, args, &told) : false;

  return ran ? told : called_slowly(self, args, kwargs);
}

static PyObject *made(PyTypeObject *type, PyObject *args, PyObject *kwargs)
{
  (void)args;
  (void)kwargs;
  part_t *self = quick_alloc_part(type);
  if (self != NULL)
  {
    self->c = Py_NewRef(Py_None);
  }
  return quick_as_obj(self);
}

static int traversed(PyObject *self, visitproc visit, void *arg)
{
  Py_VISIT(((part_t *)self)->c);
  return 0;
}

static int cleared(PyObject *self)
{
  Py_CLEAR(((part_t *)self)->c);
  return 0;
}

static void dropped(PyObject *self)
{
  PyObject_GC_UnTrack(self);
  (void)cleared(self);
  Py_TYPE(self)->tp_free(self);
}

static int quick_wbuf_ok(PyObject *o, int type_num, Py_ssize_t min_len, void **out)
{
  const PyArrayObject_fields *a = quick_arr_fields(o);
  const bool ok = (quick_ndarray != NULL) && (PyObject_TypeCheck(o, quick_ndarray) != 0)
                  && ((a->flags & NPY_ARRAY_C_CONTIGUOUS) != 0) && ((a->flags & NPY_ARRAY_WRITEABLE) != 0)
                  && (a->nd == 1) && (a->descr->type_num == type_num) && PyArray_ISNBO(a->descr->byteorder)
                  && (a->dimensions[0] >= min_len);

  if (ok)
  {
    *out = a->data;
  }
  return ok ? 1 : 0;
}

/* Overlay cell `i`: its key (row, column) and value (one char or its code, key) laid; false where one is no int or
 * the char not one, no exception left beside the answer. */
static bool overlay_laid(PyObject *key, PyObject *val, int32_t *ov_r, int32_t *ov_c, uint32_t *ov_ch, int64_t *ov_k,
                         Py_ssize_t i)
{
  const long rv = PyLong_AsLong(PyTuple_GET_ITEM(key, 0));
  const long cv = PyLong_AsLong(PyTuple_GET_ITEM(key, 1));
  PyObject  *cho = PyTuple_GET_ITEM(val, 0);
  uint32_t   chv = 0U;
  bool       laid_in = true;

  if (PyUnicode_CheckExact(cho) != 0)
  {
    laid_in = PyUnicode_GET_LENGTH(cho) == 1;
    chv = laid_in ? (uint32_t)PyUnicode_READ_CHAR(cho, 0) : 0U;
  }
  else
  {
    chv = (uint32_t)PyLong_AsUnsignedLong(cho);
  }

  const long long kv = laid_in ? PyLong_AsLongLong(PyTuple_GET_ITEM(val, 1)) : 0;

  laid_in = laid_in && (PyErr_Occurred() == NULL);
  if (laid_in)
  {
    ov_r[i] = (int32_t)rv;
    ov_c[i] = (int32_t)cv;
    ov_ch[i] = chv;
    ov_k[i] = (int64_t)kv;
  }
  else
  {
    PyErr_Clear();
  }
  return laid_in;
}

/* The overlay's cells into its four columns: how many, -1 where one is not as laid. */
static Py_ssize_t overlay_cells(PyObject *const *args, Py_ssize_t count, void *pr, void *pc, void *pch, void *pk)
{
  Py_ssize_t pos = 0;
  PyObject  *key = NULL;
  PyObject  *val = NULL;
  Py_ssize_t i = 0;

  while (PyDict_Next(args[0], &pos, &key, &val) != 0)
  {
    bool laid_in = false;
    if ((i < count) && (PyTuple_CheckExact(key) != 0) && (PyTuple_GET_SIZE(key) == 2)
        && (PyTuple_CheckExact(val) != 0) && (PyTuple_GET_SIZE(val) == 2))
    {
      laid_in = overlay_laid(key, val, quick_buf_i32(pr), quick_buf_i32(pc), quick_buf_u32(pch),
                             quick_buf_i64(pk), i);
    }
    if (!laid_in)
    {
      i = -1;
      break;
    }
    i++;
  }
  return i;
}

/* unpack_overlay's dict into its four arrays: how many cells, -1 where one or an array is not as laid. */
static Py_ssize_t overlay_unpacked(PyObject *const *args)
{
  Py_ssize_t i = -1;
  const Py_ssize_t count = PyDict_GET_SIZE(args[0]);
  void            *pr = NULL;
  void            *pc = NULL;
  void            *pch = NULL;
  void            *pk = NULL;
  if ((quick_wbuf_ok(args[1], NPY_INT32, count, &pr) != 0) && (quick_wbuf_ok(args[2], NPY_INT32, count, &pc) != 0)
      && (quick_wbuf_ok(args[3], NPY_UINT32, count, &pch) != 0)
      && (quick_wbuf_ok(args[4], NPY_INT64, count, &pk) != 0))
  {
    i = overlay_cells(args, count, pr, pc, pch, pk);
  }
  return i;
}

PyObject *quick_unpack_overlay(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  Py_ssize_t i = -1;

  (void)self;
  if ((n == 5) && (PyDict_CheckExact(args[0]) != 0))
  {
    i = overlay_unpacked(args);
  }
  return PyLong_FromSsize_t(i);
}

int quick_part_ready(PyObject *module)
{
  static PyMemberDef  members[] = {{"c", Py_T_OBJECT_EX, offsetof(part_t, c), 0, "its Bound, None before its C"},
                                   {NULL, 0, 0, 0, NULL}};
  static PyTypeObject part_type = {
    PyVarObject_HEAD_INIT(NULL, 0).tp_name = "_quick.Part",
    .tp_basicsize = sizeof(part_t),
    .tp_dealloc = dropped,
    .tp_call = called,
    .tp_flags = Py_TPFLAGS_DEFAULT | Py_TPFLAGS_BASETYPE | Py_TPFLAGS_HAVE_GC,
    .tp_doc = "A compiled part called from C: its Bound's runner's result, its `slow` where it has none or misses.",
    .tp_traverse = traversed,
    .tp_clear = cleared,
    .tp_members = members,
    .tp_new = made,
  };
  int ready = -1;

  runner_name = PyUnicode_InternFromString("runner");
  slow_name = (runner_name != NULL) ? PyUnicode_InternFromString("slow") : NULL;
  if ((slow_name != NULL) && (PyType_Ready(&part_type) >= 0))
  {
    ready = PyModule_AddObjectRef(module, "Part", quick_as_obj(&part_type));
  }
  return ready;
}
