/** quick_looks.c - a look's things stacked as arrays and a map's boxes laid as things, for `tools.cores.quick`:
 * machine.eyes.stacked.stack and machine.eyes.things.things past numpy's conversions, which were two thirds of a look
 * in its process. No float is computed here: each double is copied, its bits the same. Host-only. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>

/* An array's elements, its lengths' product. */
static Py_ssize_t elements(const PyArrayObject_fields *a)
{
  Py_ssize_t held = 1;

  for (int d = 0; d < a->nd; d++)
  {
    held *= a->dimensions[d];
  }
  return held;
}

/* A float64 array in C's order of `count` elements, written to where `written`: its fields, NULL where `o` is none. */
static const PyArrayObject_fields *plain(PyObject *o, int type_num, Py_ssize_t count, bool written)
{
  const PyArrayObject_fields *a = quick_arr_fields(o);
  const bool                  is = (quick_ndarray != NULL) && (Py_TYPE(o) == quick_ndarray)
                                   && ((a->flags & NPY_ARRAY_C_CONTIGUOUS) != 0) && (a->descr->type_num == type_num)
                                   && PyArray_ISNBO(a->descr->byteorder) && (elements(a) == count)
                                   && (!written || ((a->flags & NPY_ARRAY_WRITEABLE) != 0));

  return is ? a : NULL;
}

/* The three floats of the tuple `t` into `dst`: whether it is a tuple of three floats, no other. */
static bool three(PyObject *t, double *dst)
{
  bool ok = (PyTuple_CheckExact(t) != 0) && (PyTuple_GET_SIZE(t) == 3);

  for (Py_ssize_t k = 0; ok && (k < 3); k++)
  {
    PyObject *v = PyTuple_GET_ITEM(t, k);
    ok = (PyFloat_CheckExact(v) != 0);
    dst[k] = ok ? PyFloat_AS_DOUBLE(v) : 0.0;
  }
  return ok;
}

/* The arrays a look is stacked into. The type is named for this file: a system's headers hold names of their own that
 * end so - macOS's signal stack is a stack_t, and the interpreter's header brings that one in there. */
typedef struct
{
  double  *centre;
  double  *half;
  double  *turn;
  int64_t *ids;
  double  *clear;
} looks_rows_t;

/* Thing `p` of a look into row `k` of `s`: whether it is a box as the robot's eyes lay one - a kind, a centre, half
 * sizes, a turn of three rows, then its id and whether the space over it is clear where it has them. */
static bool stacked_row(PyObject *p, Py_ssize_t k, const looks_rows_t *s)
{
  const Py_ssize_t fields = (PyTuple_CheckExact(p) != 0) ? PyTuple_GET_SIZE(p) : 0;
  bool             ok = (fields >= 4) && (PyUnicode_CheckExact(PyTuple_GET_ITEM(p, 0)) != 0);

  if (ok)
  {
    PyObject *turn = PyTuple_GET_ITEM(p, 3);
    ok = three(PyTuple_GET_ITEM(p, 1), &s->centre[k * 3]) && three(PyTuple_GET_ITEM(p, 2), &s->half[k * 3])
         && (PyTuple_CheckExact(turn) != 0) && (PyTuple_GET_SIZE(turn) == 3);
    for (Py_ssize_t r = 0; ok && (r < 3); r++)
    {
      ok = three(PyTuple_GET_ITEM(turn, r), &s->turn[(k * 9) + (r * 3)]);
    }
  }
  s->ids[k] = 0;
  s->clear[k] = 1.0;
  if (ok && (fields > 4))
  {
    PyObject *id = PyTuple_GET_ITEM(p, 4);
    int       over = 0;
    ok = (PyLong_CheckExact(id) != 0);
    s->ids[k] = ok ? (int64_t)PyLong_AsLongLongAndOverflow(id, &over) : 0;
    ok = ok && (over == 0);
  }
  if (ok && (fields > 5))
  {
    PyObject *clear = PyTuple_GET_ITEM(p, 5);
    ok = (PyFloat_CheckExact(clear) != 0);
    s->clear[k] = ok ? PyFloat_AS_DOUBLE(clear) : 1.0;
  }
  return ok;
}

/* The looks' things into the five arrays' rows: their kinds, a list; None where a thing is no such box. */
static PyObject *looks_rows(const PyArrayObject_fields *c, const PyArrayObject_fields *h, const PyArrayObject_fields *t,
                            const PyArrayObject_fields *i, const PyArrayObject_fields *f, Py_ssize_t count,
                            PyObject *const *args)
{
  PyObject *out = Py_None;
  const looks_rows_t s = {(double *)(void *)c->data, (double *)(void *)h->data, (double *)(void *)t->data,
                     (int64_t *)(void *)i->data, (double *)(void *)f->data};
  bool          ok = true;
  for (Py_ssize_t k = 0; ok && (k < count); k++)
  {
    ok = stacked_row(PyList_GET_ITEM(args[0], k), k, &s);
  }
  if (ok)
  {
    out = PyList_New(count);
    for (Py_ssize_t k = 0; (out != NULL) && (k < count); k++)
    {
      PyList_SET_ITEM(out, k, Py_NewRef(PyTuple_GET_ITEM(PyList_GET_ITEM(args[0], k), 0)));
    }
  }
  return out;
}

/* looks_stacked's arrays held and filled: the kinds, None where an array is no such array or a thing no such box. */
static PyObject *looks_kinds(PyObject *const *args)
{
  PyObject                    *out = Py_None;
  const Py_ssize_t            count = PyList_GET_SIZE(args[0]);
  const PyArrayObject_fields *c = plain(args[1], (int)NPY_DOUBLE, count * 3, true);
  const PyArrayObject_fields *h = plain(args[2], (int)NPY_DOUBLE, count * 3, true);
  const PyArrayObject_fields *t = plain(args[3], (int)NPY_DOUBLE, count * 9, true);
  const PyArrayObject_fields *i = plain(args[4], (int)NPY_INT64, count, true);
  const PyArrayObject_fields *f = plain(args[5], (int)NPY_DOUBLE, count, true);
  if ((c != NULL) && (h != NULL) && (t != NULL) && (i != NULL) && (f != NULL))
  {
    out = looks_rows(c, h, t, i, f, count, args);
  }
  return out;
}

/* looks_stacked(looks, centre, half, turn, ids, clear): the list `looks`' things into the arrays - (n, 3), (n, 3) and
 * (n, 3, 3) float64, (n,) int64 and float64 - and their kinds, a list; None where a thing is no such box or an array
 * no such array: Python's own way then, the arrays' contents nothing. */
PyObject *quick_looks_stacked(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = Py_None;

  (void)self;
  if ((n == 6) && (PyList_CheckExact(args[0]) != 0))
  {
    out = looks_kinds(args);
  }
  return out;
}

/* A turn's three rows of `r` as a tuple of three tuples of floats; NULL, its error set, where none can be made. */
static PyObject *turned(const double *r)
{
  PyObject *out = PyTuple_New(3);

  for (Py_ssize_t k = 0; (out != NULL) && (k < 3); k++)
  {
    PyObject *row = quick_tuple3_f64(r[k * 3], r[(k * 3) + 1], r[(k * 3) + 2]);
    if (row != NULL)
    {
      PyTuple_SET_ITEM(out, k, row);
    }
    else
    {
      Py_CLEAR(out);
    }
  }
  return out;
}

/* The floor velocity `v` as `tuple(map(float, v))` lays it - its floats themselves, in a tuple of its own -; NULL with
 * no error where it is no tuple of floats, with one where none can be made. */
static PyObject *floats(PyObject *v)
{
  const Py_ssize_t size = (PyTuple_CheckExact(v) != 0) ? PyTuple_GET_SIZE(v) : -1;
  bool             ok = (size >= 0);
  PyObject        *out = NULL;

  for (Py_ssize_t k = 0; ok && (k < size); k++)
  {
    ok = (PyFloat_CheckExact(PyTuple_GET_ITEM(v, k)) != 0);
  }
  if (ok)
  {
    out = PyTuple_New(size);
    for (Py_ssize_t k = 0; (out != NULL) && (k < size); k++)
    {
      PyTuple_SET_ITEM(out, k, Py_NewRef(PyTuple_GET_ITEM(v, k)));
    }
  }
  return out;
}

/* What `things_laid` is given: the lists of a thing's kind, slot, clear and swell, its floor velocities' or NULL, and
 * the arrays' rows. */
typedef struct
{
  PyObject     *lists[4];
  PyObject     *vel;
  const double *centre;
  const double *half;
  const double *turn;
} looks_boxes_t;

/* Thing `k` of `b`: (kind, centre, half sizes, turn, slot, clear, swell[, floor velocity]); NULL, its error set where
 * none can be made, `*miss` set where its floor velocity is no tuple of floats. */
static PyObject *thing(const looks_boxes_t *b, Py_ssize_t k, bool *miss)
{
  const Py_ssize_t fields = (b->vel != NULL) ? 8 : 7;
  PyObject        *parts[8] = {NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL};
  bool             whole = true;
  PyObject        *out = NULL;

  /* each made where the one before was: none is made over another's error */
  parts[1] = quick_tuple3_f64(b->centre[k * 3], b->centre[(k * 3) + 1], b->centre[(k * 3) + 2]);
  parts[2] = (parts[1] != NULL) ? quick_tuple3_f64(b->half[k * 3], b->half[(k * 3) + 1], b->half[(k * 3) + 2]) : NULL;
  parts[3] = (parts[2] != NULL) ? turned(&b->turn[k * 9]) : NULL;
  parts[7] = ((parts[3] != NULL) && (b->vel != NULL)) ? floats(PyList_GET_ITEM(b->vel, k)) : NULL;
  parts[0] = Py_NewRef(PyList_GET_ITEM(b->lists[0], k));
  for (Py_ssize_t f = 1; f < 4; f++)
  {
    parts[f + 3] = Py_NewRef(PyList_GET_ITEM(b->lists[f], k));
  }
  for (Py_ssize_t f = 0; f < fields; f++)
  {
    whole = whole && (parts[f] != NULL);
  }
  *miss = (b->vel != NULL) && (parts[7] == NULL) && (PyErr_Occurred() == NULL);
  out = whole ? PyTuple_New(fields) : NULL;
  for (Py_ssize_t f = 0; f < 8; f++)
  {
    if ((out != NULL) && (f < fields))
    {
      PyTuple_SET_ITEM(out, f, parts[f]);
    }
    else
    {
      Py_XDECREF(parts[f]);
    }
  }
  return out;
}

/* The `count` things of the parts, a tuple each in a list: None where a part's is none, NULL on an error. */
static PyObject *things_made(PyObject *const *args, Py_ssize_t n, const PyArrayObject_fields *c,
                             const PyArrayObject_fields *h, const PyArrayObject_fields *t, Py_ssize_t count)
{
  const looks_boxes_t b = {{args[0], args[4], args[5], args[6]}, (n == 8) ? args[7] : NULL,
                     (const double *)(const void *)c->data, (const double *)(const void *)h->data,
                     (const double *)(const void *)t->data};
  bool          miss = false;
  PyObject *out = PyList_New(count);

  for (Py_ssize_t k = 0; (out != NULL) && (k < count); k++)
  {
    PyObject *row = thing(&b, k, &miss);
    if (row != NULL)
    {
      PyList_SET_ITEM(out, k, row);
    }
    else
    {
      Py_CLEAR(out);
    }
  }
  if ((out == NULL) && miss)
  {
    out = Py_None;
  }
  return out;
}

/* things_laid's parts held, and their things made: None where a part is no such list or array. */
static PyObject *things_listed(PyObject *const *args, Py_ssize_t n)
{
  PyObject                    *out = Py_None;
  const Py_ssize_t            count = PyList_GET_SIZE(args[0]);
  const PyArrayObject_fields *c = plain(args[1], (int)NPY_DOUBLE, count * 3, false);
  const PyArrayObject_fields *h = plain(args[2], (int)NPY_DOUBLE, count * 3, false);
  const PyArrayObject_fields *t = plain(args[3], (int)NPY_DOUBLE, count * 9, false);
  bool                        ok = (c != NULL) && (h != NULL) && (t != NULL);
  for (Py_ssize_t a = 4; ok && (a < n); a++)
  {
    ok = (PyList_CheckExact(args[a]) != 0) && (PyList_GET_SIZE(args[a]) == count);
  }
  if (ok)
  {
    out = things_made(args, n, c, h, t, count);
  }
  return out;
}

/* things_laid(kinds, centre, half, turn, slots, clears, swells[, vels]): `registry.boxed`'s parts as a list of things,
 * a tuple each, their numbers Python's floats; None where a part is no list of their count or no such array, or a
 * floor velocity no tuple of floats: Python's own way then. */
PyObject *quick_things_laid(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = Py_None;

  (void)self;
  if (((n == 7) || (n == 8)) && (PyList_CheckExact(args[0]) != 0))
  {
    out = things_listed(args, n);
  }
  return out;
}

/* The map's fields `boxed` reads, each a float64 array over its slots, and what it is asked: the least salience taken,
 * a look's seconds, the floor speed of each slot. */
typedef struct
{
  const double *on;
  const double *salience;
  const double *shown;
  const double *swell;
  const double *vel;
  const double *moving;
  const double *clear;
  const double *hyp;
  double        least;
  double        look_s;
} looks_map_t;

/* Whether `kind`, a slot's, is a door: 1, 0, or -1 where it is neither a word nor None - Python's own `==` then. */
static int is_door(PyObject *kind)
{
  int out = -1;

  if (PyUnicode_CheckExact(kind) != 0)
  {
    out = (PyUnicode_CompareWithASCIIString(kind, "door") == 0) ? 1 : 0;
  }
  else if (kind == Py_None)
  {
    out = 0;
  }
  else
  {
    /* another object: its own equality */
  }
  return out;
}

/* Slot `i`'s place `k` in the lists `out` (kinds, slots, clears, swells, floor velocities), `kinds` the map's: 0, or
 * -1 with an error set where a number cannot be made. The swell is the slot's and a door's look wake - a look's
 * seconds times what it shows times its floor speed -, summed as numpy sums it: one product after another, one sum. */
static int boxed_row(const looks_map_t *m, PyObject *kinds, Py_ssize_t i, Py_ssize_t k, PyObject *const *out)
{
  PyObject    *kind = PyList_GET_ITEM(kinds, i);
  const double wake = ((is_door(kind) == 1) ? 1.0 : 0.0) * m->shown[i];
  const double wide = (m->look_s * wake) * m->hyp[i];
  PyObject    *parts[4] = {NULL, NULL, NULL, NULL};
  int          rc = 0;

  /* each made where the one before was: none is made over another's error */
  parts[0] = PyLong_FromSsize_t(i);
  parts[1] = (parts[0] != NULL) ? PyFloat_FromDouble(m->clear[i]) : NULL;
  parts[2] = (parts[1] != NULL) ? PyFloat_FromDouble(m->swell[i] + wide) : NULL;
  parts[3] = (parts[2] != NULL) ? quick_tuple2_f64(m->moving[i] * m->vel[i * 3], m->moving[i] * m->vel[(i * 3) + 2])
                                : NULL;
  PyList_SET_ITEM(out[0], k, Py_NewRef(kind));
  for (Py_ssize_t p = 0; p < 4; p++)
  {
    if (parts[p] != NULL)
    {
      PyList_SET_ITEM(out[p + 1], k, parts[p]);
    }
    else
    {
      rc = -1;
    }
  }
  return rc;
}

/* The slots of `m`'s map that are on at its least salience, their indices into `taken`; how many, or -1 where a kind
 * among them is no word (is_door). */
static Py_ssize_t boxed_taken(const looks_map_t *m, PyObject *kinds, Py_ssize_t slots, Py_ssize_t *taken)
{
  Py_ssize_t count = 0;

  for (Py_ssize_t i = 0; (count >= 0) && (i < slots); i++)
  {
    if ((m->on[i] > 0.0) && (m->salience[i] >= m->least))
    {
      taken[count] = i;
      count = (is_door(PyList_GET_ITEM(kinds, i)) >= 0) ? (count + 1) : -1;
    }
  }
  return count;
}

/* The rows `taken` (`count` of them, `width` doubles each) of the float64 array `from` as an array of its own, `nd`
 * dimensions `dims`; NULL, its error set, where none can be made. */
static PyObject *gathered(const PyArrayObject_fields *from, const Py_ssize_t *taken, Py_ssize_t count, int nd,
                          npy_intp *dims, Py_ssize_t width)
{
  PyObject *out = PyArray_SimpleNew(nd, dims, (int)NPY_DOUBLE);

  if (out != NULL)
  {
    double       *dst = (double *)(void *)quick_arr_fields(out)->data;
    const double *src = (const double *)(const void *)from->data;
    for (Py_ssize_t k = 0; k < count; k++)
    {
      for (Py_ssize_t f = 0; f < width; f++)
      {
        dst[(k * width) + f] = src[(taken[k] * width) + f];
      }
    }
  }
  return out;
}

/* The slots' count of a map at most: wbc_registry.h's. */
#define LOOKS_SLOTS 1024
/* map_boxed's arguments, and those of them that are the map's fields, a float64 array each. */
#define BOXED_ARGS   14
#define BOXED_FIELDS 11

/* The boxes of the slots `taken` (`count` of them) of `m`'s map, `a` its fields' arrays from the floor speeds on: the
 * tuple `boxed_twin` gives; NULL, its error set, where a part cannot be made. */
static PyObject *boxed_laid(const looks_map_t *m, PyObject *kinds, const PyArrayObject_fields *const *a,
                            const Py_ssize_t *taken, Py_ssize_t count)
{
  npy_intp  dims[3] = {(npy_intp)count, 3, 3};
  PyObject *parts[8] = {NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL};
  PyObject *out = NULL;
  bool      whole = true;

  /* each made where the one before was: none is made over another's error */
  parts[0] = PyList_New(count);
  parts[1] = (parts[0] != NULL) ? gathered(a[8], taken, count, 2, dims, 3) : NULL;
  parts[2] = (parts[1] != NULL) ? gathered(a[9], taken, count, 2, dims, 3) : NULL;
  parts[3] = (parts[2] != NULL) ? gathered(a[10], taken, count, 3, dims, 9) : NULL;
  parts[4] = (parts[3] != NULL) ? PyList_New(count) : NULL;
  parts[5] = (parts[4] != NULL) ? PyList_New(count) : NULL;
  parts[6] = (parts[5] != NULL) ? PyList_New(count) : NULL;
  parts[7] = (parts[6] != NULL) ? PyList_New(count) : NULL;
  whole = (parts[7] != NULL);
  if (whole)
  {
    PyObject *const lists[5] = {parts[0], parts[4], parts[5], parts[6], parts[7]};
    for (Py_ssize_t k = 0; whole && (k < count); k++)
    {
      whole = (boxed_row(m, kinds, taken[k], k, lists) == 0);
    }
  }
  out = whole ? PyTuple_New(8) : NULL;
  for (Py_ssize_t p = 0; p < 8; p++)
  {
    if (out != NULL)
    {
      PyTuple_SET_ITEM(out, p, parts[p]);
    }
    else
    {
      Py_XDECREF(parts[p]);
    }
  }
  return out;
}

/* map_boxed's fields held, and the boxes of the slots taken laid: None where a field is no such array. */
static PyObject *map_boxes(PyObject *const *args)
{
  /* what a slot's field takes, doubles: its hypotenuse, on, salience, shown, swell, its velocity, moving, clear, its
   * centre, its half sizes and its turn */
  static const Py_ssize_t BOXED_WIDTHS[BOXED_FIELDS] = {1, 1, 1, 1, 1, 3, 1, 1, 3, 3, 9};

  PyObject                    *out = Py_None;
  const Py_ssize_t            slots = PyList_GET_SIZE(args[0]);
  const PyArrayObject_fields *a[BOXED_FIELDS];
  bool                        ok = true;
  for (Py_ssize_t f = 0; f < BOXED_FIELDS; f++)
  {
    a[f] = plain(args[f + 3], (int)NPY_DOUBLE, slots * BOXED_WIDTHS[f], false);
    ok = ok && (a[f] != NULL);
  }
  if (ok)
  {
    const looks_map_t      m = {(const double *)(const void *)a[1]->data, (const double *)(const void *)a[2]->data,
                          (const double *)(const void *)a[3]->data, (const double *)(const void *)a[4]->data,
                          (const double *)(const void *)a[5]->data, (const double *)(const void *)a[6]->data,
                          (const double *)(const void *)a[7]->data, (const double *)(const void *)a[0]->data,
                          PyFloat_AS_DOUBLE(args[1]), PyFloat_AS_DOUBLE(args[2])};
    Py_ssize_t       taken[LOOKS_SLOTS];
    const Py_ssize_t count = boxed_taken(&m, args[0], slots, taken);
    out = (count >= 0) ? boxed_laid(&m, args[0], a, taken, count) : Py_None;
  }
  return out;
}

/* map_boxed(kinds, least, look_s, hyp, on, salience, shown, swell, vel, moving, clear, centre, half, turn): the map's
 * boxes as `registry.boxed_twin` lays them - (kinds, centres, half sizes, turns, slots, clears, swells, floor
 * velocities) of the slots on at `least` salience -, `hyp` each slot's floor speed; None where a field is no float64
 * array over the kinds' slots or a kind taken is no word: Python's own way then. */
PyObject *quick_map_boxed(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = Py_None;

  (void)self;
  if ((n == BOXED_ARGS) && (PyList_CheckExact(args[0]) != 0) && (PyFloat_CheckExact(args[1]) != 0)
      && (PyFloat_CheckExact(args[2]) != 0) && (PyList_GET_SIZE(args[0]) <= LOOKS_SLOTS))
  {
    out = map_boxes(args);
  }
  return out;
}
