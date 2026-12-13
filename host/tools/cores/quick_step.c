/** quick_step.c - the robot's step's ask and senses laid into its struct, its C called and its answer made in one C call
 * (tools.cores.step's `_stepped`): its pointed write, the robot's contacts, the ask's fields as numpy's assignments set
 * them (its defaults `_stepped`'s), the call - the interpreter let go, as ctypes lets it go - and its dict, the same
 * objects; a sensing not the robot's compiled sensing's last, a value of another kind or layout its miss, Python's path
 * then. The host's alone. */
#define NO_IMPORT_ARRAY
#include "quick_step.h"
#include <numpy/arrayscalars.h>

#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

static PyObject *K[KEYS];

/* Field `f` of the struct's memory, at its offset, as the type the step's C lays there. */
static inline int *fi(const step_t *t, int f)
{
  return (int *)&t->k[t->off[f]];
}

static inline double *fd(const step_t *t, int f)
{
  return (double *)&t->k[t->off[f]];
}

static inline void **fp(const step_t *t, int f)
{
  return (void **)&t->k[t->off[f]];
}

/* A stepper let go: its references and its memory. */
static void freed(step_t *t)
{
  Py_XDECREF(t->keys);
  Py_XDECREF(t->miss);
  Py_XDECREF(t->singular);
  PyMem_Free(t->spread);
  PyMem_Free(t);
}

static void dropped(PyObject *capsule)
{
  step_t *t = PyCapsule_GetPointer(capsule, "quick.step");

  if (t != NULL)
  {
    freed(t);
  }
}

/* An ndarray of native float64, C-contiguous and aligned with at least `min_elems`: its data; else NULL. */
static double *f64(PyObject *o, npy_intp min_elems)
{
  double *data = NULL;

  if ((o != NULL) && PyArray_Check(o))
  {
    PyArrayObject *a = (PyArrayObject *)o;

    if ((PyArray_TYPE(a) == (int)NPY_DOUBLE) && PyArray_IS_C_CONTIGUOUS(a) && PyArray_ISALIGNED(a)
        && PyArray_ISNOTSWAPPED(a) && (PyArray_SIZE(a) >= min_elems))
    {
      data = (double *)PyArray_DATA(a);
    }
  }
  return data;
}

/* `o` as float() reads it where it is a number - Python's, numpy's or a 0-d array -: true; else false, no error set. */
static bool real(PyObject *o, double *x)
{
  bool is = false;

  if ((o != NULL) && (PyFloat_Check(o) || PyLong_Check(o) || PyArray_IsScalar(o, Number) || PyArray_IsScalar(o, Bool)
                      || (PyArray_Check(o) && (PyArray_NDIM((PyArrayObject *)o) == 0))))
  {
    *x = PyFloat_AsDouble(o);
    if ((*x != -1.0) || (PyErr_Occurred() == NULL))
    {
      is = true;
    }
    else
    {
      PyErr_Clear();
    }
  }
  return is;
}

/* `o` into the n doubles at `d` as numpy's `d[:] = o` sets them, `d` laid (n / cols, cols) where `cols`: an ndarray of
 * float64 of that shape, a number everywhere, a sequence of n numbers where `d` is flat; else false. */
static bool fill(PyObject *o, double *d, Py_ssize_t n, Py_ssize_t cols)
{
  double x;
  bool   done = false;

  if ((o != NULL) && PyArray_Check(o) && (PyArray_NDIM((PyArrayObject *)o) > 0))
  {
    PyArrayObject  *a = (PyArrayObject *)o;
    const npy_intp *dims = PyArray_DIMS(a);
    const bool      laid = (cols != 0) ? ((PyArray_NDIM(a) == 2) && (dims[0] == (n / cols)) && (dims[1] == cols))
                                       : ((PyArray_NDIM(a) == 1) && (dims[0] == n));
    const double   *src = f64(o, n);

    if (laid && (src != NULL))
    {
      (void)memcpy(d, src, (size_t)n * sizeof(double));
      done = true;
    }
  }
  else if (real(o, &x))
  {
    for (Py_ssize_t i = 0; i < n; i++)
    {
      d[i] = x;
    }
    done = true;
  }
  else
  {
    done = (cols == 0) && (o != NULL) && (PyTuple_Check(o) || PyList_Check(o)) && (PySequence_Fast_GET_SIZE(o) == n);
    for (Py_ssize_t i = 0; done && (i < n); i++)
    {
      done = real(PySequence_Fast_GET_ITEM(o, i), &d[i]);
    }
  }
  return done;
}

/* [bool(x) for x in o] into two ints, `o` a tuple or list of two; else false. */
static bool truths(PyObject *o, int *d)
{
  bool done = (o != NULL) && (PyTuple_Check(o) || PyList_Check(o)) && (PySequence_Fast_GET_SIZE(o) == 2);

  for (Py_ssize_t i = 0; done && (i < 2); i++)
  {
    const int b = PyObject_IsTrue(PySequence_Fast_GET_ITEM(o, i));

    if (b >= 0)
    {
      d[i] = b;
    }
    else
    {
      PyErr_Clear();
      done = false;
    }
  }
  return done;
}

/* An integer as int() takes it (Python's or numpy's): true; else false, no error set. */
static bool whole(PyObject *o, int *d)
{
  bool is = false;

  if ((o != NULL) && (PyLong_Check(o) || PyArray_IsScalar(o, Integer)))
  {
    const long v = PyLong_AsLong(o);

    if (((v != -1) || (PyErr_Occurred() == NULL)) && (v >= INT_MIN) && (v <= INT_MAX))
    {
      *d = (int)v;
      is = true;
    }
    else
    {
      PyErr_Clear();
    }
  }
  return is;
}

/* `d`'s value for key `k` (borrowed), NULL where it has none - an error raised by the lookup cleared, `*bad` set. */
static PyObject *got(PyObject *d, int k, bool *bad)
{
  PyObject *v = PyDict_GetItemWithError(d, K[k]);

  if ((v == NULL) && (PyErr_Occurred() != NULL))
  {
    PyErr_Clear();
    *bad = true;
  }
  return v;
}

/* `ask`'s `k` into n doubles (`fill`), `none` everywhere where it has none. */
static bool filled(PyObject *ask, int k, double *d, Py_ssize_t n, Py_ssize_t cols, double none, bool *bad)
{
  PyObject *o = got(ask, k, bad);
  bool      done;

  if (o != NULL)
  {
    done = fill(o, d, n, cols);
  }
  else
  {
    for (Py_ssize_t i = 0; i < n; i++)
    {
      d[i] = none;
    }
    done = !*bad;
  }
  return done;
}

/* `ask`'s `k` as float() reads it, `none` where it has none. */
static bool number(PyObject *ask, int k, double *x, double none, bool *bad)
{
  PyObject *o = got(ask, k, bad);
  bool      done;

  if (o != NULL)
  {
    done = real(o, x);
  }
  else
  {
    *x = none;
    done = !*bad;
  }
  return done;
}

/* A derate, lo or hi (`_spread`): an ndarray of nd float64 pointed at, a number broadcast into `buf`; else NULL. */
static double *spread(PyObject *o, double *buf, Py_ssize_t nd, double none)
{
  double  x = none;
  double *at = NULL;

  if ((o != NULL) && PyArray_Check(o) && (PyArray_NDIM((PyArrayObject *)o) == 1))
  {
    if (PyArray_DIMS((PyArrayObject *)o)[0] == nd)
    {
      at = f64(o, nd);
    }
  }
  else if ((o == NULL) || real(o, &x))
  {
    for (Py_ssize_t i = 0; i < nd; i++)
    {
      buf[i] = x;
    }
    at = buf;
  }
  else
  {
    /* a value no number: not as laid */
  }
  return at;
}

/* The robot's sensing pointed at, `_stepped`'s pointed write: its compiled sensing's last, `s`'s the same
 * objects. */
static bool pointed(step_t *t, PyObject *kobj, PyObject *s)
{
  PyObject *sensed = PyObject_GetAttr(kobj, K[K_SENSED]);
  PyObject *placed = PyObject_GetAttr(kobj, K[K_PLACED]);
  PyObject *last = (sensed != NULL) ? PyObject_GetAttr(sensed, K[K_LAST]) : NULL;
  PyObject *c = (sensed != NULL) ? PyObject_GetAttr(sensed, K[K_C]) : NULL;
  bool      ok = (last != NULL) && (c != NULL) && (placed != NULL) && PyTuple_Check(last)
            && (PyTuple_GET_SIZE(last) == 2) && PyDict_Check(PyTuple_GET_ITEM(last, 0)) && PyTuple_Check(placed)
            && (PyTuple_GET_SIZE(placed) == 2) && (PyTuple_GET_ITEM(placed, 0) == c)
            && PyArray_Check(PyTuple_GET_ITEM(placed, 1));

  if (ok)
  {
    PyObject      *was = PyTuple_GET_ITEM(last, 0);
    PyObject      *laid = PyTuple_GET_ITEM(placed, 1);
    PyArrayObject *offs = (PyArrayObject *)laid;
    const uint64_t base = PyLong_AsUnsignedLongLong(PyTuple_GET_ITEM(last, 1));

    ok = (PyErr_Occurred() == NULL) && (PyArray_TYPE(offs) == (int)NPY_UINT64) && PyArray_IS_C_CONTIGUOUS(offs)
         && (PyArray_SIZE(offs) == t->npointed);
    for (Py_ssize_t i = 0; ok && (i < PyTuple_GET_SIZE(t->keys)); i++)
    {
      PyObject *key = PyTuple_GET_ITEM(t->keys, i);
      PyObject *mine = PyDict_GetItemWithError(s, key);
      PyObject *theirs = PyDict_GetItemWithError(was, key);

      ok = (PyErr_Occurred() == NULL) && (mine == theirs);
    }
    if (ok)
    {
      uint64_t       *words = &((uint64_t *)(void *)t->k)[t->pointed];
      const uint64_t *off = (const uint64_t *)PyArray_DATA(offs);

      for (Py_ssize_t i = 0; i < t->npointed; i++)
      {
        words[i] = off[i] + base;
      }
    }
  }
  PyErr_Clear();
  Py_XDECREF(sensed);
  Py_XDECREF(placed);
  Py_XDECREF(last);
  Py_XDECREF(c);
  return ok;
}

/* Contact `c`'s `k` (`got`): none there, or read by `whole` into `*d`. */
static bool part(PyObject *c, int k, int *d, bool *bad)
{
  PyObject *o = got(c, k, bad);

  return ((o == NULL) && !*bad) || whole(o, d);
}

/* The robot's contacts (`s.get('contacts', ())`) pointed at, their patches, bodies and give: false where one is not as
 * laid. */
static bool touched(step_t *t, PyObject *s)
{
  static const int ptrs[5][2] = {{K_J, F_CJ}, {K_P, F_CP}, {K_DJV, F_CDJV}, {K_F, F_CF}, {K_N, F_CN}};
  bool             bad = false;
  PyObject        *contacts = got(s, K_CONTACTS, &bad);
  Py_ssize_t       nc = 0;
  bool             ok = !bad && ((contacts == NULL) || PyList_Check(contacts) || PyTuple_Check(contacts));

  if (ok && (contacts != NULL))
  {
    nc = PySequence_Fast_GET_SIZE(contacts);
    ok = nc <= t->most;
  }
  for (Py_ssize_t at = 0; ok && (at < nc); at++)
  {
    PyObject *c = PySequence_Fast_GET_ITEM(contacts, at);
    double    give = 0.0;
    int       patch = 0;
    int       body = 0;

    ok = PyDict_Check(c) != 0;
    for (int j = 0; ok && (j < 5); j++)
    {
      double *each = f64(got(c, ptrs[j][0], &bad), (j == 0) ? (3 * (*fi(t, F_N))) : 3);

      fp(t, ptrs[j][1])[at] = each;
      ok = each != NULL;
    }
    ok = ok && part(c, K_PATCH, &patch, &bad) && part(c, K_BODY, &body, &bad);
    if (ok)
    {
      PyObject *o = got(c, K_GIVE, &bad);

      ok = ((o == NULL) && !bad) || real(o, &give);
    }
    fi(t, F_CPATCH)[at] = patch;
    fi(t, F_CBODY)[at] = body;
    fd(t, F_CGIVE)[at] = give;
  }
  *fi(t, F_NC) = (int)nc;
  return ok;
}

/* The ask's swings and folds (`swing`, `fold`: {side: ...}): false where one is not as laid. */
static bool sides(step_t *t, PyObject *ask)
{
  bool      bad = false;
  PyObject *swing = got(ask, K_SWING, &bad);
  PyObject *fold = got(ask, K_FOLD, &bad);
  bool      ok = !bad && ((swing == NULL) || PyDict_Check(swing)) && ((fold == NULL) || PyDict_Check(fold));

  for (long side = 0; ok && (side < 2); side++)
  {
    PyObject *key = PyLong_FromLong(side);
    PyObject *sw = ((key != NULL) && (swing != NULL)) ? PyDict_GetItemWithError(swing, key) : NULL;
    PyObject *fo = ((key != NULL) && (fold != NULL)) ? PyDict_GetItemWithError(fold, key) : NULL;
    double    v[3];

    ok = (key != NULL) && (PyErr_Occurred() == NULL);
    Py_XDECREF(key);
    fi(t, F_SWING)[side] = (sw != NULL) ? 1 : 0;
    fi(t, F_FOLD)[side] = (fo != NULL) ? 1 : 0;
    ok = ok && ((sw == NULL) || (PyTuple_Check(sw) && (PyTuple_GET_SIZE(sw) == 4)
                                 && fill(PyTuple_GET_ITEM(sw, 0), &fd(t, F_SWING_AT)[3 * side], 3, 0)
                                 && fill(PyTuple_GET_ITEM(sw, 1), &fd(t, F_SWING_SPEED)[3 * side], 3, 0)
                                 && fill(PyTuple_GET_ITEM(sw, 2), &fd(t, F_SWING_ACC)[3 * side], 3, 0)
                                 && fill(PyTuple_GET_ITEM(sw, 3), &fd(t, F_SWING_QUAT)[4 * side], 4, 0)));
    ok = ok && ((fo == NULL) || (PyTuple_Check(fo) && (PyTuple_GET_SIZE(fo) == 3) && real(PyTuple_GET_ITEM(fo, 0), &v[0])
                                 && real(PyTuple_GET_ITEM(fo, 1), &v[1]) && real(PyTuple_GET_ITEM(fo, 2), &v[2])));
    if (ok && (fo != NULL))
    {
      fd(t, F_FOLD_KNEE)[side] = v[0];
      fd(t, F_FOLD_RATE)[side] = v[1];
      fd(t, F_FOLD_ACC)[side] = v[2];
    }
  }
  PyErr_Clear();
  return ok;
}

/* Two flags of the ask (`truths`), zeros where it has none: `ok` held on where they are as laid. */
static bool paired(PyObject *o, int *d, bool ok)
{
  if (o == NULL)
  {
    d[1] = 0;
    d[0] = 0;
  }
  return ok && ((o == NULL) || truths(o, d));
}

/* The ask's WEP flag where `ok`: whether it is read. */
static bool weighed(step_t *t, PyObject *wep, bool ok)
{
  bool read = ok;

  if (ok)
  {
    const int on = (wep == NULL) ? 0 : PyObject_IsTrue(wep);

    read = on >= 0;
    *fi(t, F_WEP) = (on > 0) ? 1 : 0;
  }
  return read;
}

/* The ask's flags, numbers and small arrays, `_stepped`'s defaults where it has none: false where one is not as laid. */
static bool asked(step_t *t, PyObject *ask)
{
  bool       bad = false;
  PyObject  *turns = got(ask, K_TURNS, &bad);
  PyObject  *kdot = got(ask, K_KDOT, &bad);
  PyObject  *let_go = got(ask, K_LET_GO, &bad);
  PyObject  *open = got(ask, K_OPEN, &bad);
  PyObject  *twist = got(ask, K_TWIST, &bad);
  PyObject  *free_ = got(ask, K_FREE, &bad);
  PyObject  *wep = got(ask, K_WEP, &bad);
  Py_ssize_t nturns = 0;
  bool       ok = !bad && truths(got(ask, K_STANCE, &bad), fi(t, F_STANCE))
            && fill(got(ask, K_COM_ACC, &bad), fd(t, F_COM_ACC), 3, 0);
  ok = ok && ((turns == NULL) || PyTuple_Check(turns) || PyList_Check(turns));
  if (ok && (turns != NULL))
  {
    nturns = PySequence_Fast_GET_SIZE(turns);
    ok = nturns <= 2;
  }
  for (Py_ssize_t i = 0; ok && (i < nturns); i++)
  {
    ok = fill(PySequence_Fast_GET_ITEM(turns, i), &fd(t, F_TURN)[4 * i], 4, 0);
  }
  *fi(t, F_NTURNS) = (int)nturns;
  *fi(t, F_KDOT_GIVEN) = ((kdot != NULL) && (kdot != Py_None)) ? 1 : 0;
  ok = ok && ((kdot == NULL) || (kdot == Py_None) || fill(kdot, fd(t, F_KDOT), 3, 0));
  ok = paired(let_go, fi(t, F_LET_GO), ok);
  ok = ok && filled(ask, K_SETTLE, fd(t, F_SETTLE), 12, 6, 0.0, &bad) && filled(ask, K_EDGE, fd(t, F_EDGE), 2, 0, 0.0, &bad)
       && filled(ask, K_MU, fd(t, F_MUS), 2, 0, t->mu, &bad) && filled(ask, K_RESTS, fd(t, F_RESTS), 2, 0, 0.0, &bad)
       && filled(ask, K_SLIDE, fd(t, F_SLIDE), 3, 0, 0.0, &bad)
       && number(ask, K_FZ_CAP, fd(t, F_FZ_CAP), INFINITY, &bad) && number(ask, K_SLID_CAP, fd(t, F_SLID_CAP), INFINITY, &bad)
       && number(ask, K_HAND_CAP, fd(t, F_HAND_CAP), 0.0, &bad)
       && filled(ask, K_LET_CAP, fd(t, F_LET_CAP), 2, 0, INFINITY, &bad)
       && filled(ask, K_LET_HOLD, fd(t, F_LET_HOLD), 2, 0, 0.0, &bad);
  if (open == NULL)
  {
    fd(t, F_FREED)[1] = 0.0;
    fd(t, F_FREED)[0] = 0.0;
    *fd(t, F_OPEN_KD) = 0.0;
    *fd(t, F_OPEN_KP) = 0.0;
  }
  ok = ok && ((open == NULL) || ((PyTuple_Check(open) || PyList_Check(open)) && (PySequence_Fast_GET_SIZE(open) == 3)
                                 && real(PySequence_Fast_GET_ITEM(open, 0), fd(t, F_OPEN_KP))
                                 && real(PySequence_Fast_GET_ITEM(open, 1), fd(t, F_OPEN_KD))
                                 && fill(PySequence_Fast_GET_ITEM(open, 2), fd(t, F_FREED), 2, 0)));
  ok = ok && number(ask, K_STRIDES, fd(t, F_STRIDES), 0.0, &bad) && number(ask, K_BORNE, fd(t, F_BORNE), 0.0, &bad)
       && number(ask, K_HOLD, fd(t, F_HOLD), 1.0, &bad) && number(ask, K_SAT, fd(t, F_SAT), 0.0, &bad)
       && number(ask, K_LEAN, fd(t, F_LEAN), 0.0, &bad);
  if (twist == NULL)
  {
    *fd(t, F_CHAIN_VX) = 0.0;
  }
  ok = ok && ((twist == NULL) || ((PyTuple_Check(twist) || PyList_Check(twist)) && (PySequence_Fast_GET_SIZE(twist) > 0)
                                  && real(PySequence_Fast_GET_ITEM(twist, 0), fd(t, F_CHAIN_VX))));
  ok = paired(free_, fi(t, F_CHAIN_FREE), ok);
  ok = ok && filled(ask, K_KNEE_RATE, fd(t, F_KNEE_RATE), 2, 0, 0.0, &bad);
  ok = ok && filled(ask, K_HANG, fd(t, F_HANG), 2, 0, 0.0, &bad) && number(ask, K_HANG_RATE, fd(t, F_HANG_RATE), 0.0, &bad);
  ok = weighed(t, wep, ok);
  PyErr_Clear();
  return ok && !bad;
}

/* `at` laid into pointer field `f`: whether it is one. */
static bool put(step_t *t, int f, double *at)
{
  *fp(t, f) = at;
  return at != NULL;
}

/* `ask`'s `k`, a derate, lo or hi (`spread`), into pointer field `f`: false where not as laid. */
static bool spreads(step_t *t, PyObject *ask, int k, int f, double *buf, double none, bool *bad)
{
  double *at = spread(got(ask, k, bad), buf, t->nd, none);
  bool    ok = (at != NULL) && !*bad;

  if (ok)
  {
    *fp(t, f) = at;
  }
  return ok;
}

/* The robot's ask's arrays and its body's (`_stepped`'s): posture, derate, clamp, WEP, mass, lo and hi; false where not
 * as laid. Caller owns `held_refs[0..1]` (`clamp`, `wep`) across GIL-released execution. */
static bool arrays(step_t *t, PyObject *b, PyObject *ask, PyObject *held_refs[2])
{
  bool      bad = false;
  PyObject *clamp = PyObject_GetAttr(b, K[K_CLAMP]);
  PyObject *wep = PyObject_GetAttr(b, K[K_WEP]);
  PyObject *mass = PyObject_GetAttr(b, K[K_MASS]);
  bool      ok = (clamp != NULL) && (wep != NULL) && (mass != NULL) && put(t, F_CLAMP, f64(clamp, t->nd))
            && put(t, F_WEP_NM, f64(wep, t->nd)) && real(mass, fd(t, F_MASS))
            && put(t, F_POSTURE, f64(got(ask, K_POSTURE, &bad), t->nd));

  ok = ok && spreads(t, ask, K_DERATE, F_DERATE, t->spread, 1.0, &bad)
       && spreads(t, ask, K_LO, F_LO, &t->spread[t->nd], -INFINITY, &bad)
       && spreads(t, ask, K_HI, F_HI, &t->spread[2 * t->nd], INFINITY, &bad);
  PyErr_Clear();
  Py_XDECREF(mass);
  if (ok)
  {
    held_refs[0] = clamp;
    held_refs[1] = wep;
  }
  else
  {
    Py_XDECREF(clamp);
    Py_XDECREF(wep);
  }
  return ok;
}

static PyObject *copied(const double *d, int nd, npy_intp rows, npy_intp cols)
{
  npy_intp  dims[2] = {rows, cols};
  PyObject *out = PyArray_SimpleNew(nd, dims, NPY_DOUBLE);

  if (out != NULL)
  {
    const npy_intp count = rows * ((nd == 2) ? cols : 1);

    (void)memcpy(PyArray_DATA((PyArrayObject *)out), d, (size_t)count * sizeof(double));
  }
  return out;
}

/* The step's answer as `_stepped` makes it, `b.load` set. */
static PyObject *answer(step_t *t, PyObject *b)
{
  const int nd = *fi(t, F_ND);
  const int nn = *fi(t, F_N);
  const int nc = *fi(t, F_NC);
  const int copn = *fi(t, F_COP_N);
  PyObject *load = copied(fd(t, F_LOAD), 1, nd, 0);
  PyObject *out = NULL;
  if ((load != NULL) && (PyObject_SetAttr(b, K[K_LOAD], load) >= 0))
  {
    Py_DECREF(load);
    npy_intp  n_over = nd;
    PyObject *cop = PyList_New(copn);
    PyObject *over = PyArray_SimpleNew(1, &n_over, NPY_BOOL);
    PyObject *bears = Py_BuildValue("[dd]", fd(t, F_BEARS)[0], fd(t, F_BEARS)[1]);
    for (int side = 0; (cop != NULL) && (side < copn); side++)
    {
      PyObject *item = (fi(t, F_COP_NONE)[side] != 0) ? Py_NewRef(Py_None) : copied(&fd(t, F_COP)[2 * side], 1, 2, 0);
      if (item != NULL)
      {
        PyList_SET_ITEM(cop, side, item);
      }
      else
      {
        Py_CLEAR(cop);
      }
    }
    if (over != NULL)
    {
      for (int i = 0; i < nd; i++)
      {
        ((npy_bool *)PyArray_DATA((PyArrayObject *)over))[i] = (fi(t, F_OVER)[i] != 0) ? 1U : 0U;
      }
    }
    PyObject *values[] = {copied(fd(t, F_TAU), 1, nd, 0), copied(fd(t, F_QACC), 1, nn, 0), bears, cop, over,
                          PyList_New(0), PyTuple_New(0), copied(fd(t, F_FORCES), 2, nc, 3),
                          PyFloat_FromDouble(*fd(t, F_SCALE)), PyFloat_FromDouble(*fd(t, F_RESIDUAL)),
                          copied(fd(t, F_SOLES_FREE), 2, 2, 6), copied(fd(t, F_SOLES), 2, 2, 6),
                          copied(fd(t, F_ROWS_FREE), 1, 10, 0)};
    static const int keys[] = {K_TAU,   K_QACC,     K_BEARS, K_COP,   K_OVER,       K_SLACK, K_HELD,
                               K_BORNE, K_SCALE,    K_RESIDUAL, K_SOLES_FREE, K_SOLES, K_ROWS_FREE};
    out = PyDict_New();
    for (size_t i = 0; i < (sizeof(keys) / sizeof(keys[0])); i++)
    {
      if ((out != NULL) && ((values[i] == NULL) || (PyDict_SetItem(out, K[keys[i]], values[i]) < 0)))
      {
        Py_CLEAR(out);
      }
      Py_XDECREF(values[i]);
    }
    if ((out != NULL) && (PyErr_Occurred() != NULL))
    {
      Py_CLEAR(out);
    }
  }
  else
  {
    Py_XDECREF(load);
  }
  return out;
}

/* The keys interned once: false, Python's error set, where one is not. */
static bool interned(void)
{
  static const char *const NAMES[] = {QUICK_STEP_NAMES};
  bool ok = true;

  for (int i = 0; ok && (i < KEYS); i++)
  {
    if (K[i] == NULL)
    {
      K[i] = PyUnicode_InternFromString(NAMES[i]);
      ok = K[i] != NULL;
    }
  }
  return ok;
}

/* A stepper's struct laid from quick_stepper's arguments: false, Python's error set, where not. */
static bool laid(step_t *t, PyObject *const *args)
{
  bool ok = false;

  t->k = (char *)PyLong_AsVoidPtr(args[0]);
  t->step = (int (*)(void *))(uintptr_t)PyLong_AsVoidPtr(args[1]);
  for (int f = 0; f < FIELDS; f++)
  {
    t->off[f] = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[2], f));
  }
  t->most = PyLong_AsSsize_t(args[3]);
  t->pointed = PyLong_AsSsize_t(args[4]);
  t->npointed = PyLong_AsSsize_t(args[5]);
  t->mu = PyFloat_AsDouble(args[6]);
  if ((PyErr_Occurred() == NULL) && (t->k != NULL) && (t->step != NULL))
  {
    t->nd = *fi(t, F_ND);
    if (t->nd >= 0)
    {
      t->spread = PyMem_Calloc((3U * (size_t)t->nd) + 1U, sizeof(double));
      ok = t->spread != NULL;
      if (!ok)
      {
        (void)PyErr_NoMemory();
      }
    }
    else
    {
      PyErr_SetString(PyExc_ValueError, "stepper: negative nd");
    }
  }
  else if (PyErr_Occurred() == NULL)
  {
    PyErr_SetString(PyExc_ValueError, "stepper: null kernel or step pointer");
  }
  else
  {
    /* the arguments' own error stands */
  }
  return ok;
}

PyObject *quick_stepper(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *capsule = NULL;

  (void)self;
  if ((n == 10) && PyTuple_Check(args[2]) && (PyTuple_GET_SIZE(args[2]) == FIELDS) && PyTuple_Check(args[7]))
  {
    step_t *t = NULL;

    if (interned())
    {
      t = PyMem_Calloc(1, sizeof(step_t));
      if (t == NULL)
      {
        (void)PyErr_NoMemory();
      }
    }
    if ((t != NULL) && laid(t, args))
    {
      t->keys = Py_NewRef(args[7]);
      t->miss = Py_NewRef(args[8]);
      t->singular = Py_NewRef(args[9]);
      capsule = PyCapsule_New(t, "quick.step", dropped);
    }
    if ((capsule == NULL) && (t != NULL))
    {
      freed(t);
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "stepper(k, step, offsets, most, pointed, npointed, mu, keys, miss, singular)");
  }
  return capsule;
}

/* The step's C called on stepper `t` (quick_step's args): its answer, its miss, or NULL with an error. */
static PyObject *stepped(step_t *t, PyObject *const *args)
{
  PyObject *ans = NULL;

  if (t->busy == 0)
  {
    PyObject      *kobj = args[1];
    PyObject      *b = args[2];
    PyObject      *s = args[3];
    PyObject      *ask = args[4];
    const npy_intp nn = *fi(t, F_N);
    PyObject      *held_refs[2] = {NULL, NULL};
    bool           bad = false;

    t->busy = 1;
    /* Laid is the hot path: gcc's call heuristic takes each guarded call of the chain for cold. */
    if (__builtin_expect(PyDict_Check(s) && PyDict_Check(ask) && pointed(t, kobj, s)
                             && put(t, F_M, f64(got(s, K_M, &bad), nn * nn)) && !bad && touched(t, s) && asked(t, ask)
                             && sides(t, ask) && arrays(t, b, ask, held_refs),
                         1))
    {
      int r;

      Py_BEGIN_ALLOW_THREADS
      r = t->step(t->k);
      Py_END_ALLOW_THREADS
      Py_XDECREF(held_refs[0]);
      Py_XDECREF(held_refs[1]);
      if (r == 0)
      {
        ans = answer(t, b);
        t->busy = 0;
      }
      else
      {
        t->busy = 0;
        PyErr_SetString(t->singular, "Singular matrix");
      }
    }
    else
    {
      t->busy = 0;
      ans = Py_NewRef(t->miss);
    }
  }
  else
  {
    ans = Py_NewRef(t->miss);
  }
  return ans;
}

PyObject *quick_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *ans = NULL;

  (void)self;
  if (n == 5)
  {
    step_t *t = PyCapsule_GetPointer(args[0], "quick.step");

    if (t != NULL)
    {
      ans = stepped(t, args);
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "step(stepper, k, b, s, ask)");
  }
  return ans;
}
