/** quick_step_ask.c - the robot's step's ask laid into its struct (quick_step.h, quick_step.c): scalars, flags,
 * swings, folds, and hands. The host's alone. */
#define NO_IMPORT_ARRAY
#include "quick_step.h"

#include <math.h>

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

/* `ask`'s `k` into n doubles (`fill`), `none` everywhere where it has none. */
static bool filled(PyObject *ask, int k, double *d, Py_ssize_t n, Py_ssize_t cols, double none, bool *bad)
{
  PyObject *o = quick_step_got(ask, k, bad);
  bool      done;

  if (o != NULL)
  {
    done = quick_step_fill(o, d, n, cols);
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
  PyObject *o = quick_step_got(ask, k, bad);
  bool      done;

  if (o != NULL)
  {
    done = quick_step_real(o, x);
  }
  else
  {
    *x = none;
    done = !*bad;
  }
  return done;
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
    *quick_step_fi(t, F_WEP) = (on > 0) ? 1 : 0;
  }
  return read;
}

/* A side's swing `sw` (its foot's place, speed, acceleration and turn) laid into `t`: false where it is not as
 * laid, true where the side has none. */
static bool swung(step_t *t, PyObject *sw, long side)
{
  return (sw == NULL) || (PyTuple_Check(sw) && (PyTuple_GET_SIZE(sw) == 4)
                          && quick_step_fill(PyTuple_GET_ITEM(sw, 0), &quick_step_fd(t, F_SWING_AT)[3 * side], 3, 0)
                          && quick_step_fill(PyTuple_GET_ITEM(sw, 1), &quick_step_fd(t, F_SWING_SPEED)[3 * side], 3, 0)
                          && quick_step_fill(PyTuple_GET_ITEM(sw, 2), &quick_step_fd(t, F_SWING_ACC)[3 * side], 3, 0)
                          && quick_step_fill(PyTuple_GET_ITEM(sw, 3), &quick_step_fd(t, F_SWING_QUAT)[4 * side], 4, 0));
}

/* A side's fold `fo` (its knee, rate and acceleration) laid into `t` whole or not at all: false where it is not
 * as laid, true where the side has none. */
static bool folded(step_t *t, PyObject *fo, long side)
{
  double v[3];
  bool   ok = (fo == NULL) || (PyTuple_Check(fo) && (PyTuple_GET_SIZE(fo) == 3)
                               && quick_step_real(PyTuple_GET_ITEM(fo, 0), &v[0])
                               && quick_step_real(PyTuple_GET_ITEM(fo, 1), &v[1])
                               && quick_step_real(PyTuple_GET_ITEM(fo, 2), &v[2]));

  if (ok && (fo != NULL))
  {
    quick_step_fd(t, F_FOLD_KNEE)[side] = v[0];
    quick_step_fd(t, F_FOLD_RATE)[side] = v[1];
    quick_step_fd(t, F_FOLD_ACC)[side] = v[2];
  }
  return ok;
}

/* The ask's swings and folds (`swing`, `fold`: {side: ...}): false where one is not as laid. */
bool quick_step_sides(step_t *t, PyObject *ask)
{
  bool      bad = false;
  PyObject *swing = quick_step_got(ask, K_SWING, &bad);
  PyObject *fold = quick_step_got(ask, K_FOLD, &bad);
  bool      ok = !bad && ((swing == NULL) || PyDict_Check(swing)) && ((fold == NULL) || PyDict_Check(fold));

  for (long side = 0; ok && (side < 2); side++)
  {
    PyObject *key = PyLong_FromLong(side);
    PyObject *sw = ((key != NULL) && (swing != NULL)) ? PyDict_GetItemWithError(swing, key) : NULL;
    PyObject *fo = ((key != NULL) && (fold != NULL)) ? PyDict_GetItemWithError(fold, key) : NULL;

    ok = (key != NULL) && (PyErr_Occurred() == NULL);
    Py_XDECREF(key);
    quick_step_fi(t, F_SWING)[side] = (sw != NULL) ? 1 : 0;
    quick_step_fi(t, F_FOLD)[side] = (fo != NULL) ? 1 : 0;
    ok = ok && swung(t, sw, side) && folded(t, fo, side);
  }
  PyErr_Clear();
  return ok;
}

/* The ask's hands ({side: (the fist's point, the point's velocity, the point's acceleration), world}) by side, as
 * `_stepped` sorts them: false where one is not as laid. */
bool quick_step_handed(step_t *t, PyObject *ask)
{
  bool      bad = false;
  int       nh = 0;
  int      *hside = quick_step_fi(t, F_HSIDE);
  double   *hat = quick_step_fd(t, F_HAT);
  double   *hspeed = quick_step_fd(t, F_HSPEED);
  double   *hacc = quick_step_fd(t, F_HACC);
  PyObject *hands = quick_step_got(ask, K_HANDS, &bad);
  bool      ok = !bad && ((hands == NULL) || (PyDict_Check(hands) != 0));

  for (long side = 0; ok && (side < 2); side++)
  {
    PyObject *key = PyLong_FromLong(side);
    PyObject *at = ((key != NULL) && (hands != NULL)) ? PyDict_GetItemWithError(hands, key) : NULL;

    ok = (key != NULL) && (PyErr_Occurred() == NULL);
    Py_XDECREF(key);
    if (ok && (at != NULL))
    {
      hside[nh] = (int)side;
      ok = PyTuple_Check(at) && (PyTuple_GET_SIZE(at) == 3) && quick_step_fill(PyTuple_GET_ITEM(at, 0), &hat[3 * nh], 3, 0)
           && quick_step_fill(PyTuple_GET_ITEM(at, 1), &hspeed[3 * nh], 3, 0)
           && quick_step_fill(PyTuple_GET_ITEM(at, 2), &hacc[3 * nh], 3, 0);
      nh += 1;
    }
  }
  if (ok && (hands != NULL))
  {
    ok = PyDict_GET_SIZE(hands) == (Py_ssize_t)nh;
  }
  *quick_step_fi(t, F_NHANDS) = nh;
  PyErr_Clear();
  return ok;
}

/* The ask's `open` (its gains and the sides freed) laid into `t` where the ask stands `ok` so far, at rest where
 * the ask has none: false where it is not as laid. */
static bool opened(step_t *t, PyObject *open, bool ok)
{
  if (open == NULL)
  {
    quick_step_fd(t, F_FREED)[1] = 0.0;
    quick_step_fd(t, F_FREED)[0] = 0.0;
    *quick_step_fd(t, F_OPEN_KD) = 0.0;
    *quick_step_fd(t, F_OPEN_KP) = 0.0;
  }
  return ok && ((open == NULL) || ((PyTuple_Check(open) || PyList_Check(open)) && (PySequence_Fast_GET_SIZE(open) == 3)
                                   && quick_step_real(PySequence_Fast_GET_ITEM(open, 0), quick_step_fd(t, F_OPEN_KP))
                                   && quick_step_real(PySequence_Fast_GET_ITEM(open, 1), quick_step_fd(t, F_OPEN_KD))
                                   && quick_step_fill(PySequence_Fast_GET_ITEM(open, 2), quick_step_fd(t, F_FREED), 2, 0)));
}

/* The ask's turns, `kdot`, `let_go`, and `open` laid into `t`: false where one is not as laid. */
static bool asked_open(step_t *t, PyObject *ask, bool *bad)
{
  PyObject  *turns = quick_step_got(ask, K_TURNS, bad);
  PyObject  *kdot = quick_step_got(ask, K_KDOT, bad);
  PyObject  *let_go = quick_step_got(ask, K_LET_GO, bad);
  PyObject  *open = quick_step_got(ask, K_OPEN, bad);
  Py_ssize_t nturns = 0;
  bool       ok = !*bad && truths(quick_step_got(ask, K_STANCE, bad), quick_step_fi(t, F_STANCE))
            && quick_step_fill(quick_step_got(ask, K_COM_ACC, bad), quick_step_fd(t, F_COM_ACC), 3, 0);

  ok = ok && ((turns == NULL) || PyTuple_Check(turns) || PyList_Check(turns));
  if (ok && (turns != NULL))
  {
    nturns = PySequence_Fast_GET_SIZE(turns);
    ok = nturns <= 2;
  }
  for (Py_ssize_t i = 0; ok && (i < nturns); i++)
  {
    ok = quick_step_fill(PySequence_Fast_GET_ITEM(turns, i), &quick_step_fd(t, F_TURN)[4 * i], 4, 0);
  }
  *quick_step_fi(t, F_NTURNS) = (int)nturns;
  *quick_step_fi(t, F_KDOT_GIVEN) = ((kdot != NULL) && (kdot != Py_None)) ? 1 : 0;
  ok = ok && ((kdot == NULL) || (kdot == Py_None) || quick_step_fill(kdot, quick_step_fd(t, F_KDOT), 3, 0));
  ok = paired(let_go, quick_step_fi(t, F_LET_GO), ok);
  return opened(t, open, ok);
}

/* The ask's numbers and small arrays laid into `t`, `_stepped`'s defaults where it has none: false where one is
 * not as laid. */
static bool numbered(step_t *t, PyObject *ask, bool *bad)
{
  return filled(ask, K_SETTLE, quick_step_fd(t, F_SETTLE), 12, 6, 0.0, bad)
         && filled(ask, K_EDGE, quick_step_fd(t, F_EDGE), 2, 0, 0.0, bad)
         && filled(ask, K_MU, quick_step_fd(t, F_MUS), 2, 0, t->mu, bad)
         && filled(ask, K_RESTS, quick_step_fd(t, F_RESTS), 2, 0, 0.0, bad)
         && filled(ask, K_SLIDE, quick_step_fd(t, F_SLIDE), 3, 0, 0.0, bad)
         && number(ask, K_FZ_CAP, quick_step_fd(t, F_FZ_CAP), INFINITY, bad)
         && number(ask, K_SLID_CAP, quick_step_fd(t, F_SLID_CAP), INFINITY, bad)
         && number(ask, K_HAND_CAP, quick_step_fd(t, F_HAND_CAP), 0.0, bad)
         && filled(ask, K_LET_CAP, quick_step_fd(t, F_LET_CAP), 2, 0, INFINITY, bad)
         && filled(ask, K_LET_HOLD, quick_step_fd(t, F_LET_HOLD), 2, 0, 0.0, bad)
         && number(ask, K_STRIDES, quick_step_fd(t, F_STRIDES), 0.0, bad)
         && number(ask, K_BORNE, quick_step_fd(t, F_BORNE), 0.0, bad)
         && number(ask, K_HOLD, quick_step_fd(t, F_HOLD), 1.0, bad)
         && number(ask, K_SAT, quick_step_fd(t, F_SAT), 0.0, bad)
         && number(ask, K_LEAN, quick_step_fd(t, F_LEAN), 0.0, bad)
         && number(ask, K_SPIN, quick_step_fd(t, F_CHAIN_WZ), 0.0, bad);
}

/* The ask's flags, numbers and small arrays, `_stepped`'s defaults where it has none: false where one is not as laid. */
bool quick_step_asked(step_t *t, PyObject *ask)
{
  bool      bad = false;
  PyObject *twist = quick_step_got(ask, K_TWIST, &bad);
  PyObject *free_ = quick_step_got(ask, K_FREE, &bad);
  PyObject *wep = quick_step_got(ask, K_WEP, &bad);
  bool      ok = asked_open(t, ask, &bad);

  ok = ok && numbered(t, ask, &bad);
  if (twist == NULL)
  {
    *quick_step_fd(t, F_CHAIN_VX) = 0.0;
  }
  ok = ok && ((twist == NULL) || ((PyTuple_Check(twist) || PyList_Check(twist)) && (PySequence_Fast_GET_SIZE(twist) > 0)
                                  && quick_step_real(PySequence_Fast_GET_ITEM(twist, 0), quick_step_fd(t, F_CHAIN_VX))));
  ok = paired(free_, quick_step_fi(t, F_CHAIN_FREE), ok);
  ok = ok && filled(ask, K_KNEE_RATE, quick_step_fd(t, F_KNEE_RATE), 2, 0, 0.0, &bad);
  ok = ok && filled(ask, K_HANG, quick_step_fd(t, F_HANG), 2, 0, 0.0, &bad)
       && number(ask, K_HANG_RATE, quick_step_fd(t, F_HANG_RATE), 0.0, &bad);
  ok = weighed(t, wep, ok);
  PyErr_Clear();
  return ok && !bad;
}
