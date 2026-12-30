/** quick_em_open.c - CPython C-API glue for emancipation.opened: its part called directly via PyObject_Vectorcall, no Python
 * or numpy glue a pass. */
#define NO_IMPORT_ARRAY
#include "quick_glue.h"

#include <stdbool.h>
#include <string.h>

/* How many arguments the opening's part takes, how many values of the gait's dict it reads, and how many arguments
 * quick_em_opened takes. */
#define OPEN_ARGS   6
#define OPEN_KEYS   11
#define OPENED_ARGS 11

/* emancipation.opened's results `res` laid: the opening's posture and reference copied, the open's gains and the hang
 * asked; the hips' part called where a leg lets go. True, NULL on an error. */
static PyObject *em_open_laid(PyObject *const *args, PyObject *res, double *ap, double *qo, npy_intp nq,
                              const double *ref, const double *pos)
{
  PyObject *ret = NULL;
  PyObject *ot;

  (void)memcpy(qo, ref, (size_t)nq * sizeof(double));
  (void)memcpy(ap, pos, (size_t)nq * sizeof(double));
  ot = PyTuple_New(3);
  if (ot != NULL)
  {
    bool bad;

    PyTuple_SET_ITEM(ot, 0, Py_NewRef(args[7]));
    PyTuple_SET_ITEM(ot, 1, Py_NewRef(args[8]));
    PyTuple_SET_ITEM(ot, 2, Py_NewRef(PyTuple_GET_ITEM(res, 3)));
    bad = (PyDict_SetItem(args[0], quick_lk[LK_HIGH], PyTuple_GET_ITEM(res, 0)) < 0)
          || (PyDict_SetItem(args[2], quick_lk[LK_OPEN], ot) < 0)
          || (PyDict_SetItem(args[2], quick_lk[LK_LET_HOLD], PyTuple_GET_ITEM(res, 4)) < 0)
          || (PyDict_SetItem(args[2], quick_lk[LK_HANG], PyTuple_GET_ITEM(res, 5)) < 0)
          || (PyDict_SetItem(args[2], quick_lk[LK_HANG_RATE], args[9]) < 0);
    Py_DECREF(ot);
    ret = bad ? NULL : Py_True;
  }
  return ret;
}

/* The hips' part (args[5]) called where the opening lets a leg go: True, NULL on an error. */
static PyObject *em_hipped(PyObject *const *args)
{
  const double *lg = quick_cf64(args[6], 2);
  const bool    goes = (lg != NULL) && ((lg[0] > 0.5) || (lg[1] > 0.5));
  PyObject     *h_args[3] = {args[0], args[1], args[2]};
  PyObject     *hr = goes ? PyObject_Vectorcall(args[5], h_args, 3, NULL) : Py_NewRef(Py_None);
  const bool    ok = hr != NULL;

  Py_XDECREF(hr);
  return ok ? Py_NewRef(Py_True) : NULL;
}

/* The opening's results `res` laid into `ap_o` and `qo_o`: True, False where an array is not as traced, NULL on an
   error. */
static PyObject *em_open_told(PyObject *ap_o, PyObject *qo_o, PyObject *res, PyObject *const *args)
{
  PyObject      *ret = NULL;
  double        *ap = quick_wf64(ap_o, 1);
  double        *qo = quick_wf64(qo_o, 1);
  const npy_intp nq = (qo != NULL) ? PyArray_SIZE(quick_as_arr(qo_o)) : -1;
  const double  *ref = (nq > 0) ? quick_cf64(PyTuple_GET_ITEM(res, 1), nq) : NULL;
  const double  *pos = (nq > 0) ? quick_cf64(PyTuple_GET_ITEM(res, 2), nq) : NULL;

  if ((ap != NULL) && (qo != NULL) && (ref != NULL) && (pos != NULL) && (PyArray_SIZE(quick_as_arr(ap_o)) == nq))
  {
    ret = em_open_laid(args, res, ap, qo, nq, ref, pos);
  }
  else
  {
    ret = Py_False;
  }
  return ret;
}

/* The opening's part called on what the posture and the reference hold (`gv`, `sq_o`, `iota_o`), they held across
 * it: its results laid where they are as traced - True -, False where not, NULL on an error. */
static PyObject *em_open_called(PyObject *const *args, PyObject *sq_o, PyObject *iota_o, PyObject *ap_o,
                                PyObject *qo_o, PyObject *const *gv)
{
  PyObject *leg_in = PyTuple_Pack(4, args[6], iota_o, gv[4], gv[10]);
  PyObject *state_in = (leg_in != NULL) ? PyTuple_Pack(5, sq_o, gv[0], gv[1], gv[2], PyTuple_GET_ITEM(args[10], 0))
                                        : NULL;
  PyObject *env_in = (state_in != NULL) ? PyTuple_Pack(3, gv[3], PyTuple_GET_ITEM(args[10], 1), gv[5]) : NULL;
  PyObject *posture_in = (env_in != NULL) ? PyTuple_Pack(4, ap_o, gv[6], qo_o, gv[7]) : NULL;
  PyObject *bounds_in = (posture_in != NULL) ? PyTuple_Pack(2, gv[8], gv[9]) : NULL;
  PyObject *res = NULL;
  PyObject *ret = NULL;

  Py_INCREF(ap_o);
  Py_INCREF(qo_o);
  if (bounds_in != NULL)
  {
    PyObject *op_args[OPEN_ARGS] = {leg_in, state_in, env_in, posture_in, bounds_in, args[3]};

    res = PyObject_Vectorcall(args[4], op_args, OPEN_ARGS, NULL);
  }
  Py_XDECREF(bounds_in);
  Py_XDECREF(posture_in);
  Py_XDECREF(env_in);
  Py_XDECREF(state_in);
  Py_XDECREF(leg_in);
  if ((res != NULL) && PyTuple_Check(res) && (PyTuple_GET_SIZE(res) == 6))
  {
    ret = em_open_told(ap_o, qo_o, res, args);
  }
  Py_DECREF(ap_o);
  Py_DECREF(qo_o);
  Py_XDECREF(res);
  return ((ret == NULL) && (PyErr_Occurred() == NULL)) ? Py_False : ret;
}

/* emancipation.opened's call, its arguments checked: True where it was laid, False where it was not as traced, NULL
 * with an error. */
static PyObject *em_opening(PyObject *const *args)
{
  static const int g_keys[OPEN_KEYS] = {
    LK_FR, LK_A, LK_Y, LK_HIGH, LK_FREED, LK_SAT, LK_BEND, LK_POSTURE, LK_Q_LO, LK_Q_HI, LK_EMANCIPATED
  };
  PyObject     *em_d = got(args[0], LK_EMANCIPATION);
  PyObject     *iota_o = ((em_d != NULL) && PyDict_Check(em_d)) ? got(em_d, LK_IOTA) : NULL;
  PyObject     *sq_o = got(args[1], LK_Q);
  PyObject     *ap_o = got(args[2], LK_POSTURE);
  PyObject     *qo_o = got(args[0], LK_Q_OPEN);
  const double *ap = quick_wf64(ap_o, 1);
  const double *qo = quick_wf64(qo_o, 1);
  const double *lg = quick_cf64(args[6], 2);
  PyObject     *gv[OPEN_KEYS];
  bool          ok = (PyErr_Occurred() == NULL) && (iota_o != NULL) && (sq_o != NULL) && (ap != NULL) && (qo != NULL)
                     && (lg != NULL);
  PyObject     *ret = Py_False;

  for (int i = 0; ok && (i < OPEN_KEYS); i++)
  {
    gv[i] = got(args[0], g_keys[i]);
    ok = gv[i] != NULL;
  }
  if (ok)
  {
    ret = em_open_called(args, sq_o, iota_o, ap_o, qo_o, gv);
    ret = (ret == Py_True) ? em_hipped(args) : ret;
  }
  else
  {
    PyErr_Clear();
  }
  return (ret == Py_False) ? Py_NewRef(Py_False) : ret;
}

PyObject *quick_em_opened(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *ret = NULL;

  (void)self;
  if ((n == OPENED_ARGS) && PyDict_Check(args[0]) && PyDict_Check(args[1]) && PyDict_Check(args[2])
      && PyTuple_Check(args[10]) && (PyTuple_GET_SIZE(args[10]) == 2))
  {
    ret = em_opening(args);
  }
  else
  {
    ret = Py_NewRef(Py_False);
  }
  return ret;
}
