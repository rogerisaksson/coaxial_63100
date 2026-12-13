/** quick_glue.c - CPython C-API glue for emancipation.step, emancipation.opened, and somatic.asked.
 * Calls the already-compiled C Parts directly via PyObject_Vectorcall and avoids per-pass Python/numpy glue. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <math.h>
#include <string.h>

/* d[quick_lk[k]], borrowed; NULL where it is not there or an error is pending: nothing is asked past one. */
static PyObject *got(PyObject *d, int k)
{
  return PyErr_Occurred() ? NULL : PyDict_GetItemWithError(d, quick_lk[k]);
}

/* got(d, k) as a double, 0.0 where it is not there; *ok cleared on an error, or where `need`ed and not there. */
static double dict_f64(PyObject *d, int k, int need, int *ok)
{
  PyObject *v = *ok ? got(d, k) : NULL;
  if (v != NULL)
    return quick_float(v, ok);
  if (need || PyErr_Occurred())
    *ok = 0;
  return 0.0;
}

/* Whether each of idx[0..n) is a place in an array of nout: checked before the first of them is written. */
static int within(const npy_intp *idx, npy_intp n, npy_intp nout)
{
  for (npy_intp i = 0; i < n; i++)
  {
    if (idx[i] < 0 || idx[i] >= nout)
      return 0;
  }
  return 1;
}

/* ---- quick_em_step helpers + entry -------------------------------------------------- */

/* `part` at rest, its call skipped: its working set's 0 in `g`, as composer.rested lays it. */
static int em_rested(PyObject *g, PyObject *part)
{
  int       laid = -1;
  PyObject *name = PyObject_GetAttrString(part, "part");
  PyObject *zero = PyLong_FromLong(0L);
  PyObject *w = PyDict_GetItemString(g, "working"); /* borrowed */
  PyObject *made = (w == NULL) ? PyDict_New() : NULL;

  if ((made != NULL) && (PyDict_SetItemString(g, "working", made) == 0))
  {
    w = made; /* g holds it */
  }
  if ((name != NULL) && (zero != NULL) && (w != NULL))
  {
    laid = PyDict_SetItem(w, name, zero);
  }
  Py_XDECREF(made);
  Py_XDECREF(name);
  Py_XDECREF(zero);
  return laid;
}

static PyObject *em_store(PyObject *g, PyObject *out_o, PyObject *a_o, PyObject *hr_o, Py_ssize_t lg_idx,
                          const npy_intp *r_idx, npy_intp nleg, PyObject *sat_o, PyObject *iota_o, PyObject *om_o,
                          PyObject *xi_o, PyObject *parts_o, PyObject *sup_o, PyObject *rel_res, PyObject *miss)
{
  double        *out = (double *)PyArray_DATA((PyArrayObject *)out_o);
  const npy_intp nout = PyArray_SIZE((PyArrayObject *)out_o);
  double        *a_ptr = (double *)PyArray_DATA((PyArrayObject *)a_o);
  double        *hr = (double *)PyArray_DATA((PyArrayObject *)hr_o);
  const double  *lg = quick_cf64(PyTuple_GET_ITEM(rel_res, 2), 2);
  const double  *hd = quick_cf64(PyTuple_GET_ITEM(rel_res, 6), nleg);
  const double  *rt = quick_cf64(PyTuple_GET_ITEM(rel_res, 7), nleg);
  const double  *ac = quick_cf64(PyTuple_GET_ITEM(rel_res, 8), nleg);
  const double  *src[3] = {hd, rt, ac};
  if (lg == NULL || hd == NULL || rt == NULL || ac == NULL
      || PyArray_SIZE((PyArrayObject *)hr_o) < nleg || !within(r_idx, 3 * nleg, nout))
    return Py_NewRef(miss);
  for (int k = 0; k < 3; k++)
  {
    for (npy_intp i = 0; i < nleg; i++)
      out[r_idx[k * nleg + i]] = src[k][i];
  }
  a_ptr[lg_idx] = lg[0];
  a_ptr[lg_idx + 1] = lg[1];
  memcpy(hr, hd, (size_t)nleg * sizeof(double));

  PyObject *em_d = PyDict_New(), *gamma_o = PyTuple_GET_ITEM(rel_res, 1);
  int bad = (em_d == NULL
             || PyDict_SetItem(g, quick_lk[LK_SAT], sat_o) < 0
             || PyDict_SetItem(em_d, quick_lk[LK_IOTA], iota_o) < 0
             || PyDict_SetItem(em_d, quick_lk[LK_ETA], PyTuple_GET_ITEM(rel_res, 0)) < 0
             || PyDict_SetItem(em_d, quick_lk[LK_PARTS], parts_o) < 0
             || PyDict_SetItem(em_d, quick_lk[LK_XI], xi_o) < 0
             || PyDict_SetItem(em_d, quick_lk[LK_OM], om_o) < 0
             || PyDict_SetItem(em_d, quick_lk[LK_SUPPORT], sup_o) < 0
             || PyDict_SetItem(g, quick_lk[LK_EMANCIPATED], gamma_o) < 0
             || PyDict_SetItem(g, quick_lk[LK_UNANCHORED], PyTuple_GET_ITEM(rel_res, 3)) < 0
             || PyDict_SetItem(g, quick_lk[LK_LET_CAP], PyTuple_GET_ITEM(rel_res, 4)) < 0
             || PyDict_SetItem(g, quick_lk[LK_FREED], PyTuple_GET_ITEM(rel_res, 5)) < 0
             || PyDict_SetItem(g, quick_lk[LK_EMANCIPATION], em_d) < 0);
  Py_XDECREF(em_d);
  return bad ? NULL : Py_NewRef(gamma_o);
}

PyObject *quick_em_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 15)
  {
    PyErr_SetString(PyExc_TypeError, "em_step(...) expects 15 arguments");
    return NULL;
  }
  if (!PyDict_Check(args[0]) || !PyDict_Check(args[1]))
    return Py_NewRef(args[14]);
  PyObject        *g = args[0], *s = args[1], *out_o = args[2], *told_o = args[3], *dt_o = args[4];
  PyObject        *loads_o = args[5], *no_rel = args[6], *asked_fn = args[7], *gated_fn = args[8], *rel_fn = args[9];
  PyObject        *leg_idx_o = args[13], *miss = args[14];
  /* each read only where the one before it was: -1 is an error's, and no place in an array */
  const Py_ssize_t w_idx = PyLong_AsSsize_t(args[10]), fl_idx = (w_idx < 0) ? -1 : PyLong_AsSsize_t(args[11]);
  const Py_ssize_t lg_idx = (fl_idx < 0) ? -1 : PyLong_AsSsize_t(args[12]);
  if (lg_idx < 0)
  {
    PyErr_Clear();
    return Py_NewRef(miss);
  }
  PyObject        *fr_o = got(g, LK_FR), *a_o = got(g, LK_A), *y_o = got(g, LK_Y), *hr_o = got(g, LK_HELD_REF);
  PyObject        *ld_o = got(g, LK_LOADS), *com_o = got(s, LK_COM), *vcom_o = got(s, LK_VCOM);
  const Py_ssize_t fr_need = (w_idx > fl_idx ? w_idx : fl_idx) + 1;
  double          *loads = quick_wf64(loads_o, 2);
  const double    *fr = quick_cf64(fr_o, fr_need);
  if (PyErr_Occurred() || quick_wf64(out_o, 1) == NULL || loads == NULL || fr == NULL
      || quick_wf64(a_o, lg_idx + 2) == NULL || quick_wf64(hr_o, 1) == NULL || y_o == NULL
      || quick_cf64(com_o, 3) == NULL || quick_cf64(vcom_o, 3) == NULL || ld_o == NULL
      || !(PyList_Check(ld_o) && PyList_GET_SIZE(ld_o) == 2)
      || !PyArray_Check(leg_idx_o) || !PyArray_IS_C_CONTIGUOUS((PyArrayObject *)leg_idx_o)
      || PyArray_NDIM((PyArrayObject *)leg_idx_o) != 2 || PyArray_DIM((PyArrayObject *)leg_idx_o, 0) < 3
      || PyArray_DESCR((PyArrayObject *)leg_idx_o)->type_num != NPY_INTP)
  {
    PyErr_Clear();
    return Py_NewRef(miss);
  }
  int          ok = 1;
  const double d0 = quick_float(PyList_GET_ITEM(ld_o, 0), &ok), d1 = quick_float(PyList_GET_ITEM(ld_o, 1), &ok);
  double       sat = dict_f64(g, LK_SAT, 1, &ok);
  const double s_on = dict_f64(g, LK_SEAT_ON, 1, &ok), stay = sat * dict_f64(g, LK_SEAT_NEAR, 1, &ok);
  if (!ok)
  {
    PyErr_Clear();
    return Py_NewRef(miss);
  }
  loads[0] = d0;
  loads[1] = d1;
  sat = (stay > s_on) ? stay : s_on; /* Python's max: its first on a tie or a NaN */
  const double wt_val = fr[w_idx];
  PyObject    *sat_o = PyFloat_FromDouble(sat), *fl_o = (sat_o != NULL) ? PyFloat_FromDouble(fr[fl_idx]) : NULL;
  if (fl_o == NULL)
  {
    Py_XDECREF(sat_o);
    return NULL;
  }
  PyObject *was_o = PyDict_GetItemWithError(g, quick_lk[LK_EMANCIPATED]);
  if (was_o == NULL)
  {
    if (PyErr_Occurred())
    {
      Py_DECREF(sat_o);
      Py_DECREF(fl_o);
      return NULL;
    }
    was_o = no_rel;
  }
  Py_INCREF(was_o);
  Py_INCREF(fr_o);
  Py_INCREF(a_o);
  Py_INCREF(y_o);
  Py_INCREF(hr_o);
  Py_INCREF(com_o);
  Py_INCREF(vcom_o);
  PyObject *ask_args[7] = {was_o, sat_o, told_o, out_o, com_o, vcom_o, fl_o};
  PyObject *ask_res = PyObject_Vectorcall(asked_fn, ask_args, 7, NULL);
  PyObject *g_res = NULL, *rel_res = NULL, *ret = NULL;
  if (ask_res == NULL || !PyTuple_Check(ask_res) || PyTuple_GET_SIZE(ask_res) != 4)
    goto done;
  PyObject     *kept_o = PyTuple_GET_ITEM(ask_res, 0), *iota_o = PyTuple_GET_ITEM(ask_res, 1);
  PyObject     *om_o = PyTuple_GET_ITEM(ask_res, 2), *xi_o = PyTuple_GET_ITEM(ask_res, 3);
  const double *iota = quick_cf64(iota_o, 2);
  if (iota == NULL)
  {
    ret = Py_NewRef(miss);
    goto done;
  }
  /* the gated part called where `iota` is off zero, its activity; at rest its rest, 0 laid */
  PyObject *eta_in = no_rel;
  PyObject *parts_o = Py_None;
  PyObject *sup_o = Py_None;
  int       given = 0;
  if ((iota[0] != 0.0) || (iota[1] != 0.0))
  {
    PyObject *wt_o = PyFloat_FromDouble(wt_val);
    PyObject *g_args[9] = {g, s, told_o, fl_o, iota_o, loads_o, xi_o, vcom_o, wt_o};

    g_res = (wt_o != NULL) ? PyObject_Vectorcall(gated_fn, g_args, 9, NULL) : NULL;
    Py_XDECREF(wt_o);
    given = ((g_res != NULL) && PyTuple_Check(g_res) && (PyTuple_GET_SIZE(g_res) == 3)) ? 1 : -1;
  }
  else
  {
    given = (em_rested(g, gated_fn) == 0) ? 0 : -1;
  }
  if (given < 0)
    goto done;
  if (given > 0)
  {
    eta_in = PyTuple_GET_ITEM(g_res, 0);
    parts_o = PyTuple_GET_ITEM(g_res, 1);
    sup_o = PyTuple_GET_ITEM(g_res, 2);
  }
  if (quick_wf64(a_o, lg_idx + 2) == NULL || quick_wf64(hr_o, 1) == NULL || quick_wf64(out_o, 1) == NULL)
  {
    ret = Py_NewRef(miss);
    goto done;
  }
  PyObject *rel_args[14] = {was_o, iota_o, eta_in, kept_o, sat_o, told_o, a_o, y_o,
                            com_o, loads_o, fr_o, hr_o, out_o, dt_o};
  rel_res = PyObject_Vectorcall(rel_fn, rel_args, 14, NULL);
  if (rel_res == NULL || !PyTuple_Check(rel_res) || PyTuple_GET_SIZE(rel_res) != 9)
    goto done;
  if (quick_wf64(a_o, lg_idx + 2) == NULL || quick_wf64(hr_o, 1) == NULL || quick_wf64(out_o, 1) == NULL
      || !PyArray_Check(leg_idx_o) || !PyArray_IS_C_CONTIGUOUS((PyArrayObject *)leg_idx_o)
      || PyArray_NDIM((PyArrayObject *)leg_idx_o) != 2 || PyArray_DIM((PyArrayObject *)leg_idx_o, 0) < 3
      || PyArray_DESCR((PyArrayObject *)leg_idx_o)->type_num != NPY_INTP)
  {
    ret = Py_NewRef(miss);
    goto done;
  }
  ret = em_store(g, out_o, a_o, hr_o, lg_idx, (const npy_intp *)PyArray_DATA((PyArrayObject *)leg_idx_o),
                 PyArray_DIM((PyArrayObject *)leg_idx_o, 1), sat_o, iota_o, om_o, xi_o, parts_o, sup_o, rel_res, miss);
done:
  Py_DECREF(vcom_o);
  Py_DECREF(com_o);
  Py_DECREF(hr_o);
  Py_DECREF(y_o);
  Py_DECREF(a_o);
  Py_DECREF(fr_o);
  Py_DECREF(was_o);
  Py_DECREF(sat_o);
  Py_DECREF(fl_o);
  Py_XDECREF(ask_res);
  Py_XDECREF(g_res);
  Py_XDECREF(rel_res);
  return (ret == NULL && !PyErr_Occurred()) ? Py_NewRef(miss) : ret;
}

/* ---- quick_em_opened: emancipation.opened in CPython C-API -------------------------- */

PyObject *quick_em_opened(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 11 || !PyDict_Check(args[0]) || !PyDict_Check(args[1]) || !PyDict_Check(args[2])
      || !PyTuple_Check(args[10]) || PyTuple_GET_SIZE(args[10]) != 2)
    Py_RETURN_FALSE;
  PyObject     *g = args[0], *s = args[1], *ask = args[2], *dt_o = args[3];
  PyObject     *open_fn = args[4], *hipped_fn = args[5], *let_view = args[6];
  PyObject     *kp_o = args[7], *kd_o = args[8], *hang_rate_o = args[9];
  PyObject     *em_d = got(g, LK_EMANCIPATION);
  PyObject     *iota_o = (em_d != NULL && PyDict_Check(em_d)) ? got(em_d, LK_IOTA) : NULL;
  PyObject     *sq_o = got(s, LK_Q), *ap_o = got(ask, LK_POSTURE), *qo_o = got(g, LK_Q_OPEN);
  double       *ap = quick_wf64(ap_o, 1), *qo = quick_wf64(qo_o, 1);
  const double *lg = quick_cf64(let_view, 2);
  if (PyErr_Occurred() || iota_o == NULL || sq_o == NULL || ap == NULL || qo == NULL || lg == NULL)
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  static const int g_keys[11] = {
    LK_FR, LK_A, LK_Y, LK_HIGH, LK_FREED, LK_SAT, LK_BEND, LK_POSTURE, LK_Q_LO, LK_Q_HI, LK_EMANCIPATED
  };
  PyObject *gv[11];
  for (int i = 0; i < 11; i++)
  {
    gv[i] = got(g, g_keys[i]);
    if (gv[i] == NULL)
    {
      PyErr_Clear();
      Py_RETURN_FALSE;
    }
  }
  PyObject *op_args[19] = {
    let_view, sq_o, gv[0], gv[1], gv[2], PyTuple_GET_ITEM(args[10], 0),
    gv[3], iota_o, gv[4], PyTuple_GET_ITEM(args[10], 1), gv[5], ap_o,
    gv[6], qo_o, gv[7], gv[8], gv[9], gv[10], dt_o
  };
  for (int i = 0; i < 19; i++)
    Py_INCREF(op_args[i]);
  Py_INCREF(ap_o);
  Py_INCREF(qo_o);
  PyObject *res = PyObject_Vectorcall(open_fn, op_args, 19, NULL);
  for (int i = 0; i < 19; i++)
    Py_DECREF(op_args[i]);
  if (res == NULL || !PyTuple_Check(res) || PyTuple_GET_SIZE(res) != 6)
  {
    Py_DECREF(ap_o);
    Py_DECREF(qo_o);
    Py_XDECREF(res);
    return PyErr_Occurred() ? NULL : Py_NewRef(Py_False);
  }
  ap = quick_wf64(ap_o, 1);
  qo = quick_wf64(qo_o, 1);
  const npy_intp nq = (qo != NULL) ? PyArray_SIZE((PyArrayObject *)qo_o) : -1;
  const double  *ref = (nq > 0) ? quick_cf64(PyTuple_GET_ITEM(res, 1), nq) : NULL;
  const double  *pos = (nq > 0) ? quick_cf64(PyTuple_GET_ITEM(res, 2), nq) : NULL;
  if (ap == NULL || qo == NULL || ref == NULL || pos == NULL || PyArray_SIZE((PyArrayObject *)ap_o) != nq)
  {
    Py_DECREF(ap_o);
    Py_DECREF(qo_o);
    Py_DECREF(res);
    Py_RETURN_FALSE;
  }
  memcpy(qo, ref, (size_t)nq * sizeof(double));
  memcpy(ap, pos, (size_t)nq * sizeof(double));
  Py_DECREF(ap_o);
  Py_DECREF(qo_o);
  PyObject *ot = PyTuple_New(3);
  if (ot == NULL)
  {
    Py_DECREF(res);
    return NULL;
  }
  PyTuple_SET_ITEM(ot, 0, Py_NewRef(kp_o));
  PyTuple_SET_ITEM(ot, 1, Py_NewRef(kd_o));
  PyTuple_SET_ITEM(ot, 2, Py_NewRef(PyTuple_GET_ITEM(res, 3)));
  int bad = (PyDict_SetItem(g, quick_lk[LK_HIGH], PyTuple_GET_ITEM(res, 0)) < 0
             || PyDict_SetItem(ask, quick_lk[LK_OPEN], ot) < 0
             || PyDict_SetItem(ask, quick_lk[LK_LET_HOLD], PyTuple_GET_ITEM(res, 4)) < 0
             || PyDict_SetItem(ask, quick_lk[LK_HANG], PyTuple_GET_ITEM(res, 5)) < 0
             || PyDict_SetItem(ask, quick_lk[LK_HANG_RATE], hang_rate_o) < 0);
  Py_DECREF(ot);
  Py_DECREF(res);
  if (bad)
    return NULL;
  lg = quick_cf64(let_view, 2);
  if (lg != NULL && (lg[0] > 0.5 || lg[1] > 0.5))
  {
    PyObject *h_args[3] = {g, s, ask};
    PyObject *hr = PyObject_Vectorcall(hipped_fn, h_args, 3, NULL);
    if (hr == NULL)
      return NULL;
    Py_DECREF(hr);
  }
  return Py_NewRef(Py_True);
}

/* ---- quick_somatic_asked helpers + entry -------------------------------------------- */

/* The pass's end. All of it is read and checked before its first write: a miss (1) leaves `g` and `ask` as they
 * were for the reference to run on; 0 done, -1 an error set. */
static int somatic_tail(PyObject *g, PyObject *s, PyObject *ask, PyObject *fr_o, PyObject *kept_fn,
                        PyObject *fists_o, PyObject *ed_t, PyObject *c_res, double l0, double l1, const double *way,
                        const double *sl, double weight, double palmar, double prop_on, double row_bpm,
                        double two_rests)
{
  PyObject     *had = got(g, LK_FISTS), *prop_o = got(s, LK_PROP), *played_o = got(g, LK_PLAYED);
  PyObject     *tw_o = got(g, LK_TWIST), *row_o = got(g, LK_ROW), *kr = NULL, *tw_out = NULL, *fr_out = NULL;
  PyObject     *nr = NULL, *k_args[6] = {NULL, fr_o, NULL, NULL, NULL, (had != NULL) ? had : fists_o};
  const double *ff = quick_cf64(k_args[5], 14);
  int           ok = !PyErr_Occurred(), tw_on = 0, rc = 1;
  const double  now = dict_f64(g, LK_T, 0, &ok);
  double        prop0 = 0.0, phase = 0.0, last = now;
  const int     told = (played_o == NULL || played_o == Py_None) && tw_o != NULL && tw_o != Py_None;
  if (!ok || ff == NULL || (prop_o != NULL && !(PyTuple_Check(prop_o) && PyTuple_GET_SIZE(prop_o) >= 1))
      || (told && !(PyTuple_Check(tw_o) && PyTuple_GET_SIZE(tw_o) == 3))
      || (row_o != NULL && !(PyTuple_Check(row_o) && PyTuple_GET_SIZE(row_o) == 2)))
    goto done;
  const int keeps = palmar > 0.0 || ff[3] != 0.0 || ff[10] != 0.0 || ff[4] != 0.0 || ff[11] != 0.0;
  if (keeps)
  {
    k_args[0] = got(g, LK_Y);
    k_args[3] = got(ask, LK_POSTURE);
    k_args[4] = got(s, LK_Q);
    if (k_args[0] == NULL || k_args[3] == NULL || k_args[4] == NULL)
      goto done;
  }
  if (prop_o != NULL)
    prop0 = quick_float(PyTuple_GET_ITEM(prop_o, 0), &ok);
  for (int i = 0; told && i < 3; i++)
    tw_on |= quick_float(PyTuple_GET_ITEM(tw_o, i), &ok) != 0.0;
  if (row_o != NULL)
  {
    phase = quick_float(PyTuple_GET_ITEM(row_o, 0), &ok);
    last = quick_float(PyTuple_GET_ITEM(row_o, 1), &ok);
  }
  if (!ok)
    goto done;
  /* the reference's phase, operation for operation: Python's `%` gives +0.0 for a zero, [0, 1) below it */
  phase = tw_on ? fmod(phase + (now - last) * row_bpm / 60.0, 1.0) : 0.0;
  phase = (phase < 0.0) ? phase + 1.0 : ((phase == 0.0) ? 0.0 : phase);
  const double soles = (l0 + (0.0 + l1)) / weight;
  const double slide_along = (sl[0] * way[0] + sl[1] * way[1]) + sl[2] * way[2];
  double       s_cl = 1.0 - soles / two_rests;
  s_cl = (s_cl < 0.0) ? 0.0 : ((s_cl > 1.0) ? 1.0 : s_cl);
  rc = -1;
  tw_out = tw_on ? Py_NewRef(tw_o) : quick_tuple3_f64(slide_along * s_cl, 0.0, 0.0);
  fr_out = (tw_out != NULL) ? PyTuple_New(2) : NULL;
  nr = (fr_out != NULL) ? quick_tuple2_f64(phase, now) : NULL;
  if (nr == NULL)
    goto done;
  PyTuple_SET_ITEM(fr_out, 0, Py_NewRef((tw_on && phase >= 0.5) ? Py_True : Py_False));
  PyTuple_SET_ITEM(fr_out, 1, Py_NewRef((tw_on && phase < 0.5) ? Py_True : Py_False));
  if (keeps)
  {
    k_args[2] = PyFloat_FromDouble(palmar);
    if (k_args[2] == NULL)
      goto done;
    for (int i = 0; i < 6; i++) /* each its own across the part's call, whatever rebinds them meanwhile */
      Py_INCREF(k_args[i]);
    Py_DECREF(k_args[2]);
    kr = PyObject_Vectorcall(kept_fn, k_args, 6, NULL);
    for (int i = 0; i < 6; i++)
      Py_DECREF(k_args[i]);
    if (kr == NULL)
      goto done;
    if (!PyTuple_Check(kr) || PyTuple_GET_SIZE(kr) != 2)
    {
      rc = 1;
      goto done;
    }
  }
  if (PyDict_SetItem(ask, quick_lk[LK_EDGE], ed_t) < 0
      || PyDict_SetItem(ask, quick_lk[LK_SLIDE], PyTuple_GET_ITEM(c_res, 1)) < 0
      || PyDict_SetItem(ask, quick_lk[LK_FZ_CAP], PyTuple_GET_ITEM(c_res, 2)) < 0
      || PyDict_SetItem(ask, quick_lk[LK_HAND_CAP], PyTuple_GET_ITEM(c_res, 3)) < 0
      || PyDict_SetItem(ask, quick_lk[LK_SLID_CAP], PyTuple_GET_ITEM(c_res, 4)) < 0
      || (had == NULL && PyDict_SetItem(g, quick_lk[LK_FISTS], fists_o) < 0)
      || (kr != NULL && (PyDict_SetItem(ask, quick_lk[LK_POSTURE], PyTuple_GET_ITEM(kr, 0)) < 0
                         || PyDict_SetItem(g, quick_lk[LK_FISTS], PyTuple_GET_ITEM(kr, 1)) < 0))
      || PyDict_SetItem(ask, quick_lk[LK_PROPPED], (prop0 >= prop_on) ? Py_True : Py_False) < 0
      || PyDict_SetItem(g, quick_lk[LK_ROW], nr) < 0 || PyDict_SetItem(ask, quick_lk[LK_TWIST], tw_out) < 0
      || PyDict_SetItem(ask, quick_lk[LK_FREE], fr_out) < 0)
    goto done;
  rc = 0;
done:
  if (rc == 1)
    PyErr_Clear();
  Py_XDECREF(kr);
  Py_XDECREF(tw_out);
  Py_XDECREF(fr_out);
  Py_XDECREF(nr);
  return rc;
}

PyObject *quick_somatic_asked(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 15 || !PyDict_Check(args[0]) || !PyDict_Check(args[1]) || !PyDict_Check(args[4])
      || !PyTuple_Check(args[12]) || PyTuple_GET_SIZE(args[12]) != 6)
    Py_RETURN_FALSE;
  PyObject        *g = args[0], *s = args[1], *out_o = args[2], *told_o = args[3], *ask = args[4];
  PyObject        *edge_buf_o = args[5], *way_view = args[6], *rot_view = args[7];
  PyObject        *capped_fn = args[8], *leaned_fn = args[9], *kept_fn = args[10];
  PyObject        *consts = args[12], *fists_o = args[13], *z0 = args[14];
  /* each read only where the one before it was: -1 is an error's, and no place in an array */
  const int       *nc_ptr = (const int *)PyLong_AsVoidPtr(args[11]);
  const Py_ssize_t slid_idx = PyErr_Occurred() ? -1 : PyLong_AsSsize_t(PyTuple_GET_ITEM(consts, 0));
  const Py_ssize_t wt_idx = (slid_idx < 0) ? -1 : PyLong_AsSsize_t(PyTuple_GET_ITEM(consts, 1));
  const Py_ssize_t pal_idx = (wt_idx < 0) ? -1 : PyLong_AsSsize_t(PyTuple_GET_ITEM(consts, 2));
  int              ok = pal_idx >= 0;
  const double     prop_on = quick_float(PyTuple_GET_ITEM(consts, 3), &ok);
  const double     row_bpm = quick_float(PyTuple_GET_ITEM(consts, 4), &ok);
  const double     two_rests = quick_float(PyTuple_GET_ITEM(consts, 5), &ok);
  if (!ok)
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }

  double       *eb = quick_wf64(edge_buf_o, 2);
  const double *out = quick_cf64(out_o, slid_idx + 1), *told = quick_cf64(told_o, pal_idx + 1);
  const double *way = quick_cf64(way_view, 3);
  PyObject     *fr_o = got(g, LK_FR), *hips_o = got(s, LK_HIPS), *feet_o = got(s, LK_FEET);
  PyObject     *ein = got(ask, LK_EDGE), *ld_o = got(g, LK_LOADS), *sat_o = got(g, LK_SAT);
  const double *fr = quick_cf64(fr_o, wt_idx + 1);
  const int     feet_ok = (feet_o != NULL)
                          && ((PyList_Check(feet_o) && PyList_GET_SIZE(feet_o) >= 2)
                              || (PyTuple_Check(feet_o) && PyTuple_GET_SIZE(feet_o) >= 2));
  if (PyErr_Occurred() || eb == NULL || out == NULL || told == NULL || way == NULL || fr == NULL
      || hips_o == NULL || !feet_ok || ein == NULL || ld_o == NULL || sat_o == NULL
      || !PyTuple_Check(ein) || PyTuple_GET_SIZE(ein) != 2
      || !(PyList_Check(ld_o) && PyList_GET_SIZE(ld_o) == 2))
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  PyObject *f0_d = PyList_Check(feet_o) ? PyList_GET_ITEM(feet_o, 0) : PyTuple_GET_ITEM(feet_o, 0);
  PyObject *f1_d = PyList_Check(feet_o) ? PyList_GET_ITEM(feet_o, 1) : PyTuple_GET_ITEM(feet_o, 1);
  if (!PyDict_Check(f0_d) || !PyDict_Check(f1_d))
    Py_RETURN_FALSE;
  PyObject *sole0 = got(f0_d, LK_SOLE), *sole1 = got(f1_d, LK_SOLE);
  if (sole0 == NULL || sole1 == NULL)
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  const double e0 = quick_float(PyTuple_GET_ITEM(ein, 0), &ok), e1 = quick_float(PyTuple_GET_ITEM(ein, 1), &ok);
  const double l0 = quick_float(PyList_GET_ITEM(ld_o, 0), &ok), l1 = quick_float(PyList_GET_ITEM(ld_o, 1), &ok);
  const double weight = fr[wt_idx], palmar = told[pal_idx];
  PyObject    *wt_o = ok ? PyFloat_FromDouble(weight) : NULL;
  PyObject    *slid_o = (wt_o != NULL) ? PyFloat_FromDouble(out[slid_idx]) : NULL;
  if (slid_o == NULL)
  {
    Py_XDECREF(wt_o);
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  eb[0] = e0;
  eb[1] = e1;
  Py_INCREF(fr_o);
  Py_INCREF(hips_o);
  Py_INCREF(sole0);
  Py_INCREF(sole1);
  Py_INCREF(sat_o);
  PyObject *lev_o = z0, *prp_o = z0, *ln_res = NULL;
  if (nc_ptr == NULL || *nc_ptr != 0)
  {
    PyObject *l_args[3] = {s, way_view, wt_o};
    ln_res = PyObject_Vectorcall(leaned_fn, l_args, 3, NULL);
    if (ln_res == NULL || !PyTuple_Check(ln_res) || PyTuple_GET_SIZE(ln_res) != 2)
    {
      Py_DECREF(fr_o);
      Py_DECREF(hips_o);
      Py_DECREF(sole0);
      Py_DECREF(sole1);
      Py_DECREF(sat_o);
      Py_DECREF(wt_o);
      Py_DECREF(slid_o);
      Py_XDECREF(ln_res);
      return PyErr_Occurred() ? NULL : Py_NewRef(Py_False);
    }
    lev_o = PyTuple_GET_ITEM(ln_res, 0);
    prp_o = PyTuple_GET_ITEM(ln_res, 1);
  }
  PyObject *c_args[11] = {hips_o, sole0, sole1, told_o, edge_buf_o, rot_view, slid_o, wt_o, sat_o, lev_o, prp_o};
  PyObject *c_res = PyObject_Vectorcall(capped_fn, c_args, 11, NULL);
  Py_DECREF(hips_o);
  Py_DECREF(sole0);
  Py_DECREF(sole1);
  Py_DECREF(sat_o);
  Py_DECREF(wt_o);
  Py_DECREF(slid_o);
  Py_XDECREF(ln_res);
  if (c_res == NULL || !PyTuple_Check(c_res) || PyTuple_GET_SIZE(c_res) != 5)
  {
    Py_DECREF(fr_o);
    Py_XDECREF(c_res);
    return PyErr_Occurred() ? NULL : Py_NewRef(Py_False);
  }
  const double *ed_out = quick_cf64(PyTuple_GET_ITEM(c_res, 0), 2);
  const double *slp = quick_cf64(PyTuple_GET_ITEM(c_res, 1), 3);
  const double *wv = quick_cf64(way_view, 3);
  if (ed_out == NULL || slp == NULL || wv == NULL)
  {
    Py_DECREF(fr_o);
    Py_DECREF(c_res);
    Py_RETURN_FALSE;
  }
  PyObject *ed_t = quick_tuple2_f64(ed_out[0], ed_out[1]);
  int       trc = (ed_t == NULL) ? -1
                                 : somatic_tail(g, s, ask, fr_o, kept_fn, fists_o, ed_t, c_res, l0, l1, wv, slp,
                                                weight, palmar, prop_on, row_bpm, two_rests);
  Py_XDECREF(ed_t);
  Py_DECREF(c_res);
  Py_DECREF(fr_o);
  if (trc < 0)
    return NULL;
  return Py_NewRef(trc == 0 ? Py_True : Py_False);
}
