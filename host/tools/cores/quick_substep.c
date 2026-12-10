/** quick_substep.c - CPython C-API glue for twist_step, touch_step, waits_backs, and surety. */
#define NO_IMPORT_ARRAY
#include "quick.h"

/* ---- helper: read 3 floats from a tuple/list/ndarray -------------------------------- */

static int read3(PyObject *o, double out[3])
{
  if (o == NULL)
  {
    out[0] = out[1] = out[2] = 0.0;
    return 1;
  }
  if (PyTuple_Check(o) && PyTuple_GET_SIZE(o) == 3)
  {
    out[0] = PyFloat_AsDouble(PyTuple_GET_ITEM(o, 0));
    out[1] = PyFloat_AsDouble(PyTuple_GET_ITEM(o, 1));
    out[2] = PyFloat_AsDouble(PyTuple_GET_ITEM(o, 2));
    return !PyErr_Occurred();
  }
  const double *p = quick_cf64(o, 3);
  if (p != NULL)
  {
    out[0] = p[0];
    out[1] = p[1];
    out[2] = p[2];
    return 1;
  }
  return 0;
}

static double dict_f64(PyObject *d, PyObject *k, double def, int *ok)
{
  if (!*ok || PyErr_Occurred())
  {
    *ok = 0;
    return def;
  }
  PyObject *v = PyDict_GetItemWithError(d, k);
  if (v == NULL)
  {
    if (PyErr_Occurred())
      *ok = 0;
    return def;
  }
  double r = PyFloat_AsDouble(v);
  if (PyErr_Occurred())
  {
    *ok = 0;
    return def;
  }
  return r;
}

/* ---- quick_twist_step: se2.step_physical_twist + wbh_twist_step in C ---------------- */

typedef void (*twist_fn_t)(void *, void *, double, const void *, const void *, const void *);

PyObject *quick_twist_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 8 || !PyDict_Check(args[5]) || !PyTuple_Check(args[4]) || PyTuple_GET_SIZE(args[4]) != 12)
    Py_RETURN_FALSE;
  const twist_fn_t fn = (twist_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
  void            *at = PyLong_AsVoidPtr(args[1]), *tp = PyLong_AsVoidPtr(args[2]);
  double          *w = quick_wf64(args[3], 1);
  PyObject        *g = args[5];
  const double     dt = PyFloat_AsDouble(args[6]);
  const double    *fr = quick_cf64(args[7], 1);
  if (PyErr_Occurred() || fn == NULL || at == NULL || tp == NULL || w == NULL || fr == NULL)
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  Py_ssize_t     idx[12];
  const npy_intp nw = PyArray_SIZE((PyArrayObject *)args[3]), nfr = PyArray_SIZE((PyArrayObject *)args[7]);
  int            idx_bad = 0;
  for (int i = 0; i < 12; i++)
  {
    idx[i] = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[4], i));
    const npy_intp need = (i == 3 || i == 4) ? 3 : 1;
    const npy_intp cap = (i == 11) ? nfr : nw;
    idx_bad |= (idx[i] < 0 || cap < need || idx[i] > cap - need);
  }
  if (idx_bad || PyErr_Occurred())
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  PyObject *est = PyDict_GetItemWithError(g, quick_lk[LK_EST]);
  PyObject *vel_o = (!PyErr_Occurred() && est != NULL && PyDict_Check(est))
                        ? PyDict_GetItemWithError(est, quick_lk[LK_VEL])
                        : NULL;
  PyObject *held_o = !PyErr_Occurred() ? PyDict_GetItemWithError(g, quick_lk[LK_HELD]) : NULL;
  PyObject *prior_o = !PyErr_Occurred() ? PyDict_GetItemWithError(g, quick_lk[LK_GRIP_PRIOR]) : NULL;
  const double *vel = quick_cf64(vel_o, 3), *held = quick_cf64(held_o, 2), *prior = quick_cf64(prior_o, 2);
  if (PyErr_Occurred() || vel == NULL || held == NULL || prior == NULL)
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  if (PyDict_GetItemWithError(g, quick_lk[LK_FLOOR0]) == NULL)
  {
    if (PyErr_Occurred())
      return NULL;
    PyObject *f0 = PyFloat_FromDouble(fr[idx[11]]);
    if (f0 == NULL || PyDict_SetItem(g, quick_lk[LK_FLOOR0], f0) < 0)
    {
      Py_XDECREF(f0);
      return NULL;
    }
    Py_DECREF(f0);
  }
  int ok = 1;
  w[idx[0]] = dict_f64(g, quick_lk[LK_HEADING], 0.0, &ok);
  w[idx[1]] = dict_f64(g, quick_lk[LK_TARGET_HEADING], 0.0, &ok);
  w[idx[2]] = dict_f64(g, quick_lk[LK_HAS_HEADING], 0.0, &ok);
  if (!read3(!PyErr_Occurred() ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST]) : NULL, w + idx[3])
      || !read3(!PyErr_Occurred() ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST_ACTUAL]) : NULL, w + idx[4]))
    ok = 0;
  PyObject *ta = !PyErr_Occurred() ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST_ACTIVE]) : NULL;
  const int ta_b = (ta != NULL) ? PyObject_IsTrue(ta) : 0;
  if (ta_b < 0)
    ok = 0;
  w[idx[5]] = (ta_b > 0) ? 1.0 : 0.0;
  w[idx[6]] = dict_f64(g, quick_lk[LK_TWIST_STOP], 0.0, &ok);
  w[idx[7]] = dict_f64(g, quick_lk[LK_T], 0.0, &ok);
  if (!ok || PyErr_Occurred())
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  fn(at, tp, dt, vel, held, prior);
  PyObject *nh = PyFloat_FromDouble(w[idx[0]]);
  PyObject *na = quick_tuple3_f64(w[idx[4]], w[idx[4] + 1], w[idx[4] + 2]);
  PyObject *nb = PyFloat_FromDouble(w[idx[8]]);
  PyObject *ny = PyFloat_FromDouble(w[idx[9]]);
  PyObject *nc = PyFloat_FromDouble(w[idx[10]]);
  int bad = (nh == NULL || na == NULL || nb == NULL || ny == NULL || nc == NULL
             || PyDict_SetItem(g, quick_lk[LK_HEADING], nh) < 0
             || PyDict_SetItem(g, quick_lk[LK_TWIST_ACTUAL], na) < 0
             || PyDict_SetItem(g, quick_lk[LK_W_BACK], nb) < 0
             || PyDict_SetItem(g, quick_lk[LK_BACKING_YAW], ny) < 0
             || PyDict_SetItem(g, quick_lk[LK_TWIST_CLEAR], nc) < 0);
  Py_XDECREF(nh);
  Py_XDECREF(na);
  Py_XDECREF(nb);
  Py_XDECREF(ny);
  Py_XDECREF(nc);
  if (bad)
    return NULL;
  return Py_NewRef(Py_True);
}

/* ---- quick_touch_step: touch.step + wbh_touch_step in C ----------------------------- */

typedef void (*touch_fn_t)(void *, void *, const void *, void *, double, double, double, const void *);

PyObject *quick_touch_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 5 || !PyDict_Check(args[3]))
    Py_RETURN_FALSE;
  const touch_fn_t fn = (touch_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
  void            *at = PyLong_AsVoidPtr(args[1]), *tp = PyLong_AsVoidPtr(args[2]);
  PyObject        *g = args[3];
  const double     dt = PyFloat_AsDouble(args[4]);
  if (PyErr_Occurred() || fn == NULL || at == NULL || tp == NULL)
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  PyObject        *est = PyDict_GetItemWithError(g, quick_lk[LK_EST]);
  PyObject        *vel_o = (!PyErr_Occurred() && est != NULL && PyDict_Check(est))
                               ? PyDict_GetItemWithError(est, quick_lk[LK_VEL])
                               : NULL;
  const double    *vel = quick_cf64(vel_o, 3);
  if (PyErr_Occurred() || vel == NULL)
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  PyObject *ask_o = PyDict_GetItemWithError(g, quick_lk[LK_GOVERNED]);
  if (ask_o == NULL && !PyErr_Occurred())
    ask_o = PyDict_GetItemWithError(g, quick_lk[LK_ASKED]);
  double asked[3], twist[3];
  int    ok = 1;
  if (PyErr_Occurred() || !read3(ask_o, asked)
      || !read3(!PyErr_Occurred() ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST]) : NULL, twist))
    ok = 0;
  PyObject    *ta = !PyErr_Occurred() ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST_ACTIVE]) : NULL;
  const int    ta_b = (ta != NULL) ? PyObject_IsTrue(ta) : 0;
  if (ta_b < 0)
    ok = 0;
  const double tw_on = (ta_b > 0) ? 1.0 : 0.0;
  const double heading = dict_f64(g, quick_lk[LK_HEADING], 0.0, &ok);
  if (!ok || PyErr_Occurred())
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  fn(at, tp, asked, twist, tw_on, heading, dt, vel);
  PyObject *out = quick_tuple3_f64(twist[0], twist[1], twist[2]);
  if (out == NULL || PyDict_SetItem(g, quick_lk[LK_TWIST], out) < 0)
  {
    Py_XDECREF(out);
    return NULL;
  }
  Py_DECREF(out);
  Py_RETURN_TRUE;
}

/* ---- quick_waits_backs: waits.backs + wbh_wait_backs in C --------------------------- */

typedef void (*backs_fn_t)(void *, void *, void *, int, void *, void *, void *, void *, void *, double, double, void *);

PyObject *quick_waits_backs(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 13)
  {
    PyErr_SetString(PyExc_TypeError, "waits_backs(...) expects 13 arguments");
    return NULL;
  }
  if (!PyDict_Check(args[10]))
    return Py_NewRef(args[12]);
  const backs_fn_t fn = (backs_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
  void            *k = PyLong_AsVoidPtr(args[1]), *wp = PyLong_AsVoidPtr(args[2]);
  void            *a0 = PyLong_AsVoidPtr(args[3]), *a1 = PyLong_AsVoidPtr(args[4]);
  void            *a2 = PyLong_AsVoidPtr(args[5]), *a3 = PyLong_AsVoidPtr(args[6]);
  void            *a4 = PyLong_AsVoidPtr(args[7]), *empty_t = PyLong_AsVoidPtr(args[8]);
  const Py_ssize_t max_rows = PyLong_AsSsize_t(args[9]);
  PyObject        *g = args[10];
  const double     dt = PyFloat_AsDouble(args[11]);
  if (PyErr_Occurred() || fn == NULL || k == NULL || wp == NULL
      || a0 == NULL || a1 == NULL || a2 == NULL || a3 == NULL || a4 == NULL)
  {
    PyErr_Clear();
    return Py_NewRef(args[12]);
  }
  PyObject        *tab_o = PyDict_GetItemWithError(g, quick_lk[LK_TAB]);
  double          *tab = quick_wf64(tab_o, 0);
  if (PyErr_Occurred() || tab == NULL || PyArray_NDIM((PyArrayObject *)tab_o) != 2)
  {
    PyErr_Clear();
    return Py_NewRef(args[12]);
  }
  const npy_intp nrows = PyArray_DIM((PyArrayObject *)tab_o, 0);
  const npy_intp ncols = PyArray_DIM((PyArrayObject *)tab_o, 1);
  const int      want_cols = *(const int *)wp;
  if (nrows < 0 || nrows > max_rows || nrows > INT_MAX || want_cols <= 0 || ncols != want_cols
      || (nrows == 0 && empty_t == NULL))
    return Py_NewRef(args[12]);
  int    ok = 1;
  double t = dict_f64(g, quick_lk[LK_T], 0.0, &ok);
  double all[12] = {0};
  all[10] = dict_f64(g, quick_lk[LK_HELD_S], 0.0, &ok);
  all[11] = dict_f64(g, quick_lk[LK_PROP_UNTIL], -1.0, &ok);
  if (!ok || PyErr_Occurred())
  {
    PyErr_Clear();
    return Py_NewRef(args[12]);
  }
  fn(k, wp, (nrows > 0) ? (void *)tab : empty_t, (int)nrows, a0, a1, a2, a3, a4, t, dt, all);
  PyObject *hs = PyFloat_FromDouble(all[10]), *pu = PyFloat_FromDouble(all[11]);
  int       bad = (hs == NULL || pu == NULL || PyDict_SetItem(g, quick_lk[LK_HELD_S], hs) < 0
             || PyDict_SetItem(g, quick_lk[LK_PROP_UNTIL], pu) < 0);
  Py_XDECREF(hs);
  Py_XDECREF(pu);
  if (bad)
    return NULL;
  if (!(all[0] || all[2] || all[4] || all[6] || all[8]))
    Py_RETURN_NONE;
  PyObject *res = PyTuple_New(5);
  if (res == NULL)
    return NULL;
  for (int i = 0; i < 5; i++)
  {
    PyObject *pair = quick_tuple2_f64(all[2 * i], all[2 * i + 1]);
    if (pair == NULL)
    {
      Py_DECREF(res);
      return NULL;
    }
    PyTuple_SET_ITEM(res, i, pair);
  }
  return res;
}

/* ---- quick_surety: motion.surety + wbh_imp_surety in C ------------------------------ */

typedef double (*surety_fn_t)(void *, void *, double, double, double, double, void *);

PyObject *quick_surety(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 6 || !PyDict_Check(args[3]))
  {
    PyErr_SetString(PyExc_TypeError, "surety(fn_ptr, k_ptr, sp_ptr, g, dt, ct)");
    return NULL;
  }
  const surety_fn_t fn = (surety_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
  void             *k = PyLong_AsVoidPtr(args[1]), *sp = PyLong_AsVoidPtr(args[2]);
  PyObject         *g = args[3];
  const double      dt = PyFloat_AsDouble(args[4]), ct = PyFloat_AsDouble(args[5]);
  int               ok = 1;
  const double      prev = dict_f64(g, quick_lk[LK_SURETY], 1.0, &ok);
  const double      t = dict_f64(g, quick_lk[LK_T], 0.0, &ok);
  if (PyErr_Occurred())
    return NULL;
  if (!ok || fn == NULL || k == NULL || sp == NULL)
  {
    PyErr_SetString(PyExc_ValueError, "surety: null pointer or invalid state");
    return NULL;
  }
  double       vec[5] = {0};
  const double cur = fn(k, sp, prev, dt, ct, t, vec);
  PyObject    *nc = PyFloat_FromDouble(cur), *np_ = PyFloat_FromDouble(vec[4]);
  PyObject    *nv = PyTuple_New(4);
  if (nc == NULL || np_ == NULL || nv == NULL)
  {
    Py_XDECREF(nc);
    Py_XDECREF(np_);
    Py_XDECREF(nv);
    return NULL;
  }
  for (int i = 0; i < 4; i++)
  {
    PyObject *vi = PyFloat_FromDouble(vec[i]);
    if (vi == NULL)
    {
      Py_DECREF(nc);
      Py_DECREF(np_);
      Py_DECREF(nv);
      return NULL;
    }
    PyTuple_SET_ITEM(nv, i, vi);
  }
  int bad = (PyDict_SetItem(g, quick_lk[LK_SURETY], nc) < 0
             || PyDict_SetItem(g, quick_lk[LK_SURETY_VEC], nv) < 0
             || PyDict_SetItem(g, quick_lk[LK_SURETY_PROBE], np_) < 0);
  Py_DECREF(nv);
  Py_DECREF(np_);
  if (bad)
  {
    Py_DECREF(nc);
    return NULL;
  }
  return nc;
}
