/** quick_substep.c - CPython C-API glue for twist_step, touch_step, waits_backs, and surety. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>

/* Which of the twist's twelve indices is the floor's, its value in `fr`: the others' are in `w`. */
#define TWIST_FLOOR 11

/* ---- helper: read 3 floats from a tuple/list/ndarray -------------------------------- */

static int read3(PyObject *o, double out[3])
{
  int ok = 0;

  if (o == NULL)
  {
    out[2] = 0.0;
    out[1] = 0.0;
    out[0] = 0.0;
    ok = 1;
  }
  else if ((PyTuple_Check(o) != 0) && (PyTuple_GET_SIZE(o) == 3))
  {
    out[0] = PyFloat_AsDouble(PyTuple_GET_ITEM(o, 0));
    out[1] = PyFloat_AsDouble(PyTuple_GET_ITEM(o, 1));
    out[2] = PyFloat_AsDouble(PyTuple_GET_ITEM(o, 2));
    ok = (PyErr_Occurred() == NULL) ? 1 : 0;
  }
  else
  {
    const double *p = quick_cf64(o, 3);
    if (p != NULL)
    {
      out[0] = p[0];
      out[1] = p[1];
      out[2] = p[2];
      ok = 1;
    }
  }
  return ok;
}

static double dict_f64(PyObject *d, PyObject *k, double def, int *ok)
{
  double r = def;

  if ((*ok != 0) && (PyErr_Occurred() == NULL))
  {
    PyObject    *v = PyDict_GetItemWithError(d, k);
    const double got = (v != NULL) ? PyFloat_AsDouble(v) : def;
    if (PyErr_Occurred() == NULL)
    {
      r = got;
    }
    else
    {
      *ok = 0;
    }
  }
  else
  {
    *ok = 0;
  }
  return r;
}

/* ---- quick_twist_step: se2.step_physical_twist + wbh_twist_step in C ---------------- */

typedef void (*twist_fn_t)(void *, void *, double, const void *, const void *, const void *);

/* The twist's twelve indices into `w` (`nw` long) and `fr` (`nfr`), each with the room its value takes there. */
static bool twist_idx(PyObject *idx_o, Py_ssize_t idx[12], npy_intp nw, npy_intp nfr)
{
  unsigned int idx_bad = 0U;

  for (int i = 0; i < 12; i++)
  {
    idx[i] = PyLong_AsSsize_t(PyTuple_GET_ITEM(idx_o, i));
    const npy_intp need = ((i == 3) || (i == 4)) ? 3 : 1;
    const npy_intp cap = (i == TWIST_FLOOR) ? nfr : nw;
    idx_bad |= ((idx[i] < 0) || (cap < need) || (idx[i] > (cap - need))) ? 1U : 0U;
  }
  return (idx_bad == 0U) && (PyErr_Occurred() == NULL);
}

/* The floor's first height laid in `g` where it has none: false on an error, its exception set. */
static bool floor_laid(PyObject *g, double floor0)
{
  bool laid = true;

  if (PyDict_GetItemWithError(g, quick_lk[LK_FLOOR0]) == NULL)
  {
    PyObject *f0 = (PyErr_Occurred() == NULL) ? PyFloat_FromDouble(floor0) : NULL;
    laid = false;
    if (f0 != NULL)
    {
      laid = PyDict_SetItem(g, quick_lk[LK_FLOOR0], f0) >= 0;
      Py_DECREF(f0);
    }
  }
  return laid;
}

/* The twist's state read from `g` into `w`: false where one is not there as it should be (`ok` cleared). */
static bool twist_read(PyObject *g, double *w, const Py_ssize_t idx[12])
{
  int ok = 1;

  w[idx[0]] = dict_f64(g, quick_lk[LK_HEADING], 0.0, &ok);
  w[idx[1]] = dict_f64(g, quick_lk[LK_TARGET_HEADING], 0.0, &ok);
  w[idx[2]] = dict_f64(g, quick_lk[LK_HAS_HEADING], 0.0, &ok);
  if (read3((PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST]) : NULL, &w[idx[3]]) == 0)
  {
    ok = 0;
  }
  else if (read3((PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST_ACTUAL]) : NULL,
                 &w[idx[4]]) == 0)
  {
    ok = 0;
  }
  else
  {
    /* both read */
  }
  PyObject *ta = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST_ACTIVE]) : NULL;
  const int ta_b = (ta != NULL) ? PyObject_IsTrue(ta) : 0;
  if (ta_b < 0)
  {
    ok = 0;
  }
  w[idx[5]] = (ta_b > 0) ? 1.0 : 0.0;
  w[idx[6]] = dict_f64(g, quick_lk[LK_TWIST_STOP], 0.0, &ok);
  w[idx[7]] = dict_f64(g, quick_lk[LK_T], 0.0, &ok);
  return (ok != 0) && (PyErr_Occurred() == NULL);
}

/* What the twist's C wrote back laid in `g`: false on an error, its exception set. */
static bool twist_told(PyObject *g, const double *w, const Py_ssize_t idx[12])
{
  PyObject *nh = PyFloat_FromDouble(w[idx[0]]);
  PyObject *na = quick_tuple3_f64(w[idx[4]], w[idx[4] + 1], w[idx[4] + 2]);
  PyObject *nb = PyFloat_FromDouble(w[idx[8]]);
  PyObject *ny = PyFloat_FromDouble(w[idx[9]]);
  PyObject *nc = PyFloat_FromDouble(w[idx[10]]);
  bool      told = (nh != NULL) && (na != NULL) && (nb != NULL) && (ny != NULL) && (nc != NULL);

  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_HEADING], nh) >= 0;
  }
  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_TWIST_ACTUAL], na) >= 0;
  }
  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_W_BACK], nb) >= 0;
  }
  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_BACKING_YAW], ny) >= 0;
  }
  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_TWIST_CLEAR], nc) >= 0;
  }
  Py_XDECREF(nh);
  Py_XDECREF(na);
  Py_XDECREF(nb);
  Py_XDECREF(ny);
  Py_XDECREF(nc);
  return told;
}

/* The run's estimate's velocity, its held and its grip's prior read out of `g` as rows: false where one is not
 * there or not as laid. */
static bool twist_given(PyObject *g, const double **vel, const double **held, const double **prior)
{
  PyObject *est = PyDict_GetItemWithError(g, quick_lk[LK_EST]);
  PyObject *vel_o = ((PyErr_Occurred() == NULL) && (est != NULL) && (PyDict_Check(est) != 0))
                      ? PyDict_GetItemWithError(est, quick_lk[LK_VEL])
                      : NULL;
  PyObject *held_o = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_HELD]) : NULL;
  PyObject *prior_o = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_GRIP_PRIOR]) : NULL;

  *vel = quick_cf64(vel_o, 3);
  *held = quick_cf64(held_o, 2);
  *prior = quick_cf64(prior_o, 2);
  return (PyErr_Occurred() == NULL) && (*vel != NULL) && (*held != NULL) && (*prior != NULL);
}

PyObject *quick_twist_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = Py_False;

  (void)self;
  if ((n == 8) && (PyDict_Check(args[5]) != 0) && (PyTuple_Check(args[4]) != 0) && (PyTuple_GET_SIZE(args[4]) == 12))
  {
    const twist_fn_t fn = (twist_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
    void            *at = PyLong_AsVoidPtr(args[1]);
    void            *tp = PyLong_AsVoidPtr(args[2]);
    double          *w = quick_wf64(args[3], 1);
    PyObject        *g = args[5];
    const double     dt = PyFloat_AsDouble(args[6]);
    const double    *fr = quick_cf64(args[7], 1);
    Py_ssize_t       idx[12];
    const double    *vel = NULL;
    const double    *held = NULL;
    const double    *prior = NULL;
    bool             laid = (PyErr_Occurred() == NULL) && (fn != NULL) && (at != NULL) && (tp != NULL) && (w != NULL)
                            && (fr != NULL);
    if (laid)
    {
      laid = twist_idx(args[4], idx, PyArray_SIZE((PyArrayObject *)args[3]), PyArray_SIZE((PyArrayObject *)args[7]));
    }
    if (laid)
    {
      laid = twist_given(g, &vel, &held, &prior);
    }
    if (!laid)
    {
      PyErr_Clear();
    }
    else if (!floor_laid(g, fr[idx[TWIST_FLOOR]]))
    {
      out = NULL;
    }
    else if (!twist_read(g, w, idx))
    {
      PyErr_Clear();
    }
    else
    {
      fn(at, tp, dt, vel, held, prior);
      out = twist_told(g, w, idx) ? Py_NewRef(Py_True) : NULL;
    }
  }
  return out;
}

/* ---- quick_touch_step: touch.step + wbh_touch_step in C ----------------------------- */

typedef void (*touch_fn_t)(void *, void *, const void *, void *, double, double, double, const void *);

/* Read velocity, asked, twist, active flag, and heading from `g` for `quick_touch_step`. */
static bool touch_read(PyObject *g, const double **vel, double asked[3], double twist[3], double *tw_on,
                       double *heading)
{
  PyObject *est = PyDict_GetItemWithError(g, quick_lk[LK_EST]);
  PyObject *vel_o = ((PyErr_Occurred() == NULL) && (est != NULL) && (PyDict_Check(est) != 0))
                      ? PyDict_GetItemWithError(est, quick_lk[LK_VEL])
                      : NULL;
  bool      laid;

  *vel = quick_cf64(vel_o, 3);
  laid = (PyErr_Occurred() == NULL) && (*vel != NULL);
  if (laid)
  {
    PyObject *ask_o = PyDict_GetItemWithError(g, quick_lk[LK_GOVERNED]);
    int       ok = 1;
    PyObject *ta;
    int       ta_b;

    if ((ask_o == NULL) && (PyErr_Occurred() == NULL))
    {
      ask_o = PyDict_GetItemWithError(g, quick_lk[LK_ASKED]);
    }
    if ((PyErr_Occurred() != NULL) || (read3(ask_o, asked) == 0)
        || (read3((PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST]) : NULL, twist) == 0))
    {
      ok = 0;
    }
    ta = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_TWIST_ACTIVE]) : NULL;
    ta_b = (ta != NULL) ? PyObject_IsTrue(ta) : 0;
    *tw_on = (ta_b > 0) ? 1.0 : 0.0;
    ok = (ta_b < 0) ? 0 : ok;
    *heading = dict_f64(g, quick_lk[LK_HEADING], 0.0, &ok);
    laid = (ok != 0) && (PyErr_Occurred() == NULL);
  }
  return laid;
}

PyObject *quick_touch_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = Py_False;

  (void)self;
  if ((n == 5) && (PyDict_Check(args[3]) != 0))
  {
    const touch_fn_t fn = (touch_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
    void            *at = PyLong_AsVoidPtr(args[1]);
    void            *tp = PyLong_AsVoidPtr(args[2]);
    PyObject        *g = args[3];
    const double     dt = PyFloat_AsDouble(args[4]);
    const double    *vel = NULL;
    double           asked[3];
    double           twist[3];
    double           tw_on = 0.0;
    double           heading = 0.0;

    if ((PyErr_Occurred() == NULL) && (fn != NULL) && (at != NULL) && (tp != NULL)
        && touch_read(g, &vel, asked, twist, &tw_on, &heading))
    {
      PyObject *got;

      fn(at, tp, asked, twist, tw_on, heading, dt, vel);
      got = quick_tuple3_f64(twist[0], twist[1], twist[2]);
      out = NULL;
      if (got != NULL)
      {
        out = (PyDict_SetItem(g, quick_lk[LK_TWIST], got) >= 0) ? Py_True : NULL;
        Py_DECREF(got);
      }
    }
    else
    {
      PyErr_Clear();
    }
  }
  return out;
}

/* ---- quick_waits_backs: waits.backs + wbh_wait_backs in C --------------------------- */

typedef void (*backs_fn_t)(void *, void *, void *, int, void *, void *, void *, void *, void *, double, double, void *);

/* The backs' five (start, end) pairs as a tuple, None where all five are none: NULL on an error, its exception set. */
static PyObject *backs_told(const double all[12])
{
  PyObject *res = Py_None;

  if ((all[0] != 0.0) || (all[2] != 0.0) || (all[4] != 0.0) || (all[6] != 0.0) || (all[8] != 0.0))
  {
    res = PyTuple_New(5);
    for (int i = 0; (i < 5) && (res != NULL); i++)
    {
      PyObject *pair = quick_tuple2_f64(all[2 * i], all[(2 * i) + 1]);
      if (pair != NULL)
      {
        PyTuple_SET_ITEM(res, i, pair);
      }
      else
      {
        Py_CLEAR(res);
      }
    }
  }
  return res;
}

/* The backs' held and prop times laid in `g`, then their pairs (`backs_told`): NULL on an error, its exception set. */
static PyObject *backs_laid(PyObject *g, const double all[12])
{
  PyObject *hs = PyFloat_FromDouble(all[10]);
  PyObject *pu = PyFloat_FromDouble(all[11]);
  bool      told = (hs != NULL) && (pu != NULL);

  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_HELD_S], hs) >= 0;
  }
  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_PROP_UNTIL], pu) >= 0;
  }
  Py_XDECREF(hs);
  Py_XDECREF(pu);
  return told ? backs_told(all) : NULL;
}

/* Whether the backs' five arrays are all given. */
static bool backs_given(const void *a0, const void *a1, const void *a2, const void *a3, const void *a4)
{
  return (a0 != NULL) && (a1 != NULL) && (a2 != NULL) && (a3 != NULL) && (a4 != NULL);
}

/* The backs' C run on the table of `args[10]` and laid back (`backs_laid`): `args[12]` where an argument, the table or
 * a time is not as it should be, NULL on an error. */
static PyObject *backs_stepped(PyObject *const *args)
{
  const backs_fn_t fn = (backs_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
  void            *k = PyLong_AsVoidPtr(args[1]);
  void            *wp = PyLong_AsVoidPtr(args[2]);
  void            *a0 = PyLong_AsVoidPtr(args[3]);
  void            *a1 = PyLong_AsVoidPtr(args[4]);
  void            *a2 = PyLong_AsVoidPtr(args[5]);
  void            *a3 = PyLong_AsVoidPtr(args[6]);
  void            *a4 = PyLong_AsVoidPtr(args[7]);
  void            *empty_t = PyLong_AsVoidPtr(args[8]);
  const Py_ssize_t max_rows = PyLong_AsSsize_t(args[9]);
  PyObject        *g = args[10];
  const double     dt = PyFloat_AsDouble(args[11]);
  PyObject        *tab_o = NULL;
  double          *tab = NULL;
  PyObject        *res = NULL;
  bool             laid = (PyErr_Occurred() == NULL) && (fn != NULL) && (k != NULL) && (wp != NULL)
                          && backs_given(a0, a1, a2, a3, a4);

  if (laid)
  {
    tab_o = PyDict_GetItemWithError(g, quick_lk[LK_TAB]);
    tab = quick_wf64(tab_o, 0);
    laid = (PyErr_Occurred() == NULL) && (tab != NULL) && (PyArray_NDIM((PyArrayObject *)tab_o) == 2);
  }
  if (laid)
  {
    const npy_intp nrows = PyArray_DIM((PyArrayObject *)tab_o, 0);
    const npy_intp ncols = PyArray_DIM((PyArrayObject *)tab_o, 1);
    const int      want_cols = *(const int *)wp;
    if ((nrows >= 0) && (nrows <= max_rows) && (nrows <= INT_MAX) && (want_cols > 0) && (ncols == want_cols)
        && ((nrows != 0) || (empty_t != NULL)))
    {
      int          ok = 1;
      const double t = dict_f64(g, quick_lk[LK_T], 0.0, &ok);
      double       all[12] = {0};
      all[10] = dict_f64(g, quick_lk[LK_HELD_S], 0.0, &ok);
      all[11] = dict_f64(g, quick_lk[LK_PROP_UNTIL], -1.0, &ok);
      if ((ok != 0) && (PyErr_Occurred() == NULL))
      {
        fn(k, wp, (nrows > 0) ? (void *)tab : empty_t, (int)nrows, a0, a1, a2, a3, a4, t, dt, all);
        res = backs_laid(g, all);
      }
      else
      {
        laid = false;
      }
    }
    else
    {
      res = Py_NewRef(args[12]);
    }
  }
  if (!laid)
  {
    PyErr_Clear();
    res = Py_NewRef(args[12]);
  }
  return res;
}

PyObject *quick_waits_backs(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if ((n == 13) && (PyDict_Check(args[10]) != 0))
  {
    out = backs_stepped(args);
  }
  else if (n == 13)
  {
    out = Py_NewRef(args[12]);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "waits_backs(...) expects 13 arguments");
  }
  return out;
}

/* ---- quick_surety: motion.surety + wbh_imp_surety in C ------------------------------ */

typedef double (*surety_fn_t)(void *, void *, double, double, double, double, void *);

/* The surety `nc`, its vector and its probe laid in `g`, `nc` handed back: NULL on an error, its exception set. */
static PyObject *surety_told(PyObject *g, PyObject *nc, const double vec[5])
{
  PyObject *np_ = PyFloat_FromDouble(vec[4]);
  PyObject *nv = PyTuple_New(4);
  PyObject *out = NULL;
  bool      told = (nc != NULL) && (np_ != NULL) && (nv != NULL);

  for (int i = 0; told && (i < 4); i++)
  {
    PyObject *vi = PyFloat_FromDouble(vec[i]);
    told = vi != NULL;
    if (told)
    {
      PyTuple_SET_ITEM(nv, i, vi);
    }
  }
  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_SURETY], nc) >= 0;
  }
  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_SURETY_VEC], nv) >= 0;
  }
  if (told)
  {
    told = PyDict_SetItem(g, quick_lk[LK_SURETY_PROBE], np_) >= 0;
  }
  Py_XDECREF(nv);
  Py_XDECREF(np_);
  if (told)
  {
    out = nc;
  }
  else
  {
    Py_XDECREF(nc);
  }
  return out;
}

PyObject *quick_surety(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if ((n == 6) && (PyDict_Check(args[3]) != 0))
  {
    const surety_fn_t fn = (surety_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
    void             *k = PyLong_AsVoidPtr(args[1]);
    void             *sp = PyLong_AsVoidPtr(args[2]);
    PyObject         *g = args[3];
    const double      dt = PyFloat_AsDouble(args[4]);
    const double      ct = PyFloat_AsDouble(args[5]);
    int               ok = 1;
    const double      prev = dict_f64(g, quick_lk[LK_SURETY], 1.0, &ok);
    const double      t = dict_f64(g, quick_lk[LK_T], 0.0, &ok);
    if (PyErr_Occurred() != NULL)
    {
      /* its exception stands */
    }
    else if ((ok == 0) || (fn == NULL) || (k == NULL) || (sp == NULL))
    {
      PyErr_SetString(PyExc_ValueError, "surety: null pointer or invalid state");
    }
    else
    {
      double       vec[5] = {0};
      const double cur = fn(k, sp, prev, dt, ct, t, vec);
      out = surety_told(g, PyFloat_FromDouble(cur), vec);
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "surety(fn_ptr, k_ptr, sp_ptr, g, dt, ct)");
  }
  return out;
}
