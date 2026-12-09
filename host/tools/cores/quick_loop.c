/** quick_loop.c - hot 1 kHz and law-pass loop glue in CPython C-API:
 * observer beside gather, motion.drives direct call + sync, motion._told copies, seat_f sum, and worker post-step. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <string.h>

/* ---- quick_beside_fill: fill hips/arms/elbows/qp + grip_xmat + v_act in one C call -- */

PyObject *quick_beside_fill(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 14)
    Py_RETURN_FALSE;
  const double  *xpos = quick_cf64(args[0], 0), *sq = quick_cf64(args[1], 0), *qpos = quick_cf64(args[2], 0);
  double        *hips = quick_wf64(args[4], 6), *arms = quick_wf64(args[5], 2), *elbows = quick_wf64(args[6], 2);
  const npy_intp nq = (qpos != NULL) ? PyArray_SIZE((PyArrayObject *)args[2]) : 0;
  double        *qp = quick_wf64(args[7], nq);
  const double  *xmat = quick_cf64(args[8], 0);
  double        *gbuf = quick_wf64(args[10], 36);
  const double  *sv = quick_cf64(args[11], 0);
  double        *vbuf = quick_wf64(args[13], 0);
  if (xpos == NULL || sq == NULL || qpos == NULL || hips == NULL || arms == NULL || elbows == NULL
      || qp == NULL || xmat == NULL || gbuf == NULL || sv == NULL || vbuf == NULL
      || !PyTuple_Check(args[3]) || PyTuple_GET_SIZE(args[3]) != 6
      || !PyTuple_Check(args[9]) || PyTuple_GET_SIZE(args[9]) != 4
      || !PyArray_Check(args[12]))
    Py_RETURN_FALSE;

  const Py_ssize_t h0 = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[3], 0));
  const Py_ssize_t h1 = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[3], 1));
  const Py_ssize_t s0 = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[3], 2));
  const Py_ssize_t s1 = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[3], 3));
  const Py_ssize_t e0 = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[3], 4));
  const Py_ssize_t e1 = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[3], 5));
  if (PyErr_Occurred())
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  memcpy(hips, xpos + 3 * h0, 3 * sizeof(double));
  memcpy(hips + 3, xpos + 3 * h1, 3 * sizeof(double));
  arms[0] = sq[s0];
  arms[1] = sq[s1];
  elbows[0] = sq[e0];
  elbows[1] = sq[e1];
  memcpy(qp, qpos, (size_t)nq * sizeof(double));
  for (int i = 0; i < 4; i++)
  {
    const Py_ssize_t bid = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[9], i));
    memcpy(gbuf + 9 * i, xmat + 9 * bid, 9 * sizeof(double));
  }
  PyArrayObject *act_a = (PyArrayObject *)args[12];
  const npy_intp na = PyArray_SIZE(act_a);
  if (!PyArray_IS_C_CONTIGUOUS(act_a) || PyArray_SIZE((PyArrayObject *)args[13]) != na)
    Py_RETURN_FALSE;
  const int tnum = PyArray_DESCR(act_a)->type_num;
  if (tnum == NPY_INT64)
  {
    const npy_int64 *act = (const npy_int64 *)PyArray_DATA(act_a);
    for (npy_intp i = 0; i < na; i++)
      vbuf[i] = sv[act[i]];
  }
  else if (tnum == NPY_INT32)
  {
    const npy_int32 *act = (const npy_int32 *)PyArray_DATA(act_a);
    for (npy_intp i = 0; i < na; i++)
      vbuf[i] = sv[act[i]];
  }
  else
    Py_RETURN_FALSE;
  Py_RETURN_TRUE;
}

/* ---- quick_drives: motion.drives direct C call + g dict sync at 1 kHz --------------- */

typedef void (*beat_fn_t)(void *, double, double, double, double);

PyObject *quick_drives(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 8 || !PyDict_Check(args[7]))
  {
    PyErr_SetString(PyExc_TypeError, "drives(fn_ptr, at_ptr, tick_dptr, dt, now, wo, limp, g)");
    return NULL;
  }
  const beat_fn_t fn = (beat_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
  void           *at = PyLong_AsVoidPtr(args[1]);
  double         *td = (double *)PyLong_AsVoidPtr(args[2]);
  const double    dt = PyFloat_AsDouble(args[3]), now = PyFloat_AsDouble(args[4]);
  const double    wo = PyFloat_AsDouble(args[5]), limp = PyFloat_AsDouble(args[6]);
  PyObject       *g = args[7];
  PyObject       *os = PyDict_GetItemWithError(g, quick_lk[LK_SURETY]);
  PyObject       *ol = PyDict_GetItemWithError(g, quick_lk[LK_LEFT]);
  if (PyErr_Occurred())
    return NULL;
  if (fn == NULL || at == NULL || td == NULL || os == NULL || ol == NULL)
  {
    PyErr_SetString(PyExc_ValueError, "drives: null pointer or missing surety/left key");
    return NULL;
  }
  td[0] = PyFloat_AsDouble(os);
  td[1] = PyFloat_AsDouble(ol);
  if (PyErr_Occurred())
    return NULL;
  fn(at, dt, now, wo, limp);
  PyObject *ns = PyFloat_FromDouble(td[0]);
  PyObject *nl = PyFloat_FromDouble(td[1]);
  PyObject *np_ = PyFloat_FromDouble(td[6]);
  PyObject *nv = PyTuple_New(4);
  if (ns == NULL || nl == NULL || np_ == NULL || nv == NULL)
  {
    Py_XDECREF(ns);
    Py_XDECREF(nl);
    Py_XDECREF(np_);
    Py_XDECREF(nv);
    return NULL;
  }
  for (int i = 0; i < 4; i++)
  {
    PyObject *vi = PyFloat_FromDouble(td[2 + i]);
    if (vi == NULL)
    {
      Py_DECREF(ns);
      Py_DECREF(nl);
      Py_DECREF(np_);
      Py_DECREF(nv);
      return NULL;
    }
    PyTuple_SET_ITEM(nv, i, vi);
  }
  int bad = PyDict_SetItem(g, quick_lk[LK_SURETY], ns) < 0
            || PyDict_SetItem(g, quick_lk[LK_LEFT], nl) < 0
            || PyDict_SetItem(g, quick_lk[LK_SURETY_PROBE], np_) < 0
            || PyDict_SetItem(g, quick_lk[LK_SURETY_VEC], nv) < 0;
  Py_DECREF(ns);
  Py_DECREF(nl);
  Py_DECREF(np_);
  Py_DECREF(nv);
  if (bad)
    return NULL;
  Py_RETURN_NONE;
}

/* ---- quick_told: motion._told 4 array copies in C ----------------------------------- */

PyObject *quick_told(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 6 || !PyDict_Check(args[0]))
    Py_RETURN_FALSE;
  PyObject     *gq = PyDict_GetItemWithError(args[0], quick_lk[LK_QACC]);
  PyObject     *gt = PyDict_GetItemWithError(args[0], quick_lk[LK_TAU]);
  PyObject     *go = PyDict_GetItemWithError(args[0], quick_lk[LK_OVER]);
  const double *sq = quick_cf64(gq, 0), *st = quick_cf64(gt, 0), *sj = quick_cf64(args[5], 0);
  double       *dq = quick_wf64(args[1], 0), *dt = quick_wf64(args[2], 0), *dj = quick_wf64(args[3], 0);
  if (PyErr_Occurred() || sq == NULL || st == NULL || sj == NULL || dq == NULL || dt == NULL || dj == NULL
      || go == NULL || !PyArray_Check(go) || !PyArray_Check(args[4]))
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  PyArrayObject *so = (PyArrayObject *)go, *do_ = (PyArrayObject *)args[4];
  const npy_intp nq = PyArray_SIZE((PyArrayObject *)gq), nt = PyArray_SIZE((PyArrayObject *)gt);
  if (nq != PyArray_SIZE((PyArrayObject *)args[1]) || nt != PyArray_SIZE((PyArrayObject *)args[2])
      || nt != PyArray_SIZE((PyArrayObject *)args[3]) || nt != PyArray_SIZE((PyArrayObject *)args[5])
      || nt != PyArray_SIZE(so) || nt != PyArray_SIZE(do_)
      || !PyArray_IS_C_CONTIGUOUS(so) || !PyArray_IS_C_CONTIGUOUS(do_)
      || PyArray_DESCR(so)->type_num != NPY_BOOL || PyArray_DESCR(do_)->type_num != NPY_BOOL)
    Py_RETURN_FALSE;
  memcpy(dq, sq, (size_t)nq * sizeof(double));
  memcpy(dt, st, (size_t)nt * sizeof(double));
  memcpy(dj, sj, (size_t)nt * sizeof(double));
  memcpy(PyArray_DATA(do_), PyArray_DATA(so), (size_t)nt * sizeof(npy_bool));
  Py_RETURN_TRUE;
}

/* ---- quick_seat_f: sum seat corner vertical forces in C ----------------------------- */

PyObject *quick_seat_f(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 3)
    Py_RETURN_FALSE;
  double *out = quick_wf64(args[2], 1);
  if (out == NULL)
    Py_RETURN_FALSE;
  const npy_intp nf = PyArray_SIZE((PyArrayObject *)args[2]);
  memset(out, 0, (size_t)nf * sizeof(double));
  PyObject *contacts = args[0], *borne = args[1];
  if (!PyList_Check(contacts) && !PyTuple_Check(contacts))
    Py_RETURN_FALSE;
  const Py_ssize_t nc = PyList_Check(contacts) ? PyList_GET_SIZE(contacts) : PyTuple_GET_SIZE(contacts);
  if (nc == 0)
    Py_RETURN_TRUE;
  if (!PyArray_Check(borne) && !PyList_Check(borne) && !PyTuple_Check(borne))
    Py_RETURN_FALSE;
  const double *bf = quick_cf64(borne, 0);
  if (bf != NULL && PyArray_NDIM((PyArrayObject *)borne) == 2 && PyArray_DIM((PyArrayObject *)borne, 1) >= 2)
  {
    const Py_ssize_t nb = PyArray_DIM((PyArrayObject *)borne, 0);
    const Py_ssize_t cols = PyArray_DIM((PyArrayObject *)borne, 1);
    const Py_ssize_t m = (nc < nb) ? nc : nb;
    for (Py_ssize_t i = 0; i < m; i++)
    {
      PyObject *c = PyList_Check(contacts) ? PyList_GET_ITEM(contacts, i) : PyTuple_GET_ITEM(contacts, i);
      if (!PyDict_Check(c))
        Py_RETURN_FALSE;
      PyObject *co = PyDict_GetItemWithError(c, quick_lk[LK_CORNER]);
      if (PyErr_Occurred())
        return NULL;
      if (co != NULL)
      {
        const Py_ssize_t idx = PyLong_AsSsize_t(co);
        if (PyErr_Occurred() || idx < 0 || idx >= nf)
        {
          PyErr_Clear();
          Py_RETURN_FALSE;
        }
        out[idx] += bf[i * cols + 1];
      }
    }
    Py_RETURN_TRUE;
  }
  Py_RETURN_FALSE;
}

/* ---- quick_post: 1 kHz worker post-step (paired + averaged + drawn) in one C call --- */

typedef int (*paired_fn_t)(void *, void *, void *, double);
typedef void (*avg_fn_t)(void *, double, void *, void *);
typedef double (*drawn_fn_t)(void *, void *, void *, void *, void *, void *, void *, double, double);

PyObject *quick_post(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 20)
  {
    PyErr_SetString(PyExc_TypeError, "post(...) expects 20 arguments");
    return NULL;
  }
  const int         check_fall = PyObject_IsTrue(args[0]);
  const paired_fn_t p_fn = (paired_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[1]);
  void             *steps_at = PyLong_AsVoidPtr(args[2]);
  void             *a_at = PyLong_AsVoidPtr(args[3]), *b_at = PyLong_AsVoidPtr(args[4]);
  const double      below = PyFloat_AsDouble(args[5]);
  const avg_fn_t    a_fn = (avg_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[6]);
  void             *pass_at = PyLong_AsVoidPtr(args[7]);
  const double      k = PyFloat_AsDouble(args[8]);
  void             *t_at = PyLong_AsVoidPtr(args[9]), *p_at = PyLong_AsVoidPtr(args[10]);
  const drawn_fn_t  d_fn = (drawn_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[11]);
  void             *dm = PyLong_AsVoidPtr(args[12]);
  void             *dv = (args[13] == Py_None) ? NULL : PyLong_AsVoidPtr(args[13]);
  void             *d0 = PyLong_AsVoidPtr(args[14]), *d1 = PyLong_AsVoidPtr(args[15]);
  void             *d2 = PyLong_AsVoidPtr(args[16]), *d3 = PyLong_AsVoidPtr(args[17]);
  const double      hk = PyFloat_AsDouble(args[18]), sw = PyFloat_AsDouble(args[19]);
  if (PyErr_Occurred())
    return NULL;
  if (a_fn == NULL || d_fn == NULL)
  {
    PyErr_SetString(PyExc_ValueError, "post: null function pointer");
    return NULL;
  }
  const int    fallen = (check_fall && p_fn != NULL) ? p_fn(steps_at, a_at, b_at, below) : 0;
  a_fn(pass_at, k, t_at, p_at);
  const double watts = d_fn(pass_at, dm, dv, d0, d1, d2, d3, hk, sw);
  PyObject    *r = PyTuple_New(2);
  PyObject    *fw = PyFloat_FromDouble(watts);
  if (r == NULL || fw == NULL)
  {
    Py_XDECREF(r);
    Py_XDECREF(fw);
    return NULL;
  }
  PyTuple_SET_ITEM(r, 0, Py_NewRef(fallen ? Py_True : Py_False));
  PyTuple_SET_ITEM(r, 1, fw);
  return r;
}

/* ---- quick_stalest: edge.held SIL bus stalest check in C ---------------------------- */

typedef int (*stalest_fn_t)(int *);

PyObject *quick_stalest(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 2)
  {
    PyErr_SetString(PyExc_TypeError, "stalest(fn_ptr, passes)");
    return NULL;
  }
  const stalest_fn_t fn = (stalest_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
  const double       passes = PyFloat_AsDouble(args[1]);
  if (PyErr_Occurred() || fn == NULL)
    return NULL;
  int       bus = -1;
  const int run = fn(&bus);
  if ((double)run <= passes)
    Py_RETURN_NONE;
  return Py_BuildValue("(ii)", run, bus);
}

/* ---- quick_field_due: field.due table scan in C ------------------------------------- */

PyObject *quick_field_due(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 6)
  {
    PyErr_SetString(PyExc_TypeError, "field_due(tab, contact_col, at_col, lo, hi, miss)");
    return NULL;
  }
  const double    *tab = quick_cf64(args[0], 0);
  const Py_ssize_t c_col = PyLong_AsSsize_t(args[1]), a_col = PyLong_AsSsize_t(args[2]);
  const double     lo = PyFloat_AsDouble(args[3]), hi = PyFloat_AsDouble(args[4]);
  if (PyErr_Occurred() || tab == NULL || PyArray_NDIM((PyArrayObject *)args[0]) != 2)
  {
    PyErr_Clear();
    return Py_NewRef(args[5]);
  }
  const npy_intp rows = PyArray_DIM((PyArrayObject *)args[0], 0);
  const npy_intp cols = PyArray_DIM((PyArrayObject *)args[0], 1);
  if (c_col < 0 || c_col >= cols || a_col < 0 || a_col >= cols)
    return Py_NewRef(args[5]);
  for (npy_intp r = 0; r < rows; r++)
  {
    const double *row = tab + r * cols;
    if (row[c_col] > 0.5 && row[a_col] > lo && row[a_col] <= hi)
      return PyFloat_FromDouble(1.0);
  }
  return PyFloat_FromDouble(0.0);
}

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
  Py_ssize_t idx[12];
  for (int i = 0; i < 12; i++)
    idx[i] = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[4], i));
  PyObject *est = PyDict_GetItemWithError(g, quick_lk[LK_EST]);
  PyObject *vel_o = (est != NULL && PyDict_Check(est)) ? PyDict_GetItemWithError(est, quick_lk[LK_VEL]) : NULL;
  PyObject *held_o = PyDict_GetItemWithError(g, quick_lk[LK_HELD]);
  PyObject *prior_o = PyDict_GetItemWithError(g, quick_lk[LK_GRIP_PRIOR]);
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
  if (!read3(PyDict_GetItemWithError(g, quick_lk[LK_TWIST]), w + idx[3])
      || !read3(PyDict_GetItemWithError(g, quick_lk[LK_TWIST_ACTUAL]), w + idx[4]))
    ok = 0;
  PyObject *ta = PyDict_GetItemWithError(g, quick_lk[LK_TWIST_ACTIVE]);
  w[idx[5]] = (ta != NULL && PyObject_IsTrue(ta)) ? 1.0 : 0.0;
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
  Py_RETURN_TRUE;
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
  PyObject        *est = PyDict_GetItemWithError(g, quick_lk[LK_EST]);
  PyObject        *vel_o = (est != NULL && PyDict_Check(est)) ? PyDict_GetItemWithError(est, quick_lk[LK_VEL]) : NULL;
  const double    *vel = quick_cf64(vel_o, 3);
  if (PyErr_Occurred() || fn == NULL || at == NULL || tp == NULL || vel == NULL)
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
  }
  PyObject *ask_o = PyDict_GetItemWithError(g, quick_lk[LK_GOVERNED]);
  if (ask_o == NULL)
    ask_o = PyDict_GetItemWithError(g, quick_lk[LK_ASKED]);
  double asked[3], twist[3];
  int    ok = 1;
  if (!read3(ask_o, asked) || !read3(PyDict_GetItemWithError(g, quick_lk[LK_TWIST]), twist))
    ok = 0;
  PyObject    *ta = PyDict_GetItemWithError(g, quick_lk[LK_TWIST_ACTIVE]);
  const double tw_on = (ta != NULL && PyObject_IsTrue(ta)) ? 1.0 : 0.0;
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
  if (n != 13 || !PyDict_Check(args[10]))
    return Py_NewRef(args[12]);
  const backs_fn_t fn = (backs_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
  void            *k = PyLong_AsVoidPtr(args[1]), *wp = PyLong_AsVoidPtr(args[2]);
  void            *a0 = PyLong_AsVoidPtr(args[3]), *a1 = PyLong_AsVoidPtr(args[4]);
  void            *a2 = PyLong_AsVoidPtr(args[5]), *a3 = PyLong_AsVoidPtr(args[6]);
  void            *a4 = PyLong_AsVoidPtr(args[7]), *empty_t = PyLong_AsVoidPtr(args[8]);
  const Py_ssize_t max_rows = PyLong_AsSsize_t(args[9]);
  PyObject        *g = args[10];
  const double     dt = PyFloat_AsDouble(args[11]);
  PyObject        *tab_o = PyDict_GetItemWithError(g, quick_lk[LK_TAB]);
  double          *tab = quick_wf64(tab_o, 0);
  if (PyErr_Occurred() || fn == NULL || tab == NULL || PyArray_NDIM((PyArrayObject *)tab_o) != 2)
  {
    PyErr_Clear();
    return Py_NewRef(args[12]);
  }
  const npy_intp nrows = PyArray_DIM((PyArrayObject *)tab_o, 0);
  if (nrows > max_rows)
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
  if (!ok || PyErr_Occurred() || fn == NULL || k == NULL || sp == NULL)
    return NULL;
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
