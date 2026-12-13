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
  const npy_intp   nxp = PyArray_SIZE((PyArrayObject *)args[0]), nsq = PyArray_SIZE((PyArrayObject *)args[1]);
  const npy_intp   nxm = PyArray_SIZE((PyArrayObject *)args[8]), nsv = PyArray_SIZE((PyArrayObject *)args[11]);
  Py_ssize_t       bids[4];
  for (int i = 0; i < 4; i++)
    bids[i] = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[9], i));
  if (PyErr_Occurred() || h0 < 0 || h1 < 0 || h0 > (nxp - 3) / 3 || h1 > (nxp - 3) / 3 || nxp < 3
      || s0 < 0 || s1 < 0 || e0 < 0 || e1 < 0 || s0 >= nsq || s1 >= nsq || e0 >= nsq || e1 >= nsq
      || bids[0] < 0 || bids[1] < 0 || bids[2] < 0 || bids[3] < 0 || nxm < 9
      || bids[0] > (nxm - 9) / 9 || bids[1] > (nxm - 9) / 9 || bids[2] > (nxm - 9) / 9 || bids[3] > (nxm - 9) / 9)
  {
    PyErr_Clear();
    Py_RETURN_FALSE;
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
    {
      if (act[i] < 0 || act[i] >= nsv)
        Py_RETURN_FALSE;
      vbuf[i] = sv[act[i]];
    }
  }
  else if (tnum == NPY_INT32)
  {
    const npy_int32 *act = (const npy_int32 *)PyArray_DATA(act_a);
    for (npy_intp i = 0; i < na; i++)
    {
      if (act[i] < 0 || act[i] >= nsv)
        Py_RETURN_FALSE;
      vbuf[i] = sv[act[i]];
    }
  }
  else
    Py_RETURN_FALSE;
  memcpy(hips, xpos + 3 * h0, 3 * sizeof(double));
  memcpy(hips + 3, xpos + 3 * h1, 3 * sizeof(double));
  arms[0] = sq[s0];
  arms[1] = sq[s1];
  elbows[0] = sq[e0];
  elbows[1] = sq[e1];
  memcpy(qp, qpos, (size_t)nq * sizeof(double));
  for (int i = 0; i < 4; i++)
    memcpy(gbuf + 9 * i, xmat + 9 * bids[i], 9 * sizeof(double));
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
  if (PyErr_Occurred())
    return NULL;
  PyObject       *g = args[7];
  PyObject       *os = PyDict_GetItemWithError(g, quick_lk[LK_SURETY]);
  PyObject       *ol = !PyErr_Occurred() ? PyDict_GetItemWithError(g, quick_lk[LK_LEFT]) : NULL;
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
  return Py_NewRef(Py_None);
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
      || !PyArray_IS_C_CONTIGUOUS(so) || !PyArray_IS_C_CONTIGUOUS(do_) || !PyArray_ISWRITEABLE(do_)
      || PyArray_DESCR(so)->type_num != NPY_BOOL || PyArray_DESCR(do_)->type_num != NPY_BOOL)
    Py_RETURN_FALSE;
  memcpy(dq, sq, (size_t)nq * sizeof(double));
  memcpy(dt, st, (size_t)nt * sizeof(double));
  memcpy(dj, sj, (size_t)nt * sizeof(double));
  memcpy(PyArray_DATA(do_), PyArray_DATA(so), (size_t)nt * sizeof(npy_bool));
  return Py_NewRef(Py_True);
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
    return Py_NewRef(Py_True);
  }
  return Py_NewRef(Py_False);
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
  if (check_fall < 0)
    return NULL;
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
  if (PyErr_Occurred())
    return NULL;
  if (fn == NULL)
  {
    PyErr_SetString(PyExc_ValueError, "stalest: null function pointer");
    return NULL;
  }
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
