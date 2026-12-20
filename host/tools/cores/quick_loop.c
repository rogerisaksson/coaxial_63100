/** quick_loop.c - hot 1 kHz and law-pass loop glue in CPython C-API:
 * observer beside gather, motion.drives direct call + sync, motion._told copies, seat_f sum, and worker post-step. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>
#include <string.h>

/* How many arguments quick_beside_fill and quick_post take. */
#define BESIDE_ARGS 14
#define POST_ARGS   20

/* A guard the hot path passes is told to gcc as expected (__builtin_expect): its call heuristic else takes a
 * guarded block of calls for cold, as an early return's own prediction did not. */

/* ---- quick_beside_fill: fill hips/arms/elbows/qp + grip_xmat + v_act in one C call -- */

/* vbuf[i] = sv[act[i]] for the `na` indices of `act_a` (int64 or int32): false at the first one outside `sv`'s `nsv`,
 * and for another index type. */
static bool picked(PyArrayObject *act_a, npy_intp na, const double *sv, npy_intp nsv, double *vbuf)
{
  const int tnum = PyArray_DESCR(act_a)->type_num;
  bool      ok = true;

  if (tnum == (int)NPY_INT64)
  {
    const npy_int64 *act = (const npy_int64 *)PyArray_DATA(act_a);

    for (npy_intp i = 0; ok && (i < na); i++)
    {
      ok = (act[i] >= 0) && (act[i] < nsv);
      if (ok)
      {
        vbuf[i] = sv[act[i]];
      }
    }
  }
  else if (tnum == (int)NPY_INT32)
  {
    const npy_int32 *act = (const npy_int32 *)PyArray_DATA(act_a);

    for (npy_intp i = 0; ok && (i < na); i++)
    {
      ok = (act[i] >= 0) && (act[i] < nsv);
      if (ok)
      {
        vbuf[i] = sv[act[i]];
      }
    }
  }
  else
  {
    ok = false;
  }
  return ok;
}

/* Whether the two hips' indices lie within `nxp` positions' triples and the four arm joints' within `nsq`. */
static bool joints_within(const Py_ssize_t idx[6], npy_intp nxp, npy_intp nsq)
{
  return (idx[0] >= 0) && (idx[1] >= 0) && (idx[0] <= ((nxp - 3) / 3)) && (idx[1] <= ((nxp - 3) / 3)) && (nxp >= 3)
         && (idx[2] >= 0) && (idx[3] >= 0) && (idx[4] >= 0) && (idx[5] >= 0) && (idx[2] < nsq) && (idx[3] < nsq)
         && (idx[4] < nsq) && (idx[5] < nsq);
}

/* Whether the four bodies' indices lie within `nxm` rotations' nines. */
static bool bodies_within(const Py_ssize_t bids[4], npy_intp nxm)
{
  return (bids[0] >= 0) && (bids[1] >= 0) && (bids[2] >= 0) && (bids[3] >= 0) && (nxm >= 9)
         && (bids[0] <= ((nxm - 9) / 9)) && (bids[1] <= ((nxm - 9) / 9)) && (bids[2] <= ((nxm - 9) / 9))
         && (bids[3] <= ((nxm - 9) / 9));
}

/* Read and validate the 6 joint indices `idx` and 4 body indices `bids` for `quick_beside_fill`. */
static bool beside_indices(PyObject *t3, PyObject *t9, npy_intp nxp, npy_intp nsq, npy_intp nxm,
                           Py_ssize_t idx[6], Py_ssize_t bids[4])
{
  bool ok = false;

  for (int i = 0; i < 6; i++)
  {
    idx[i] = PyLong_AsSsize_t(PyTuple_GET_ITEM(t3, i));
  }
  for (int i = 0; i < 4; i++)
  {
    bids[i] = PyLong_AsSsize_t(PyTuple_GET_ITEM(t9, i));
  }
  if (__builtin_expect((PyErr_Occurred() == NULL) && joints_within(idx, nxp, nsq) && bodies_within(bids, nxm), 1))
  {
    ok = true;
  }
  else
  {
    PyErr_Clear();
  }
  return ok;
}

/* Whether `quick_beside_fill`'s index tuples and its act array are of their kinds and lengths. */
static bool beside_shaped(PyObject *const *args)
{
  return PyTuple_Check(args[3]) && (PyTuple_GET_SIZE(args[3]) == 6) && PyTuple_Check(args[9])
         && (PyTuple_GET_SIZE(args[9]) == 4) && PyArray_Check(args[12]);
}

PyObject *quick_beside_fill(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *done = Py_False;

  (void)self;
  if (__builtin_expect(n == BESIDE_ARGS, 1))
  {
    const double  *xpos = quick_cf64(args[0], 0);
    const double  *sq = quick_cf64(args[1], 0);
    const double  *qpos = quick_cf64(args[2], 0);
    double        *hips = quick_wf64(args[4], 6);
    double        *arms = quick_wf64(args[5], 2);
    double        *elbows = quick_wf64(args[6], 2);
    const npy_intp nq = (qpos != NULL) ? PyArray_SIZE((PyArrayObject *)args[2]) : 0;
    double        *qp = quick_wf64(args[7], nq);
    const double  *xmat = quick_cf64(args[8], 0);
    double        *gbuf = quick_wf64(args[10], 36);
    const double  *sv = quick_cf64(args[11], 0);
    double        *vbuf = quick_wf64(args[13], 0);

    if (__builtin_expect((xpos != NULL) && (sq != NULL) && (qpos != NULL) && (hips != NULL) && (arms != NULL)
                             && (elbows != NULL) && (qp != NULL) && (xmat != NULL) && (gbuf != NULL) && (sv != NULL)
                             && (vbuf != NULL) && beside_shaped(args),
                         1))
    {
      const npy_intp nxp = PyArray_SIZE((PyArrayObject *)args[0]);
      const npy_intp nsq = PyArray_SIZE((PyArrayObject *)args[1]);
      const npy_intp nxm = PyArray_SIZE((PyArrayObject *)args[8]);
      const npy_intp nsv = PyArray_SIZE((PyArrayObject *)args[11]);
      Py_ssize_t     idx[6];
      Py_ssize_t     bids[4];
      PyArrayObject *act_a = (PyArrayObject *)args[12];
      const npy_intp na = PyArray_SIZE(act_a);

      if (__builtin_expect(beside_indices(args[3], args[9], nxp, nsq, nxm, idx, bids)
                               && PyArray_IS_C_CONTIGUOUS(act_a) && (PyArray_SIZE((PyArrayObject *)args[13]) == na)
                               && picked(act_a, na, sv, nsv, vbuf),
                           1))
      {
        (void)memcpy(hips, &xpos[3 * idx[0]], 3U * sizeof(double));
        (void)memcpy(&hips[3], &xpos[3 * idx[1]], 3U * sizeof(double));
        arms[0] = sq[idx[2]];
        arms[1] = sq[idx[3]];
        elbows[0] = sq[idx[4]];
        elbows[1] = sq[idx[5]];
        (void)memcpy(qp, qpos, (size_t)nq * sizeof(double));
        for (int i = 0; i < 4; i++)
        {
          (void)memcpy(&gbuf[9 * i], &xmat[9 * bids[i]], 9U * sizeof(double));
        }
        done = Py_True;
      }
    }
  }
  return done;
}

/* ---- quick_drives: motion.drives direct C call + g dict sync at 1 kHz --------------- */

typedef void (*beat_fn_t)(void *, double, double, double, double);

/* The drives' surety, left, probe and vector (td[0], td[1], td[6], td[2..5]) set in `g`: false, an error set, where
 * not. */
static bool synced(PyObject *g, const double *td)
{
  PyObject *ns = PyFloat_FromDouble(td[0]);
  PyObject *nl = PyFloat_FromDouble(td[1]);
  PyObject *np_ = PyFloat_FromDouble(td[6]);
  PyObject *nv = PyTuple_New(4);
  bool      ok = (ns != NULL) && (nl != NULL) && (np_ != NULL) && (nv != NULL);

  if (ok)
  {
    for (int i = 0; ok && (i < 4); i++)
    {
      PyObject *vi = PyFloat_FromDouble(td[2 + i]);

      ok = vi != NULL;
      if (ok)
      {
        PyTuple_SET_ITEM(nv, i, vi);
      }
    }
    ok = ok && (PyDict_SetItem(g, quick_lk[LK_SURETY], ns) >= 0) && (PyDict_SetItem(g, quick_lk[LK_LEFT], nl) >= 0)
         && (PyDict_SetItem(g, quick_lk[LK_SURETY_PROBE], np_) >= 0)
         && (PyDict_SetItem(g, quick_lk[LK_SURETY_VEC], nv) >= 0);
    Py_DECREF(ns);
    Py_DECREF(nl);
    Py_DECREF(np_);
    Py_DECREF(nv);
  }
  else
  {
    Py_XDECREF(ns);
    Py_XDECREF(nl);
    Py_XDECREF(np_);
    Py_XDECREF(nv);
  }
  return ok;
}

PyObject *quick_drives(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *done = NULL;

  (void)self;
  if (__builtin_expect((n == 8) && PyDict_Check(args[7]), 1))
  {
    const beat_fn_t fn = (beat_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
    void           *at = PyLong_AsVoidPtr(args[1]);
    double         *td = (double *)PyLong_AsVoidPtr(args[2]);
    const double    dt = PyFloat_AsDouble(args[3]);
    const double    now = PyFloat_AsDouble(args[4]);
    const double    wo = PyFloat_AsDouble(args[5]);
    const double    limp = PyFloat_AsDouble(args[6]);
    PyObject       *g = args[7];
    PyObject       *os = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_SURETY]) : NULL;
    PyObject       *ol = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_LEFT]) : NULL;

    const bool      failed = PyErr_Occurred() != NULL;

    if (__builtin_expect(!failed && (fn != NULL) && (at != NULL) && (td != NULL) && (os != NULL) && (ol != NULL), 1))
    {
      td[0] = PyFloat_AsDouble(os);
      td[1] = PyFloat_AsDouble(ol);
      if (__builtin_expect(PyErr_Occurred() == NULL, 1))
      {
        fn(at, dt, now, wo, limp);
        if (synced(g, td))
        {
          done = Py_NewRef(Py_None);
        }
      }
    }
    else if (!failed)
    {
      PyErr_SetString(PyExc_ValueError, "drives: null pointer or missing surety/left key");
    }
    else
    {
      /* an argument's or a key's error stands */
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "drives(fn_ptr, at_ptr, tick_dptr, dt, now, wo, limp, g)");
  }
  return done;
}

/* ---- quick_told: motion._told 4 array copies in C ----------------------------------- */

/* Whether `quick_told`'s arrays take `nq` accelerations and `nt` torques each. */
static bool told_sized(PyObject *const *args, npy_intp nq, npy_intp nt)
{
  return (nq == PyArray_SIZE((PyArrayObject *)args[1])) && (nt == PyArray_SIZE((PyArrayObject *)args[2]))
         && (nt == PyArray_SIZE((PyArrayObject *)args[3])) && (nt == PyArray_SIZE((PyArrayObject *)args[5]));
}

/* Whether the over flags `so` and their copy `do_` are `nt` contiguous Booleans each, the copy writeable. */
static bool flags_laid(PyArrayObject *so, PyArrayObject *do_, npy_intp nt)
{
  return (nt == PyArray_SIZE(so)) && (nt == PyArray_SIZE(do_)) && PyArray_IS_C_CONTIGUOUS(so)
         && PyArray_IS_C_CONTIGUOUS(do_) && PyArray_ISWRITEABLE(do_) && (PyArray_DESCR(so)->type_num == (int)NPY_BOOL)
         && (PyArray_DESCR(do_)->type_num == (int)NPY_BOOL);
}

PyObject *quick_told(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *done = Py_False;

  (void)self;
  if (__builtin_expect((n == 6) && PyDict_Check(args[0]), 1))
  {
    PyObject     *gq = PyDict_GetItemWithError(args[0], quick_lk[LK_QACC]);
    PyObject     *gt = PyDict_GetItemWithError(args[0], quick_lk[LK_TAU]);
    PyObject     *go = PyDict_GetItemWithError(args[0], quick_lk[LK_OVER]);
    const double *sq = quick_cf64(gq, 0);
    const double *st = quick_cf64(gt, 0);
    const double *sj = quick_cf64(args[5], 0);
    double       *dq = quick_wf64(args[1], 0);
    double       *dt = quick_wf64(args[2], 0);
    double       *dj = quick_wf64(args[3], 0);

    if (__builtin_expect((PyErr_Occurred() == NULL) && (sq != NULL) && (st != NULL) && (sj != NULL) && (dq != NULL)
                             && (dt != NULL) && (dj != NULL) && (go != NULL) && PyArray_Check(go)
                             && PyArray_Check(args[4]),
                         1))
    {
      PyArrayObject *so = (PyArrayObject *)go;
      PyArrayObject *do_ = (PyArrayObject *)args[4];
      const npy_intp nq = PyArray_SIZE((PyArrayObject *)gq);
      const npy_intp nt = PyArray_SIZE((PyArrayObject *)gt);

      if (told_sized(args, nq, nt) && flags_laid(so, do_, nt))
      {
        (void)memcpy(dq, sq, (size_t)nq * sizeof(double));
        (void)memcpy(dt, st, (size_t)nt * sizeof(double));
        (void)memcpy(dj, sj, (size_t)nt * sizeof(double));
        (void)memcpy(PyArray_DATA(do_), PyArray_DATA(so), (size_t)nt * sizeof(npy_bool));
        done = Py_NewRef(Py_True);
      }
    }
    else
    {
      PyErr_Clear();
    }
  }
  return done;
}

/* ---- quick_seat_f: sum seat corner vertical forces in C ----------------------------- */

/* Each of the first `m` contacts' borne force (bf[i][1], rows of `cols`) summed into its corner's out[idx]: 1 summed, 0
 * where a contact or its corner is not as laid, -1 where a corner's lookup fails. */
static int summed(PyObject *contacts, Py_ssize_t m, const double *bf, Py_ssize_t cols, double *out, npy_intp nf)
{
  int at = 1;

  for (Py_ssize_t i = 0; (at > 0) && (i < m); i++)
  {
    PyObject *c = PyList_Check(contacts) ? PyList_GET_ITEM(contacts, i) : PyTuple_GET_ITEM(contacts, i);

    if (PyDict_Check(c) != 0)
    {
      PyObject *co = PyDict_GetItemWithError(c, quick_lk[LK_CORNER]);

      if (PyErr_Occurred() != NULL)
      {
        at = -1;
      }
      else if (co != NULL)
      {
        const Py_ssize_t idx = PyLong_AsSsize_t(co);

        if ((PyErr_Occurred() == NULL) && (idx >= 0) && (idx < nf))
        {
          out[idx] += bf[(i * cols) + 1];
        }
        else
        {
          PyErr_Clear();
          at = 0;
        }
      }
      else
      {
        /* a contact of no corner bears on none */
      }
    }
    else
    {
      at = 0;
    }
  }
  return at;
}

PyObject *quick_seat_f(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  double   *out = (n == 3) ? quick_wf64(args[2], 1) : NULL;
  PyObject *sum = Py_False;

  (void)self;
  if (out != NULL)
  {
    const npy_intp nf = PyArray_SIZE((PyArrayObject *)args[2]);
    PyObject      *contacts = args[0];
    PyObject      *borne = args[1];

    (void)memset(out, 0, (size_t)nf * sizeof(double));
    if (PyList_Check(contacts) || PyTuple_Check(contacts))
    {
      const Py_ssize_t nc = PyList_Check(contacts) ? PyList_GET_SIZE(contacts) : PyTuple_GET_SIZE(contacts);

      if (nc == 0)
      {
        sum = Py_True;
      }
      else if (PyArray_Check(borne) || PyList_Check(borne) || PyTuple_Check(borne))
      {
        const double  *bf = quick_cf64(borne, 0);
        PyArrayObject *a = (PyArrayObject *)borne;

        if ((bf != NULL) && (PyArray_NDIM(a) == 2) && (PyArray_DIM(a, 1) >= 2))
        {
          const Py_ssize_t nb = PyArray_DIM(a, 0);
          const Py_ssize_t cols = PyArray_DIM(a, 1);
          const int        at = summed(contacts, (nc < nb) ? nc : nb, bf, cols, out, nf);

          sum = (at > 0) ? Py_NewRef(Py_True) : ((at == 0) ? Py_False : NULL);
        }
        else
        {
          sum = Py_NewRef(Py_False);
        }
      }
      else
      {
        /* borne neither an array nor a sequence: not as laid */
      }
    }
  }
  return sum;
}

/* ---- quick_post: 1 kHz worker post-step (paired + averaged + drawn) in one C call --- */

typedef int (*paired_fn_t)(void *, void *, void *, double);
typedef void (*avg_fn_t)(void *, double, void *, void *);
typedef double (*drawn_fn_t)(void *, void *, void *, void *, void *, void *, void *, double, double);

/* The post-step's calls (paired, averaged, drawn) on post's arguments: (fallen, watts), or NULL with an error set. */
static PyObject *posted(PyObject *const *args, int check_fall)
{
  const paired_fn_t p_fn = (paired_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[1]);
  void             *steps_at = PyLong_AsVoidPtr(args[2]);
  void             *a_at = PyLong_AsVoidPtr(args[3]);
  void             *b_at = PyLong_AsVoidPtr(args[4]);
  const double      below = PyFloat_AsDouble(args[5]);
  const avg_fn_t    a_fn = (avg_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[6]);
  void             *pass_at = PyLong_AsVoidPtr(args[7]);
  const double      k = PyFloat_AsDouble(args[8]);
  void             *t_at = PyLong_AsVoidPtr(args[9]);
  void             *p_at = PyLong_AsVoidPtr(args[10]);
  const drawn_fn_t  d_fn = (drawn_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[11]);
  void             *dm = PyLong_AsVoidPtr(args[12]);
  void             *dv = (args[13] == Py_None) ? NULL : PyLong_AsVoidPtr(args[13]);
  void             *d0 = PyLong_AsVoidPtr(args[14]);
  void             *d1 = PyLong_AsVoidPtr(args[15]);
  void             *d2 = PyLong_AsVoidPtr(args[16]);
  void             *d3 = PyLong_AsVoidPtr(args[17]);
  const double      hk = PyFloat_AsDouble(args[18]);
  const double      sw = PyFloat_AsDouble(args[19]);
  const bool        failed = PyErr_Occurred() != NULL;
  PyObject         *r = NULL;

  if (!failed && (a_fn != NULL) && (d_fn != NULL))
  {
    const int fallen = ((check_fall != 0) && (p_fn != NULL)) ? p_fn(steps_at, a_at, b_at, below) : 0;

    a_fn(pass_at, k, t_at, p_at);
    const double watts = d_fn(pass_at, dm, dv, d0, d1, d2, d3, hk, sw);
    PyObject    *pair = PyTuple_New(2);
    PyObject    *fw = PyFloat_FromDouble(watts);

    if ((pair != NULL) && (fw != NULL))
    {
      PyTuple_SET_ITEM(pair, 0, Py_NewRef((fallen != 0) ? Py_True : Py_False));
      PyTuple_SET_ITEM(pair, 1, fw);
      r = pair;
    }
    else
    {
      Py_XDECREF(pair);
      Py_XDECREF(fw);
    }
  }
  else if (!failed)
  {
    PyErr_SetString(PyExc_ValueError, "post: null function pointer");
  }
  else
  {
    /* an argument's error stands */
  }
  return r;
}

PyObject *quick_post(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *r = NULL;

  (void)self;
  if (n == POST_ARGS)
  {
    const int check_fall = PyObject_IsTrue(args[0]);

    if (check_fall >= 0)
    {
      r = posted(args, check_fall);
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "post(...) expects 20 arguments");
  }
  return r;
}

/* ---- quick_stalest: edge.held SIL bus stalest check in C ---------------------------- */

typedef int (*stalest_fn_t)(int *);

PyObject *quick_stalest(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *got = NULL;

  (void)self;
  if (n == 2)
  {
    const stalest_fn_t fn = (stalest_fn_t)(uintptr_t)PyLong_AsVoidPtr(args[0]);
    const double       passes = PyFloat_AsDouble(args[1]);
    const bool         failed = PyErr_Occurred() != NULL;

    if (!failed && (fn != NULL))
    {
      int       bus = -1;
      const int run = fn(&bus);

      got = ((double)run <= passes) ? Py_None : Py_BuildValue("(ii)", run, bus);
    }
    else if (!failed)
    {
      PyErr_SetString(PyExc_ValueError, "stalest: null function pointer");
    }
    else
    {
      /* the arguments' error stands */
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "stalest(fn_ptr, passes)");
  }
  return got;
}

/* ---- quick_field_due: field.due table scan in C ------------------------------------- */

PyObject *quick_field_due(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *due = NULL;

  (void)self;
  if (__builtin_expect(n == 6, 1))
  {
    const double    *tab = quick_cf64(args[0], 0);
    const Py_ssize_t c_col = PyLong_AsSsize_t(args[1]);
    const Py_ssize_t a_col = PyLong_AsSsize_t(args[2]);
    const double     lo = PyFloat_AsDouble(args[3]);
    const double     hi = PyFloat_AsDouble(args[4]);
    PyArrayObject   *a = (PyArrayObject *)args[0];

    if (__builtin_expect((PyErr_Occurred() == NULL) && (tab != NULL) && (PyArray_NDIM(a) == 2), 1))
    {
      const npy_intp rows = PyArray_DIM(a, 0);
      const npy_intp cols = PyArray_DIM(a, 1);

      if (__builtin_expect((c_col >= 0) && (c_col < cols) && (a_col >= 0) && (a_col < cols), 1))
      {
        npy_intp r = 0;

        while ((r < rows) && !((tab[(r * cols) + c_col] > 0.5) && (tab[(r * cols) + a_col] > lo)
                               && (tab[(r * cols) + a_col] <= hi)))
        {
          r++;
        }
        if (r < rows)
        {
          due = PyFloat_FromDouble(1.0);
        }
        else
        {
          due = PyFloat_FromDouble(0.0);
        }
      }
      else
      {
        due = Py_NewRef(args[5]);
      }
    }
    else
    {
      PyErr_Clear();
      due = Py_NewRef(args[5]);
    }
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "field_due(tab, contact_col, at_col, lo, hi, miss)");
  }
  return due;
}
