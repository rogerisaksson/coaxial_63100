/** quick_loop.c - hot 1 kHz and law-pass loop glue in CPython C-API:
 * motion.drives direct call + sync, motion._told copies, seat_f sum, and worker post-step. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>
#include <string.h>

/* How many arguments quick_post takes. */
#define POST_ARGS 20

/* A guard the hot path passes is told to gcc as expected (__builtin_expect): its call heuristic else takes a
 * guarded block of calls for cold, as an early return's own prediction did not. */

/* ---- quick_beside_fill: fill hips/arms/elbows/qp + grip_xmat + v_act in one C call -- */

/* ---- quick_drives: motion.drives direct C call + g dict sync at 1 kHz --------------- */

/* The drives' surety, left, probe and vector (td[0], td[1], td[6], td[2..5]) set in `g`: false, an error set, where
 * not. */
static bool synced(PyObject *g, const double *td)
{
  PyObject *ns = PyFloat_FromDouble(td[0]);
  PyObject *nl = (ns != NULL) ? PyFloat_FromDouble(td[1]) : NULL;
  PyObject *np_ = (nl != NULL) ? PyFloat_FromDouble(td[6]) : NULL;
  PyObject *nv = (np_ != NULL) ? PyTuple_New(4) : NULL;
  bool      ok = nv != NULL;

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
  Py_XDECREF(ns);
  Py_XDECREF(nl);
  Py_XDECREF(np_);
  Py_XDECREF(nv);
  return ok;
}

/* The drives' tick called by quick_drives's arguments, its surety and what is left read of `g` and set there again: None,
 * or NULL with an error. */
static PyObject *drives_beat(PyObject *const *args)
{
  const quick_beat_fn_t fn = quick_fn_beat(args[0]);
  void                 *at = PyLong_AsVoidPtr(args[1]);
  double               *td = quick_long_f64(args[2]);
  const double          dt = PyFloat_AsDouble(args[3]);
  const double          now = PyFloat_AsDouble(args[4]);
  const double          wo = PyFloat_AsDouble(args[5]);
  const double          limp = PyFloat_AsDouble(args[6]);
  PyObject             *g = args[7];
  PyObject             *os = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_SURETY]) : NULL;
  PyObject             *ol = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(g, quick_lk[LK_LEFT]) : NULL;
  const bool            read = PyErr_Occurred() == NULL;
  const bool            given = read && (fn != NULL) && (at != NULL) && (td != NULL) && (os != NULL) && (ol != NULL);
  bool                  beats = false;

  if (__builtin_expect(given, 1))
  {
    td[0] = PyFloat_AsDouble(os);
    td[1] = PyFloat_AsDouble(ol);
    beats = PyErr_Occurred() == NULL;
  }
  else if (read)
  {
    PyErr_SetString(PyExc_ValueError, "drives: null pointer or missing surety/left key");
  }
  else
  {
    /* an argument's or a key's error stands */
  }
  if (__builtin_expect(beats, 1))
  {
    fn(at, dt, now, wo, limp);
  }
  return (beats && synced(g, td)) ? Py_NewRef(Py_None) : NULL;
}

PyObject *quick_drives(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *done = NULL;

  (void)self;
  if (__builtin_expect((n == 8) && PyDict_Check(args[7]), 1))
  {
    done = drives_beat(args);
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
  return (nq == PyArray_SIZE(quick_as_arr(args[1]))) && (nt == PyArray_SIZE(quick_as_arr(args[2])))
         && (nt == PyArray_SIZE(quick_as_arr(args[3]))) && (nt == PyArray_SIZE(quick_as_arr(args[5])));
}

/* Whether the over flags `so` and their copy `do_` are `nt` contiguous Booleans each, the copy writeable. */
static bool flags_laid(PyArrayObject *so, PyArrayObject *do_, npy_intp nt)
{
  return (nt == PyArray_SIZE(so)) && (nt == PyArray_SIZE(do_)) && PyArray_IS_C_CONTIGUOUS(so)
         && PyArray_IS_C_CONTIGUOUS(do_) && PyArray_ISWRITEABLE(do_) && (PyArray_DESCR(so)->type_num == (int)NPY_BOOL)
         && (PyArray_DESCR(do_)->type_num == (int)NPY_BOOL);
}

/* motion._told's copies of what the state in args[0] holds: True made, False where one is not as laid. */
static PyObject *told_kept(PyObject *const *args)
{
  PyObject     *done = NULL;
  PyObject     *gq = PyDict_GetItemWithError(args[0], quick_lk[LK_QACC]);
  PyObject     *gt = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(args[0], quick_lk[LK_TAU]) : NULL;
  PyObject     *go = (PyErr_Occurred() == NULL) ? PyDict_GetItemWithError(args[0], quick_lk[LK_OVER]) : NULL;
  const double *sq = quick_cf64(gq, 0);
  const double *st = quick_cf64(gt, 0);
  const double *sj = quick_cf64(args[5], 0);
  double       *dq = quick_wf64(args[1], 0);
  double       *dt = quick_wf64(args[2], 0);
  double       *dj = quick_wf64(args[3], 0);
  const npy_intp nq = ((gq != NULL) && (sq != NULL)) ? PyArray_SIZE(quick_as_arr(gq)) : 0;
  const npy_intp nt = ((gt != NULL) && (st != NULL)) ? PyArray_SIZE(quick_as_arr(gt)) : 0;

  if (__builtin_expect((PyErr_Occurred() == NULL) && (sq != NULL) && (st != NULL) && (sj != NULL) && (dq != NULL)
                           && (dt != NULL) && (dj != NULL) && (go != NULL) && PyArray_Check(go)
                           && PyArray_Check(args[4]) && told_sized(args, nq, nt)
                           && flags_laid(quick_as_arr(go), quick_as_arr(args[4]), nt),
                       1))
  {
    (void)memcpy(dq, sq, (size_t)nq * sizeof(double));
    (void)memcpy(dt, st, (size_t)nt * sizeof(double));
    (void)memcpy(dj, sj, (size_t)nt * sizeof(double));
    (void)memcpy(PyArray_DATA(quick_as_arr(args[4])), PyArray_DATA(quick_as_arr(go)), (size_t)nt * sizeof(npy_bool));
    done = Py_NewRef(Py_True);
  }
  else
  {
    PyErr_Clear();
    done = Py_NewRef(Py_False);
  }
  return done;
}

PyObject *quick_told(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *done = NULL;

  (void)self;
  if (__builtin_expect((n == 6) && PyDict_Check(args[0]), 1))
  {
    done = told_kept(args);
  }
  else
  {
    done = Py_NewRef(Py_False);
  }
  return done;
}

/* ---- quick_seat_f: sum seat corner vertical forces in C ----------------------------- */

/* Contact `i`'s borne force into its corner `co`'s place of `out`: 1, 0 where that is none of its `nf`. */
static int corner_borne(PyObject *co, npy_intp nf, double *out, const double *bf, Py_ssize_t i, Py_ssize_t cols)
{
  int              at = 1;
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
  return at;
}

/* Contact `c`, the `i`th, its borne force summed into its corner's: 1, 0 where the corner is not as laid, -1 where
   its lookup fails. */
static int contact_summed(PyObject *c, npy_intp nf, double *out, const double *bf, Py_ssize_t i, Py_ssize_t cols)
{
  int       at = 1;
  PyObject *co = PyDict_GetItemWithError(c, quick_lk[LK_CORNER]);

  if (PyErr_Occurred() != NULL)
  {
    at = -1;
  }
  else if (co != NULL)
  {
    at = corner_borne(co, nf, out, bf, i, cols);
  }
  else
  {
    /* a contact of no corner bears on none */
  }
  return at;
}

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
      at = contact_summed(c, nf, out, bf, i, cols);
    }
    else
    {
      at = 0;
    }
  }
  return at;
}

/* The first `nc` contacts' rows of `borne` summed (`summed`): True, False where they are not as laid, NULL on an
   error. */
static PyObject *borne_summed(PyObject *borne, PyObject *contacts, Py_ssize_t nc, double *out, npy_intp nf)
{
  PyObject      *sum = NULL;
  const double  *bf = quick_cf64(borne, 0);
  PyArrayObject *a = quick_as_arr(borne);

  if ((bf != NULL) && (PyArray_NDIM(a) == 2) && (PyArray_DIM(a, 1) >= 2))
  {
    const Py_ssize_t nb = PyArray_DIM(a, 0);
    const Py_ssize_t cols = PyArray_DIM(a, 1);
    const int        at = summed(contacts, (nc < nb) ? nc : nb, bf, cols, out, nf);

    sum = (at > 0) ? Py_NewRef(Py_True) : ((at == 0) ? Py_NewRef(Py_False) : NULL);
  }
  else
  {
    sum = Py_NewRef(Py_False);
  }
  return sum;
}

/* The contacts' borne forces into their corners': True summed or none to sum, False where they are not as laid, NULL
   on an error. */
static PyObject *seat_borne(PyObject *contacts, PyObject *borne, double *out, npy_intp nf)
{
  PyObject *sum = NULL;
  const Py_ssize_t nc = PyList_Check(contacts) ? PyList_GET_SIZE(contacts) : PyTuple_GET_SIZE(contacts);

  if (nc == 0)
  {
    sum = Py_NewRef(Py_True);
  }
  else if (PyArray_Check(borne) || PyList_Check(borne) || PyTuple_Check(borne))
  {
    sum = borne_summed(borne, contacts, nc, out, nf);
  }
  else
  {
    sum = Py_NewRef(Py_False);
  }
  return sum;
}

/* The seat's corners' forces into `out`: True summed, False where the contacts are not as laid, NULL on an error. */
static PyObject *seat_summed(PyObject *const *args, double *out)
{
  PyObject *sum = NULL;
  const npy_intp nf = PyArray_SIZE(quick_as_arr(args[2]));
  PyObject      *contacts = args[0];
  PyObject      *borne = args[1];

  (void)memset(out, 0, (size_t)nf * sizeof(double));
  if (PyList_Check(contacts) || PyTuple_Check(contacts))
  {
    sum = seat_borne(contacts, borne, out, nf);
  }
  else
  {
    sum = Py_NewRef(Py_False);
  }
  return sum;
}

PyObject *quick_seat_f(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  double   *out = (n == 3) ? quick_wf64(args[2], 1) : NULL;
  PyObject *sum = NULL;

  (void)self;
  if (out != NULL)
  {
    sum = seat_summed(args, out);
  }
  else
  {
    sum = Py_NewRef(Py_False);
  }
  return sum;
}

/* ---- quick_post: 1 kHz worker post-step (paired + averaged + drawn) in one C call --- */

/* (fallen, watts): NULL on an error. */
static PyObject *posted_told(double watts, int fallen)
{
  PyObject *r = NULL;
  PyObject *pair = PyTuple_New(2);
  PyObject *fw = (pair != NULL) ? PyFloat_FromDouble(watts) : NULL;

  if (fw != NULL)
  {
    PyTuple_SET_ITEM(pair, 0, Py_NewRef((fallen != 0) ? Py_True : Py_False));
    PyTuple_SET_ITEM(pair, 1, fw);
    r = pair;
  }
  else
  {
    Py_XDECREF(pair);
  }
  return r;
}

/* The post-step's calls (paired, averaged, drawn) on post's arguments: (fallen, watts), or NULL with an error set. */
static PyObject *posted(PyObject *const *args, int check_fall)
{
  const quick_paired_fn_t p_fn = quick_fn_paired(args[1]);
  void                   *steps_at = PyLong_AsVoidPtr(args[2]);
  void                   *a_at = PyLong_AsVoidPtr(args[3]);
  void                   *b_at = PyLong_AsVoidPtr(args[4]);
  const double            below = PyFloat_AsDouble(args[5]);
  const quick_avg_fn_t    a_fn = quick_fn_avg(args[6]);
  void                   *pass_at = PyLong_AsVoidPtr(args[7]);
  const double            k = PyFloat_AsDouble(args[8]);
  void                   *t_at = PyLong_AsVoidPtr(args[9]);
  void                   *p_at = PyLong_AsVoidPtr(args[10]);
  const quick_drawn_fn_t  d_fn = quick_fn_drawn(args[11]);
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
    r = posted_told(watts, fallen);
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

    r = (check_fall >= 0) ? posted(args, check_fall) : NULL;
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "post(...) expects 20 arguments");
  }
  return r;
}

/* ---- quick_stalest: edge.held SIL bus stalest check in C ---------------------------- */

/* The bus the longest behind asked for: None within args[1] passes, else (passes, bus); NULL on an error. */
static PyObject *stalest_asked(PyObject *const *args)
{
  PyObject *got = NULL;
  const quick_stalest_fn_t fn = quick_fn_stalest(args[0]);
  const double       passes = PyFloat_AsDouble(args[1]);
  const bool         failed = PyErr_Occurred() != NULL;

  if (!failed && (fn != NULL))
  {
    int       bus = -1;
    const int run = fn(&bus);

    got = ((double)run <= passes) ? Py_NewRef(Py_None) : Py_BuildValue("(ii)", run, bus);
  }
  else if (!failed)
  {
    PyErr_SetString(PyExc_ValueError, "stalest: null function pointer");
  }
  else
  {
    /* the arguments' error stands */
  }
  return got;
}

PyObject *quick_stalest(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *got = NULL;

  (void)self;
  if (n == 2)
  {
    got = stalest_asked(args);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "stalest(fn_ptr, passes)");
  }
  return got;
}

/* ---- quick_field_due: field.due table scan in C ------------------------------------- */

/* field.due's scan of the table args[0]: 1.0 where a contact's row falls due, 0.0 none, args[5] where the table is
   not as laid. */
static PyObject *due_scanned(PyObject *const *args)
{
  PyObject        *due = NULL;
  const double    *tab = quick_cf64(args[0], 0);
  const Py_ssize_t c_col = PyLong_AsSsize_t(args[1]);
  const Py_ssize_t a_col = PyLong_AsSsize_t(args[2]);
  const double     lo = PyFloat_AsDouble(args[3]);
  const double     hi = PyFloat_AsDouble(args[4]);
  PyArrayObject   *a = quick_as_arr(args[0]);
  const bool       laid = (PyErr_Occurred() == NULL) && (tab != NULL) && (PyArray_NDIM(a) == 2);
  const npy_intp   rows = laid ? PyArray_DIM(a, 0) : 0;
  const npy_intp   cols = laid ? PyArray_DIM(a, 1) : 0;

  if (__builtin_expect(laid && (c_col >= 0) && (c_col < cols) && (a_col >= 0) && (a_col < cols), 1))
  {
    npy_intp r = 0;

    while ((r < rows) && !((tab[(r * cols) + c_col] > 0.5) && (tab[(r * cols) + a_col] > lo)
                           && (tab[(r * cols) + a_col] <= hi)))
    {
      r++;
    }
    due = PyFloat_FromDouble((r < rows) ? 1.0 : 0.0);
  }
  else
  {
    PyErr_Clear();
    due = Py_NewRef(args[5]);
  }
  return due;
}

PyObject *quick_field_due(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *due = NULL;

  (void)self;
  if (__builtin_expect(n == 6, 1))
  {
    due = due_scanned(args);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "field_due(tab, contact_col, at_col, lo, hi, miss)");
  }
  return due;
}
