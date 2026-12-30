/** quick_substep.c - CPython C-API glue for twist_step, touch_step, waits_backs, and surety. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>

/* Which of the twist's twelve indices is the floor's, its value in `fr`: the others' are in `w`. */
#define TWIST_FLOOR 11
/* The places of the twist asked and of the twist as it is: three doubles each, the rest one. */
#define TWIST_ASKED 3
#define TWIST_IS    4

/* ---- helper: read 3 floats from a tuple/list/ndarray -------------------------------- */

/* Three doubles copied where there are any: 1, else 0. */
static int copied3(const double *p, double out[3])
{
  const bool any = p != NULL;

  if (any)
  {
    out[0] = p[0];
    out[1] = p[1];
    out[2] = p[2];
  }
  return any ? 1 : 0;
}

static int read3(PyObject *o, double out[3])
{
  static const double none[3] = {0.0, 0.0, 0.0};
  int                 ok;

  if ((o != NULL) && (PyTuple_Check(o) != 0) && (PyTuple_GET_SIZE(o) == 3))
  {
    out[0] = PyFloat_AsDouble(PyTuple_GET_ITEM(o, 0));
    out[1] = PyFloat_AsDouble(PyTuple_GET_ITEM(o, 1));
    out[2] = PyFloat_AsDouble(PyTuple_GET_ITEM(o, 2));
    ok = (PyErr_Occurred() == NULL) ? 1 : 0;
  }
  else
  {
    const double *p = (o != NULL) ? quick_cf64(o, 3) : none;

    ok = copied3(p, out);
  }
  return ok;
}

/* `dict_f64` where no error stands. */
static void dict_read(PyObject *d, PyObject *k, double def, double *r, int *ok)
{
  PyObject    *v = PyDict_GetItemWithError(d, k);
  const double got = (v != NULL) ? PyFloat_AsDouble(v) : def;
  if (PyErr_Occurred() == NULL)
  {
    *r = got;
  }
  else
  {
    *ok = 0;
  }
}

static double dict_f64(PyObject *d, PyObject *k, double def, int *ok)
{
  double r = def;

  if ((*ok != 0) && (PyErr_Occurred() == NULL))
  {
    dict_read(d, k, def, &r, ok);
  }
  else
  {
    *ok = 0;
  }
  return r;
}

/* ---- quick_twist_step: se2.step_physical_twist + wbh_twist_step in C ---------------- */

/* The twist's twelve indices into `w` (`nw` long) and `fr` (`nfr`), each with the room its value takes there. */
static bool twist_idx(PyObject *idx_o, Py_ssize_t idx[12], npy_intp nw, npy_intp nfr)
{
  unsigned int idx_bad = 0U;

  for (int i = 0; i < 12; i++)
  {
    idx[i] = PyLong_AsSsize_t(PyTuple_GET_ITEM(idx_o, i));
    const npy_intp need = ((i == TWIST_ASKED) || (i == TWIST_IS)) ? 3 : 1;
    const npy_intp cap = (i == TWIST_FLOOR) ? nfr : nw;
    idx_bad |= ((idx[i] < 0) || (cap < need) || (idx[i] > (cap - need))) ? 1U : 0U;
  }
  return (idx_bad == 0U) && (PyErr_Occurred() == NULL);
}

/* The floor's first height into `g`: false on an error, its exception set. */
static bool floor_first(double floor0, PyObject *g)
{
  PyObject *f0 = (PyErr_Occurred() == NULL) ? PyFloat_FromDouble(floor0) : NULL;
  bool laid = false;

  if (f0 != NULL)
  {
    laid = PyDict_SetItem(g, quick_lk[LK_FLOOR0], f0) >= 0;
    Py_DECREF(f0);
  }
  return laid;
}

/* The floor's first height laid in `g` where it has none: false on an error, its exception set. */
static bool floor_laid(PyObject *g, double floor0)
{
  bool laid = true;

  if (PyDict_GetItemWithError(g, quick_lk[LK_FLOOR0]) == NULL)
  {
    laid = floor_first(floor0, g);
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
  /* each made where the one before it was: the last is there only with all of them */
  PyObject *nh = PyFloat_FromDouble(w[idx[0]]);
  PyObject *na = (nh != NULL) ? quick_tuple3_f64(w[idx[4]], w[idx[4] + 1], w[idx[4] + 2]) : NULL;
  PyObject *nb = (na != NULL) ? PyFloat_FromDouble(w[idx[8]]) : NULL;
  PyObject *ny = (nb != NULL) ? PyFloat_FromDouble(w[idx[9]]) : NULL;
  PyObject *nc = (ny != NULL) ? PyFloat_FromDouble(w[idx[10]]) : NULL;
  bool      told = nc != NULL;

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

/* The twist's C on `args` as given: True stepped, False where one of them is not as it should be, NULL on an
   error. */
static PyObject *twist_stepped(PyObject *const *args)
{
  PyObject *out = Py_False;
  const quick_twist_fn_t fn = quick_fn_twist(args[0]);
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
    laid = twist_idx(args[4], idx, PyArray_SIZE(quick_as_arr(args[3])), PyArray_SIZE(quick_as_arr(args[7])));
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
  return out;
}

PyObject *quick_twist_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = Py_False;

  (void)self;
  if ((n == 8) && (PyDict_Check(args[5]) != 0) && (PyTuple_Check(args[4]) != 0) && (PyTuple_GET_SIZE(args[4]) == 12))
  {
    out = twist_stepped(args);
  }
  return out;
}

/* ---- quick_touch_step: touch.step + wbh_touch_step in C ----------------------------- */

/* The ask, the twist and the heading of `g`: false where one is not as it should be. */
static bool touch_asked(PyObject *g, double asked[3], double twist[3], double *tw_on, double *heading)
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
  return (ok != 0) && (PyErr_Occurred() == NULL);
}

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
    laid = touch_asked(g, asked, twist, tw_on, heading);
  }
  return laid;
}

/* The touch's `twist` kept in `g`: True, or NULL on an error. */
static PyObject *touch_kept(PyObject *g, const double twist[3])
{
  PyObject *got = quick_tuple3_f64(twist[0], twist[1], twist[2]);
  PyObject *out = NULL;

  if (got != NULL)
  {
    out = (PyDict_SetItem(g, quick_lk[LK_TWIST], got) >= 0) ? Py_True : NULL;
    Py_DECREF(got);
  }
  return out;
}

/* The touch's C on `args` as given: True stepped, False where one of them is not as it should be, NULL on an
   error. */
static PyObject *touch_stepped(PyObject *const *args)
{
  PyObject *out = Py_False;
  const quick_touch_fn_t fn = quick_fn_touch(args[0]);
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
    fn(at, tp, asked, twist, tw_on, heading, dt, vel);
    out = touch_kept(g, twist);
  }
  else
  {
    PyErr_Clear();
  }
  return out;
}

PyObject *quick_touch_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = Py_False;

  (void)self;
  if ((n == 5) && (PyDict_Check(args[3]) != 0))
  {
    out = touch_stepped(args);
  }
  return out;
}

/* ---- quick_waits_backs: waits.backs + wbh_wait_backs in C --------------------------- */

/* The five pairs of `all` into the tuple `res`: NULL, the tuple let go, on an error. */
static void pairs_told(const double all[12], PyObject **res)
{
  for (int i = 0; (i < 5) && (*res != NULL); i++)
  {
    PyObject *pair = quick_tuple2_f64(all[2 * i], all[(2 * i) + 1]);
    if (pair != NULL)
    {
      PyTuple_SET_ITEM(*res, i, pair);
    }
    else
    {
      Py_CLEAR(*res);
    }
  }
}

/* The backs' five (start, end) pairs as a tuple, None where all five are none: NULL on an error, its exception set. */
static PyObject *backs_told(const double all[12])
{
  const bool any = (all[0] != 0.0) || (all[2] != 0.0) || (all[4] != 0.0) || (all[6] != 0.0) || (all[8] != 0.0);
  PyObject  *res = any ? PyTuple_New(5) : Py_None;

  if (any && (res != NULL))
  {
    pairs_told(all, &res);
  }
  return res;
}

/* The backs' held and prop times laid in `g`, then their pairs (`backs_told`): NULL on an error, its exception set. */
static PyObject *backs_laid(PyObject *g, const double all[12])
{
  PyObject *hs = PyFloat_FromDouble(all[10]);
  PyObject *pu = (hs != NULL) ? PyFloat_FromDouble(all[11]) : NULL;
  bool      told = pu != NULL;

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

/* The backs' C and what it is called on, of quick_waits_backs's arguments. */
typedef struct
{
  quick_backs_fn_t fn;
  void            *k;
  void            *wp;
  void            *a[5];
  void            *empty_t;
  Py_ssize_t       max_rows;
  PyObject        *g;
  double           dt;
} backs_t;

/* Whether a table of `nrows` by `ncols` is one the C takes: its columns those of `wp`, its rows `max_rows` at the most,
 * none only where `empty_t` stands in for them. */
static bool backs_fit(const backs_t *b, npy_intp nrows, npy_intp ncols)
{
  const int want_cols = *quick_buf_cint(b->wp);

  return (nrows >= 0) && (nrows <= b->max_rows) && (nrows <= INT_MAX) && (want_cols > 0) && (ncols == want_cols)
         && ((nrows != 0) || (b->empty_t != NULL));
}

/* The C run on the table `tab` of `nrows` rows, its times read of the state, and laid back (`backs_laid`): `miss` where
 * a time is not as it should be, NULL on an error. */
static PyObject *backs_run(const backs_t *b, void *tab, npy_intp nrows, PyObject *miss)
{
  int          ok = 1;
  double       all[12] = {0};
  const double t = dict_f64(b->g, quick_lk[LK_T], 0.0, &ok);
  PyObject    *res;

  all[10] = dict_f64(b->g, quick_lk[LK_HELD_S], 0.0, &ok);
  all[11] = dict_f64(b->g, quick_lk[LK_PROP_UNTIL], -1.0, &ok);
  if ((ok != 0) && (PyErr_Occurred() == NULL))
  {
    b->fn(b->k, b->wp, (nrows > 0) ? tab : b->empty_t, (int)nrows, b->a[0], b->a[1], b->a[2], b->a[3], b->a[4], t, b->dt,
          all);
    res = backs_laid(b->g, all);
  }
  else
  {
    PyErr_Clear();
    res = Py_NewRef(miss);
  }
  return res;
}

/* The backs' C run on the table of `args[10]`: `args[12]` where an argument, the table or a time is not as it should be,
 * NULL on an error. */
static PyObject *backs_stepped(PyObject *const *args)
{
  backs_t b;

  b.fn = quick_fn_backs(args[0]);
  b.k = PyLong_AsVoidPtr(args[1]);
  b.wp = PyLong_AsVoidPtr(args[2]);
  for (int i = 0; i < 5; i++)
  {
    b.a[i] = PyLong_AsVoidPtr(args[3 + i]);
  }
  b.empty_t = PyLong_AsVoidPtr(args[8]);
  b.max_rows = PyLong_AsSsize_t(args[9]);
  b.g = args[10];
  b.dt = PyFloat_AsDouble(args[11]);

  const bool     given = (PyErr_Occurred() == NULL) && (b.fn != NULL) && (b.k != NULL) && (b.wp != NULL)
                         && backs_given(b.a[0], b.a[1], b.a[2], b.a[3], b.a[4]);
  PyObject      *tab_o = given ? PyDict_GetItemWithError(b.g, quick_lk[LK_TAB]) : NULL;
  double        *tab = given ? quick_wf64(tab_o, 0) : NULL;
  const bool     tabled = (tab != NULL) && (PyErr_Occurred() == NULL) && (PyArray_NDIM(quick_as_arr(tab_o)) == 2);
  const npy_intp nrows = tabled ? PyArray_DIM(quick_as_arr(tab_o), 0) : 0;
  const npy_intp ncols = tabled ? PyArray_DIM(quick_as_arr(tab_o), 1) : 0;
  PyObject      *res;

  if (tabled && backs_fit(&b, nrows, ncols))
  {
    res = backs_run(&b, tab, nrows, args[12]);
  }
  else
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

/* The surety `nc`, its vector and its probe laid in `g`, `nc` handed back: NULL on an error, its exception set. */
static PyObject *surety_told(PyObject *g, PyObject *nc, const double vec[5])
{
  PyObject *np_ = (nc != NULL) ? PyFloat_FromDouble(vec[4]) : NULL;
  PyObject *nv = (np_ != NULL) ? PyTuple_New(4) : NULL;
  PyObject *out = NULL;
  bool      told = nv != NULL;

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

/* The surety's C on `args` as given: its answer, or NULL with an error. */
static PyObject *surety_run(PyObject *const *args)
{
  PyObject *out = NULL;
  const quick_surety_fn_t fn = quick_fn_surety(args[0]);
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
  return out;
}

PyObject *quick_surety(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if ((n == 6) && (PyDict_Check(args[3]) != 0))
  {
    out = surety_run(args);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "surety(fn_ptr, k_ptr, sp_ptr, g, dt, ct)");
  }
  return out;
}
