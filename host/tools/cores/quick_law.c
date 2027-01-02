/** quick_law.c - hot Python glue for modal.given and shared law array/tuple helpers in CPython C-API.
 * No floating-point semantics changed; bit-for-bit identical to the Python reference paths. */
#define NO_IMPORT_ARRAY
#include "quick_law.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

PyObject        *quick_lk[LK_COUNT];
static PyObject *INT0;
static PyObject *INT1;

int quick_law_ready(void)
{
  static const char *const lnames[LK_COUNT] = {
    "stance", "let_go", "com_acc", "turns", "posture", "kdot", "knee_rate", "settle", "edge",
    "strides", "borne", "rests", "reclined", "swing", "fold",
    "d", "h", "which", "spill", "held",
    "surety", "left", "surety_vec", "surety_probe",
    "qacc", "tau", "over", "corner",
    "floor0", "heading", "target_heading", "has_heading", "twist", "twist_actual",
    "_twist_active", "_twist_stop_until", "t", "_w_back", "_backing_yaw", "_twist_clear",
    "est", "vel", "grip_prior", "governed", "asked", "tab", "_held_s", "_prop_until",
    "loads", "seat_on", "seat_near", "sat", "emancipated", "unanchored", "let_cap", "freed",
    "held_ref", "emancipation", "iota", "eta", "parts", "xi", "om", "support",
    "com", "vcom", "q", "high", "q_open", "q_lo", "q_hi", "open", "let_hold", "hang", "hang_rate",
    "hips", "feet", "sole", "prop", "slide", "fz_cap", "hand_cap", "slid_cap",
    "propped", "fists", "played", "_row", "free", "a", "y", "fr", "bend"
  };
  int rc = 0;

  for (int i = 0; (rc == 0) && (i < LK_COUNT); i++)
  {
    if (quick_lk[i] == NULL)
    {
      quick_lk[i] = PyUnicode_InternFromString(lnames[i]);
      rc = (quick_lk[i] == NULL) ? -1 : rc;
    }
  }
  if ((rc == 0) && (INT0 == NULL))
  {
    INT0 = PyLong_FromLong(0L);
    rc = (INT0 == NULL) ? -1 : rc;
  }
  if ((rc == 0) && (INT1 == NULL))
  {
    INT1 = PyLong_FromLong(1L);
    rc = (INT1 == NULL) ? -1 : rc;
  }
  return rc;
}

const double *quick_cf64(PyObject *o, Py_ssize_t min_size)
{
  return quick_cf64_at(o, min_size);
}

double *quick_wf64(PyObject *o, Py_ssize_t min_size)
{
  return quick_wf64_at(o, min_size);
}

PyObject *quick_f64_copy(const double *src, npy_intp n)
{
  PyObject *out = PyArray_SimpleNew(1, &n, NPY_DOUBLE);

  if ((out != NULL) && (n > 0))
  {
    (void)memcpy(PyArray_DATA(quick_as_arr(out)), src, (size_t)n * sizeof(double));
  }
  return out;
}

PyObject *quick_f64_copy2(const double *src, npy_intp r, npy_intp c)
{
  npy_intp       dims[2] = {r, c};
  PyObject      *out = PyArray_SimpleNew(2, dims, NPY_DOUBLE);
  const npy_intp n = r * c;

  if ((out != NULL) && (n > 0))
  {
    (void)memcpy(PyArray_DATA(quick_as_arr(out)), src, (size_t)n * sizeof(double));
  }
  return out;
}

static PyObject *view_row_f64(PyObject *base, const double *ptr, npy_intp cols)
{
  PyObject *v;

  Py_INCREF(quick_f64);
  v = PyArray_ISWRITEABLE(quick_as_arr(base)) ? quick_new_f64_view(quick_f64, 1, &cols, ptr)
                                              : quick_new_f64_view_ro(quick_f64, 1, &cols, ptr);
  if ((v != NULL) && (PyArray_SetBaseObject(quick_as_arr(v), Py_NewRef(base)) < 0))
  {
    Py_CLEAR(v);
  }
  return v;
}

/* Each object below is made only where the one before it was: nothing asked of the C-API with an error pending. */
PyObject *quick_tuple2_f64(double a, double b)
{
  PyObject *t = PyTuple_New(2);
  PyObject *fa = (t != NULL) ? PyFloat_FromDouble(a) : NULL;
  PyObject *fb = (fa != NULL) ? PyFloat_FromDouble(b) : NULL;

  if (fb != NULL)
  {
    PyTuple_SET_ITEM(t, 0, fa);
    PyTuple_SET_ITEM(t, 1, fb);
  }
  else
  {
    Py_XDECREF(fa);
    Py_CLEAR(t);
  }
  return t;
}

PyObject *quick_tuple3_f64(double a, double b, double c)
{
  PyObject *t = PyTuple_New(3);
  PyObject *fa = (t != NULL) ? PyFloat_FromDouble(a) : NULL;
  PyObject *fb = (fa != NULL) ? PyFloat_FromDouble(b) : NULL;
  PyObject *fc = (fb != NULL) ? PyFloat_FromDouble(c) : NULL;

  if (fc != NULL)
  {
    PyTuple_SET_ITEM(t, 0, fa);
    PyTuple_SET_ITEM(t, 1, fb);
    PyTuple_SET_ITEM(t, 2, fc);
  }
  else
  {
    Py_XDECREF(fa);
    Py_XDECREF(fb);
    Py_CLEAR(t);
  }
  return t;
}

static PyObject *tuple2_bool(bool a, bool b)
{
  PyObject *t = PyTuple_New(2);

  if (t != NULL)
  {
    PyTuple_SET_ITEM(t, 0, Py_NewRef(a ? Py_True : Py_False));
    PyTuple_SET_ITEM(t, 1, Py_NewRef(b ? Py_True : Py_False));
  }
  return t;
}

/* ---- quick_given: CPython C-API twin of modal.given --------------------------------- */

enum
{
  G_ST0, G_LG0, G_COM, G_TURNED, G_KDOT, G_BEND_RATE, G_SETTLE, G_ED0, G_STRIDES, G_BORNE,
  G_RS0, G_FL0, G_SW0, G_FD0, G_FR0, G_VSOLE, G_SOLE_ACC, G_ROT, G_N_OFF
};

/* The ask's length, the last of its places (modal.ASK): an activity is as long at the least. */
#define MODAL_ASK 93

typedef struct quick_given_s
{
  Py_ssize_t off[G_N_OFF];
  Py_ssize_t min_a;
  double     reclined_rad;
  PyObject  *miss;
} given_t;

typedef struct
{
  const double *a;
  const double *y;
  const double *sw;
  const double *pose;
  const double *turns;
  const double *tips;
  const double *bend;
  const double *fr;
  Py_ssize_t    k0;
  Py_ssize_t    k1;
} given_in_t;

static void drop_given(PyObject *cap)
{
  given_t *c = quick_capsule_given(cap);

  if (c != NULL)
  {
    Py_XDECREF(c->miss);
    PyMem_Free(c);
  }
}

/* Populate `c->off`, `c->min_a`, and `c->reclined_rad` from `args`: false on error (exception set). */
static bool given_ctx_laid(given_t *c, PyObject *const *args)
{
  static const Py_ssize_t g_width[G_N_OFF] = {
    2, 2, 3, 1, 3, 1, 12, 2, 1, 1, 2, 2, 2, 2, 2, 0, 6, 0
  };
  bool ok = true;

  c->min_a = MODAL_ASK;
  for (int i = 0; ok && (i < G_N_OFF); i++)
  {
    c->off[i] = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[0], i));
    ok = PyErr_Occurred() == NULL;
    if (ok && (c->off[i] < 0))
    {
      PyErr_SetString(PyExc_ValueError, "given_ctx: negative offset");
      ok = false;
    }
    else if (ok && (g_width[i] > 0) && ((c->off[i] + g_width[i]) > c->min_a))
    {
      c->min_a = c->off[i] + g_width[i];
    }
    else
    {
      /* valid non-widening offset */
    }
  }
  if (ok)
  {
    c->reclined_rad = PyFloat_AsDouble(args[1]);
    ok = PyErr_Occurred() == NULL;
  }
  return ok;
}

/* The context `c` in a capsule that lets it go: NULL, `c` freed, with an error. */
static PyObject *given_capsuled(given_t *c, PyObject *const *args)
{
  c->miss = Py_NewRef(args[2]);
  PyObject *cap = PyCapsule_New(c, "quick.given", drop_given);

  if (cap == NULL)
  {
    Py_DECREF(c->miss);
    PyMem_Free(c);
  }
  return cap;
}

/* A context of the arguments in its capsule: NULL with an error. */
static PyObject *given_ctx_made(PyObject *const *args)
{
  PyObject *cap = NULL;
  given_t *c = quick_calloc_given(sizeof(*c));

  if (c == NULL)
  {
    cap = PyErr_NoMemory();
  }
  else if (given_ctx_laid(c, args))
  {
    cap = given_capsuled(c, args);
  }
  else
  {
    PyMem_Free(c);
  }
  return cap;
}

PyObject *quick_given_ctx(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *cap = NULL;

  (void)self;
  if ((n == 3) && PyTuple_Check(args[0]) && (PyTuple_GET_SIZE(args[0]) == G_N_OFF))
  {
    cap = given_ctx_made(args);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "given_ctx(offsets_18, reclined_rad, miss)");
  }
  return cap;
}

/* Whether the pitch `p`, let go here, leans back past the seat's, by what is borne: 0, 1 where it is not as
   traced. */
static int reclined_told(PyObject *p, double *out, double borne, const given_t *c)
{
  int rc = 0;
  const double *pd = quick_cf64_at(p, 2);

  if (pd == NULL)
  {
    rc = 1;
  }
  else
  {
    *out = borne * ((pd[1] < -c->reclined_rad) ? 1.0 : 0.0);
  }
  Py_DECREF(p);
  return rc;
}

/* The pitch of the pose `rot`, let go here, asked of `pitched_fn`: 0 told, 1 not as traced, -1 an error set. */
static int reclined_asked(PyObject *pitched_fn, PyObject *y_obj, PyObject *rot, double *out, double borne,
                          const given_t *c)
{
  int rc = 0;
  PyObject *p = PyObject_CallFunctionObjArgs(pitched_fn, y_obj, rot, NULL);

  Py_DECREF(rot);
  if (p == NULL)
  {
    rc = -1;
  }
  else
  {
    rc = reclined_told(p, out, borne, c);
  }
  return rc;
}

/* How far what is borne leans on the seat's back, by the pose in `fr`: 0 told, 1 not as traced, -1 an error set. */
static int reclined_borne(const double *fr, const given_t *c, PyObject *fr_obj, PyObject *pitched_fn, PyObject *y_obj,
                          double *out, double borne)
{
  int       rc = 0;
  npy_intp  rdims[2] = {3, 3};
  PyObject *rot;

  Py_INCREF(quick_f64);
  rot = quick_new_f64_view(quick_f64, 2, rdims, &fr[c->off[G_ROT]]);
  if (rot == NULL)
  {
    rc = -1;
  }
  else if (PyArray_SetBaseObject(quick_as_arr(rot), Py_NewRef(fr_obj)) < 0)
  {
    Py_DECREF(rot);
    rc = -1;
  }
  else
  {
    rc = reclined_asked(pitched_fn, y_obj, rot, out, borne, c);
  }
  return rc;
}

static int given_reclined(const given_t *c, double borne, PyObject *y_obj, PyObject *fr_obj, const double *fr,
                          PyObject *pitched_fn, double *out)
{
  int rc = 0;

  *out = 0.0;
  if (borne != 0.0)
  {
    rc = reclined_borne(fr, c, fr_obj, pitched_fn, y_obj, out, borne);
  }
  return rc;
}

/* One swing leg tuple added into `swing[keys[i]]`: 0, -1 on error. */
static int given_swing_one(const given_t *c, const given_in_t *in, PyObject *tips_obj, PyObject *key, PyObject *swing,
                           int i)
{
  PyObject *sw_t = PyTuple_New(4);
  PyObject *s0 = (sw_t != NULL) ? quick_f64_copy(&in->sw[3 * i], 3) : NULL;
  PyObject *s1 = (s0 != NULL) ? quick_f64_copy(&in->y[c->off[G_VSOLE] + (3 * i)], 3) : NULL;
  PyObject *s2 = (s1 != NULL) ? quick_f64_copy(&in->a[c->off[G_SOLE_ACC] + (3 * i)], 3) : NULL;
  PyObject *s3 = (s2 != NULL) ? view_row_f64(tips_obj, &in->tips[4 * i], 4) : NULL;
  int       rc = -1;

  if ((sw_t != NULL) && (s0 != NULL) && (s1 != NULL) && (s2 != NULL) && (s3 != NULL))
  {
    PyTuple_SET_ITEM(sw_t, 0, s0);
    PyTuple_SET_ITEM(sw_t, 1, s1);
    PyTuple_SET_ITEM(sw_t, 2, s2);
    PyTuple_SET_ITEM(sw_t, 3, s3);
    rc = (PyDict_SetItem(swing, key, sw_t) < 0) ? -1 : 0;
    Py_DECREF(sw_t);
  }
  else
  {
    Py_XDECREF(sw_t);
    Py_XDECREF(s0);
    Py_XDECREF(s1);
    Py_XDECREF(s2);
    Py_XDECREF(s3);
  }
  return rc;
}

/* One fold 3-tuple laid into `fold[key]`: 0, -1 on error. */
static int given_fold_put(PyObject *fold, PyObject *key, double a, double b, double c_val)
{
  PyObject *ft = quick_tuple3_f64(a, b, c_val);
  const int rc = (ft == NULL) ? -1 : ((PyDict_SetItem(fold, key, ft) < 0) ? -1 : 0);

  Py_XDECREF(ft);
  return rc;
}

/* Each swung leg (`fs`) laid into `swing`, and the knee of one that folds, swung or standing (`sts`), into `fold`: 0,
 * -1 on error. */
static int given_limbs(const given_t *c, const given_in_t *in, PyObject *tips_obj, const bool fs[2],
                       const double sts[2], PyObject *swing, PyObject *fold)
{
  PyObject        *keys[2] = {INT0, INT1};
  const Py_ssize_t ks[2] = {in->k0, in->k1};
  int              rc = 0;

  for (int i = 0; (rc == 0) && (i < 2); i++)
  {
    if (fs[i])
    {
      rc = given_swing_one(c, in, tips_obj, keys[i], swing, i);
    }
    if ((rc == 0) && fs[i] && (in->a[c->off[G_FL0] + i] > 0.5))
    {
      rc = given_fold_put(fold, keys[i], in->pose[ks[i]] + in->a[c->off[G_FD0] + i], in->a[c->off[G_FR0] + i], 0.0);
    }
  }
  for (int i = 0; (rc == 0) && (i < 2); i++)
  {
    if ((sts[i] > 0.5) && (in->a[c->off[G_SW0] + i] > 0.5))
    {
      rc = given_fold_put(fold, keys[i], in->pose[ks[i]], 0.0, 0.0);
    }
  }
  return rc;
}

/* d[quick_lk[k]] = v, `v` taken: -1 where it was not made (its error pending) or not laid. */
static int given_put(PyObject *d, int k, PyObject *v)
{
  const int rc = (v == NULL) ? -1 : PyDict_SetItem(d, quick_lk[k], v);

  Py_XDECREF(v);
  return rc;
}

static PyObject *given_turns(PyObject *turns_obj, const double *turns, bool turned)
{
  PyObject  *t = PyTuple_New(turned ? 2 : 0);
  const bool rows = turned && (t != NULL);
  PyObject  *t0 = rows ? view_row_f64(turns_obj, turns, 4) : NULL;
  PyObject  *t1 = (t0 != NULL) ? view_row_f64(turns_obj, &turns[4], 4) : NULL;

  if (t1 != NULL)
  {
    PyTuple_SET_ITEM(t, 0, t0);
    PyTuple_SET_ITEM(t, 1, t1);
  }
  else if (rows)
  {
    Py_XDECREF(t0);
    Py_CLEAR(t);
  }
  else
  {
    /* none turned, or no tuple of it */
  }
  return t;
}

/* Check and read all array inputs for `quick_given` into `in`: false on miss (error cleared). */
static bool given_inputs(const given_t *c, PyObject *const *args, given_in_t *in, bool check_k)
{
  in->a = quick_cf64_at(args[1], c->min_a);
  in->y = quick_cf64_at(args[2], c->off[G_VSOLE] + 6);
  in->sw = quick_cf64_at(args[3], 6);
  in->pose = quick_cf64_at(args[4], 1);
  in->turns = quick_cf64_at(args[5], 8);
  in->tips = quick_cf64_at(args[6], 8);
  in->bend = quick_cf64_at(args[9], 1);
  in->fr = quick_cf64_at(args[10], c->off[G_ROT] + 9);
  if (check_k)
  {
    in->k0 = PyLong_AsSsize_t(args[7]);
    in->k1 = (in->k0 < 0) ? -1 : PyLong_AsSsize_t(args[8]);
  }
  const bool ptrs = (in->k1 >= 0) && (in->a != NULL) && (in->y != NULL) && (in->sw != NULL) && (in->pose != NULL)
                    && (in->turns != NULL) && (in->tips != NULL) && (in->bend != NULL) && (in->fr != NULL);
  bool       ok = ptrs;

  if (ok)
  {
    const npy_intp nd = PyArray_SIZE(quick_as_arr(args[4]));
    const npy_intp nb = PyArray_SIZE(quick_as_arr(args[9]));

    ok = (in->k0 < nd) && (in->k1 < nd) && (in->k0 < nb) && (in->k1 < nb) && isfinite(in->a[c->off[G_TURNED]]);
  }
  if (!ok)
  {
    PyErr_Clear();
  }
  return ok;
}

/* The ask's last keys in reference order - settle, edge, strides, borne, rests, reclined, swing, fold - put where
 * `bad` so far is none: 0, or -1 on an error. */
static int given_tail(int bad_in, PyObject *ask, const given_t *c, const double *a, double reclined, PyObject *swing,
                      PyObject *fold)
{
  int bad = bad_in;

  bad = (bad < 0) ? bad : given_put(ask, LK_SETTLE, quick_f64_copy2(&a[c->off[G_SETTLE]], 2, 6));
  bad = (bad < 0) ? bad : given_put(ask, LK_EDGE, quick_tuple2_f64(a[c->off[G_ED0]], a[c->off[G_ED0] + 1]));
  bad = (bad < 0) ? bad : given_put(ask, LK_STRIDES, PyFloat_FromDouble(a[c->off[G_STRIDES]]));
  bad = (bad < 0) ? bad : given_put(ask, LK_BORNE, PyFloat_FromDouble(a[c->off[G_BORNE]]));
  bad = (bad < 0) ? bad : given_put(ask, LK_RESTS, quick_tuple2_f64(a[c->off[G_RS0]], a[c->off[G_RS0] + 1]));
  bad = (bad < 0) ? bad : given_put(ask, LK_RECLINED, PyFloat_FromDouble(reclined));
  bad = (bad < 0) ? bad : PyDict_SetItem(ask, quick_lk[LK_SWING], swing);
  bad = (bad < 0) ? bad : PyDict_SetItem(ask, quick_lk[LK_FOLD], fold);
  return bad;
}

/* Populate the `ask` dict in reference key order: new reference, or NULL on error. */
static PyObject *given_dict(const given_t *c, const given_in_t *in, PyObject *const *args, double reclined)
{
  const double     st0 = in->a[c->off[G_ST0]];
  const double     st1 = in->a[c->off[G_ST0] + 1];
  const double     lg0 = in->a[c->off[G_LG0]];
  const double     lg1 = in->a[c->off[G_LG0] + 1];
  /* the rate the knees' bend is damped toward: its told rate, its told acceleration fed through the damper */
  const double     bend_rate = in->a[c->off[G_BEND_RATE]];
  const bool       fs[2] = {(st0 < 0.5) && (lg0 < 0.5), (st1 < 0.5) && (lg1 < 0.5)};
  const double     sts[2] = {st0, st1};
  PyObject        *ask = PyDict_New();
  PyObject        *swing = (ask != NULL) ? PyDict_New() : NULL;
  PyObject        *fold = (swing != NULL) ? PyDict_New() : NULL;
  PyObject        *t_turns = (fold != NULL) ? given_turns(args[5], in->turns, trunc(in->a[c->off[G_TURNED]]) > 0.0)
                                            : NULL;
  int              bad = (t_turns != NULL) ? given_limbs(c, in, args[6], fs, sts, swing, fold) : -1;

  if (bad == 0)
  {
    const double *a = in->a;

    bad = given_put(ask, LK_STANCE, tuple2_bool(st0 > 0.5, st1 > 0.5));
    bad = (bad < 0) ? bad : given_put(ask, LK_LET_GO, tuple2_bool(lg0 > 0.5, lg1 > 0.5));
    bad = (bad < 0) ? bad : given_put(ask, LK_COM_ACC, quick_f64_copy(&a[c->off[G_COM]], 3));
    bad = (bad < 0) ? bad : PyDict_SetItem(ask, quick_lk[LK_TURNS], t_turns);
    bad = (bad < 0) ? bad : PyDict_SetItem(ask, quick_lk[LK_POSTURE], args[4]);
    bad = (bad < 0) ? bad : given_put(ask, LK_KDOT, quick_f64_copy(&a[c->off[G_KDOT]], 3));
    bad = (bad < 0) ? bad
                    : given_put(ask, LK_KNEE_RATE,
                                quick_tuple2_f64(in->bend[in->k0] * bend_rate, in->bend[in->k1] * bend_rate));
    bad = given_tail(bad, ask, c, a, reclined, swing, fold);
  }
  Py_XDECREF(t_turns);
  Py_XDECREF(swing);
  Py_XDECREF(fold);
  if (bad < 0)
  {
    Py_CLEAR(ask);
  }
  return ask;
}

/* The law's dict of the inputs `in`: the context's miss where one is not as traced, NULL on an error. */
static PyObject *given_told(const given_t *c, PyObject *const *args, given_in_t *in)
{
  PyObject *out = NULL;
  const double borne = in->a[c->off[G_BORNE]];
  double       reclined = 0.0;
  const int    rrc = given_reclined(c, borne, args[2], args[10], in->fr, args[11], &reclined);

  if (rrc != 0)
  {
    out = (rrc < 0) ? NULL : Py_NewRef(c->miss);
  }
  else if ((borne != 0.0) && !given_inputs(c, args, in, false))
  {
    out = Py_NewRef(c->miss);
  }
  else
  {
    out = given_dict(c, in, args, reclined);
  }
  return out;
}

/* The law's dict by the context `c`: its miss where an input is not as traced, NULL on an error. */
static PyObject *given_on(const given_t *c, PyObject *const *args)
{
  PyObject *out = NULL;
  given_in_t in;

  if (!given_inputs(c, args, &in, true))
  {
    out = Py_NewRef(c->miss);
  }
  else
  {
    out = given_told(c, args, &in);
  }
  return out;
}

PyObject *quick_given(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if (n == 12)
  {
    const given_t *c = quick_capsule_given(args[0]);

    out = (c != NULL) ? given_on(c, args) : NULL;
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "given(ctx, a, y, sw_at, pose, turns, tips, k0, k1, bend, fr, pitched)");
  }
  return out;
}
