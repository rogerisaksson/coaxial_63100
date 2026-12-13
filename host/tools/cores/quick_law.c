/** quick_law.c - hot Python glue for modal.given, schema.shielded, and emancipation.held in CPython C-API.
 * No floating-point semantics changed; bit-for-bit identical to the Python reference paths. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <math.h>
#include <string.h>

static const char *const LNAMES[LK_COUNT] = {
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

PyObject        *quick_lk[LK_COUNT];
static PyObject *INT0, *INT1;

int quick_law_ready(void)
{
  for (int i = 0; i < LK_COUNT; i++)
  {
    if (quick_lk[i] == NULL && (quick_lk[i] = PyUnicode_InternFromString(LNAMES[i])) == NULL)
      return -1;
  }
  if (INT0 == NULL && (INT0 = PyLong_FromLong(0)) == NULL)
    return -1;
  if (INT1 == NULL && (INT1 = PyLong_FromLong(1)) == NULL)
    return -1;
  return 0;
}

/* An array's doubles read in place: in C's order and aligned, one test of its flags. */
#define QUICK_LAID (NPY_ARRAY_C_CONTIGUOUS | NPY_ARRAY_ALIGNED)

const double *quick_cf64(PyObject *o, Py_ssize_t min_size)
{
  if (o == NULL || quick_ndarray == NULL || Py_TYPE(o) != quick_ndarray)
    return NULL;
  const PyArrayObject_fields *f = (const PyArrayObject_fields *)o;
  if ((f->flags & QUICK_LAID) != QUICK_LAID || f->descr->type_num != NPY_DOUBLE
      || !PyArray_ISNBO(f->descr->byteorder))
    return NULL;
  npy_intp sz = 1;
  for (int d = 0; d < f->nd; d++)
    sz *= f->dimensions[d];
  return (sz >= min_size) ? (const double *)f->data : NULL;
}

double *quick_wf64(PyObject *o, Py_ssize_t min_size)
{
  if (o == NULL || quick_ndarray == NULL || Py_TYPE(o) != quick_ndarray)
    return NULL;
  const PyArrayObject_fields *f = (const PyArrayObject_fields *)o;
  if ((f->flags & (QUICK_LAID | NPY_ARRAY_WRITEABLE)) != (QUICK_LAID | NPY_ARRAY_WRITEABLE)
      || f->descr->type_num != NPY_DOUBLE || !PyArray_ISNBO(f->descr->byteorder))
    return NULL;
  npy_intp sz = 1;
  for (int d = 0; d < f->nd; d++)
    sz *= f->dimensions[d];
  return (sz >= min_size) ? (double *)f->data : NULL;
}

static PyObject *copy_f64_1d(const double *src, npy_intp n)
{
  PyObject *out = PyArray_SimpleNew(1, &n, NPY_DOUBLE);
  if (out != NULL && n > 0)
    memcpy(PyArray_DATA((PyArrayObject *)out), src, (size_t)n * sizeof(double));
  return out;
}

static PyObject *copy_f64_2d(const double *src, npy_intp r, npy_intp c)
{
  npy_intp dims[2] = {r, c};
  PyObject *out = PyArray_SimpleNew(2, dims, NPY_DOUBLE);
  if (out != NULL && r * c > 0)
    memcpy(PyArray_DATA((PyArrayObject *)out), src, (size_t)(r * c) * sizeof(double));
  return out;
}

static PyObject *view_row_f64(PyObject *base, const double *ptr, npy_intp cols)
{
  Py_INCREF(quick_f64);
  PyObject *v = PyArray_NewFromDescr(&PyArray_Type, quick_f64, 1, &cols, NULL, (void *)ptr,
                                     NPY_ARRAY_CARRAY, NULL);
  if (v == NULL)
    return NULL;
  if (PyArray_SetBaseObject((PyArrayObject *)v, Py_NewRef(base)) < 0)
  {
    Py_DECREF(v);
    return NULL;
  }
  return v;
}

/* Each object below is made only where the one before it was: nothing asked of the C-API with an error pending. */
PyObject *quick_tuple2_f64(double a, double b)
{
  PyObject *t = PyTuple_New(2);
  if (t == NULL)
    return NULL;
  PyObject *fa = PyFloat_FromDouble(a), *fb = (fa != NULL) ? PyFloat_FromDouble(b) : NULL;
  if (fa == NULL || fb == NULL)
  {
    Py_XDECREF(fa);
    Py_XDECREF(fb);
    Py_DECREF(t);
    return NULL;
  }
  PyTuple_SET_ITEM(t, 0, fa);
  PyTuple_SET_ITEM(t, 1, fb);
  return t;
}

PyObject *quick_tuple3_f64(double a, double b, double c)
{
  PyObject *t = PyTuple_New(3);
  if (t == NULL)
    return NULL;
  PyObject *fa = PyFloat_FromDouble(a), *fb = (fa != NULL) ? PyFloat_FromDouble(b) : NULL;
  PyObject *fc = (fb != NULL) ? PyFloat_FromDouble(c) : NULL;
  if (fa == NULL || fb == NULL || fc == NULL)
  {
    Py_XDECREF(fa);
    Py_XDECREF(fb);
    Py_XDECREF(fc);
    Py_DECREF(t);
    return NULL;
  }
  PyTuple_SET_ITEM(t, 0, fa);
  PyTuple_SET_ITEM(t, 1, fb);
  PyTuple_SET_ITEM(t, 2, fc);
  return t;
}

static PyObject *tuple2_bool(int a, int b)
{
  PyObject *t = PyTuple_New(2);
  if (t == NULL)
    return NULL;
  PyTuple_SET_ITEM(t, 0, Py_NewRef(a ? Py_True : Py_False));
  PyTuple_SET_ITEM(t, 1, Py_NewRef(b ? Py_True : Py_False));
  return t;
}

/* ---- quick_given: CPython C-API twin of modal.given --------------------------------- */

enum
{
  G_ST0, G_LG0, G_COM, G_TURNED, G_KDOT, G_BEND_RATE, G_SETTLE, G_ED0, G_STRIDES, G_BORNE,
  G_RS0, G_FL0, G_SW0, G_FD0, G_FR0, G_VSOLE, G_SOLE_ACC, G_ROT, G_N_OFF
};

typedef struct
{
  Py_ssize_t off[G_N_OFF];
  Py_ssize_t min_a;
  double     reclined_rad;
  PyObject  *miss;
} given_t;

static void drop_given(PyObject *cap)
{
  given_t *c = PyCapsule_GetPointer(cap, "quick.given");
  if (c == NULL)
    return;
  Py_XDECREF(c->miss);
  PyMem_Free(c);
}

PyObject *quick_given_ctx(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 3 || !PyTuple_Check(args[0]) || PyTuple_GET_SIZE(args[0]) != G_N_OFF)
  {
    PyErr_SetString(PyExc_TypeError, "given_ctx(offsets_18, reclined_rad, miss)");
    return NULL;
  }
  given_t *c = PyMem_Calloc(1, sizeof *c);
  if (c == NULL)
    return PyErr_NoMemory();
  static const Py_ssize_t g_width[G_N_OFF] = {
    2, 2, 3, 1, 3, 1, 12, 2, 1, 1, 2, 2, 2, 2, 2, 0, 6, 0
  };
  c->min_a = 93;
  for (int i = 0; i < G_N_OFF && !PyErr_Occurred(); i++)
  {
    c->off[i] = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[0], i));
    if (c->off[i] < 0 && !PyErr_Occurred())
      PyErr_SetString(PyExc_ValueError, "given_ctx: negative offset");
    else if (g_width[i] > 0 && c->off[i] + g_width[i] > c->min_a)
      c->min_a = c->off[i] + g_width[i];
  }
  if (!PyErr_Occurred())
    c->reclined_rad = PyFloat_AsDouble(args[1]);
  if (PyErr_Occurred())
  {
    PyMem_Free(c);
    return NULL;
  }
  c->miss = Py_NewRef(args[2]);
  PyObject *cap = PyCapsule_New(c, "quick.given", drop_given);
  if (cap == NULL)
  {
    Py_DECREF(c->miss);
    PyMem_Free(c);
  }
  return cap;
}

static int given_reclined(const given_t *c, double borne, PyObject *y_obj, PyObject *fr_obj,
                          const double *fr, PyObject *pitched_fn, double *out)
{
  *out = 0.0;
  if (borne == 0.0)
    return 0;
  npy_intp rdims[2] = {3, 3};
  Py_INCREF(quick_f64);
  PyObject *rot = PyArray_NewFromDescr(&PyArray_Type, quick_f64, 2, rdims, NULL,
                                       (void *)(fr + c->off[G_ROT]), NPY_ARRAY_CARRAY, NULL);
  if (rot == NULL)
    return -1;
  if (PyArray_SetBaseObject((PyArrayObject *)rot, Py_NewRef(fr_obj)) < 0)
  {
    Py_DECREF(rot);
    return -1;
  }
  PyObject *p = PyObject_CallFunctionObjArgs(pitched_fn, y_obj, rot, NULL);
  Py_DECREF(rot);
  if (p == NULL)
    return -1;
  const double *pd = quick_cf64(p, 2);
  if (pd == NULL)
  {
    Py_DECREF(p);
    return 1;
  }
  *out = borne * (double)(pd[1] < -c->reclined_rad);
  Py_DECREF(p);
  return 0;
}

static int given_limbs(const given_t *c, const double *a, const double *y, const double *sw,
                       const double *pose, PyObject *tips_obj, const double *tips,
                       const Py_ssize_t ks[2], const int fs[2], const double sts[2],
                       PyObject *swing, PyObject *fold)
{
  PyObject *keys[2] = {INT0, INT1};
  for (int i = 0; i < 2; i++)
  {
    if (fs[i])
    {
      PyObject *sw_t = PyTuple_New(4);
      PyObject *s0 = (sw_t != NULL) ? copy_f64_1d(sw + 3 * i, 3) : NULL;
      PyObject *s1 = (s0 != NULL) ? copy_f64_1d(y + c->off[G_VSOLE] + 3 * i, 3) : NULL;
      PyObject *s2 = (s1 != NULL) ? copy_f64_1d(a + c->off[G_SOLE_ACC] + 3 * i, 3) : NULL;
      PyObject *s3 = (s2 != NULL) ? view_row_f64(tips_obj, tips + 4 * i, 4) : NULL;
      if (sw_t == NULL || s0 == NULL || s1 == NULL || s2 == NULL || s3 == NULL)
      {
        Py_XDECREF(sw_t);
        Py_XDECREF(s0);
        Py_XDECREF(s1);
        Py_XDECREF(s2);
        Py_XDECREF(s3);
        return -1;
      }
      PyTuple_SET_ITEM(sw_t, 0, s0);
      PyTuple_SET_ITEM(sw_t, 1, s1);
      PyTuple_SET_ITEM(sw_t, 2, s2);
      PyTuple_SET_ITEM(sw_t, 3, s3);
      int rc = PyDict_SetItem(swing, keys[i], sw_t);
      Py_DECREF(sw_t);
      if (rc < 0)
        return -1;
    }
    if (fs[i] && a[c->off[G_FL0] + i] > 0.5)
    {
      PyObject *ft = Py_BuildValue("(ddd)", pose[ks[i]] + a[c->off[G_FD0] + i], a[c->off[G_FR0] + i], 0.0);
      if (ft == NULL || PyDict_SetItem(fold, keys[i], ft) < 0)
      {
        Py_XDECREF(ft);
        return -1;
      }
      Py_DECREF(ft);
    }
  }
  for (int i = 0; i < 2; i++)
  {
    if (sts[i] > 0.5 && a[c->off[G_SW0] + i] > 0.5)
    {
      PyObject *ft = Py_BuildValue("(ddd)", pose[ks[i]], 0.0, 0.0);
      if (ft == NULL || PyDict_SetItem(fold, keys[i], ft) < 0)
      {
        Py_XDECREF(ft);
        return -1;
      }
      Py_DECREF(ft);
    }
  }
  return 0;
}

/* d[quick_lk[k]] = v, `v` taken: -1 where it was not made (its error pending) or not laid. */
static int given_put(PyObject *d, int k, PyObject *v)
{
  const int rc = (v == NULL) ? -1 : PyDict_SetItem(d, quick_lk[k], v);
  Py_XDECREF(v);
  return rc;
}

static PyObject *given_turns(PyObject *turns_obj, const double *turns, int turned)
{
  if (!turned)
    return PyTuple_New(0);
  PyObject *t = PyTuple_New(2);
  if (t == NULL)
    return NULL;
  PyObject *t0 = view_row_f64(turns_obj, turns, 4);
  PyObject *t1 = (t0 != NULL) ? view_row_f64(turns_obj, turns + 4, 4) : NULL;
  if (t0 == NULL || t1 == NULL)
  {
    Py_XDECREF(t0);
    Py_XDECREF(t1);
    Py_DECREF(t);
    return NULL;
  }
  PyTuple_SET_ITEM(t, 0, t0);
  PyTuple_SET_ITEM(t, 1, t1);
  return t;
}

PyObject *quick_given(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 12)
  {
    PyErr_SetString(PyExc_TypeError, "given(ctx, a, y, sw_at, pose, turns, tips, k0, k1, bend, fr, pitched)");
    return NULL;
  }
  const given_t *c = PyCapsule_GetPointer(args[0], "quick.given");
  if (c == NULL)
    return NULL;
  const double *a = quick_cf64(args[1], c->min_a), *y = quick_cf64(args[2], c->off[G_VSOLE] + 6);
  const double *sw = quick_cf64(args[3], 6), *pose = quick_cf64(args[4], 1);
  const double *turns = quick_cf64(args[5], 8), *tips = quick_cf64(args[6], 8);
  const double *bend = quick_cf64(args[9], 1), *fr = quick_cf64(args[10], c->off[G_ROT] + 9);
  const Py_ssize_t k0 = PyLong_AsSsize_t(args[7]), k1 = (k0 < 0) ? -1 : PyLong_AsSsize_t(args[8]);
  if (k1 < 0 || a == NULL || y == NULL || sw == NULL || pose == NULL || turns == NULL
      || tips == NULL || bend == NULL || fr == NULL)
  {
    PyErr_Clear();
    return Py_NewRef(c->miss);
  }
  const npy_intp nd = PyArray_SIZE((PyArrayObject *)args[4]);
  if (k0 >= nd || k1 >= nd || k0 >= PyArray_SIZE((PyArrayObject *)args[9])
      || k1 >= PyArray_SIZE((PyArrayObject *)args[9]) || !isfinite(a[c->off[G_TURNED]]))
    return Py_NewRef(c->miss);

  const double st0 = a[c->off[G_ST0]], st1 = a[c->off[G_ST0] + 1];
  const double lg0 = a[c->off[G_LG0]], lg1 = a[c->off[G_LG0] + 1];
  const double borne = a[c->off[G_BORNE]], bend_rate = a[c->off[G_BEND_RATE]];
  const int    fs[2] = {(st0 < 0.5) && (lg0 < 0.5), (st1 < 0.5) && (lg1 < 0.5)};
  const double sts[2] = {st0, st1};
  const Py_ssize_t ks[2] = {k0, k1};
  double       reclined = 0.0;
  int          rrc = given_reclined(c, borne, args[2], args[10], fr, args[11], &reclined);
  if (rrc != 0)
    return (rrc < 0) ? NULL : Py_NewRef(c->miss);
  if (borne != 0.0)
  {
    a = quick_cf64(args[1], c->min_a);
    y = quick_cf64(args[2], c->off[G_VSOLE] + 6);
    sw = quick_cf64(args[3], 6);
    pose = quick_cf64(args[4], 1);
    turns = quick_cf64(args[5], 8);
    tips = quick_cf64(args[6], 8);
    bend = quick_cf64(args[9], 1);
    if (a == NULL || y == NULL || sw == NULL || pose == NULL || turns == NULL || tips == NULL || bend == NULL
        || k0 >= PyArray_SIZE((PyArrayObject *)args[4]) || k1 >= PyArray_SIZE((PyArrayObject *)args[4])
        || k0 >= PyArray_SIZE((PyArrayObject *)args[9]) || k1 >= PyArray_SIZE((PyArrayObject *)args[9]))
      return Py_NewRef(c->miss);
  }

  /* in the reference's order, each value made only once the one before it is laid: a step taken while none
   * failed (`bad` its last result, below 0 a failure) */
  PyObject *ask = PyDict_New();
  PyObject *swing = (ask != NULL) ? PyDict_New() : NULL;
  PyObject *fold = (swing != NULL) ? PyDict_New() : NULL;
  PyObject *t_turns = (fold != NULL) ? given_turns(args[5], turns, trunc(a[c->off[G_TURNED]]) > 0.0) : NULL;
  int       bad = (t_turns != NULL) ? given_limbs(c, a, y, sw, pose, args[6], tips, ks, fs, sts, swing, fold) : -1;

  bad = (bad < 0) ? bad : given_put(ask, LK_STANCE, tuple2_bool(st0 > 0.5, st1 > 0.5));
  bad = (bad < 0) ? bad : given_put(ask, LK_LET_GO, tuple2_bool(lg0 > 0.5, lg1 > 0.5));
  bad = (bad < 0) ? bad : given_put(ask, LK_COM_ACC, copy_f64_1d(a + c->off[G_COM], 3));
  bad = (bad < 0) ? bad : PyDict_SetItem(ask, quick_lk[LK_TURNS], t_turns);
  bad = (bad < 0) ? bad : PyDict_SetItem(ask, quick_lk[LK_POSTURE], args[4]);
  bad = (bad < 0) ? bad : given_put(ask, LK_KDOT, copy_f64_1d(a + c->off[G_KDOT], 3));
  bad = (bad < 0) ? bad : given_put(ask, LK_KNEE_RATE, quick_tuple2_f64(bend[k0] * bend_rate, bend[k1] * bend_rate));
  bad = (bad < 0) ? bad : given_put(ask, LK_SETTLE, copy_f64_2d(a + c->off[G_SETTLE], 2, 6));
  bad = (bad < 0) ? bad : given_put(ask, LK_EDGE, quick_tuple2_f64(a[c->off[G_ED0]], a[c->off[G_ED0] + 1]));
  bad = (bad < 0) ? bad : given_put(ask, LK_STRIDES, PyFloat_FromDouble(a[c->off[G_STRIDES]]));
  bad = (bad < 0) ? bad : given_put(ask, LK_BORNE, PyFloat_FromDouble(borne));
  bad = (bad < 0) ? bad : given_put(ask, LK_RESTS, quick_tuple2_f64(a[c->off[G_RS0]], a[c->off[G_RS0] + 1]));
  bad = (bad < 0) ? bad : given_put(ask, LK_RECLINED, PyFloat_FromDouble(reclined));
  bad = (bad < 0) ? bad : PyDict_SetItem(ask, quick_lk[LK_SWING], swing);
  bad = (bad < 0) ? bad : PyDict_SetItem(ask, quick_lk[LK_FOLD], fold);
  Py_XDECREF(t_turns);
  Py_XDECREF(swing);
  Py_XDECREF(fold);
  if (bad < 0)
  {
    Py_CLEAR(ask);
  }
  return ask;
}

/* ---- quick_shielded: fast path for schema.shielded ---------------------------------- */

PyObject *quick_shielded(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 11)
  {
    PyErr_SetString(PyExc_TypeError, "shielded(d, J, M, v, q, posture, volts, act, thresh, shield_fn, miss)");
    return NULL;
  }
  const double *d = quick_cf64(args[0], 0), *posture = quick_cf64(args[5], 1), *thresh = quick_cf64(args[8], 0);
  if (d == NULL || posture == NULL || thresh == NULL)
    return Py_NewRef(args[10]);
  const npy_intp nd_pair = PyArray_SIZE((PyArrayObject *)args[0]);
  if (nd_pair > 128 || PyArray_SIZE((PyArrayObject *)args[8]) != nd_pair)
    return Py_NewRef(args[10]);

  npy_intp idx[128], nw = 0;
  for (npy_intp i = 0; i < nd_pair; i++)
  {
    if (d[i] < thresh[i])
      idx[nw++] = i;
  }
  PyObject *hw_arr = NULL;
  if (nw > 0)
  {
    PyObject *res = PyObject_CallFunctionObjArgs(args[9], args[0], args[1], args[2], args[3], args[4],
                                                 args[5], args[6], args[7], NULL);
    if (res == NULL)
      return NULL;
    if (!PyTuple_Check(res) || PyTuple_GET_SIZE(res) != 2)
    {
      Py_DECREF(res);
      return Py_NewRef(args[10]);
    }
    const double *h = quick_cf64(PyTuple_GET_ITEM(res, 0), nd_pair);
    const double *sh = quick_cf64(PyTuple_GET_ITEM(res, 1), nd_pair);
    posture = quick_cf64(args[5], 1);
    if (h == NULL || sh == NULL || posture == NULL)
    {
      Py_DECREF(res);
      return Py_NewRef(args[10]);
    }
    for (npy_intp k = 0; k < nw; k++)
    {
      if (sh[idx[k]] > 0.0)
      {
        Py_DECREF(res);
        return Py_NewRef(args[10]);
      }
    }
    hw_arr = PyArray_SimpleNew(1, &nw, NPY_DOUBLE);
    if (hw_arr == NULL)
    {
      Py_DECREF(res);
      return NULL;
    }
    double *hwo = (double *)PyArray_DATA((PyArrayObject *)hw_arr);
    for (npy_intp k = 0; k < nw; k++)
      hwo[k] = h[idx[k]];
    Py_DECREF(res);
  }
  else
  {
    npy_intp z = 0;
    hw_arr = PyArray_SimpleNew(1, &z, NPY_DOUBLE);
    if (hw_arr == NULL)
      return NULL;
  }

  PyObject *post_out = copy_f64_1d(posture, PyArray_SIZE((PyArrayObject *)args[5]));
  PyObject *which_arr = (post_out != NULL) ? PyArray_SimpleNew(1, &nw, NPY_INTP) : NULL;
  PyObject *spill_arr = (which_arr != NULL) ? PyArray_ZEROS(1, &nw, NPY_DOUBLE, 0) : NULL;
  PyObject *held_list = (spill_arr != NULL) ? PyList_New(0) : NULL;
  PyObject *info = (held_list != NULL) ? PyDict_New() : NULL;
  PyObject *pair = (info != NULL) ? PyTuple_New(2) : NULL;
  if (post_out == NULL || which_arr == NULL || spill_arr == NULL || held_list == NULL
      || info == NULL || pair == NULL)
  {
    Py_XDECREF(hw_arr);
    Py_XDECREF(post_out);
    Py_XDECREF(which_arr);
    Py_XDECREF(spill_arr);
    Py_XDECREF(held_list);
    Py_XDECREF(info);
    Py_XDECREF(pair);
    return NULL;
  }
  if (nw > 0)
    memcpy(PyArray_DATA((PyArrayObject *)which_arr), idx, (size_t)nw * sizeof(npy_intp));
  int bad = PyDict_SetItem(info, quick_lk[LK_D], args[0]) < 0
            || PyDict_SetItem(info, quick_lk[LK_H], hw_arr) < 0
            || PyDict_SetItem(info, quick_lk[LK_WHICH], which_arr) < 0
            || PyDict_SetItem(info, quick_lk[LK_SPILL], spill_arr) < 0
            || PyDict_SetItem(info, quick_lk[LK_HELD], held_list) < 0;
  Py_DECREF(hw_arr);
  Py_DECREF(which_arr);
  Py_DECREF(spill_arr);
  Py_DECREF(held_list);
  if (bad)
  {
    Py_DECREF(post_out);
    Py_DECREF(info);
    Py_DECREF(pair);
    return NULL;
  }
  PyTuple_SET_ITEM(pair, 0, post_out);
  PyTuple_SET_ITEM(pair, 1, info);
  return pair;
}

/* ---- quick_held: emancipation.held + observer.bearing scan in C --------------------- */

PyObject *quick_held(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 14)
  {
    PyErr_SetString(PyExc_TypeError, "held(l0, l1, touch_n, iota, lat, plan, obs_f, obs_pts, f0, f1, buf, strides, unfelt, miss)");
    return NULL;
  }
  int           ok = 1;
  const double  l0 = quick_float(args[0], &ok), l1 = quick_float(args[1], &ok);
  const double  touch_n = quick_float(args[2], &ok);
  const double *iota = quick_cf64(args[3], 2), *lat = quick_cf64(args[4], 1);
  const double *obs_f = quick_cf64(args[6], 1), *obs_pts = quick_cf64(args[7], 3);
  const double *f0 = quick_cf64(args[8], 12), *f1 = quick_cf64(args[9], 12);
  double       *buf = quick_wf64(args[10], 24);
  const double  strides = quick_float(args[11], &ok), unfelt = quick_float(args[12], &ok);
  if (!ok || iota == NULL || lat == NULL || obs_f == NULL || obs_pts == NULL
      || f0 == NULL || f1 == NULL || buf == NULL || !PyArray_Check(args[5]))
  {
    PyErr_Clear();
    return Py_NewRef(args[13]);
  }
  PyArrayObject *plan_a = (PyArrayObject *)args[5];
  if (!PyArray_IS_C_CONTIGUOUS(plan_a) || PyArray_DESCR(plan_a)->type_num != NPY_INT32
      || PyArray_NDIM(plan_a) != 2 || PyArray_DIM(plan_a, 1) != 4
      || PyArray_NDIM((PyArrayObject *)args[7]) != 2 || PyArray_DIM((PyArrayObject *)args[7], 1) != 3)
    return Py_NewRef(args[13]);
  const npy_intp   nplan = PyArray_DIM(plan_a, 0);
  const npy_int32 *plan = (const npy_int32 *)PyArray_DATA(plan_a);
  const npy_intp   nlat = PyArray_SIZE((PyArrayObject *)args[4]);
  const npy_intp   nf = PyArray_SIZE((PyArrayObject *)args[6]);
  const npy_intp   npts_obs = PyArray_DIM((PyArrayObject *)args[7], 0);
  npy_intp         hits[64], nhits = 0;

  for (npy_intp j = 0; j < nplan; j++)
  {
    const npy_int32 p = plan[4 * j], r = plan[4 * j + 1], c0 = plan[4 * j + 2], c1 = plan[4 * j + 3];
    if (r < 0 || r >= nlat || c0 < 0 || c1 > nf || p < 0 || p >= npts_obs)
      return Py_NewRef(args[13]);
    if (lat[r] > 0.5)
    {
      double s = 0.0;
      for (npy_int32 c = c0; c < c1; c++)
        s += obs_f[c];
      if (s > 0.0)
      {
        if (nhits >= 64)
          return Py_NewRef(args[13]);
        hits[nhits++] = p;
      }
    }
  }
  const npy_intp n0 = PyArray_DIM((PyArrayObject *)args[8], 0);
  const npy_intp n1 = PyArray_DIM((PyArrayObject *)args[9], 0);
  if (PyArray_NDIM((PyArrayObject *)args[8]) != 2 || PyArray_NDIM((PyArrayObject *)args[9]) != 2
      || PyArray_DIM((PyArrayObject *)args[8], 1) != 3 || PyArray_DIM((PyArrayObject *)args[9], 1) != 3
      || PyArray_NDIM((PyArrayObject *)args[10]) != 2 || PyArray_DIM((PyArrayObject *)args[10], 1) != 3
      || PyArray_DIM((PyArrayObject *)args[10], 0) != n0 + n1)
    return Py_NewRef(args[13]);

  const int    b0 = l0 >= touch_n, b1 = l1 >= touch_n;
  const double i0 = iota[0], i1 = iota[1];
  const int    s0 = b0 && (i0 < 1.0), s1 = b1 && (i1 < 1.0);
  const int    fb = !(s0 || s1) && (nhits < 3);
  const int    k0 = s0 || fb, k1 = s1 || fb;
  PyObject    *pts = NULL;

  if (nhits == 0)
  {
    if (k0 && k1)
    {
      memcpy(buf, f0, (size_t)(3 * n0) * sizeof(double));
      memcpy(buf + 3 * n0, f1, (size_t)(3 * n1) * sizeof(double));
      pts = Py_NewRef(args[10]);
    }
    else if (k0)
      pts = copy_f64_2d(f0, n0, 3);
    else if (k1)
      pts = copy_f64_2d(f1, n1, 3);
    else
      pts = copy_f64_2d(f0, 0, 3);
  }
  else
  {
    const npy_intp total = (k0 ? n0 : 0) + (k1 ? n1 : 0) + nhits;
    npy_intp       dims[2] = {total, 3};
    pts = PyArray_SimpleNew(2, dims, NPY_DOUBLE);
    if (pts != NULL)
    {
      double *dst = (double *)PyArray_DATA((PyArrayObject *)pts);
      if (k0)
      {
        memcpy(dst, f0, (size_t)(3 * n0) * sizeof(double));
        dst += 3 * n0;
      }
      if (k1)
      {
        memcpy(dst, f1, (size_t)(3 * n1) * sizeof(double));
        dst += 3 * n1;
      }
      for (npy_intp j = 0; j < nhits; j++)
      {
        memcpy(dst, obs_pts + 3 * hits[j], 3 * sizeof(double));
        dst += 3;
      }
    }
  }
  if (pts == NULL)
    return NULL;
  const double u = ((b0 || b1) ? 1.0 : 0.0) * unfelt;
  const double im = (i1 > i0) ? i1 : i0;
  const double rest = (1.0 - strides) * ((im > u) ? im : u);
  PyObject    *r = PyFloat_FromDouble(rest), *pair = (r != NULL) ? PyTuple_New(2) : NULL;
  if (r == NULL || pair == NULL)
  {
    Py_DECREF(pts);
    Py_XDECREF(r);
    Py_XDECREF(pair);
    return NULL;
  }
  PyTuple_SET_ITEM(pair, 0, pts);
  PyTuple_SET_ITEM(pair, 1, r);
  return pair;
}
