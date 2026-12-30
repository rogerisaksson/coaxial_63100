/** quick_held.c - hot Python glue for schema.shielded and emancipation.held in CPython C-API: the shield's weights
 * and the held points, bit for bit the Python reference's. */
#define NO_IMPORT_ARRAY
#include "quick_law.h"

#include <stdbool.h>
#include <string.h>

/* How many arguments quick_shielded and quick_held take, as their errors name them. */
#define SHIELDED_ARGS 11
#define HELD_ARGS 14

/* ---- quick_shielded: fast path for schema.shielded ---------------------------------- */

/* The weights `h` of the `nw` pairs `idx`, an array of their own: NULL on an error. */
static PyObject *weights_at(npy_intp nw, const double *h, const npy_intp *idx)
{
  PyObject *hw_arr = PyArray_SimpleNew(1, &nw, NPY_DOUBLE);

  if (hw_arr != NULL)
  {
    double *hwo = quick_arr_f64(quick_as_arr(hw_arr));

    for (npy_intp k = 0; k < nw; k++)
    {
      hwo[k] = h[idx[k]];
    }
  }
  return hw_arr;
}

/* The pairs' weights of the part's two arrays `res`, none of them shielded: `miss` where one is or an array is not as
   traced. */
static PyObject *shielded_read(PyObject *res, npy_intp nd_pair, const double **posture, PyObject *const *args,
                               npy_intp nw, const npy_intp *idx, PyObject *miss)
{
  const double *h = quick_cf64_at(PyTuple_GET_ITEM(res, 0), nd_pair);
  const double *sh = quick_cf64_at(PyTuple_GET_ITEM(res, 1), nd_pair);
  bool          clear = false;

  *posture = quick_cf64_at(args[5], 1);
  if ((h != NULL) && (sh != NULL) && (*posture != NULL))
  {
    npy_intp k = 0;

    while ((k < nw) && !(sh[idx[k]] > 0.0))
    {
      k++;
    }
    clear = k == nw;
  }
  return clear ? weights_at(nw, h, idx) : miss;
}

/* The shield part's results `res` at the `nw` pairs `idx` under their thresholds: its weights `h` there in a new
 * array where none of them is shielded (`sh`), `*posture` read again after its Python. The array, `miss` (args[10],
 * not taken) where one is not as traced, NULL on an error. */
static PyObject *shielded_h(PyObject *const *args, PyObject *res, const npy_intp *idx, npy_intp nw, npy_intp nd_pair,
                            const double **posture)
{
  PyObject *hw_arr = args[10];

  if (PyTuple_Check(res) && (PyTuple_GET_SIZE(res) == 2))
  {
    hw_arr = shielded_read(res, nd_pair, posture, args, nw, idx, hw_arr);
  }
  return hw_arr;
}

/* The shield's part called for the weights of the pairs `idx`: NULL on an error. */
static PyObject *weights_asked(PyObject *const *args, const npy_intp *idx, npy_intp nw, npy_intp nd_pair,
                               const double **posture)
{
  PyObject *hw_arr = NULL;
  PyObject *res = PyObject_CallFunctionObjArgs(args[9], args[0], args[1], args[2], args[3], args[4], args[5],
                                               args[6], args[7], NULL);

  if (res != NULL)
  {
    hw_arr = shielded_h(args, res, idx, nw, nd_pair, posture);
    Py_DECREF(res);
  }
  return hw_arr;
}

/* The shield's weights at the `nw` pairs `idx`: the shield's part (args[9]) asked where any is, none where none is. A
 * new array, `miss` (args[10], not taken) where the part's are not as traced, NULL on an error. */
static PyObject *shielded_weights(PyObject *const *args, const npy_intp *idx, npy_intp nw, npy_intp nd_pair,
                                  const double **posture)
{
  PyObject *hw_arr = NULL;

  if (nw > 0)
  {
    hw_arr = weights_asked(args, idx, nw, nd_pair, posture);
  }
  else
  {
    npy_intp z = 0;

    hw_arr = PyArray_SimpleNew(1, &z, NPY_DOUBLE);
  }
  return hw_arr;
}

/* The shield's answer laid: the posture copied, the pairs held (`idx`, `nw` of them), their weights `hw_arr` (taken),
 * none spilt, none held. (posture, info), NULL on an error. */
static PyObject *shielded_made(PyObject *const *args, const double *posture, const npy_intp *idx, npy_intp nw,
                               PyObject *hw_arr)
{
  PyObject *post_out = quick_f64_copy(posture, PyArray_SIZE(quick_as_arr(args[5])));
  PyObject *which_arr = (post_out != NULL) ? PyArray_SimpleNew(1, &nw, NPY_INTP) : NULL;
  PyObject *spill_arr = (which_arr != NULL) ? PyArray_ZEROS(1, &nw, NPY_DOUBLE, 0) : NULL;
  PyObject *held_list = (spill_arr != NULL) ? PyList_New(0) : NULL;
  PyObject *info = (held_list != NULL) ? PyDict_New() : NULL;
  PyObject *pair = (info != NULL) ? PyTuple_New(2) : NULL;

  bool ok = pair != NULL;

  if (ok && (nw > 0))
  {
    (void)memcpy(PyArray_DATA(quick_as_arr(which_arr)), idx, (size_t)nw * sizeof(npy_intp));
  }
  ok = ok && (PyDict_SetItem(info, quick_lk[LK_D], args[0]) >= 0) && (PyDict_SetItem(info, quick_lk[LK_H], hw_arr) >= 0)
       && (PyDict_SetItem(info, quick_lk[LK_WHICH], which_arr) >= 0)
       && (PyDict_SetItem(info, quick_lk[LK_SPILL], spill_arr) >= 0)
       && (PyDict_SetItem(info, quick_lk[LK_HELD], held_list) >= 0);
  Py_XDECREF(hw_arr);
  Py_XDECREF(which_arr);
  Py_XDECREF(spill_arr);
  Py_XDECREF(held_list);
  if (ok)
  {
    PyTuple_SET_ITEM(pair, 0, post_out);
    PyTuple_SET_ITEM(pair, 1, info);
  }
  else
  {
    Py_XDECREF(post_out);
    Py_XDECREF(info);
    Py_CLEAR(pair);
  }
  return pair;
}

/* The pairs whose distances `d` are under their thresholds `thresh`: their places into `idx`, how many. */
static npy_intp shielded_pairs(const double *d, const double *thresh, npy_intp nd_pair, npy_intp idx[128])
{
  npy_intp nw = 0;

  for (npy_intp i = 0; i < nd_pair; i++)
  {
    if (d[i] < thresh[i])
    {
      idx[nw] = i;
      nw++;
    }
  }
  return nw;
}

/* The shield's answer on `nd_pair` distances: `miss` where an array is not as traced, NULL on an error. */
static PyObject *shielded_pairs_told(const double *d, const double *thresh, npy_intp nd_pair, PyObject *const *args,
                                     const double *posture)
{
  PyObject       *ret = NULL;
  npy_intp       idx[128];
  const npy_intp nw = shielded_pairs(d, thresh, nd_pair, idx);
  PyObject      *hw_arr = shielded_weights(args, idx, nw, nd_pair, &posture);

  if (hw_arr == args[10])
  {
    ret = Py_NewRef(hw_arr);
  }
  else
  {
    ret = (hw_arr != NULL) ? shielded_made(args, posture, idx, nw, hw_arr) : NULL;
  }
  return ret;
}

/* schema.shielded's call: the pairs its distances `d` put under their thresholds, their weights, its answer. The answer,
 * `miss` (args[10]) where an array is not as traced, NULL on an error. */
static PyObject *shielded_called(PyObject *const *args)
{
  const double  *d = quick_cf64_at(args[0], 0);
  const double  *posture = quick_cf64_at(args[5], 1);
  const double  *thresh = quick_cf64_at(args[8], 0);
  const npy_intp nd_pair = ((d != NULL) && (posture != NULL) && (thresh != NULL))
                               ? PyArray_SIZE(quick_as_arr(args[0]))
                               : -1;
  PyObject      *ret = NULL;

  if ((nd_pair >= 0) && (nd_pair <= 128) && (PyArray_SIZE(quick_as_arr(args[8])) == nd_pair))
  {
    ret = shielded_pairs_told(d, thresh, nd_pair, args, posture);
  }
  else
  {
    ret = Py_NewRef(args[10]);
  }
  return ret;
}

PyObject *quick_shielded(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *ret = NULL;

  (void)self;
  if (n == SHIELDED_ARGS)
  {
    ret = shielded_called(args);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "shielded(d, J, M, v, q, posture, volts, act, thresh, shield_fn, miss)");
  }
  return ret;
}

/* ---- quick_held: emancipation.held + observer.bearing scan in C --------------------- */

/* emancipation.held's floats and arrays as one call reads them. */
typedef struct
{
  double        l0;
  double        l1;
  double        touch_n;
  double        strides;
  double        unfelt;
  const double *iota;
  const double *lat;
  const double *obs_f;
  const double *obs_pts;
  const double *f0;
  const double *f1;
  double       *buf;
} held_t;

/* The hits a scan keeps at the most. */
#define HITS_MOST 64

/* The forces of the contacts `c0` to `c1`, summed in their order. */
static double forces_sum(const double *obs_f, npy_int32 c0, npy_int32 c1)
{
  double s = 0.0;

  for (npy_int32 c = c0; c < c1; c++)
  {
    s += obs_f[c];
  }
  return s;
}

/* The observer's bearing scan of plan `plan_a` (point, row, first, past a row): a point whose row `h->lat` holds and
 * whose forces `h->obs_f` sum above none into `hits`, 64 at most. False where a row is out of its arrays, `nlat`, `nf`
 * and `npts_obs` long, or the hits overflow. */
static bool held_hits(PyArrayObject *plan_a, const held_t *h, npy_intp nlat, npy_intp nf, npy_intp npts_obs,
                      npy_intp hits[HITS_MOST], npy_intp *nhits)
{
  const double    *lat = h->lat;
  const double    *obs_f = h->obs_f;
  const npy_intp   nplan = PyArray_DIM(plan_a, 0);
  const npy_int32 *plan = quick_arr_ci32(plan_a);
  bool             ok = true;

  for (npy_intp j = 0; ok && (j < nplan); j++)
  {
    const npy_int32 p = plan[4 * j];
    const npy_int32 r = plan[(4 * j) + 1];
    const npy_int32 c0 = plan[(4 * j) + 2];
    const npy_int32 c1 = plan[(4 * j) + 3];

    ok = (r >= 0) && (r < nlat) && (c0 >= 0) && (c1 <= nf) && (p >= 0) && (p < npts_obs);

    const bool hit = ok && (lat[r] > 0.5) && (forces_sum(obs_f, c0, c1) > 0.0);

    ok = ok && (!hit || (*nhits < HITS_MOST));
    if (hit && ok)
    {
      hits[*nhits] = p;
      (*nhits)++;
    }
  }
  return ok;
}

/* Whether the feet's points (args[8], args[9]) and the buffer (args[10]) are rows of three, the buffer as long as both
 * feet. */
static bool held_shaped(PyObject *const *args)
{
  PyArrayObject *a0 = quick_as_arr(args[8]);
  PyArrayObject *a1 = quick_as_arr(args[9]);
  PyArrayObject *ab = quick_as_arr(args[10]);

  return (PyArray_NDIM(a0) == 2) && (PyArray_NDIM(a1) == 2) && (PyArray_DIM(a0, 1) == 3) && (PyArray_DIM(a1, 1) == 3)
         && (PyArray_NDIM(ab) == 2) && (PyArray_DIM(ab, 1) == 3)
         && (PyArray_DIM(ab, 0) == (PyArray_DIM(a0, 0) + PyArray_DIM(a1, 0)));
}

/* The doubles of the two feet's points, of the one kept alone: none of a foot let go. */
typedef struct
{
  npy_intp w0;
  npy_intp w1;
} feet_t;

/* The feet kept, then the points hit, into the array `pts`. */
static void points_laid(PyObject *pts, const held_t *h, const feet_t *kept, const npy_intp *hits, npy_intp nhits)
{
  double  *dst = quick_arr_f64(quick_as_arr(pts));
  npy_intp at = kept->w0 + kept->w1;

  (void)memcpy(dst, h->f0, (size_t)kept->w0 * sizeof(double));
  (void)memcpy(&dst[kept->w0], h->f1, (size_t)kept->w1 * sizeof(double));
  for (npy_intp j = 0; j < nhits; j++)
  {
    (void)memcpy(&dst[at], &h->obs_pts[3 * hits[j]], 3U * sizeof(double));
    at += 3;
  }
}

/* The feet kept and the points hit, an array of their own: NULL on an error. */
static PyObject *points_hit(const held_t *h, const feet_t *kept, const npy_intp *hits, npy_intp nhits)
{
  npy_intp dims[2] = {((kept->w0 + kept->w1) / 3) + nhits, 3};
  PyObject *pts = PyArray_SimpleNew(2, dims, NPY_DOUBLE);

  if (pts != NULL)
  {
    points_laid(pts, h, kept, hits, nhits);
  }
  return pts;
}

/* The held points with the scan's `nhits` hits: the feet kept (`k0` the first's `n0`, `k1` the second's `n1`), then
 * the points hit - in the buffer (args[10]) where both feet are kept and none was hit. A new reference, NULL on an
 * error. */
static PyObject *held_points(PyObject *const *args, const held_t *h, bool k0, bool k1, const npy_intp *hits,
                             npy_intp nhits)
{
  const npy_intp n0 = PyArray_DIM(quick_as_arr(args[8]), 0);
  const npy_intp n1 = PyArray_DIM(quick_as_arr(args[9]), 0);
  const npy_intp w0 = 3 * n0;
  const npy_intp w1 = 3 * n1;
  const feet_t   kept = {k0 ? w0 : 0, k1 ? w1 : 0};
  PyObject      *pts = NULL;

  if (nhits != 0)
  {
    pts = points_hit(h, &kept, hits, nhits);
  }
  else if (k0 && k1)
  {
    (void)memcpy(h->buf, h->f0, (size_t)w0 * sizeof(double));
    (void)memcpy(&h->buf[w0], h->f1, (size_t)w1 * sizeof(double));
    pts = Py_NewRef(args[10]);
  }
  else
  {
    pts = k0 ? quick_f64_copy2(h->f0, n0, 3) : (k1 ? quick_f64_copy2(h->f1, n1, 3) : quick_f64_copy2(h->f0, 0, 3));
  }
  return pts;
}

/* (points, rest), `pts` taken: NULL, it let go, on an error. */
static PyObject *held_told(bool b0, bool b1, const held_t *h, double i1, double i0, PyObject *pts)
{
  const double u = ((b0 || b1) ? 1.0 : 0.0) * h->unfelt;
  const double im = (i1 > i0) ? i1 : i0;
  const double rest = (1.0 - h->strides) * ((im > u) ? im : u);
  PyObject    *r = PyFloat_FromDouble(rest);
  PyObject *pair = (r != NULL) ? PyTuple_New(2) : NULL;

  if (pair != NULL)
  {
    PyTuple_SET_ITEM(pair, 0, pts);
    PyTuple_SET_ITEM(pair, 1, r);
  }
  else
  {
    Py_DECREF(pts);
    Py_XDECREF(r);
  }
  return pair;
}

/* The held points and the rest the strides leave: (points, rest), NULL on an error. */
static PyObject *held_made(PyObject *const *args, const held_t *h, const npy_intp *hits, npy_intp nhits)
{
  const bool   b0 = h->l0 >= h->touch_n;
  const bool   b1 = h->l1 >= h->touch_n;
  const double i0 = h->iota[0];
  const double i1 = h->iota[1];
  const bool   s0 = b0 && (i0 < 1.0);
  const bool   s1 = b1 && (i1 < 1.0);
  const bool   fb = !(s0 || s1) && (nhits < 3);
  PyObject    *pts = held_points(args, h, s0 || fb, s1 || fb, hits, nhits);
  PyObject    *pair = NULL;

  if (pts != NULL)
  {
    pair = held_told(b0, b1, h, i1, i0, pts);
  }
  return pair;
}

/* emancipation.held's call, its floats and arrays read into `h`: the plan's and the arrays' shapes checked, the scan,
 * the held points and the rest. `miss` (args[13]) where one is not as traced, NULL on an error. */
static PyObject *held_scanned(PyObject *const *args, const held_t *h)
{
  PyArrayObject *plan_a = quick_as_arr(args[5]);
  PyArrayObject *pts_a = quick_as_arr(args[7]);
  npy_intp       hits[64];
  npy_intp       nhits = 0;
  bool           ok = PyArray_IS_C_CONTIGUOUS(plan_a) && (PyArray_DESCR(plan_a)->type_num == (int)NPY_INT32)
                      && (PyArray_NDIM(plan_a) == 2) && (PyArray_DIM(plan_a, 1) == 4) && (PyArray_NDIM(pts_a) == 2)
                      && (PyArray_DIM(pts_a, 1) == 3);

  if (ok)
  {
    ok = held_hits(plan_a, h, PyArray_SIZE(quick_as_arr(args[4])), PyArray_SIZE(quick_as_arr(args[6])),
                   PyArray_DIM(pts_a, 0), hits, &nhits);
  }
  return (ok && held_shaped(args)) ? held_made(args, h, hits, nhits) : Py_NewRef(args[13]);
}

/* The held points by the arguments: args[13] where one is not as traced, NULL on an error. */
static PyObject *held_called(PyObject *const *args)
{
  PyObject *ret = NULL;
  held_t h;
  int    ok = 1;

  h.l0 = quick_float(args[0], &ok);
  h.l1 = quick_float(args[1], &ok);
  h.touch_n = quick_float(args[2], &ok);
  h.iota = quick_cf64_at(args[3], 2);
  h.lat = quick_cf64_at(args[4], 1);
  h.obs_f = quick_cf64_at(args[6], 1);
  h.obs_pts = quick_cf64_at(args[7], 3);
  h.f0 = quick_cf64_at(args[8], 12);
  h.f1 = quick_cf64_at(args[9], 12);
  h.buf = quick_wf64_at(args[10], 24);
  h.strides = quick_float(args[11], &ok);
  h.unfelt = quick_float(args[12], &ok);
  if ((ok != 0) && (h.iota != NULL) && (h.lat != NULL) && (h.obs_f != NULL) && (h.obs_pts != NULL)
      && (h.f0 != NULL) && (h.f1 != NULL) && (h.buf != NULL) && PyArray_Check(args[5]))
  {
    ret = held_scanned(args, &h);
  }
  else
  {
    PyErr_Clear();
    ret = Py_NewRef(args[13]);
  }
  return ret;
}

PyObject *quick_held(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *ret = NULL;

  (void)self;
  if (n == HELD_ARGS)
  {
    ret = held_called(args);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError,
                    "held(l0, l1, touch_n, iota, lat, plan, obs_f, obs_pts, f0, f1, buf, strides, unfelt, miss)");
  }
  return ret;
}
