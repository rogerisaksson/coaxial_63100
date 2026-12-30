/** quick_beside.c - the observer's gather beside the 1 kHz loop in CPython C-API: what MuJoCo holds of the robot's joints and
 * bodies picked into the observer's arrays. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>
#include <string.h>

/* How many arguments quick_beside_fill takes. */
#define BESIDE_ARGS 14

/* `picked` by int64 indices. */
static bool picked_i64(PyArrayObject *act_a, npy_intp na, npy_intp nsv, double *vbuf, const double *sv)
{
  bool ok = true;
  const npy_int64 *act = quick_arr_ci64(act_a);

  for (npy_intp i = 0; ok && (i < na); i++)
  {
    ok = (act[i] >= 0) && (act[i] < nsv);
    if (ok)
    {
      vbuf[i] = sv[act[i]];
    }
  }
  return ok;
}

/* `picked` by int32 indices. */
static bool picked_i32(PyArrayObject *act_a, npy_intp na, npy_intp nsv, double *vbuf, const double *sv)
{
  bool ok = true;
  const npy_int32 *act = quick_arr_ci32(act_a);

  for (npy_intp i = 0; ok && (i < na); i++)
  {
    ok = (act[i] >= 0) && (act[i] < nsv);
    if (ok)
    {
      vbuf[i] = sv[act[i]];
    }
  }
  return ok;
}

/* vbuf[i] = sv[act[i]] for the `na` indices of `act_a` (int64 or int32): false at the first one outside `sv`'s `nsv`,
 * and for another index type. */
static bool picked(PyArrayObject *act_a, npy_intp na, const double *sv, npy_intp nsv, double *vbuf)
{
  const int tnum = PyArray_DESCR(act_a)->type_num;
  bool      ok = true;

  if (tnum == (int)NPY_INT64)
  {
    ok = picked_i64(act_a, na, nsv, vbuf, sv);
  }
  else if (tnum == (int)NPY_INT32)
  {
    ok = picked_i32(act_a, na, nsv, vbuf, sv);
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

/* The indices of args[3] and args[9] held within their arrays, and the velocities args[12] names picked into `vbuf`:
 * false where one is not as laid. */
static bool beside_picked(PyObject *const *args, const double *sv, double *vbuf, Py_ssize_t idx[6], Py_ssize_t bids[4])
{
  PyArrayObject *act_a = quick_as_arr(args[12]);
  const npy_intp na = PyArray_SIZE(act_a);

  return beside_indices(args[3], args[9], PyArray_SIZE(quick_as_arr(args[0])), PyArray_SIZE(quick_as_arr(args[1])),
                        PyArray_SIZE(quick_as_arr(args[8])), idx, bids)
         && PyArray_IS_C_CONTIGUOUS(act_a) && (PyArray_SIZE(quick_as_arr(args[13])) == na)
         && picked(act_a, na, sv, PyArray_SIZE(quick_as_arr(args[11])), vbuf);
}

/* The observer's arrays filled beside the gather by quick_beside_fill's arguments: True, False where one is not as
 * laid. */
static PyObject *beside_filled(PyObject *const *args)
{
  const double  *xpos = quick_cf64(args[0], 0);
  const double  *sq = quick_cf64(args[1], 0);
  const double  *qpos = quick_cf64(args[2], 0);
  double        *hips = quick_wf64(args[4], 6);
  double        *arms = quick_wf64(args[5], 2);
  double        *elbows = quick_wf64(args[6], 2);
  const npy_intp nq = (qpos != NULL) ? PyArray_SIZE(quick_as_arr(args[2])) : 0;
  double        *qp = quick_wf64(args[7], nq);
  const double  *xmat = quick_cf64(args[8], 0);
  double        *gbuf = quick_wf64(args[10], 36);
  const double  *sv = quick_cf64(args[11], 0);
  double        *vbuf = quick_wf64(args[13], 0);
  Py_ssize_t     idx[6];
  Py_ssize_t     bids[4];
  PyObject      *done = Py_False;

  if (__builtin_expect((xpos != NULL) && (sq != NULL) && (qpos != NULL) && (hips != NULL) && (arms != NULL)
                           && (elbows != NULL) && (qp != NULL) && (xmat != NULL) && (gbuf != NULL) && (sv != NULL)
                           && (vbuf != NULL) && beside_shaped(args) && beside_picked(args, sv, vbuf, idx, bids),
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
  return done;
}

PyObject *quick_beside_fill(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  return __builtin_expect(n == BESIDE_ARGS, 1) ? beside_filled(args) : Py_False;
}
