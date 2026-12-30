/** blas_solved.c - the robot's own least squares and eigensystems (wbc_solved.h) as calls of the extension
 * (tools.cores.blas_quick): a float64 matrix at any strides of whole elements straight to the C's kernel, its outputs
 * new C-ordered arrays; anything else - another type, a list, a stack, a traced array - handed to Python's
 * (machine.blas_twin through `laid`'s other). The same bits each way. The host's alone. */
#define NO_IMPORT_ARRAY
#include "blas_quick.h"
#include "wbc_solved.h"

/* The float at `at` of the `n` args into *v, `none` where it is absent or None: 0, else -1 with its error. */
static int scalar(PyObject *const *args, Py_ssize_t n, Py_ssize_t at, double none, double *v)
{
  int ok = 0;

  *v = none;
  if ((at < n) && (args[at] != Py_None))
  {
    *v = PyFloat_AsDouble(args[at]);
    ok = ((*v == -1.0) && (PyErr_Occurred() != NULL)) ? -1 : 0;
  }
  return ok;
}

/* A new array of `count` ints' room (numpy's int32), its ints at *at; NULL where there is no memory. */
static PyArrayObject *ints(npy_intp count, int **at)
{
  npy_intp       dims[1] = {(count > 0) ? count : 1};
  PyArrayObject *a = quick_as_arr(PyArray_SimpleNew(1, dims, NPY_INT32));

  *at = (a != NULL) ? quick_slot_int(PyArray_BYTES(a), 0U) : NULL;
  return a;
}

/* A new float64 vector of `count` doubles' room, at least one. */
static PyArrayObject *doubles(npy_intp count)
{
  npy_intp dims[1] = {(count > 0) ? count : 1};

  return bq_made(1, dims);
}

/* A new (rows, cols) float64 array of the first rows cols of `from`, or NULL. */
static PyObject *laid_out(const double *from, npy_intp rows, npy_intp cols)
{
  npy_intp       dims[2] = {rows, cols};
  PyArrayObject *o = bq_made(2, dims);

  if (o != NULL)
  {
    double *to = quick_arr_f64(o);

    for (npy_intp i = 0; i < (rows * cols); i++)
    {
      to[i] = from[i];
    }
  }
  return quick_arr_as_obj(o);
}

/* (q, r, perm) of the matrix `a` by `wbc_fx_qrp`: NULL with an error. */
static PyObject *qrp_here(npy_intp da[2], wbc_view_t a)
{
  PyObject       *out = NULL;
  const int      m = (int)da[0];
  const int      c = (int)da[1];
  npy_intp       dq[2] = {da[0], da[0]};
  npy_intp       dp[1] = {da[1]};
  int           *perm = NULL;
  PyArrayObject *q = bq_made(2, dq);
  PyArrayObject *r = (q != NULL) ? bq_made(2, da) : NULL;
  PyArrayObject *p = (r != NULL) ? quick_as_arr(PyArray_SimpleNew(1, dp, NPY_INTP)) : NULL;
  PyArrayObject *work = (p != NULL) ? doubles(wbc_fx_qrp_work(m, c)) : NULL;
  PyArrayObject *iw = (work != NULL) ? ints(c, &perm) : NULL;

  if (iw != NULL)
  {
    wbc_fx_qrp(a, m, c, quick_arr_f64(q), quick_arr_f64(r), perm, quick_arr_f64(work));
    for (int j = 0; j < c; j++)
    {
      quick_arr_intp(p)[j] = (npy_intp)perm[j];
    }
    out = PyTuple_Pack(3, quick_arr_as_obj(q), quick_arr_as_obj(r), quick_arr_as_obj(p));
  }
  Py_XDECREF(iw);
  Py_XDECREF(work);
  Py_XDECREF(p);
  Py_XDECREF(r);
  Py_XDECREF(q);
  return out;
}

/* qrp(a): (q, r, perm) of a float64 matrix `wbc_fx_qrp` takes; else Python's. */
static PyObject *bq_qrp(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  wbc_view_t a;
  npy_intp   da[2];
  const int  ka = (n == 1) ? bq_taken(args[0], &a, da) : 0;
  PyObject  *out = NULL;

  (void)self;
  if (ka == BQ_MATRIX)
  {
    out = qrp_here(da, a);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : bq_elsewhere("qrp", args, n);
  }
  return out;
}

/* The null space of the matrix `a` by `wbc_fx_null`: NULL with an error. */
static PyObject *null_here(npy_intp da[2], wbc_view_t a, double rcond, double floor_)
{
  PyObject       *out = NULL;
  const int      m = (int)da[0];
  const int      c = (int)da[1];
  int           *iwork = NULL;
  PyArrayObject *null = doubles((npy_intp)c * c);
  PyArrayObject *work = (null != NULL) ? doubles(wbc_fx_lstsq_work(m, c, 0)) : NULL;
  PyArrayObject *iw = (work != NULL) ? ints(m, &iwork) : NULL;

  if (iw != NULL)
  {
    const int rank = wbc_fx_null(a, m, c, rcond, floor_, quick_arr_f64(null), quick_arr_f64(work), iwork);

    out = laid_out(quick_arr_f64(null), da[1], (npy_intp)c - rank);
  }
  Py_XDECREF(iw);
  Py_XDECREF(work);
  Py_XDECREF(null);
  return out;
}

/* null(a, rcond=None, floor=0.0): a's null space (`wbc_fx_null`); else Python's. */
static PyObject *bq_null(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  wbc_view_t a;
  npy_intp   da[2];
  double     rcond = -1.0;
  double     floor_ = 0.0;
  const int  given = ((n >= 1) && (n <= 3) && (scalar(args, n, 1, -1.0, &rcond) == 0)
                     && (scalar(args, n, 2, 0.0, &floor_) == 0)) ? 1 : 0;
  const int  ka = (given != 0) ? bq_taken(args[0], &a, da) : 0;
  PyObject  *out = NULL;

  (void)self;
  if (ka == BQ_MATRIX)
  {
    out = null_here(da, a, rcond, floor_);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : bq_elsewhere("null", args, n);
  }
  return out;
}

/* A least squares asked: a (m, c) and b (m, p) - b's `at` NULL the identity, `vector` b one of m -, the pivots past
 * `rcond` of the largest or of `floor_`. */
typedef struct
{
  wbc_view_t a;
  wbc_view_t b;
  int        m;
  int        c;
  int        p;
  int        vector;
  double     rcond;
  double     floor_;
} asked_t;

/* The least squares `k` asks: (x, rank, null) where `all`, x alone else; NULL with its error. */
static PyObject *least(const asked_t *k, int all)
{
  const wbc_view_t a = k->a;
  const wbc_view_t b = k->b;
  const int        m = k->m;
  const int        c = k->c;
  const int        p = k->p;
  const int        vector = k->vector;
  const double     rcond = k->rcond;
  const double     floor_ = k->floor_;
  npy_intp       dx[2] = {(npy_intp)c, (npy_intp)p};
  int           *iwork = NULL;
  PyObject      *out = NULL;
  PyArrayObject *x = bq_made((vector != 0) ? 1 : 2, dx);
  PyArrayObject *null = (x != NULL) ? doubles((npy_intp)c * c) : NULL;
  PyArrayObject *work = (null != NULL) ? doubles(wbc_fx_lstsq_work(m, c, p)) : NULL;
  PyArrayObject *iw = (work != NULL) ? ints((npy_intp)m + ((m < c) ? m : c), &iwork) : NULL;

  if (iw != NULL)
  {
    const int rank = wbc_fx_lstsq(a, b, m, c, p, rcond, floor_, quick_arr_f64(x), quick_arr_f64(null),
                                  quick_arr_f64(work), iwork);
    PyObject *z = (all != 0) ? laid_out(quick_arr_f64(null), (npy_intp)c, (npy_intp)c - rank) : NULL;

    out = (all == 0) ? Py_NewRef(quick_arr_as_obj(x))
                     : ((z != NULL) ? Py_BuildValue("(OiO)", quick_arr_as_obj(x), rank, z) : NULL);
    Py_XDECREF(z);
  }
  Py_XDECREF(iw);
  Py_XDECREF(work);
  Py_XDECREF(null);
  Py_XDECREF(x);
  return out;
}

/* lstsq(a, b, rcond=None, floor=0.0): (x, rank, null) of float64 a and b `wbc_fx_lstsq` takes; else Python's. */
static PyObject *bq_lstsq(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  wbc_view_t a;
  wbc_view_t b;
  npy_intp   da[2];
  npy_intp   db[2];
  double     rcond = -1.0;
  double     floor_ = 0.0;
  const int  given = ((n >= 2) && (n <= 4) && (scalar(args, n, 2, -1.0, &rcond) == 0)
                     && (scalar(args, n, 3, 0.0, &floor_) == 0)) ? 1 : 0;
  const int  ka = (given != 0) ? bq_taken(args[0], &a, da) : 0;
  const int  kb = (ka == BQ_MATRIX) ? bq_taken(args[1], &b, db) : 0;
  PyObject  *out = NULL;

  (void)self;
  if ((ka == BQ_MATRIX) && (kb != 0) && (db[0] == da[0]))
  {
    asked_t k;

    k.a = a;
    k.b = (kb == 1) ? (wbc_view_t){b.at, b.s0, 0} : b;
    k.m = (int)da[0];
    k.c = (int)da[1];
    k.p = (kb == 1) ? 1 : (int)db[1];
    k.vector = (kb == 1) ? 1 : 0;
    k.rcond = rcond;
    k.floor_ = floor_;

    out = least(&k, 1);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : bq_elsewhere("lstsq", args, n);
  }
  return out;
}

/* pinv(a, rcond=1e-15): a's least squares against the identity (`wbc_fx_lstsq`); else Python's. */
static PyObject *bq_pinv(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  wbc_view_t a;
  npy_intp   da[2];
  double     rcond = 1e-15;
  const int  given = ((n >= 1) && (n <= 2) && (scalar(args, n, 1, 1e-15, &rcond) == 0)) ? 1 : 0;
  const int  ka = (given != 0) ? bq_taken(args[0], &a, da) : 0;
  PyObject  *out = NULL;

  (void)self;
  if (ka == BQ_MATRIX)
  {
    const asked_t k = {a, {NULL, 0, 0}, (int)da[0], (int)da[1], (int)da[0], 0, rcond, 0.0};

    out = least(&k, 0);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : bq_elsewhere("pinv", args, n);
  }
  return out;
}

/* (w, v) of the square matrix `a` by `wbc_fx_eigh`: NULL with an error. */
static PyObject *eigh_here(npy_intp da[2], wbc_view_t a)
{
  PyObject       *out = NULL;
  npy_intp       dw[1] = {da[0]};
  PyArrayObject *w = bq_made(1, dw);
  PyArrayObject *v = (w != NULL) ? bq_made(2, da) : NULL;
  PyArrayObject *work = (v != NULL) ? doubles(wbc_fx_eigh_work((int)da[0])) : NULL;

  if (work != NULL)
  {
    wbc_fx_eigh(a, (int)da[0], quick_arr_f64(w), quick_arr_f64(v), quick_arr_f64(work));
    out = PyTuple_Pack(2, quick_arr_as_obj(w), quick_arr_as_obj(v));
  }
  Py_XDECREF(work);
  Py_XDECREF(v);
  Py_XDECREF(w);
  return out;
}

/* eigh(a): (w, v) of a square float64 matrix `wbc_fx_eigh` takes; else Python's. */
static PyObject *bq_eigh(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  wbc_view_t a;
  npy_intp   da[2];
  const int  ka = (n == 1) ? bq_taken(args[0], &a, da) : 0;
  PyObject  *out = NULL;

  (void)self;
  if ((ka == BQ_MATRIX) && (da[0] == da[1]))
  {
    out = eigh_here(da, a);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : bq_elsewhere("eigh", args, n);
  }
  return out;
}

PyMethodDef bq_solved[BQ_SOLVED] = {
  {"qrp", (PyCFunction)(void (*)(void))bq_qrp, METH_FASTCALL,
   "qrp(a): (q, r, perm), a's QR its columns pivoted, in wbc_solved's order; else Python's."},
  {"null", (PyCFunction)(void (*)(void))bq_null, METH_FASTCALL,
   "null(a, rcond=None, floor=0.0): an orthonormal basis of a's null space, columns; else Python's."},
  {"lstsq", (PyCFunction)(void (*)(void))bq_lstsq, METH_FASTCALL,
   "lstsq(a, b, rcond=None, floor=0.0): (x, rank, null), the least-norm least squares; else Python's."},
  {"pinv", (PyCFunction)(void (*)(void))bq_pinv, METH_FASTCALL,
   "pinv(a, rcond=1e-15): a's least squares against the identity; else Python's."},
  {"eigh", (PyCFunction)(void (*)(void))bq_eigh, METH_FASTCALL,
   "eigh(a): (w, v), a symmetric a's eigensystem by cyclic Jacobi; else Python's."},
  {NULL, NULL, 0, NULL}};
