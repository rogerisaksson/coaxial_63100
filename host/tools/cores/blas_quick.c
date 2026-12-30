/** blas_quick.c - the robot's own products and solves (wbc_fixed.h) as an extension of this interpreter
 * (tools.cores.blas_quick): a float64 array of one or two dimensions, at any strides of whole elements, straight to
 * the C's kernel - a product into a new array of numpy's matmul's shape, a float of two vectors; a solve, an inverse
 * or a Cholesky into a new C-ordered one, None where numpy raises (machine.blas raises it); anything else - a stack,
 * another type, a list, a traced array - handed to Python's (`laid`'s other). The same bits each way. The host's
 * alone. */
#include "blas_quick.h"
#include "wbc_fixed.h"

#include <stdbool.h>
#include <math.h>
#include <stdint.h>

PyMODINIT_FUNC PyInit__blas_quick(void);

/* other(name, *args): Python's way with what C takes not (`laid`). */
static PyObject *other;

static PyObject *laid(PyObject *self, PyObject *given)
{
  (void)self;
  Py_XSETREF(other, Py_NewRef(given));
  Py_RETURN_NONE;
}

/* `x` as C takes it: a float64 ndarray itself of one or two dimensions, each stride whole elements, its view into
 * *v (a vector's along s0, its s1 0) and its dimensions into d: 1, else 0. */
static int taken(PyObject *x, wbc_view_t *v, npy_intp d[2])
{
  PyArrayObject  *a = quick_as_arr(x);
  const int       nd = (quick_arr_is_f64_exact(x) != 0) ? PyArray_NDIM(a) : 0;
  const bool      is = (nd == 1) || (nd == 2);
  const npy_intp  s0 = is ? PyArray_STRIDES(a)[0] : 0;
  const npy_intp  s1 = (nd == 2) ? PyArray_STRIDES(a)[1] : 0;
  const npy_intp  d0 = is ? PyArray_DIMS(a)[0] : 0;
  const npy_intp  d1 = (nd == 2) ? PyArray_DIMS(a)[1] : 0;
  const bool      fits = is && ((s0 % (npy_intp)sizeof(double)) == 0) && ((s1 % (npy_intp)sizeof(double)) == 0)
                    && (d0 <= INT32_MAX) && (d1 <= INT32_MAX);

  if (fits)
  {
    v->at = quick_arr_cf64(a);
    v->s0 = (ptrdiff_t)(s0 / (npy_intp)sizeof(double));
    v->s1 = (ptrdiff_t)(s1 / (npy_intp)sizeof(double));
    d[0] = d0;
    d[1] = d1;
  }
  return fits ? nd : 0;
}

static PyObject *elsewhere(const char *name, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  if (other != NULL)
  {
    out = (n == 1) ? PyObject_CallFunction(other, "sO", name, args[0])
                   : PyObject_CallFunction(other, "sOO", name, args[0], args[1]);
  }
  else
  {
    (void)PyErr_Format(PyExc_TypeError, "%s: float64 arrays of one or two dimensions (no other way laid)", name);
  }
  return out;
}

/* A new float64 array of `nd` dimensions `dims`, or NULL. */
static PyArrayObject *made(int nd, npy_intp *dims)
{
  return quick_as_arr(PyArray_SimpleNew(nd, dims, NPY_DOUBLE));
}

int bq_taken(PyObject *x, wbc_view_t *v, npy_intp d[2])
{
  return taken(x, v, d);
}

PyArrayObject *bq_made(int nd, npy_intp *dims)
{
  return made(nd, dims);
}

PyObject *bq_elsewhere(const char *name, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;
  PyObject *tuple = (other != NULL) ? PyTuple_New(n + 1) : NULL;

  if (tuple != NULL)
  {
    PyTuple_SET_ITEM(tuple, 0, PyUnicode_FromString(name));
    for (Py_ssize_t i = 0; i < n; i++)
    {
      PyTuple_SET_ITEM(tuple, i + 1, Py_NewRef(args[i]));
    }
    out = PyObject_Call(other, tuple, NULL);
    Py_DECREF(tuple);
  }
  else if (PyErr_Occurred() == NULL)
  {
    (void)PyErr_Format(PyExc_TypeError, "%s: float64 arrays of one or two dimensions (no other way laid)", name);
  }
  else
  {
    /* its error set */
  }
  return out;
}

/* The dot of two vectors (`wbc_fx_matmul` of one row and one column), numpy's float64 of it, or NULL. */
static PyObject *dotted(wbc_view_t a, wbc_view_t b, int k)
{
  double         v = 0.0;
  PyArray_Descr *f64 = PyArray_DescrFromType(NPY_DOUBLE);
  PyObject      *out = NULL;

  wbc_fx_matmul(a, b, &v, 0, 0, 1, k, 1);
  if (f64 != NULL)
  {
    out = PyArray_Scalar(&v, f64, NULL);
    Py_DECREF(f64);
  }
  return out;
}

/* The product into a new array of numpy's matmul's shape: NULL with an error. */
static PyObject *product_laid(int ka, int p, int m, int kb, wbc_view_t row, wbc_view_t b, int k)
{
  npy_intp       dims[2] = {(ka == 1) ? (npy_intp)p : (npy_intp)m, (npy_intp)p};
  PyArrayObject *o = made(((ka == 1) || (kb == 1)) ? 1 : 2, dims);

  if (o != NULL)
  {
    /* a vector's output its one stride: along the columns of a row, the rows of a column */
    const ptrdiff_t om = ((ka == 1) || (kb == 1)) ? ((kb == 1) ? 1 : 0) : (ptrdiff_t)p;

    wbc_fx_matmul(row, b, quick_arr_f64(o), om, (kb == 1) ? 0 : 1, m, k, p);
  }
  return quick_arr_as_obj(o);
}

/* a @ b of two views C took (`taken`: ka and kb their dimensions, da and db their shapes), their shapes met: a vector a
 * row on the left and a column on the right, numpy's float64 of two, else a new array of numpy's matmul's shape. */
static PyObject *product(wbc_view_t a, int ka, const npy_intp da[2], wbc_view_t b, int kb, const npy_intp db[2])
{
  const int        m = (ka == 1) ? 1 : (int)da[0];
  const int        k = (ka == 1) ? (int)da[0] : (int)da[1];
  const int        p = (kb == 1) ? 1 : (int)db[1];
  const wbc_view_t row = (ka == 1) ? (wbc_view_t){a.at, 0, a.s0} : a;
  PyObject        *out = NULL;

  if ((ka == 1) && (kb == 1))
  {
    out = dotted(row, b, k);
  }
  else
  {
    out = product_laid(ka, p, m, kb, row, b, k);
  }
  return out;
}

/* a @ b where C takes both and their shapes meet (`product`), else Python's way. */
static PyObject *bq_mm(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  wbc_view_t a;
  wbc_view_t b;
  npy_intp   da[2];
  npy_intp   db[2];
  const int  ka = (n == 2) ? taken(args[0], &a, da) : 0;
  const int  kb = (ka != 0) ? taken(args[1], &b, db) : 0;
  PyObject  *out = NULL;

  (void)self;
  if ((ka != 0) && (kb != 0) && (((ka == 1) ? da[0] : da[1]) == db[0]))
  {
    out = product(a, ka, da, b, kb, db);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : elsewhere("mm", args, n);
  }
  return out;
}

/* numpy's own error where a solve finds no answer (numpy.linalg.LinAlgError), read once at the module's start. */
static PyObject *unsolvable;

/* The system solved by `wbc_fx_solve` into a new array: numpy's LinAlgError where a pivot is zero. */
static PyObject *solved_here(npy_intp da[2], int with_b, int kb, npy_intp db[2], wbc_view_t a, wbc_view_t b)
{
  PyObject       *out = NULL;
  const int      dim = (int)da[0];
  const int      nrhs = (with_b == 0) ? dim : ((kb == 1) ? 1 : (int)db[1]);
  npy_intp       wd[1] = {((npy_intp)dim * dim) + 1};
  npy_intp       dims[2] = {(npy_intp)dim, (npy_intp)nrhs};
  PyArrayObject *x = made(((with_b != 0) && (kb == 1)) ? 1 : 2, dims);
  PyArrayObject *work = (x != NULL) ? made(1, wd) : NULL;

  if ((work != NULL) && (wbc_fx_solve(a, b, dim, nrhs, quick_arr_f64(x), quick_arr_f64(work)) == 0))
  {
    out = quick_arr_as_obj(x);
    x = NULL;
  }
  else if (work != NULL)
  {
    PyErr_SetString(unsolvable, "Singular matrix");
  }
  else
  {
    /* no memory: its error set */
  }
  Py_XDECREF(work);
  Py_XDECREF(x);
  return out;
}

/* A square a and a right side b - NULL the identity - solved (`wbc_fx_solve`): x; numpy's LinAlgError where a pivot is
 * zero. */
static PyObject *solved(PyObject *const *args, Py_ssize_t n, const char *name, int with_b)
{
  wbc_view_t a;
  wbc_view_t b = {NULL, 0, 0};
  npy_intp   da[2];
  npy_intp   db[2] = {0, 0};
  const int  ka = (n == (with_b + 1)) ? taken(args[0], &a, da) : 0;
  const int  kb = ((ka == BQ_MATRIX) && (with_b != 0)) ? taken(args[1], &b, db) : BQ_MATRIX;
  PyObject  *out = NULL;

  if ((ka == BQ_MATRIX) && (kb != 0) && (da[0] == da[1]) && ((with_b == 0) || (db[0] == da[0])))
  {
    out = solved_here(da, with_b, kb, db, a, b);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : elsewhere(name, args, n);
  }
  return out;
}

static PyObject *bq_solve(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  return solved(args, n, "solve", 1);
}

static PyObject *bq_inv(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  return solved(args, n, "inv", 0);
}

/* The factor by `wbc_fx_potrf` into a new array: numpy's LinAlgError where a pivot is not positive. */
static PyObject *cholesky_here(npy_intp da[2], wbc_view_t a)
{
  PyObject       *out = NULL;
  npy_intp       dims[2] = {da[0], da[0]};
  npy_intp       wd[1] = {da[0] + 1};
  PyArrayObject *x = made(2, dims);
  PyArrayObject *work = (x != NULL) ? made(1, wd) : NULL;

  if ((work != NULL) && (wbc_fx_potrf(a, (int)da[0], quick_arr_f64(x), quick_arr_f64(work)) == 0))
  {
    out = quick_arr_as_obj(x);
    x = NULL;
  }
  else if (work != NULL)
  {
    PyErr_SetString(unsolvable, "Matrix is not positive definite");
  }
  else
  {
    /* no memory: its error set */
  }
  Py_XDECREF(work);
  Py_XDECREF(x);
  return out;
}

/* The lower factor of a square a's lower triangle (`wbc_fx_potrf`); numpy's LinAlgError where a pivot is not
 * positive. */
static PyObject *bq_cholesky(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  wbc_view_t a;
  npy_intp   da[2];
  const int  ka = (n == 1) ? taken(args[0], &a, da) : 0;
  PyObject  *out = NULL;

  (void)self;
  if ((ka == BQ_MATRIX) && (da[0] == da[1]))
  {
    out = cholesky_here(da, a);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : elsewhere("cholesky", args, n);
  }
  return out;
}

/* The norm of the view `a`, numpy's float64: NULL with an error. */
static PyObject *norm_here(int ka, npy_intp da[2], wbc_view_t *a)
{
  PyObject *out = NULL;
  const npy_intp rows = (ka == 1) ? 1 : da[0];
  const npy_intp cols = (ka == 1) ? da[0] : da[1];
  const ptrdiff_t step = (ka == 1) ? a->s0 : a->s1;
  double          acc = 0.0;

  for (npy_intp i = 0; i < rows; i++)
  {
    const double *ri = &a->at[(ptrdiff_t)i * a->s0];

    for (npy_intp j = 0; j < cols; j++)
    {
      acc = acc + (ri[(ptrdiff_t)j * step] * ri[(ptrdiff_t)j * step]);
    }
  }
  acc = sqrt(acc);
  PyArray_Descr *f64 = PyArray_DescrFromType(NPY_DOUBLE);

  if (f64 != NULL)
  {
    out = PyArray_Scalar(&acc, f64, NULL);
    Py_DECREF(f64);
  }
  return out;
}

/* np.linalg.norm(x) of no axis: the square root of the sum from zero of x's squares in C's order, numpy's float64. */
static PyObject *bq_norm(PyObject *self, PyObject *x)
{
  wbc_view_t a;
  npy_intp   da[2];
  const int  ka = taken(x, &a, da);
  PyObject  *out = NULL;

  (void)self;
  if (ka != 0)
  {
    out = norm_here(ka, da, &a);
  }
  else
  {
    PyObject *one[1] = {x};

    out = (PyErr_Occurred() != NULL) ? NULL : elsewhere("norm", one, 1);
  }
  return out;
}

/* An einsum's letters at most - its output's and its summed -, and its operands. */
#define EIN_LETTERS 8
#define EIN_OPS     3

/* An einsum laid: its operands, the output's letters then the summed ones (in the order they first stand), each one's
 * size, and each operand's element stride along it (0 where it has it not). */
typedef struct
{
  int           nops;
  int           nout;
  int           nall;
  char          letters[EIN_LETTERS];
  npy_intp      dims[EIN_LETTERS];
  ptrdiff_t     st[EIN_OPS][EIN_LETTERS];
  const double *at[EIN_OPS];
} ein_t;

/* Letter c's place among e's, laid at the end where it is new: -1 past EIN_LETTERS. */
static int lettered(ein_t *e, char c)
{
  int at = -1;

  for (int i = 0; (i < e->nall) && (at < 0); i++)
  {
    at = (e->letters[i] == c) ? i : at;
  }
  if ((at < 0) && (e->nall < EIN_LETTERS))
  {
    at = e->nall;
    e->letters[at] = c;
    e->dims[at] = -1;
    e->nall++;
  }
  return at;
}

/* Whether c is a letter numpy's einsum names an axis by. */
static int letter(char c)
{
  return (((c >= 'a') && (c <= 'z')) || ((c >= 'A') && (c <= 'Z'))) ? 1 : 0;
}

/* Where `spec`'s "->" stands: its index, -1 where it has none. */
static int arrowed(const char *spec)
{
  int arrow = -1;

  for (int i = 0; spec[i] != '\0'; i++)
  {
    arrow = ((arrow < 0) && (spec[i] == '-') && (spec[i + 1] == '>')) ? i : arrow;
  }
  return arrow;
}

/* The output's letters of `spec` (after its "->" at `arrow`) laid first: 1, else 0 (none, a repeat, past
 * EIN_LETTERS). */
static int ein_out(ein_t *e, const char *spec, int arrow)
{
  int ok = (arrow >= 0) ? 1 : 0;

  for (int i = arrow + 2; (ok != 0) && (spec[i] != '\0'); i++)
  {
    const int before = e->nall;

    ok = ((letter(spec[i]) != 0) && (lettered(e, spec[i]) == before) && (e->nall > before)) ? 1 : 0;
  }
  e->nout = e->nall;
  return ok;
}

/* Operand q's letters (spec's from..to-1), its axes' sizes and strides laid onto e's (`lettered`): 1, else 0 - not a
 * float64 array of those many axes, a letter repeated in it, a size another operand gives it otherwise, a stride of
 * part elements. */
static int ein_operand(ein_t *e, int q, const char *spec, int from, int to, PyObject *x)
{
  const int      nd = to - from;
  PyArrayObject *a = quick_as_arr(x);
  int            seen[EIN_LETTERS] = {0};
  int            ok = ((quick_arr_is_f64_exact(x) != 0) && (PyArray_NDIM(a) == nd)) ? 1 : 0;

  for (int i = 0; (i < nd) && (ok != 0); i++)
  {
    const int      at = (letter(spec[from + i]) != 0) ? lettered(e, spec[from + i]) : -1;
    const npy_intp size = (ok != 0) ? PyArray_DIM(a, i) : 0;
    const npy_intp bytes = (ok != 0) ? PyArray_STRIDE(a, i) : 0;

    ok = ((at >= 0) && ((e->dims[at] < 0) || (e->dims[at] == size)) && ((bytes % (npy_intp)sizeof(double)) == 0))
           ? 1 : 0;
    if (ok != 0)
    {
      ok = (seen[at] == 0) ? 1 : 0;
      seen[at] = 1;
      e->dims[at] = size;
      e->st[q][at] = (ptrdiff_t)(bytes / (npy_intp)sizeof(double));
    }
  }
  e->at[q] = (ok != 0) ? quick_arr_cf64(a) : NULL;
  return ok;
}

/* `spec` and its operands laid (`ein_out`, `ein_operand`): 1 where C takes them, a letter summed among them. */
static int ein_laid(ein_t *e, const char *spec, PyObject *const *ops, int nops)
{
  const int arrow = arrowed(spec);
  int       from = 0;
  int       ok = ((nops >= 1) && (nops <= EIN_OPS) && (ein_out(e, spec, arrow) != 0)) ? 1 : 0;

  e->nops = nops;
  for (int q = 0; (q < nops) && (ok != 0); q++)
  {
    int to = from;

    while ((to < arrow) && (spec[to] != ','))
    {
      to++;
    }
    ok = ein_operand(e, q, spec, from, to, ops[q]);
    from = (to < arrow) ? (to + 1) : to;
  }
  for (int d = 0; (d < e->nall) && (ok != 0); d++)
  {
    ok = (e->dims[d] >= 0) ? 1 : 0;
  }
  return ((ok != 0) && (from == arrow) && (e->nall > e->nout)) ? 1 : 0;
}

/* The odometer over letters from..to-1 a step on, the last fastest: each operand's place moved by its stride, a letter
 * past its size taken back to its start and the one before it on. */
static void ein_odometer(const ein_t *e, npy_intp *at, ptrdiff_t *off, int from, int to)
{
  int carry = 1;

  for (int d = to - 1; (d >= from) && (carry != 0); d--)
  {
    at[d]++;
    carry = (at[d] >= e->dims[d]) ? 1 : 0;
    for (int q = 0; q < e->nops; q++)
    {
      off[q] += e->st[q][d] - ((carry != 0) ? (e->st[q][d] * (ptrdiff_t)e->dims[d]) : 0);
    }
    at[d] = (carry != 0) ? 0 : at[d];
  }
}

/* Each output's sum from zero over the summed letters' elements in C's order, its operands' products left to right,
 * into `o` (C-ordered over the output's letters): odometers over both, each operand's place moved by its strides. */
static void ein_summed(const ein_t *e, double *restrict o)
{
  npy_intp  at[EIN_LETTERS] = {0};
  ptrdiff_t base[EIN_OPS] = {0};
  npy_intp  outputs = 1;
  npy_intp  terms = 1;

  for (int d = 0; d < e->nall; d++)
  {
    outputs *= (d < e->nout) ? e->dims[d] : 1;
    terms *= (d < e->nout) ? 1 : e->dims[d];
  }
  for (npy_intp p = 0; p < outputs; p++)
  {
    ptrdiff_t off[EIN_OPS] = {base[0], base[1], base[2]};
    double    acc = 0.0;

    for (npy_intp k = 0; k < terms; k++)
    {
      double term = e->at[0][off[0]];

      for (int q = 1; q < e->nops; q++)
      {
        term = term * e->at[q][off[q]];
      }
      acc = acc + term;
      ein_odometer(e, at, off, e->nout, e->nall);
    }
    o[p] = acc;
    ein_odometer(e, at, base, 0, e->nout);
  }
}

/* Python's einsum called on the arguments: NULL with an error. */
static PyObject *einsum_elsewhere(Py_ssize_t n, PyObject *const *args)
{
  PyObject *out = NULL;
  PyObject *tuple = PyTuple_New(n + 1);

  if (tuple != NULL)
  {
    PyTuple_SET_ITEM(tuple, 0, PyUnicode_FromString("einsum"));
    for (Py_ssize_t i = 0; i < n; i++)
    {
      PyTuple_SET_ITEM(tuple, i + 1, Py_NewRef(args[i]));
    }
    out = PyObject_Call(other, tuple, NULL);
    Py_DECREF(tuple);
  }
  return out;
}

/* The laid sum `e` into a new array of its output's shape: NULL with an error. */
static PyObject *einsum_here(ein_t *e)
{
  PyArrayObject *o = made(e->nout, e->dims);

  if (o != NULL)
  {
    ein_summed(e, quick_arr_f64(o));
  }
  return quick_arr_as_obj(o);
}

/* np.einsum of whole letters: `spec` and up to EIN_OPS float64 arrays (`ein_laid`) into a new array of the output's
 * letters (`ein_summed`); else Python's way. */
static PyObject *bq_einsum(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  const char *spec = ((n >= 2) && (PyUnicode_Check(args[0]) != 0)) ? PyUnicode_AsUTF8(args[0]) : NULL;
  ein_t       e = {0};
  PyObject   *out = NULL;

  (void)self;
  if ((spec != NULL) && (ein_laid(&e, spec, &args[1], (int)(n - 1)) != 0))
  {
    out = einsum_here(&e);
  }
  else if ((PyErr_Occurred() == NULL) && (other != NULL))
  {
    out = einsum_elsewhere(n, args);
  }
  else if (PyErr_Occurred() == NULL)
  {
    (void)PyErr_Format(PyExc_TypeError, "einsum: a spec and float64 arrays (no other way laid)");
  }
  else
  {
    /* its error set */
  }
  return out;
}

PyMODINIT_FUNC PyInit__blas_quick(void)
{
  static PyMethodDef methods[] = {
    {"laid", laid, METH_O, "laid(other): other(name, *args), Python's way with what C does not take."},
    {"mm", (PyCFunction)(void (*)(void))bq_mm, METH_FASTCALL, "mm(a, b): a @ b in wbc_fixed's order; else Python's."},
    {"solve", (PyCFunction)(void (*)(void))bq_solve, METH_FASTCALL,
     "solve(a, b): a's LU in wbc_fixed's order, numpy's LinAlgError at a pivot of zero; else Python's."},
    {"inv", (PyCFunction)(void (*)(void))bq_inv, METH_FASTCALL,
     "inv(a): a's solve against the identity, numpy's LinAlgError at a pivot of zero; else Python's."},
    {"cholesky", (PyCFunction)(void (*)(void))bq_cholesky, METH_FASTCALL,
     "cholesky(a): the lower factor in wbc_fixed's order, numpy's LinAlgError at a pivot not positive; else Python's."},
    {"norm", bq_norm, METH_O, "norm(x): the square root of x's dot with itself in C's order; else Python's."},
    {"einsum", (PyCFunction)(void (*)(void))bq_einsum, METH_FASTCALL,
     "einsum(spec, *ops): each output's terms summed from zero in the summed letters' order; else Python's."},
    {NULL, NULL, 0, NULL}};
  static struct PyModuleDef blas_quick = {PyModuleDef_HEAD_INIT, "_blas_quick",
                                          "The robot's own products and solves (tools.cores.blas_quick).", -1, methods,
                                          NULL, NULL, NULL, NULL};
  PyObject *module = NULL;
  PyObject *linalg = (_import_array() >= 0) ? PyImport_ImportModule("numpy.linalg") : NULL;

  unsolvable = (linalg != NULL) ? PyObject_GetAttrString(linalg, "LinAlgError") : NULL;
  Py_XDECREF(linalg);
  if (unsolvable != NULL)
  {
    module = PyModule_Create(&blas_quick);
  }
  else
  {
    PyErr_Print();
    PyErr_SetString(PyExc_ImportError, "numpy's multiarray or its linalg failed to import");
  }
  if ((module != NULL) && (PyModule_AddFunctions(module, bq_solved) != 0))
  {
    Py_CLEAR(module);
  }
  return module;
}
