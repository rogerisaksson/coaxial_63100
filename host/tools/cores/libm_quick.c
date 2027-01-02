/** libm_quick.c - the robot's own libm (wbc_libm.h) as an extension of this interpreter (tools.cores.libm_quick): a
 * number - a float, numpy's float64, an int - a call inlined, an array of float64 its run in C's order (wbc_libm.c: a
 * few a call each, more in vector lanes) into a new array of its shape - a strided one copied so first -, anything
 * else handed to Python's (`laid`'s other: an array of another type, two to broadcast). The same bits each way. The
 * host's alone. */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#define NPY_NO_DEPRECATED_API NPY_2_0_API_VERSION
#include <numpy/arrayobject.h>

#include "quick_abi.h"
#include "wbc_libm_arc.h"

#include <stdint.h>

PyMODINIT_FUNC PyInit__libm_quick(void);

typedef void (*run1_t)(const double *restrict x, double *restrict y, int32_t n);
typedef void (*run2_t)(const double *restrict a, const double *restrict b, double *restrict y, int32_t n);

/* other(name, *args): Python's way with what is neither a float nor an array laid (`laid`). */
static PyObject *other;

static PyObject *laid(PyObject *self, PyObject *given)
{
  (void)self;
  Py_XSETREF(other, Py_NewRef(given));
  Py_RETURN_NONE;
}

/* `x` as a double: 1 a float (numpy's float64 is one) or an int itself, 0 neither, -1 an int past a double (its
 * error set). */
static int number(PyObject *x, double *v)
{
  int is = 0;

  if (PyFloat_Check(x) != 0)
  {
    *v = PyFloat_AS_DOUBLE(x);
    is = 1;
  }
  else if (PyLong_CheckExact(x) != 0)
  {
    *v = PyLong_AsDouble(x);
    is = ((*v == -1.0) && (PyErr_Occurred() != NULL)) ? -1 : 1;
  }
  else
  {
    /* neither a float nor an int */
  }
  return is;
}

/* Whether `x` is an ndarray itself of native float64, of a dimension and more and an int32 of elements. */
static int float64_array(PyObject *x)
{
  PyArrayObject *a = quick_as_arr(x);

  return (quick_arr_is_f64_exact(x) != 0) && (PyArray_NDIM(a) > 0) && (PyArray_SIZE(a) <= INT32_MAX);
}

/* Whether `x` is a float64 array (`float64_array`) in C's order. */
static int laid_array(PyObject *x)
{
  return (float64_array(x) != 0) && PyArray_IS_C_CONTIGUOUS(quick_as_arr(x));
}

/* `x` as C runs it, a new reference: itself where laid, a float64 array strided - a column's view, a transpose's rows -
 * copied in C's order, as Python's way laid it (`np.ascontiguousarray`: 37 us a call there, 571 a second of the
 * robot's bed rest); NULL where it is neither - no error set - or its copy's error. */
static PyArrayObject *ordered(PyObject *x)
{
  PyArrayObject *out = NULL;

  if (laid_array(x) != 0)
  {
    out = quick_as_arr(Py_NewRef(x));
  }
  else if (float64_array(x) != 0)
  {
    out = quick_arr_copy_c(x);
  }
  else
  {
    /* neither: no error set */
  }
  return out;
}

/* A new float64 array of `a`'s shape, or NULL. */
static PyArrayObject *shaped(PyArrayObject *a)
{
  return quick_as_arr(PyArray_SimpleNew(PyArray_NDIM(a), PyArray_DIMS(a), NPY_DOUBLE));
}

static PyObject *elsewhere(const char *name, PyObject *x, PyObject *y)
{
  PyObject *out = NULL;

  if (other != NULL)
  {
    out = (y == NULL) ? PyObject_CallFunction(other, "sO", name, x) : PyObject_CallFunction(other, "sOO", name, x, y);
  }
  else
  {
    (void)PyErr_Format(PyExc_TypeError, "%s: a float or a float64 array laid in C's order (no other way laid)", name);
  }
  return out;
}

/* The run over the array `a`, let go here, into a new one of its shape: NULL with an error. */
static PyObject *run_ordered(PyArrayObject *a, run1_t run)
{
  PyArrayObject *made = shaped(a);

  if (made != NULL)
  {
    run(quick_arr_cf64(a), quick_arr_f64(made), (int32_t)PyArray_SIZE(a));
  }
  Py_DECREF(a);
  return quick_arr_as_obj(made);
}

/* A run of one over `x` (`ordered`), its error, or Python's way's where C takes it not. */
static PyObject *run_one(run1_t run, const char *name, PyObject *x)
{
  PyArrayObject *a = ordered(x);
  PyObject      *out;

  if (a != NULL)
  {
    out = run_ordered(a, run);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : elsewhere(name, x, NULL);
  }
  return out;
}

/* A number's own call (`own`, inlined), else a run of one (`run_one`); NULL, its error set, where an int is past a
 * double. */
static inline PyObject *one(double (*own)(double), run1_t run, const char *name, PyObject *x)
{
  double    v;
  const int is = number(x, &v);
  PyObject *out;

  if (is != 0)
  {
    out = (is < 0) ? NULL : PyFloat_FromDouble(own(v));
  }
  else
  {
    out = run_one(run, name, x);
  }
  return out;
}

static PyObject *lq_sin(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_sin, wbc_libm_sin, "sin", x);
}

static PyObject *lq_cos(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_cos, wbc_libm_cos, "cos", x);
}

static PyObject *lq_tan(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_tan, wbc_libm_tan, "tan", x);
}

static PyObject *lq_exp(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_exp, wbc_libm_exp, "exp", x);
}

static PyObject *lq_expm1(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_expm1, wbc_libm_expm1, "expm1", x);
}

static PyObject *lq_log(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_log, wbc_libm_log, "log", x);
}

static PyObject *lq_arctan(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_arctan, wbc_libm_arctan, "arctan", x);
}

static PyObject *lq_arcsin(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_arcsin, wbc_libm_arcsin, "arcsin", x);
}

static PyObject *lq_arccos(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_arccos, wbc_libm_arccos, "arccos", x);
}

static PyObject *lq_tanh(PyObject *self, PyObject *x)
{
  (void)self;
  return one(wbc_tanh, wbc_libm_tanh, "tanh", x);
}

/* (sines, cosines) of the array `a`, let go here: NULL with an error. */
static PyObject *sincos_ordered(PyArrayObject *a)
{
  PyObject      *out = NULL;
  PyArrayObject *sines = shaped(a);
  PyArrayObject *cosines = (sines != NULL) ? shaped(a) : NULL;

  if ((sines != NULL) && (cosines != NULL))
  {
    wbc_libm_sincos(quick_arr_cf64(a), quick_arr_f64(sines),
                    quick_arr_f64(cosines), (int32_t)PyArray_SIZE(a));
    Py_DECREF(a);
    out = Py_BuildValue("(NN)", sines, cosines);
  }
  else
  {
    Py_DECREF(a);
    Py_XDECREF(sines);
    Py_XDECREF(cosines);
  }
  return out;
}

/* An array's sines and cosines, Python's way where C takes it not: NULL with an error. */
static PyObject *sincos_run(PyObject *x)
{
  PyObject *out = NULL;
  PyArrayObject *a = ordered(x);

  if (a != NULL)
  {
    out = sincos_ordered(a);
  }
  else
  {
    out = (PyErr_Occurred() != NULL) ? NULL : elsewhere("sincos", x, NULL);
  }
  return out;
}

static PyObject *lq_sincos(PyObject *self, PyObject *x)
{
  double    v;
  const int is = number(x, &v);
  PyObject *out = NULL;

  (void)self;
  if (is > 0)
  {
    double s;
    double c;

    wbc_sincos(v, &s, &c);
    out = Py_BuildValue("(dd)", s, c);
  }
  else if (is == 0)
  {
    out = sincos_run(x);
  }
  else
  {
    /* an int past a double: its error set */
  }
  return out;
}

/* Whether two laid arrays are of one shape. */
static int alike(PyArrayObject *a, PyArrayObject *b)
{
  return quick_arr_same_shape(a, b);
}

/* An array of `like`'s shape, `v` everywhere: NULL with an error. */
static PyArrayObject *spread_number(PyArrayObject *like, double v)
{
  PyArrayObject *out = shaped(like);

  if (out != NULL)
  {
    double        *to = quick_arr_f64(out);
    const npy_intp n = PyArray_SIZE(out);

    for (npy_intp i = 0; i < n; i++)
    {
      to[i] = v;
    }
  }
  return out;
}

/* `x` as C runs it (`ordered`), a number spread to `like`'s shape (each a new reference); NULL where it is neither -
 * no error set - or its error. */
static PyArrayObject *spread(PyObject *x, PyArrayObject *like)
{
  double         v;
  PyArrayObject *out = ordered(x);

  if ((out == NULL) && (PyErr_Occurred() == NULL) && (number(x, &v) > 0))
  {
    out = spread_number(like, v);
  }
  return out;
}

/* The run over two arrays of one shape into a new one: NULL with an error. */
static PyArrayObject *ran_alike(PyArrayObject *like, run2_t run, PyArrayObject *a, PyArrayObject *b)
{
  PyArrayObject *out = shaped(like);

  if (out != NULL)
  {
    run(quick_arr_cf64(a), quick_arr_cf64(b), quick_arr_f64(out),
        (int32_t)PyArray_SIZE(like));
  }
  return out;
}

/* The run over `x` and `y`, each spread to `like`'s shape: NULL where one is not to be, or with an error. */
static PyArrayObject *run_spread(PyObject *x, PyArrayObject *like, PyObject *y, run2_t run)
{
  PyArrayObject *out = NULL;
  PyArrayObject *a = spread(x, like);
  PyArrayObject *b = (a != NULL) ? spread(y, like) : NULL;

  if ((a != NULL) && (b != NULL) && (alike(a, b) != 0))
  {
    out = ran_alike(like, run, a, b);
  }
  Py_XDECREF(a);
  Py_XDECREF(b);
  return out;
}

/* A run of two: float64 arrays of one shape, or one and a number beside it, each as C runs it (`spread`); NULL with no
 * error where it takes neither. */
static PyObject *run_two(run2_t run, PyObject *x, PyObject *y)
{
  PyArrayObject *like = (float64_array(x) != 0) ? quick_as_arr(x) : ((float64_array(y) != 0) ? quick_as_arr(y) : NULL);
  PyArrayObject *out = NULL;

  if (like != NULL)
  {
    out = run_spread(x, like, y, run);
  }
  return quick_arr_as_obj(out);
}

/* Two numbers' own call, else a run of two, else Python's way: NULL with an error. */
static inline PyObject *two_given(PyObject *const *args, double (*own)(double, double), run2_t run, const char *name)
{
  PyObject *out = NULL;
  double v = 0.0;
  double w = 0.0;
  int    is = number(args[0], &v);

  is = (is > 0) ? number(args[1], &w) : is;
  if (is != 0)
  {
    out = (is < 0) ? NULL : PyFloat_FromDouble(own(v, w));
  }
  else
  {
    PyObject *got = run_two(run, args[0], args[1]);

    out = ((got != NULL) || (PyErr_Occurred() != NULL)) ? got : elsewhere(name, args[0], args[1]);
  }
  return out;
}

/* Two numbers' own call (`own`, inlined), else a run of two (`run_two`), else Python's way; NULL, its error set,
 * where an int is past a double or the arguments are not two (`usage` told). */
static inline PyObject *two(double (*own)(double, double), run2_t run, const char *name, const char *usage,
                            PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  if (n == 2)
  {
    out = two_given(args, own, run, name);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, usage);
  }
  return out;
}

static PyObject *lq_arctan2(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  return two(wbc_arctan2, wbc_libm_arctan2, "arctan2", "arctan2(a, b)", args, n);
}

static PyObject *lq_hypot(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  return two(wbc_hypot, wbc_libm_hypot, "hypot", "hypot(a, b)", args, n);
}

static PyObject *lq_power(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  return two(wbc_power, wbc_libm_power, "power", "power(a, b)", args, n);
}

/* libm's own C names for a library that calls them through its imports (MuJoCo's: machine.libm_bound) - the robot's in
 * their place, one set of bits on every system */
static double mj_sin(double x)
{
  return wbc_sin(x);
}

static double mj_cos(double x)
{
  return wbc_cos(x);
}

static double mj_tan(double x)
{
  return wbc_tan(x);
}

static double mj_asin(double x)
{
  return wbc_arcsin(x);
}

static double mj_acos(double x)
{
  return wbc_arccos(x);
}

static double mj_atan2(double y, double x)
{
  return wbc_arctan2(y, x);
}

static double mj_exp(double x)
{
  return wbc_exp(x);
}

static double mj_log(double x)
{
  return wbc_log(x);
}

static double mj_pow(double x, double y)
{
  return wbc_power(x, y);
}

static PyObject *addresses(PyObject *self, PyObject *noargs)
{
  (void)self;
  (void)noargs;
  return Py_BuildValue("{s:K,s:K,s:K,s:K,s:K,s:K,s:K,s:K,s:K}", "sin", (unsigned long long)(uintptr_t)&mj_sin, "cos",
                       (unsigned long long)(uintptr_t)&mj_cos, "tan", (unsigned long long)(uintptr_t)&mj_tan, "asin",
                       (unsigned long long)(uintptr_t)&mj_asin, "acos", (unsigned long long)(uintptr_t)&mj_acos,
                       "atan2", (unsigned long long)(uintptr_t)&mj_atan2, "exp", (unsigned long long)(uintptr_t)&mj_exp,
                       "log", (unsigned long long)(uintptr_t)&mj_log, "pow", (unsigned long long)(uintptr_t)&mj_pow);
}

PyMODINIT_FUNC PyInit__libm_quick(void)
{
  static PyMethodDef methods[] = {
    {"laid", laid, METH_O, "laid(other): other(name, *args), Python's way with what C does not take."},
    {"addresses", addresses, METH_NOARGS, "addresses(): {libm name: the robot's own function's address}, a C library's."},
    {"sin", lq_sin, METH_O, "sin(x): wbc_libm's, a float or an array laid; else Python's."},
    {"cos", lq_cos, METH_O, "cos(x): wbc_libm's, a float or an array laid; else Python's."},
    {"tan", lq_tan, METH_O, "tan(x): wbc_libm's, a float or an array laid; else Python's."},
    {"sincos", lq_sincos, METH_O, "sincos(x): wbc_libm's, a float or an array laid; else Python's."},
    {"exp", lq_exp, METH_O, "exp(x): wbc_libm's, a float or an array laid; else Python's."},
    {"expm1", lq_expm1, METH_O, "expm1(x): wbc_libm's, a float or an array laid; else Python's."},
    {"log", lq_log, METH_O, "log(x): wbc_libm's, a float or an array laid; else Python's."},
    {"arctan", lq_arctan, METH_O, "arctan(x): wbc_libm's, a float or an array laid; else Python's."},
    {"arcsin", lq_arcsin, METH_O, "arcsin(x): wbc_libm's, a float or an array laid; else Python's."},
    {"arccos", lq_arccos, METH_O, "arccos(x): wbc_libm's, a float or an array laid; else Python's."},
    {"tanh", lq_tanh, METH_O, "tanh(x): wbc_libm's, a float or an array laid; else Python's."},
    {"arctan2", (PyCFunction)(void (*)(void))lq_arctan2, METH_FASTCALL,
     "arctan2(a, b): wbc_libm's, floats or arrays laid alike."},
    {"hypot", (PyCFunction)(void (*)(void))lq_hypot, METH_FASTCALL,
     "hypot(a, b): wbc_libm's, floats or arrays laid alike."},
    {"power", (PyCFunction)(void (*)(void))lq_power, METH_FASTCALL,
     "power(a, b): wbc_libm's, floats or arrays laid alike."},
    {NULL, NULL, 0, NULL}};
  static struct PyModuleDef libm_quick = {PyModuleDef_HEAD_INIT, "_libm_quick",
                                          "The robot's own libm, a float or an array a call (tools.cores.libm_quick).",
                                          -1, methods, NULL, NULL, NULL, NULL};
  PyObject *module = NULL;

  if (_import_array() >= 0)
  {
    module = PyModule_Create(&libm_quick);
  }
  else
  {
    PyErr_Print();
    PyErr_SetString(PyExc_ImportError, "numpy._core.multiarray failed to import");
  }
  return module;
}
