/** quick_step.c - the robot's step's ask and senses laid into its struct, its C called and its answer made in one C call
 * (tools.cores.step's `_stepped`): its pointed write, the robot's contacts, the ask's fields as numpy's assignments set
 * them (its defaults `_stepped`'s), the call - the interpreter let go, as ctypes lets it go - and its dict, the same
 * objects; a sensing not the robot's compiled sensing's last, a value of another kind or layout its miss, Python's path
 * then. The host's alone. */
#define NO_IMPORT_ARRAY
#include "quick_step.h"
#include <numpy/arrayscalars.h>

#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

static PyObject *K[KEYS];

/* Field `f` of the struct's memory, at its offset, as the type the step's C lays there. */
static inline int *fi(const step_t *t, int f)
{
  return quick_slot_int(t->k, (size_t)t->off[f]);
}

static inline double *fd(const step_t *t, int f)
{
  return quick_slot_f64(t->k, (size_t)t->off[f]);
}

int *quick_step_fi(const step_t *t, int f)
{
  return fi(t, f);
}

double *quick_step_fd(const step_t *t, int f)
{
  return fd(t, f);
}

static inline void **fp(const step_t *t, int f)
{
  return (void **)&t->k[t->off[f]];
}

/* A stepper let go: its references and its memory. */
static void freed(step_t *t)
{
  Py_XDECREF(t->keys);
  Py_XDECREF(t->miss);
  Py_XDECREF(t->singular);
  PyMem_Free(t->spread);
  PyMem_Free(t);
}

static void dropped(PyObject *capsule)
{
  step_t *t = quick_capsule_step(capsule);

  if (t != NULL)
  {
    freed(t);
  }
}

/* Whether `o` is an ndarray of native float64, C-contiguous and aligned, with at least `min_elems`. */
static bool is_f64(PyObject *o, npy_intp min_elems)
{
  return (o != NULL) && PyArray_Check(o) && (PyArray_TYPE(quick_as_arr(o)) == (int)NPY_DOUBLE)
         && PyArray_IS_C_CONTIGUOUS(quick_as_arr(o)) && PyArray_ISALIGNED(quick_as_arr(o))
         && PyArray_ISNOTSWAPPED(quick_as_arr(o)) && (PyArray_SIZE(quick_as_arr(o)) >= min_elems);
}

/* An ndarray of native float64, C-contiguous and aligned with at least `min_elems`: its data; else NULL. */
static double *f64(PyObject *o, npy_intp min_elems)
{
  return is_f64(o, min_elems) ? quick_arr_f64(quick_as_arr(o)) : NULL;
}

/* An error set by a read that found none: cleared, and false; true where none is set. */
static bool unspoilt(void)
{
  const bool ok = PyErr_Occurred() == NULL;

  if (!ok)
  {
    PyErr_Clear();
  }
  return ok;
}

/* `o` as float() reads it where it is a number - Python's, numpy's or a 0-d array -: true; else false, no error set. */
static bool real(PyObject *o, double *x)
{
  const bool number = (o != NULL)
                      && (PyFloat_Check(o) || PyLong_Check(o) || PyArray_IsScalar(o, Number) || PyArray_IsScalar(o, Bool)
                          || (PyArray_Check(o) && (PyArray_NDIM(quick_as_arr(o)) == 0)));

  if (number)
  {
    *x = PyFloat_AsDouble(o);
  }
  return number && ((*x != -1.0) || unspoilt());
}

/* Whether an array is laid as `n` doubles are, (n / cols, cols) where `cols`. */
static bool laid_as(PyArrayObject *a, Py_ssize_t n, Py_ssize_t cols)
{
  const npy_intp *dims = PyArray_DIMS(a);

  return (cols != 0) ? ((PyArray_NDIM(a) == 2) && (dims[0] == (n / cols)) && (dims[1] == cols))
                     : ((PyArray_NDIM(a) == 1) && (dims[0] == n));
}

/* `o` into the n doubles at `d` as numpy's `d[:] = o` sets them, `d` laid (n / cols, cols) where `cols`: an ndarray of
 * float64 of that shape, a number everywhere, a sequence of n numbers where `d` is flat; else false. */
static bool fill(PyObject *o, double *d, Py_ssize_t n, Py_ssize_t cols)
{
  const bool    array = (o != NULL) && PyArray_Check(o) && (PyArray_NDIM(quick_as_arr(o)) > 0);
  const double *src = (array && laid_as(quick_as_arr(o), n, cols)) ? f64(o, n) : NULL;
  double        x;
  bool          done = src != NULL;

  if (done)
  {
    (void)memcpy(d, src, (size_t)n * sizeof(double));
  }
  else if (array)
  {
    /* an array laid otherwise, or of other numbers */
  }
  else if (real(o, &x))
  {
    for (Py_ssize_t i = 0; i < n; i++)
    {
      d[i] = x;
    }
    done = true;
  }
  else
  {
    done = (cols == 0) && (o != NULL) && (PyTuple_Check(o) || PyList_Check(o)) && (PySequence_Fast_GET_SIZE(o) == n);
    for (Py_ssize_t i = 0; done && (i < n); i++)
    {
      done = real(PySequence_Fast_GET_ITEM(o, i), &d[i]);
    }
  }
  return done;
}

bool quick_step_real(PyObject *o, double *x)
{
  return real(o, x);
}

bool quick_step_fill(PyObject *o, double *d, Py_ssize_t n, Py_ssize_t cols)
{
  return fill(o, d, n, cols);
}

/* An integer as int() takes it (Python's or numpy's): true; else false, no error set. */
static bool whole(PyObject *o, int *d)
{
  const bool integer = (o != NULL) && (PyLong_Check(o) || PyArray_IsScalar(o, Integer));
  const long v = integer ? PyLong_AsLong(o) : 0;
  const bool is = integer && ((v != -1) || unspoilt()) && (v >= INT_MIN) && (v <= INT_MAX);

  if (is)
  {
    *d = (int)v;
  }
  return is;
}

/* `d`'s value for key `k` (borrowed), NULL where it has none - an error raised by the lookup cleared, `*bad` set. */
static PyObject *got(PyObject *d, int k, bool *bad)
{
  PyObject *v = PyDict_GetItemWithError(d, K[k]);

  if ((v == NULL) && (PyErr_Occurred() != NULL))
  {
    PyErr_Clear();
    *bad = true;
  }
  return v;
}

PyObject *quick_step_got(PyObject *d, int k, bool *bad)
{
  return got(d, k, bad);
}

/* A derate, lo or hi (`_spread`): an ndarray of nd float64 pointed at, a number broadcast into `buf`; else NULL. */
static double *spread(PyObject *o, double *buf, Py_ssize_t nd, double none)
{
  double  x = none;
  double *at = NULL;

  if ((o != NULL) && PyArray_Check(o) && (PyArray_NDIM(quick_as_arr(o)) == 1))
  {
    at = (PyArray_DIMS(quick_as_arr(o))[0] == nd) ? f64(o, nd) : NULL;
  }
  else if ((o == NULL) || real(o, &x))
  {
    for (Py_ssize_t i = 0; i < nd; i++)
    {
      buf[i] = x;
    }
    at = buf;
  }
  else
  {
    /* a value no number: not as laid */
  }
  return at;
}

/* Whether the last sensed pair and the placed pair are as laid: (a dict, a base) and (the sensed's own C, an
 * array). */
static bool placed_at(PyObject *last, const PyObject *c, PyObject *placed)
{
  return PyTuple_Check(last) && (PyTuple_GET_SIZE(last) == 2) && PyDict_Check(PyTuple_GET_ITEM(last, 0))
         && PyTuple_Check(placed) && (PyTuple_GET_SIZE(placed) == 2) && (PyTuple_GET_ITEM(placed, 0) == c)
         && PyArray_Check(PyTuple_GET_ITEM(placed, 1));
}

/* The sensing's words pointed at, each `offs` of them past the address of `last`: where `s` holds the very objects it was
 * laid on; else false. */
static bool pointed_at(step_t *t, PyObject *last, PyObject *laid, PyObject *s)
{
  PyObject       *was = PyTuple_GET_ITEM(last, 0);
  PyArrayObject  *offs = quick_as_arr(laid);
  const uint64_t  base = PyLong_AsUnsignedLongLong(PyTuple_GET_ITEM(last, 1));
  bool            ok = (PyErr_Occurred() == NULL) && (PyArray_TYPE(offs) == (int)NPY_UINT64)
                       && PyArray_IS_C_CONTIGUOUS(offs) && (PyArray_SIZE(offs) == t->npointed);

  for (Py_ssize_t i = 0; ok && (i < PyTuple_GET_SIZE(t->keys)); i++)
  {
    PyObject *key = PyTuple_GET_ITEM(t->keys, i);
    PyObject *mine = PyDict_GetItemWithError(s, key);
    PyObject *theirs = PyDict_GetItemWithError(was, key);

    ok = (PyErr_Occurred() == NULL) && (mine == theirs);
  }
  if (ok)
  {
    uint64_t       *words = quick_slot_u64(t->k, (size_t)t->pointed);
    const uint64_t *off = quick_arr_cu64(offs);

    for (Py_ssize_t i = 0; i < t->npointed; i++)
    {
      words[i] = off[i] + base;
    }
  }
  return ok;
}

/* The robot's sensing pointed at, `_stepped`'s pointed write: its compiled sensing's last, `s`'s the same
 * objects. */
static bool pointed(step_t *t, PyObject *kobj, PyObject *s)
{
  PyObject  *sensed = PyObject_GetAttr(kobj, K[K_SENSED]);
  PyObject  *placed = (sensed != NULL) ? PyObject_GetAttr(kobj, K[K_PLACED]) : NULL;
  PyObject  *last = (placed != NULL) ? PyObject_GetAttr(sensed, K[K_LAST]) : NULL;
  PyObject  *c = (last != NULL) ? PyObject_GetAttr(sensed, K[K_C]) : NULL;
  const bool ok = (c != NULL) && placed_at(last, c, placed) && pointed_at(t, last, PyTuple_GET_ITEM(placed, 1), s);

  PyErr_Clear();
  Py_XDECREF(sensed);
  Py_XDECREF(placed);
  Py_XDECREF(last);
  Py_XDECREF(c);
  return ok;
}

/* Contact `c`'s `k` (`got`): none there, or read by `whole` into `*d`. */
static bool part(PyObject *c, int k, int *d, bool *bad)
{
  PyObject *o = got(c, k, bad);

  return ((o == NULL) && !*bad) || whole(o, d);
}

/* The robot's contacts (`s.get('contacts', ())`) pointed at, their patches, bodies and give: false where one is not as
 * laid. */
static bool touched(step_t *t, PyObject *s)
{
  static const int ptrs[5][2] = {{K_J, F_CJ}, {K_P, F_CP}, {K_DJV, F_CDJV}, {K_F, F_CF}, {K_N, F_CN}};
  bool             bad = false;
  PyObject        *contacts = got(s, K_CONTACTS, &bad);
  Py_ssize_t       nc = 0;
  bool             ok = !bad && ((contacts == NULL) || PyList_Check(contacts) || PyTuple_Check(contacts));

  if (ok && (contacts != NULL))
  {
    nc = PySequence_Fast_GET_SIZE(contacts);
    ok = nc <= t->most;
  }
  for (Py_ssize_t at = 0; ok && (at < nc); at++)
  {
    PyObject *c = PySequence_Fast_GET_ITEM(contacts, at);
    double    give = 0.0;
    int       patch = 0;
    int       body = 0;

    ok = PyDict_Check(c) != 0;
    for (int j = 0; ok && (j < 5); j++)
    {
      double *each = f64(got(c, ptrs[j][0], &bad), (j == 0) ? (3 * (*fi(t, F_N))) : 3);

      fp(t, ptrs[j][1])[at] = each;
      ok = each != NULL;
    }
    ok = ok && part(c, K_PATCH, &patch, &bad) && part(c, K_BODY, &body, &bad);
    if (ok)
    {
      PyObject *o = got(c, K_GIVE, &bad);

      ok = ((o == NULL) && !bad) || real(o, &give);
    }
    fi(t, F_CPATCH)[at] = patch;
    fi(t, F_CBODY)[at] = body;
    fd(t, F_CGIVE)[at] = give;
  }
  *fi(t, F_NC) = (int)nc;
  return ok;
}

/* `at` laid into pointer field `f`: whether it is one. */
static bool put(step_t *t, int f, double *at)
{
  *fp(t, f) = at;
  return at != NULL;
}

/* `ask`'s `k`, a derate, lo or hi (`spread`), into pointer field `f`: false where not as laid. */
static bool spreads(step_t *t, PyObject *ask, int k, int f, double *buf, double none, bool *bad)
{
  double *at = spread(got(ask, k, bad), buf, t->nd, none);
  bool    ok = (at != NULL) && !*bad;

  if (ok)
  {
    *fp(t, f) = at;
  }
  return ok;
}

/* The robot's ask's arrays and its body's (`_stepped`'s): posture, derate, clamp, WEP, mass, lo and hi; false where not
 * as laid. Caller owns `held_refs[0..1]` (`clamp`, `wep`) across GIL-released execution. */
static bool arrays(step_t *t, PyObject *b, PyObject *ask, PyObject *held_refs[2])
{
  bool      bad = false;
  PyObject *clamp = PyObject_GetAttr(b, K[K_CLAMP]);
  PyObject *wep = (clamp != NULL) ? PyObject_GetAttr(b, K[K_WEP]) : NULL;
  PyObject *mass = (wep != NULL) ? PyObject_GetAttr(b, K[K_MASS]) : NULL;
  bool      ok = (mass != NULL) && put(t, F_CLAMP, f64(clamp, t->nd)) && put(t, F_WEP_NM, f64(wep, t->nd))
            && real(mass, fd(t, F_MASS)) && put(t, F_POSTURE, f64(got(ask, K_POSTURE, &bad), t->nd));

  ok = ok && spreads(t, ask, K_DERATE, F_DERATE, t->spread, 1.0, &bad)
       && spreads(t, ask, K_LO, F_LO, &t->spread[t->nd], -INFINITY, &bad)
       && spreads(t, ask, K_HI, F_HI, &t->spread[2 * t->nd], INFINITY, &bad);
  PyErr_Clear();
  Py_XDECREF(mass);
  if (ok)
  {
    held_refs[0] = clamp;
    held_refs[1] = wep;
  }
  else
  {
    Py_XDECREF(clamp);
    Py_XDECREF(wep);
  }
  return ok;
}

static PyObject *copied(const double *d, int nd, npy_intp rows, npy_intp cols)
{
  npy_intp  dims[2] = {rows, cols};
  PyObject *out = PyArray_SimpleNew(nd, dims, NPY_DOUBLE);

  if (out != NULL)
  {
    const npy_intp count = rows * ((nd == 2) ? cols : 1);

    (void)memcpy(PyArray_DATA(quick_as_arr(out)), d, (size_t)count * sizeof(double));
  }
  return out;
}

/* The groups: rows_free's doubles, up to soles_free (wbc_step.h). */
static npy_intp groups_n(const step_t *t)
{
  return (npy_intp)((t->off[F_SOLES_FREE] - t->off[F_ROWS_FREE]) / (Py_ssize_t)sizeof(double));
}

/* Each side's centre of pressure into the list `cop`, None where it has none: NULL, the list let go, on an error. */
static void cops_told(int copn, step_t *t, PyObject **cop)
{
  for (int side = 0; (*cop != NULL) && (side < copn); side++)
  {
    PyObject *item = (fi(t, F_COP_NONE)[side] != 0) ? Py_NewRef(Py_None) : copied(&fd(t, F_COP)[2 * side], 1, 2, 0);
    if (item != NULL)
    {
      PyList_SET_ITEM(*cop, side, item);
    }
    else
    {
      Py_CLEAR(*cop);
    }
  }
}

/* Which drives are over their peak, into the array `over`. */
static void overs_told(int nd, PyObject *over, step_t *t)
{
  for (int i = 0; i < nd; i++)
  {
    quick_arr_bool(quick_as_arr(over))[i] = (fi(t, F_OVER)[i] != 0) ? 1U : 0U;
  }
}

/* Store owned `val` into `*out[K[key]]`, clearing `*out` on error and releasing `val`. */
static void told_put(PyObject **out, int key, PyObject *val)
{
  if (PyErr_Occurred() != NULL)
  {
    Py_CLEAR(*out);
  }
  else if ((*out != NULL) && ((val == NULL) || (PyDict_SetItem(*out, K[key], val) < 0)))
  {
    Py_CLEAR(*out);
  }
  else
  {
    /* value stored or dict already cleared */
  }
  Py_XDECREF(val);
}

/* The step's answer laid in a dict, `load` told and let go here: NULL with an error. */
static PyObject *told(PyObject *load, int nd, int copn, step_t *t, int nn, int nc)
{
  Py_DECREF(load);
  npy_intp  n_over = nd;
  PyObject *out = PyDict_New();

  told_put(&out, K_TAU, (out != NULL) ? copied(fd(t, F_TAU), 1, nd, 0) : NULL);
  told_put(&out, K_QACC, (out != NULL) ? copied(fd(t, F_QACC), 1, nn, 0) : NULL);
  told_put(&out, K_BEARS, (out != NULL) ? Py_BuildValue("[dd]", fd(t, F_BEARS)[0], fd(t, F_BEARS)[1]) : NULL);
  PyObject *cop = (out != NULL) ? PyList_New(copn) : NULL;

  if (cop != NULL)
  {
    cops_told(copn, t, &cop);
  }
  told_put(&out, K_COP, cop);
  PyObject *over = (out != NULL) ? PyArray_SimpleNew(1, &n_over, NPY_BOOL) : NULL;

  if (over != NULL)
  {
    overs_told(nd, over, t);
  }
  told_put(&out, K_OVER, over);
  told_put(&out, K_SLACK, (out != NULL) ? PyList_New(0) : NULL);
  told_put(&out, K_HELD, (out != NULL) ? PyTuple_New(0) : NULL);
  told_put(&out, K_BORNE, (out != NULL) ? copied(fd(t, F_FORCES), 2, nc, 3) : NULL);
  told_put(&out, K_SCALE, (out != NULL) ? PyFloat_FromDouble(*fd(t, F_SCALE)) : NULL);
  told_put(&out, K_RESIDUAL, (out != NULL) ? PyFloat_FromDouble(*fd(t, F_RESIDUAL)) : NULL);
  told_put(&out, K_SOLES_FREE, (out != NULL) ? copied(fd(t, F_SOLES_FREE), 2, 2, 6) : NULL);
  told_put(&out, K_SOLES, (out != NULL) ? copied(fd(t, F_SOLES), 2, 2, 6) : NULL);
  told_put(&out, K_ROWS_FREE, (out != NULL) ? copied(fd(t, F_ROWS_FREE), 1, groups_n(t), 0) : NULL);
  return out;
}

/* The step's answer as `_stepped` makes it, `b.load` set. */
static PyObject *answer(step_t *t, PyObject *b)
{
  const int nd = *fi(t, F_ND);
  const int nn = *fi(t, F_N);
  const int nc = *fi(t, F_NC);
  const int copn = *fi(t, F_COP_N);
  PyObject *load = copied(fd(t, F_LOAD), 1, nd, 0);
  PyObject *out = NULL;
  if ((load != NULL) && (PyObject_SetAttr(b, K[K_LOAD], load) >= 0))
  {
    out = told(load, nd, copn, t, nn, nc);
  }
  else
  {
    Py_XDECREF(load);
  }
  return out;
}

/* The keys interned once: false, Python's error set, where one is not. */
static bool interned(void)
{
  static const char *const NAMES[] = {QUICK_STEP_NAMES};
  bool ok = true;

  for (int i = 0; ok && (i < KEYS); i++)
  {
    if (K[i] == NULL)
    {
      K[i] = PyUnicode_InternFromString(NAMES[i]);
      ok = K[i] != NULL;
    }
  }
  return ok;
}

/* The room of the drives' derates: false, Python's error set, where there is none. */
static bool spread_laid(step_t *t)
{
  t->spread = quick_calloc_f64((3U * (size_t)t->nd) + 1U);
  bool ok = t->spread != NULL;

  if (!ok)
  {
    (void)PyErr_NoMemory();
  }
  return ok;
}

/* A stepper's struct laid from quick_stepper's arguments: false, Python's error set, where not. */
static bool laid(step_t *t, PyObject *const *args)
{
  bool ok = false;

  t->k = quick_long_char(args[0]);
  t->step = quick_fn_step(args[1]);
  for (int f = 0; f < FIELDS; f++)
  {
    t->off[f] = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[2], f));
  }
  t->most = PyLong_AsSsize_t(args[3]);
  t->pointed = PyLong_AsSsize_t(args[4]);
  t->npointed = PyLong_AsSsize_t(args[5]);
  t->mu = PyFloat_AsDouble(args[6]);

  const bool read = PyErr_Occurred() == NULL;
  const bool pointers = read && (t->k != NULL) && (t->step != NULL);

  t->nd = pointers ? *fi(t, F_ND) : t->nd;
  if (!read)
  {
    /* the arguments' own error stands */
  }
  else if (!pointers)
  {
    PyErr_SetString(PyExc_ValueError, "stepper: null kernel or step pointer");
  }
  else if (t->nd < 0)
  {
    PyErr_SetString(PyExc_ValueError, "stepper: negative nd");
  }
  else
  {
    ok = spread_laid(t);
  }
  return ok;
}

/* A stepper of none: NULL, Python's error set, where the names or the room are not to be had. */
static step_t *stepper_new(void)
{
  const bool named = interned();
  step_t    *t = named ? quick_calloc_step(sizeof(step_t)) : NULL;

  if (named && (t == NULL))
  {
    (void)PyErr_NoMemory();
  }
  return t;
}

/* A stepper of the arguments in a capsule that owns it: NULL with an error. */
static PyObject *stepper_made(PyObject *const *args)
{
  PyObject *capsule = NULL;
  step_t   *t = stepper_new();

  if ((t != NULL) && laid(t, args))
  {
    t->keys = Py_NewRef(args[7]);
    t->miss = Py_NewRef(args[8]);
    t->singular = Py_NewRef(args[9]);
    capsule = PyCapsule_New(t, "quick.step", dropped);
  }
  if ((capsule == NULL) && (t != NULL))
  {
    freed(t);
  }
  return capsule;
}

PyObject *quick_stepper(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *capsule = NULL;

  (void)self;
  if ((n == 10) && PyTuple_Check(args[2]) && (PyTuple_GET_SIZE(args[2]) == FIELDS) && PyTuple_Check(args[7]))
  {
    capsule = stepper_made(args);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "stepper(k, step, offsets, most, pointed, npointed, mu, keys, miss, singular)");
  }
  return capsule;
}

/* The step's C run on what is laid: its answer, or NULL with an error. */
static PyObject *ran(step_t *t, PyObject *held_refs[2], PyObject *b)
{
  PyObject *ans = NULL;
  int r;

  Py_BEGIN_ALLOW_THREADS
  r = t->step(t->k);
  Py_END_ALLOW_THREADS
  Py_XDECREF(held_refs[0]);
  Py_XDECREF(held_refs[1]);
  if (r == 0)
  {
    ans = answer(t, b);
    t->busy = 0;
  }
  else
  {
    t->busy = 0;
    PyErr_SetString(t->singular, "Singular matrix");
  }
  return ans;
}

/* The step's C called on a stepper not busy: its answer, its miss, or NULL with an error. */
static PyObject *asked(PyObject *const *args, step_t *t)
{
  PyObject      *ans = NULL;
  PyObject      *kobj = args[1];
  PyObject      *b = args[2];
  PyObject      *s = args[3];
  PyObject      *ask = args[4];
  const npy_intp nn = *fi(t, F_N);
  PyObject      *held_refs[2] = {NULL, NULL};
  bool           bad = false;

  t->busy = 1;
  /* Laid is the hot path: gcc's call heuristic takes each guarded call of the chain for cold. */
  if (__builtin_expect(PyDict_Check(s) && PyDict_Check(ask) && pointed(t, kobj, s)
                           && put(t, F_M, f64(got(s, K_M, &bad), nn * nn)) && !bad && touched(t, s)
                           && quick_step_asked(t, ask) && quick_step_sides(t, ask) && quick_step_handed(t, ask)
                           && arrays(t, b, ask, held_refs),
                       1))
  {
    ans = ran(t, held_refs, b);
  }
  else
  {
    t->busy = 0;
    ans = Py_NewRef(t->miss);
  }
  return ans;
}

/* The step's C called on stepper `t` (quick_step's args): its answer, its miss, or NULL with an error. */
static PyObject *stepped(step_t *t, PyObject *const *args)
{
  PyObject *ans = NULL;

  if (t->busy == 0)
  {
    ans = asked(args, t);
  }
  else
  {
    ans = Py_NewRef(t->miss);
  }
  return ans;
}

PyObject *quick_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *ans = NULL;

  (void)self;
  if (n == 5)
  {
    step_t *t = quick_capsule_step(args[0]);

    ans = (t != NULL) ? stepped(t, args) : NULL;
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "step(stepper, k, b, s, ask)");
  }
  return ans;
}
