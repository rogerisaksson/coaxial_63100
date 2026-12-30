/** quick_mod.c - module registration, `pointed`, and `row_put` for the `tools.cores.quick` C extension.
 * Split from `quick.c` to keep every file well under the token budget. Host-only. */
#include "quick.h"

#include <stdbool.h>
#include <string.h>

/* An array's first element's address where it is one of type number `num` in C's order, native; else None. */
static PyObject *pointed_of(PyObject *o, long num)
{
  PyArrayObject *a = quick_as_arr(o);
  const bool     laid = (PyArray_Check(o) != 0) && PyArray_IS_C_CONTIGUOUS(a) && PyArray_ISNOTSWAPPED(a)
                    && (PyArray_DESCR(a)->type_num == num);

  return laid ? PyLong_FromVoidPtr(PyArray_DATA(a)) : Py_None;
}

/* pointed(a, type_num): `a`'s first element's address where it is an ndarray in C's order, native, of that type
 * number - a laid struct's pointer, `tools.cores.wbc.pointer`'s check and read at once -; else None. */
static PyObject *pointed(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = NULL;

  (void)self;
  if (n == 2)
  {
    const long num = PyLong_AsLong(args[1]);

    out = ((num != -1) || (PyErr_Occurred() == NULL)) ? pointed_of(args[0], num) : NULL;
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "pointed(a, type_num)");
  }
  return out;
}

/* A contiguous native float64 array. */
static bool plain_f64(const PyArrayObject_fields *a)
{
  return ((a->flags & NPY_ARRAY_C_CONTIGUOUS) != 0) && (a->descr->type_num == (int)NPY_DOUBLE)
         && PyArray_ISNBO(a->descr->byteorder);
}

/* Row `idx` of `r` takes `y` then `t` whole. */
static bool row_fits(const PyArrayObject_fields *r, const PyArrayObject_fields *y, const PyArrayObject_fields *t,
                     Py_ssize_t idx, Py_ssize_t ny, Py_ssize_t ntau)
{
  return (r->nd == 2) && (idx < r->dimensions[0]) && (ny <= r->dimensions[1]) && (ntau == (r->dimensions[1] - ny))
         && (y->nd == 1) && (y->dimensions[0] == ny) && (t->nd == 1) && (t->dimensions[0] == ntau);
}

/* `y` and `t` copied side by side into row `idx` of `r`. */
static PyObject *row_copied(const PyArrayObject_fields *r, Py_ssize_t idx, Py_ssize_t ny, const PyArrayObject_fields *y,
                            Py_ssize_t ntau, const PyArrayObject_fields *t)
{
  char *dst = &r->data[(size_t)idx * (size_t)r->dimensions[1] * sizeof(double)];
  if (ny > 0)
  {
    (void)memmove(dst, y->data, (size_t)ny * sizeof(double));
  }
  if (ntau > 0)
  {
    (void)memmove(&dst[(size_t)ny * sizeof(double)], t->data, (size_t)ntau * sizeof(double));
  }
  return Py_True;
}

/* Row args[1] laid from its two arrays: True, False where one is not as told - Python's. */
static PyObject *row_laid(PyObject *const *args)
{
  PyObject                    *out = Py_False;
  const Py_ssize_t            idx = PyLong_AsSsize_t(args[1]);
  const Py_ssize_t            ny = PyLong_AsSsize_t(args[4]);
  const Py_ssize_t            ntau = PyLong_AsSsize_t(args[5]);
  const PyArrayObject_fields *r = quick_arr_fields(args[0]);
  const PyArrayObject_fields *y = quick_arr_fields(args[2]);
  const PyArrayObject_fields *t = quick_arr_fields(args[3]);
  if ((PyErr_Occurred() != NULL) || (idx < 0) || (ny < 0) || (ntau < 0))
  {
    PyErr_Clear();
  }
  else if ((Py_TYPE(args[0]) == quick_ndarray) && (Py_TYPE(args[2]) == quick_ndarray)
           && (Py_TYPE(args[3]) == quick_ndarray)
           && plain_f64(r) && ((r->flags & NPY_ARRAY_WRITEABLE) != 0) && plain_f64(y) && plain_f64(t)
           && row_fits(r, y, t, idx, ny, ntau))
  {
    out = row_copied(r, idx, ny, y, ntau, t);
  }
  else
  {
    /* not three such arrays: Python's */
  }
  return out;
}

/* row_put(rows, idx, y, tau, ny, ntau): copy contiguous float64 `y` and `tau` into `rows[idx]`. */
static PyObject *row_put(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *out = Py_False;

  (void)self;
  if ((n == 6) && (quick_ndarray != NULL))
  {
    out = row_laid(args);
  }
  return out;
}

#define QF(f) ((PyCFunction)(void (*)(void))(f))

static void core_methods(PyMethodDef *dst)
{
  static const PyMethodDef m[] = {
    {"laid", QF(quick_laid), METH_FASTCALL, "laid(numpy.ndarray, its float64): what a leaf is."},
    {"laid_pointer", QF(quick_laid_pointer), METH_FASTCALL,
     "laid_pointer(fallback, float64, int32, bool_): register fast pointer types and error fallback."},
    {"pointer", QF(quick_fast_pointer), METH_FASTCALL,
     "pointer(a[, dtype]): native C-ordered ndarray address, raising ValueError via fallback otherwise."},
    {"data", quick_data, METH_O, "data(a): an ndarray's first element's address."},
    {"pointed", QF(pointed), METH_FASTCALL,
     "pointed(a, type_num): its address where it is a native C-ordered ndarray of that type, else None."},
    {"row_put", QF(row_put), METH_FASTCALL,
     "row_put(rows, idx, y, tau, ny, ntau): copy y and tau into rows[idx] where C-contiguous float64."},
    {"context", QF(quick_context), METH_FASTCALL,
     "context(rows, n, keys, words, scalars, own_at, nwords, nscalars, nplaces): a walk laid once."},
    {"walk", QF(quick_walk), METH_FASTCALL,
     "walk(args, context, start): n laid, -1 path missing, -2 error, else Python's leaf."},
    {"call", QF(quick_call), METH_FASTCALL,
     "call(fn, solves, eight pointers): fn's int - 0 where none -, the interpreter let go."},
    {"runner", QF(quick_runner), METH_FASTCALL,
     "runner(...): a part's call laid once - its head, walk, C and result (quick_run.c)."},
    {"run", QF(quick_run), METH_FASTCALL,
     "run(runner, args): the part's result, or its miss or slow where args are not as traced."},
    {"stepper", QF(quick_stepper), METH_FASTCALL,
     "stepper(k, step, offsets, most, pointed, npointed, mu, keys, miss, singular): a step laid once."},
    {"step", QF(quick_step), METH_FASTCALL,
     "step(stepper, k, b, s, ask): the step's answer (quick_step.c), or its miss."},
    {"missing", QF(quick_missing), METH_FASTCALL,
     "missing(miss, slow): what a runner gives back on a miss, held for Part's calls (quick_part.c)."},
    {"given_ctx", QF(quick_given_ctx), METH_FASTCALL,
     "given_ctx(offsets, reclined_rad, miss): modal.given layout laid once."},
    {"given", QF(quick_given), METH_FASTCALL, "given(ctx, ...): modal.given in CPython C-API."},
    {"shielded", QF(quick_shielded), METH_FASTCALL,
     "shielded(...): schema.shielded fast path in CPython C-API."},
    {"beside_fill", QF(quick_beside_fill), METH_FASTCALL,
     "beside_fill(...): observer beside + _sense_mid gather in C."},
    {"held", QF(quick_held), METH_FASTCALL, "held(...): emancipation.held fast path in C."},
  };
  (void)memcpy(dst, m, sizeof(m));
}

static void law_methods(PyMethodDef *dst)
{
  static const PyMethodDef m[] = {
    {"drives", QF(quick_drives), METH_FASTCALL,
     "drives(...): motion.drives direct C call + dict sync."},
    {"told", QF(quick_told), METH_FASTCALL, "told(...): motion._told array copies in C."},
    {"seat_f", QF(quick_seat_f), METH_FASTCALL,
     "seat_f(contacts, borne, out): sum seat corner forces into out in C."},
    {"post", QF(quick_post), METH_FASTCALL,
     "post(...): worker 1 kHz paired + averaged + drawn in one C call."},
    {"stalest", QF(quick_stalest), METH_FASTCALL,
     "stalest(fn_ptr, passes): edge.held SIL bus stalest check in C."},
    {"field_due", QF(quick_field_due), METH_FASTCALL,
     "field_due(tab, c_col, a_col, lo, hi, miss): field.due scan in C."},
    {"twist_step", QF(quick_twist_step), METH_FASTCALL,
     "twist_step(...): se2.step_physical_twist + wbh_twist_step in C."},
    {"touch_step", QF(quick_touch_step), METH_FASTCALL,
     "touch_step(...): touch.step + wbh_touch_step in C."},
    {"waits_backs", QF(quick_waits_backs), METH_FASTCALL,
     "waits_backs(...): waits.backs + wbh_wait_backs in C."},
    {"surety", QF(quick_surety), METH_FASTCALL,
     "surety(...): motion.surety + wbh_imp_surety in C."},
    {"em_step", QF(quick_em_step), METH_FASTCALL,
     "em_step(...): emancipation.step in CPython C-API."},
    {"em_opened", QF(quick_em_opened), METH_FASTCALL,
     "em_opened(...): emancipation.opened in CPython C-API."},
    {"somatic_asked", QF(quick_somatic_asked), METH_FASTCALL,
     "somatic_asked(...): somatic.asked in CPython C-API."},
    {"unpack_overlay", QF(quick_unpack_overlay), METH_FASTCALL,
     "unpack_overlay(dict, ov_r, ov_c, ov_ch, ov_k): unpack overlay dict into SoA buffers."},
    {"tty_lay", QF(quick_tty_lay), METH_FASTCALL,
     "tty_lay(rows, width, bands, bounds, slots, sids, styles, spinner, glyph, key, ok, mark): frame cells."},
    {"tty_row", quick_tty_row, METH_O,
     "tty_row(line): a rendered line's (segments, text, backgrounds); None where not."},
    {"tty_runs", QF(quick_tty_runs), METH_FASTCALL,
     "tty_runs(rows, row_off, r_at, r_end, r_key, segment, key_styles, style_for_key): drawing runs."},
    {"crt_scan", QF(quick_crt_scan), METH_FASTCALL,
     "crt_scan(rows, free, stride, prof, nxt, max_trail, want_halo, width, cache, helps): CRT scan."},
    {"looks_stacked", QF(quick_looks_stacked), METH_FASTCALL,
     "looks_stacked(looks, centre, half, turn, ids, clear): a look's things into arrays, their kinds; None where not."},
    {"things_laid", QF(quick_things_laid), METH_FASTCALL,
     "things_laid(kinds, centre, half, turn, slots, clears, swells[, vels]): boxes as things; None where not."},
    {"map_boxed", QF(quick_map_boxed), METH_FASTCALL,
     "map_boxed(kinds, least, look_s, hyp, on, salience, shown, swell, vel, moving, clear, centre, half, turn): boxes."},
    {NULL, NULL, 0, NULL}
  };
  (void)memcpy(dst, m, sizeof(m));
}

PyMODINIT_FUNC PyInit__quick(void);

PyMODINIT_FUNC PyInit__quick(void)
{
  static PyMethodDef        methods[41];
  static struct PyModuleDef quick = {PyModuleDef_HEAD_INIT, "_quick",
                                     "The robot's compiled parts' glue (tools.cores.quick).", -1,
                                     methods, NULL, NULL, NULL, NULL};
  PyObject                 *m = NULL;

  core_methods(methods);
  law_methods(&methods[19]);
  import_array();
  m = PyModule_Create(&quick);
  if ((m != NULL)
      && ((quick_part_ready(m) < 0) || (quick_run_ready() < 0) || (quick_law_ready() < 0) || (quick_tty_ready() < 0)
          || (quick_crt_ready() < 0)))
  {
    Py_CLEAR(m);
  }
  return m;
}
