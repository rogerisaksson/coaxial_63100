/** quick.h - what quick.c's walk and quick_run.c's runner share (tools.cores.quick): a walk's rows and its laying,
 * numpy's ndarray and float64 as this interpreter laid them, a part's C. The host's alone. */
#ifndef QUICK_H
#define QUICK_H

#define PY_SSIZE_T_CLEAN
#include <Python.h>
#define NPY_NO_DEPRECATED_API NPY_2_0_API_VERSION
#define PY_ARRAY_UNIQUE_SYMBOL quick_ARRAY_API
#include <numpy/arrayobject.h>

#include <stdbool.h>
#include <stdint.h>

#include "quick_abi.h"

/* A leaf's row (quick.py's WIDTH): the argument it is in, its first key and their count in the walk's
 * keys, its extern's slot, its place among the part's leaves, whether a float is its own scalar, its
 * dimensions' count (-1: Python's always) and each one's length. */
enum
{
  ARG,
  KEY,
  DEPTH,
  SLOT,
  PLACE,
  SCALAR,
  ND,
  DIMS,
  MAXD = 8,
  WIDTH = DIMS + MAXD
};

/* A walk laid once (`context`): its leaves' rows and keys, the table, scalars and own blocks it lays. */
typedef struct quick_walk_s
{
  Py_ssize_t      n;
  int64_t        *rows;
  PyObject       *keys;
  PyObject      **held;
  uint64_t       *words;
  double         *scalars;
  const uint64_t *own_at;
} walk_t;

/* numpy's ndarray and float64 (`laid`). */
extern PyTypeObject  *quick_ndarray;
extern PyArray_Descr *quick_f64;

/* The walk from row `start` over `given` (a tuple or a list): n all laid, -1 a path not there, -2 another error (its
 * exception cleared), else the row Python lays. */
Py_ssize_t quick_walked(const walk_t *w, PyObject *given, Py_ssize_t start);
void       quick_walk_release(const walk_t *w);

/* Core module entrypoints defined in quick.c and registered in quick_mod.c. */
PyObject *quick_laid(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_laid_pointer(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_fast_pointer(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_data(PyObject *self, PyObject *a);
PyObject *quick_context(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_walk(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_call(PyObject *self, PyObject *const *args, Py_ssize_t n);

/* runner(...) and run(runner, args), the runner's type readied with the module (quick_run.c). */
PyObject *quick_runner(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_run(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_run_direct(PyObject *runner, PyObject *given);
int       quick_is_runner(PyObject *obj);
int       quick_run_ready(void);

/* stepper(...) and step(stepper, k, b, s, ask) (quick_step.c). */
PyObject *quick_stepper(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_step(PyObject *self, PyObject *const *args, Py_ssize_t n);

/* Part, a compiled part called from C, readied on the module; missing(miss, slow): its runner's misses (quick_part.c). */
int       quick_part_ready(PyObject *module);
PyObject *quick_missing(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_unpack_overlay(PyObject *self, PyObject *const *args, Py_ssize_t n);

/* A terminal frame's rows laid as cell planes (quick_tty.c, terminal.ui.tty_plane). */
int       quick_tty_ready(void);
PyObject *quick_tty_lay(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject *quick_tty_row(PyObject *self, PyObject *line);
/* ... and a laid drawing's runs read into its rows' segments (quick_tty_runs.c, terminal.ui.marquee). */
PyObject *quick_tty_runs(PyObject *self, PyObject *const *args, Py_ssize_t n);

/* The CRT's phosphor scan: a frame's trail and halation (quick_crt.c, terminal.ui.crt_fx). */
int       quick_crt_ready(void);
PyObject *quick_crt_scan(PyObject *self, PyObject *const *args, Py_ssize_t n);

/* Hot law and 1 kHz loop glue in CPython C-API (quick_law.c, quick_loop.c, quick_substep.c, quick_glue.c). */
enum
{
  LK_STANCE, LK_LET_GO, LK_COM_ACC, LK_TURNS, LK_POSTURE, LK_KDOT, LK_KNEE_RATE, LK_SETTLE, LK_EDGE,
  LK_STRIDES, LK_BORNE, LK_RESTS, LK_RECLINED, LK_SWING, LK_FOLD,
  LK_D, LK_H, LK_WHICH, LK_SPILL, LK_HELD,
  LK_SURETY, LK_LEFT, LK_SURETY_VEC, LK_SURETY_PROBE,
  LK_QACC, LK_TAU, LK_OVER, LK_CORNER,
  LK_FLOOR0, LK_HEADING, LK_TARGET_HEADING, LK_HAS_HEADING, LK_TWIST, LK_TWIST_ACTUAL,
  LK_TWIST_ACTIVE, LK_TWIST_STOP, LK_T, LK_W_BACK, LK_BACKING_YAW, LK_TWIST_CLEAR,
  LK_EST, LK_VEL, LK_GRIP_PRIOR, LK_GOVERNED, LK_ASKED, LK_TAB, LK_HELD_S, LK_PROP_UNTIL,
  LK_LOADS, LK_SEAT_ON, LK_SEAT_NEAR, LK_SAT, LK_EMANCIPATED, LK_UNANCHORED, LK_LET_CAP, LK_FREED,
  LK_HELD_REF, LK_EMANCIPATION, LK_IOTA, LK_ETA, LK_PARTS, LK_XI, LK_OM, LK_SUPPORT,
  LK_COM, LK_VCOM, LK_Q, LK_HIGH, LK_Q_OPEN, LK_Q_LO, LK_Q_HI, LK_OPEN, LK_LET_HOLD, LK_HANG, LK_HANG_RATE,
  LK_HIPS, LK_FEET, LK_SOLE, LK_PROP, LK_SLIDE, LK_FZ_CAP, LK_HAND_CAP, LK_SLID_CAP,
  LK_PROPPED, LK_FISTS, LK_PLAYED, LK_ROW, LK_FREE, LK_A, LK_Y, LK_FR, LK_BEND,
  LK_COUNT
};

extern PyObject *quick_lk[LK_COUNT];

int           quick_law_ready(void);
const double *quick_cf64(PyObject *o, Py_ssize_t min_size);
double       *quick_wf64(PyObject *o, Py_ssize_t min_size);
PyObject     *quick_tuple2_f64(double a, double b);
PyObject     *quick_tuple3_f64(double a, double b, double c);
PyObject     *quick_given_ctx(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_given(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_shielded(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_held(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_beside_fill(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_drives(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_told(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_seat_f(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_post(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_stalest(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_field_due(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_twist_step(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_touch_step(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_waits_backs(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_surety(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_em_step(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_em_opened(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_somatic_asked(PyObject *self, PyObject *const *args, Py_ssize_t n);
/* A look's things stacked and a map's boxes laid as things (quick_looks.c). */
PyObject     *quick_looks_stacked(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_things_laid(PyObject *self, PyObject *const *args, Py_ssize_t n);
PyObject     *quick_map_boxed(PyObject *self, PyObject *const *args, Py_ssize_t n);

/* `o` as a double: a float's own value, else the interpreter's; *ok cleared on its error, and the interpreter asked
 * nothing once it is - no call is made with an exception pending. */
static inline double quick_float(PyObject *o, int *ok)
{
  const int    own = PyFloat_CheckExact(o);
  const bool   asked = (own == 0) && (*ok != 0);      /* none is, once a read before it failed */
  const double r = (own != 0) ? PyFloat_AS_DOUBLE(o) : (asked ? PyFloat_AsDouble(o) : 0.0);

  if (asked && (r == -1.0) && (PyErr_Occurred() != NULL))
  {
    *ok = 0;
  }
  return r;
}

#endif
