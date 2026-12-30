/** quick_glue.c - CPython C-API glue for somatic.asked: calls the already-compiled C Parts directly via
 * PyObject_Vectorcall and avoids per-pass Python/numpy glue. */
#define NO_IMPORT_ARRAY
#include "quick_glue.h"

#include <math.h>
#include <stdbool.h>

/* The fists' latch: the least values of its state (somatic.FIST_STATE_LEN). How many arguments `capped` takes. */
#define FIST_STATE_LEN 14
#define CAPPED_ARGS    11

/* ---- quick_somatic_asked helpers + entry -------------------------------------------- */

/* somatic.asked's unpacked arguments and read values across its C parts' calls. */
typedef struct
{
  PyObject *const *args;
  Py_ssize_t       slid_idx;
  Py_ssize_t       wt_idx;
  Py_ssize_t       pal_idx;
  double           prop_on;
  double           row_bpm;
  double           two_rests;
  double           e0;
  double           e1;
  double           l0;
  double           l1;
  double           weight;
  double           palmar;
  PyObject        *fr_o;
  PyObject        *hips_o;
  PyObject        *sole0;
  PyObject        *sole1;
  PyObject        *sat_o;
  PyObject        *wt_o;
  PyObject        *slid_o;
} som_t;

/* The kept part called on its six, each held across it: 0 done, 1 where its answer is no pair, -1 on an error. */
static int kept_called(PyObject *k_args[6], PyObject **kr, PyObject *kept_fn)
{
  int rc = -1;

  for (int i = 0; i < 6; i++) /* each its own across the part's call, whatever rebinds them meanwhile */
  {
    Py_INCREF(k_args[i]);
  }
  Py_DECREF(k_args[2]);
  *kr = PyObject_Vectorcall(kept_fn, k_args, 6, NULL);
  for (int i = 0; i < 6; i++)
  {
    Py_DECREF(k_args[i]);
  }
  if (*kr != NULL)
  {
    rc = (PyTuple_Check(*kr) && (PyTuple_GET_SIZE(*kr) == 2)) ? 0 : 1;
  }
  return rc;
}

/* The kept part's palm made a number and the part called: 0 done, 1 miss, -1 error. */
static int kept_asked(PyObject *k_args[6], double palmar, PyObject **kr, PyObject *kept_fn)
{
  int rc = -1;

  k_args[2] = PyFloat_FromDouble(palmar);
  if (k_args[2] != NULL)
  {
    rc = kept_called(k_args, kr, kept_fn);
  }
  return rc;
}

/* Kept part called where palmar or a fist flag is lit: 0 done (`*kr` new ref), 1 miss, -1 error. */
static int somatic_kept(PyObject *g, PyObject *s, PyObject *ask, PyObject *kept_fn, PyObject *k_args[6],
                        double palmar, PyObject **kr)
{
  int rc = 1;

  k_args[0] = got(g, LK_Y);
  k_args[3] = got(ask, LK_POSTURE);
  k_args[4] = got(s, LK_Q);
  if ((k_args[0] != NULL) && (k_args[3] != NULL) && (k_args[4] != NULL) && (PyErr_Occurred() == NULL))
  {
    rc = kept_asked(k_args, palmar, kr, kept_fn);
  }
  return rc;
}

/* Whether the tail's proprioception, twist (where `told`) and row are tuples of their lengths, or not there. */
static bool tail_shaped(PyObject *prop_o, PyObject *tw_o, PyObject *row_o, bool told)
{
  return ((prop_o == NULL) || (PyTuple_Check(prop_o) && (PyTuple_GET_SIZE(prop_o) >= 1)))
         && (!told || (PyTuple_Check(tw_o) && (PyTuple_GET_SIZE(tw_o) == 3)))
         && ((row_o == NULL) || (PyTuple_Check(row_o) && (PyTuple_GET_SIZE(row_o) == 2)));
}

/* What the tail reads before any write: the proprioception's first, the row's phase and when it was read, this pass's
 * time, whether a twist is asked and whether the fists are kept. */
typedef struct
{
  double prop0;
  double phase;
  double last;
  double now;
  bool   tw_on;
  bool   keeps;
} tail_in_t;

/* What the tail lays: the edge's tuple, the results of capped and of the kept part (NULL where not called), the twist,
 * the legs free, the row, and whether the robot is propped. */
typedef struct
{
  PyObject *ed_t;
  PyObject *c_res;
  PyObject *kr;
  PyObject *twist;
  PyObject *freed;
  PyObject *row;
  bool      propped;
} tail_out_t;

/* The prop, the twist, the row and the latch `f` of shapes known read into `in`: 0 read, 1 miss. */
static int tail_told(PyObject *prop_o, tail_in_t *in, int ok, bool told, PyObject *tw_o, PyObject *row_o,
                     const double *f)
{
  int rc = 1;

  if (prop_o != NULL)
  {
    in->prop0 = quick_float(PyTuple_GET_ITEM(prop_o, 0), &ok);
  }
  for (int i = 0; told && (i < 3); i++)
  {
    if (quick_float(PyTuple_GET_ITEM(tw_o, i), &ok) != 0.0)
    {
      in->tw_on = true;
    }
  }
  if (row_o != NULL)
  {
    in->phase = quick_float(PyTuple_GET_ITEM(row_o, 0), &ok);
    in->last = quick_float(PyTuple_GET_ITEM(row_o, 1), &ok);
  }
  if (ok != 0)
  {
    in->keeps = in->keeps || (f[3] != 0.0) || (f[10] != 0.0) || (f[4] != 0.0) || (f[11] != 0.0);
    rc = 0;
  }
  return rc;
}

/* Tail inputs read from `g`, `s` and the fists' latch before any write into `in`: 0 read, 1 miss. */
static int somatic_tail_read(PyObject *g, PyObject *s, PyObject *latch, tail_in_t *in)
{
  PyObject     *prop_o = got(s, LK_PROP);
  PyObject     *played_o = got(g, LK_PLAYED);
  PyObject     *tw_o = got(g, LK_TWIST);
  PyObject     *row_o = got(g, LK_ROW);
  int           ok = (PyErr_Occurred() == NULL) ? 1 : 0;
  const bool    told = ((played_o == NULL) || (played_o == Py_None)) && (tw_o != NULL) && (tw_o != Py_None);
  const double *f = quick_cf64(latch, FIST_STATE_LEN);
  int           rc = 1;

  in->now = dict_f64(g, LK_T, 0, &ok);
  in->last = in->now;
  if ((ok != 0) && (f != NULL) && tail_shaped(prop_o, tw_o, row_o, told))
  {
    rc = tail_told(prop_o, in, ok, told, tw_o, row_o, f);
  }
  return rc;
}

/* Tail outputs laid in `ask` and `g`: 0 done, -1 error set. */
static int somatic_tail_store(PyObject *g, PyObject *ask, PyObject *had, PyObject *fists_o, const tail_out_t *out)
{
  PyObject  *c_res = out->c_res;
  PyObject  *kr = out->kr;
  const bool bad = (PyDict_SetItem(ask, quick_lk[LK_EDGE], out->ed_t) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_SLIDE], PyTuple_GET_ITEM(c_res, 1)) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_FZ_CAP], PyTuple_GET_ITEM(c_res, 2)) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_HAND_CAP], PyTuple_GET_ITEM(c_res, 3)) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_SLID_CAP], PyTuple_GET_ITEM(c_res, 4)) < 0)
                   || ((had == NULL) && (PyDict_SetItem(g, quick_lk[LK_FISTS], fists_o) < 0))
                   || ((kr != NULL) && ((PyDict_SetItem(ask, quick_lk[LK_POSTURE], PyTuple_GET_ITEM(kr, 0)) < 0)
                                        || (PyDict_SetItem(g, quick_lk[LK_FISTS], PyTuple_GET_ITEM(kr, 1)) < 0)))
                   || (PyDict_SetItem(ask, quick_lk[LK_PROPPED], out->propped ? Py_True : Py_False) < 0)
                   || (PyDict_SetItem(g, quick_lk[LK_ROW], out->row) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_TWIST], out->twist) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_FREE], out->freed) < 0);

  return bad ? -1 : 0;
}

/* The pass a tail ends: its state, its dicts - the robot's, its senses', its ask -, the fists they had, the latch read
 * (theirs, or the reference's own) and the twist asked. */
typedef struct
{
  const som_t *st;
  PyObject    *g;
  PyObject    *s;
  PyObject    *ask;
  PyObject    *had;
  PyObject    *latch;
  PyObject    *tw_o;
} tail_of_t;

/* Which hands are freed by the phase told, the kept part called where one is lit, all of it stored: 0 done, 1 miss,
   -1 error. */
static int tail_kept(const tail_of_t *of, const tail_in_t *in, double phase, tail_out_t *out)
{
  const som_t *st = of->st;
  PyObject    *k_args[6] = {NULL, st->fr_o, NULL, NULL, NULL, of->latch};

  PyTuple_SET_ITEM(out->freed, 0, Py_NewRef((in->tw_on && (phase >= 0.5)) ? Py_True : Py_False));
  PyTuple_SET_ITEM(out->freed, 1, Py_NewRef((in->tw_on && (phase < 0.5)) ? Py_True : Py_False));
  int rc = in->keeps ? somatic_kept(of->g, of->s, of->ask, st->args[10], k_args, st->palmar, &out->kr) : 0;

  if (rc == 0)
  {
    rc = somatic_tail_store(of->g, of->ask, of->had, st->args[13], out);
  }
  return rc;
}

/* The pass's end on what was read: the twist, the hands freed and the row made, kept and stored: 0 done, 1 miss, -1
   error. */
static int tail_made(const tail_of_t *of, const double *sl, const double *way, const tail_in_t *in, tail_out_t *out)
{
  const som_t *st = of->st;
  /* the reference's phase, operation for operation: Python's `%` gives +0.0 for a zero, [0, 1) below it */
  const double soles = (st->l0 + (0.0 + st->l1)) / st->weight;
  const double slide_along = ((sl[0] * way[0]) + (sl[1] * way[1])) + (sl[2] * way[2]);
  double       s_cl = 1.0 - (soles / st->two_rests);
  double       phase = in->tw_on ? fmod(in->phase + (((in->now - in->last) * st->row_bpm) / 60.0), 1.0) : 0.0;

  phase = (phase < 0.0) ? (phase + 1.0) : ((phase == 0.0) ? 0.0 : phase);
  s_cl = (s_cl < 0.0) ? 0.0 : ((s_cl > 1.0) ? 1.0 : s_cl);
  int rc = -1;

  out->twist = in->tw_on ? Py_NewRef(of->tw_o) : quick_tuple3_f64(slide_along * s_cl, 0.0, 0.0);
  out->freed = (out->twist != NULL) ? PyTuple_New(2) : NULL;
  out->row = (out->freed != NULL) ? quick_tuple2_f64(phase, in->now) : NULL;
  out->propped = in->prop0 >= st->prop_on;
  if (out->row != NULL)
  {
    rc = tail_kept(of, in, phase, out);
  }
  return rc;
}

/* The pass's end. All of it is read and checked before its first write: a miss (1) leaves `g` and `ask` as they
 * were for the reference to run on; 0 done, -1 an error set. */
static int somatic_tail(const som_t *st, PyObject *ed_t, PyObject *c_res, const double *way, const double *sl)
{
  PyObject       *g = st->args[0];
  PyObject       *had = got(g, LK_FISTS);
  const tail_of_t of = {st, g, st->args[1], st->args[4], had, (had != NULL) ? had : st->args[13], got(g, LK_TWIST)};
  tail_in_t       in = {0.0, 0.0, 0.0, 0.0, false, st->palmar > 0.0};
  tail_out_t      out = {ed_t, c_res, NULL, NULL, NULL, NULL, false};
  int             rc = somatic_tail_read(g, of.s, of.latch, &in);

  if (rc == 0)
  {
    rc = tail_made(&of, sl, way, &in, &out);
  }
  if (rc == 1)
  {
    PyErr_Clear();
  }
  Py_XDECREF(out.kr);
  Py_XDECREF(out.twist);
  Py_XDECREF(out.freed);
  Py_XDECREF(out.row);
  return rc;
}

/* Unpack somatic constants and indices into `st`: false where invalid (error cleared). */
static bool somatic_consts(som_t *st, const int *nc_ptr)
{
  PyObject *consts = st->args[12];
  int       ok = 0;

  (void)nc_ptr;
  st->slid_idx = (PyErr_Occurred() == NULL) ? PyLong_AsSsize_t(PyTuple_GET_ITEM(consts, 0)) : -1;
  st->wt_idx = (st->slid_idx < 0) ? -1 : PyLong_AsSsize_t(PyTuple_GET_ITEM(consts, 1));
  st->pal_idx = (st->wt_idx < 0) ? -1 : PyLong_AsSsize_t(PyTuple_GET_ITEM(consts, 2));
  ok = (st->pal_idx >= 0) ? 1 : 0;
  st->prop_on = quick_float(PyTuple_GET_ITEM(consts, 3), &ok);
  st->row_bpm = quick_float(PyTuple_GET_ITEM(consts, 4), &ok);
  st->two_rests = quick_float(PyTuple_GET_ITEM(consts, 5), &ok);
  if (ok == 0)
  {
    PyErr_Clear();
  }
  return ok != 0;
}

/* The edge, the loads, the weight and the slide read, their objects built: false where one is no number. */
static bool held_inputs(som_t *st, PyObject *ein, PyObject *ld_o, const double *fr, const double *told, const double *out)
{
  int ok = 1;

  st->e0 = quick_float(PyTuple_GET_ITEM(ein, 0), &ok);
  st->e1 = quick_float(PyTuple_GET_ITEM(ein, 1), &ok);
  st->l0 = quick_float(PyList_GET_ITEM(ld_o, 0), &ok);
  st->l1 = quick_float(PyList_GET_ITEM(ld_o, 1), &ok);
  st->weight = fr[st->wt_idx];
  st->palmar = told[st->pal_idx];
  st->wt_o = (ok != 0) ? PyFloat_FromDouble(st->weight) : NULL;
  st->slid_o = (st->wt_o != NULL) ? PyFloat_FromDouble(out[st->slid_idx]) : NULL;
  bool ready = st->slid_o != NULL;

  if (!ready)
  {
    Py_XDECREF(st->wt_o);
    st->wt_o = NULL;
  }
  return ready;
}

/* Read feet sole dicts, edge/load scalars, and build held input objects in `st`: false on miss (error cleared). */
static bool somatic_read_inputs(som_t *st, PyObject *ein, PyObject *ld_o, PyObject *feet_o, const double *out,
                                const double *told, const double *fr)
{
  PyObject *f0_d = (PyList_Check(feet_o) != 0) ? PyList_GET_ITEM(feet_o, 0) : PyTuple_GET_ITEM(feet_o, 0);
  PyObject *f1_d = (PyList_Check(feet_o) != 0) ? PyList_GET_ITEM(feet_o, 1) : PyTuple_GET_ITEM(feet_o, 1);
  const bool dicts = (PyDict_Check(f0_d) != 0) && (PyDict_Check(f1_d) != 0);
  bool      ready = false;

  st->sole0 = dicts ? got(f0_d, LK_SOLE) : NULL;
  st->sole1 = dicts ? got(f1_d, LK_SOLE) : NULL;
  if ((st->sole0 != NULL) && (st->sole1 != NULL))
  {
    ready = held_inputs(st, ein, ld_o, fr, told, out);
  }
  if (!ready)
  {
    PyErr_Clear();
  }
  return ready;
}

/* Whether `feet_o` is a list or a tuple of two at least. */
static bool pair_laid(PyObject *feet_o)
{
  return (feet_o != NULL) && (((PyList_Check(feet_o) != 0) && (PyList_GET_SIZE(feet_o) >= 2))
                              || ((PyTuple_Check(feet_o) != 0) && (PyTuple_GET_SIZE(feet_o) >= 2)));
}

/* The pass's arrays and the entries of its dicts into `st`, its references taken: false on miss (error cleared). */
static bool somatic_unpacked(som_t *st)
{
  PyObject     *g = st->args[0];
  PyObject     *s = st->args[1];
  PyObject     *ask = st->args[4];
  double       *eb = quick_wf64(st->args[5], 2);
  const double *out = quick_cf64(st->args[2], st->slid_idx + 1);
  const double *told = quick_cf64(st->args[3], st->pal_idx + 1);
  const double *way = quick_cf64(st->args[6], 3);
  PyObject     *feet_o = got(s, LK_FEET);
  PyObject     *ein = got(ask, LK_EDGE);
  PyObject     *ld_o = got(g, LK_LOADS);

  st->fr_o = got(g, LK_FR);
  st->hips_o = got(s, LK_HIPS);
  st->sat_o = got(g, LK_SAT);

  const double *fr = quick_cf64(st->fr_o, st->wt_idx + 1);
  const bool    feet_ok = pair_laid(feet_o);
  const bool    ok = (PyErr_Occurred() == NULL) && (eb != NULL) && (out != NULL) && (told != NULL) && (way != NULL)
                  && (fr != NULL) && (st->hips_o != NULL) && feet_ok && (ein != NULL) && (ld_o != NULL)
                  && (st->sat_o != NULL) && PyTuple_Check(ein) && (PyTuple_GET_SIZE(ein) == 2)
                  && (PyList_Check(ld_o) != 0) && (PyList_GET_SIZE(ld_o) == 2)
                  && somatic_read_inputs(st, ein, ld_o, feet_o, out, told, fr);

  if (ok)
  {
    eb[0] = st->e0;
    eb[1] = st->e1;
    Py_INCREF(st->fr_o);
    Py_INCREF(st->hips_o);
    Py_INCREF(st->sole0);
    Py_INCREF(st->sole1);
    Py_INCREF(st->sat_o);
  }
  else
  {
    PyErr_Clear();
  }
  return ok;
}

/* Check and unpack all arrays and dict entries into `st` before any write: false on miss (error cleared). */
static bool somatic_prep(som_t *st, const int *nc_ptr)
{
  return somatic_consts(st, nc_ptr) && somatic_unpacked(st);
}

/* The `leaned` part asked for its lever and its prop: false where it answers no pair. */
static void leaned_asked(som_t *st, PyObject **ln_res, bool *ok, PyObject **lev_o, PyObject **prp_o)
{
  PyObject *l_args[3] = {st->args[1], st->args[6], st->wt_o};

  *ln_res = PyObject_Vectorcall(st->args[9], l_args, 3, NULL);
  *ok = (*ln_res != NULL) && PyTuple_Check(*ln_res) && (PyTuple_GET_SIZE(*ln_res) == 2);
  if (*ok)
  {
    *lev_o = PyTuple_GET_ITEM(*ln_res, 0);
    *prp_o = PyTuple_GET_ITEM(*ln_res, 1);
  }
}

/* Call `leaned` (when `*nc_ptr` != 0) and `capped`, releasing held input refs: 5-tuple `c_res` or NULL. */
static PyObject *somatic_capped(som_t *st, const int *nc_ptr)
{
  PyObject *z0 = st->args[14];
  PyObject *lev_o = z0;
  PyObject *prp_o = z0;
  PyObject *ln_res = NULL;
  PyObject *c_res = NULL;
  bool      ok = true;

  if ((nc_ptr == NULL) || (*nc_ptr != 0))
  {
    leaned_asked(st, &ln_res, &ok, &lev_o, &prp_o);
  }
  if (ok)
  {
    PyObject *c_args[CAPPED_ARGS] = {st->hips_o, st->sole0,  st->sole1, st->args[3], st->args[5], st->args[7],
                                     st->slid_o, st->wt_o,   st->sat_o, lev_o,       prp_o};

    c_res = PyObject_Vectorcall(st->args[8], c_args, CAPPED_ARGS, NULL);
  }
  Py_DECREF(st->hips_o);
  Py_DECREF(st->sole0);
  Py_DECREF(st->sole1);
  Py_DECREF(st->sat_o);
  Py_DECREF(st->wt_o);
  Py_DECREF(st->slid_o);
  Py_XDECREF(ln_res);
  return c_res;
}

/* The pass's end on the capped part's five: True, False a miss, NULL on an error. */
static PyObject *call_finished(PyObject *c_res, som_t *st)
{
  PyObject *ret = NULL;
  const double *ed_out = quick_cf64(PyTuple_GET_ITEM(c_res, 0), 2);
  const double *slp = quick_cf64(PyTuple_GET_ITEM(c_res, 1), 3);
  const double *wv = quick_cf64(st->args[6], 3);

  if ((ed_out != NULL) && (slp != NULL) && (wv != NULL))
  {
    PyObject *ed_t = quick_tuple2_f64(ed_out[0], ed_out[1]);
    const int trc = (ed_t == NULL) ? -1 : somatic_tail(st, ed_t, c_res, wv, slp);

    Py_XDECREF(ed_t);
    ret = (trc < 0) ? NULL : Py_NewRef((trc == 0) ? Py_True : Py_False);
  }
  else
  {
    ret = Py_NewRef(Py_False);
  }
  return ret;
}

/* Finish `somatic_asked` after `somatic_capped`, releasing `c_res` and `st->fr_o`: Py_True, Py_False, or NULL. */
static PyObject *somatic_call(som_t *st, const int *nc_ptr)
{
  PyObject *c_res = somatic_capped(st, nc_ptr);
  PyObject *ret = NULL;

  if ((c_res != NULL) && PyTuple_Check(c_res) && (PyTuple_GET_SIZE(c_res) == 5))
  {
    ret = call_finished(c_res, st);
  }
  else if (PyErr_Occurred() == NULL)
  {
    ret = Py_NewRef(Py_False);
  }
  else
  {
    /* exception stands */
  }
  Py_XDECREF(c_res);
  Py_DECREF(st->fr_o);
  return ret;
}

PyObject *quick_somatic_asked(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *ret = NULL;

  (void)self;
  if ((n == 15) && (PyDict_Check(args[0]) != 0) && (PyDict_Check(args[1]) != 0) && (PyDict_Check(args[4]) != 0)
      && PyTuple_Check(args[12]) && (PyTuple_GET_SIZE(args[12]) == 6))
  {
    const int *nc_ptr = quick_long_cint(args[11]);
    som_t      st = {args, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                     NULL, NULL, NULL, NULL, NULL, NULL, NULL};

    ret = somatic_prep(&st, nc_ptr) ? somatic_call(&st, nc_ptr) : Py_NewRef(Py_False);
  }
  else
  {
    ret = Py_NewRef(Py_False);
  }
  return ret;
}
