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
    rc = -1;
    k_args[2] = PyFloat_FromDouble(palmar);
    if (k_args[2] != NULL)
    {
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
    }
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

/* Tail inputs read from `g` and `s` before any write: 0 read (`tw_on`, `phase`, `now`, `prop0`, `keeps`), 1 miss. */
static int somatic_tail_read(PyObject *g, PyObject *s, PyObject *had, PyObject *fists_o, const double **ff,
                            double *prop0, double *phase, double *last, double *now, bool *tw_on, bool *keeps)
{
  PyObject *prop_o = got(s, LK_PROP);
  PyObject *played_o = got(g, LK_PLAYED);
  PyObject *tw_o = got(g, LK_TWIST);
  PyObject *row_o = got(g, LK_ROW);
  int       ok = (PyErr_Occurred() == NULL) ? 1 : 0;
  const bool told = ((played_o == NULL) || (played_o == Py_None)) && (tw_o != NULL) && (tw_o != Py_None);
  int       rc = 1;

  *ff = quick_cf64((had != NULL) ? had : fists_o, FIST_STATE_LEN);
  *now = dict_f64(g, LK_T, 0, &ok);
  *last = *now;
  if ((ok != 0) && (*ff != NULL) && tail_shaped(prop_o, tw_o, row_o, told))
  {
    if (prop_o != NULL)
    {
      *prop0 = quick_float(PyTuple_GET_ITEM(prop_o, 0), &ok);
    }
    for (int i = 0; told && (i < 3); i++)
    {
      if (quick_float(PyTuple_GET_ITEM(tw_o, i), &ok) != 0.0)
      {
        *tw_on = true;
      }
    }
    if (row_o != NULL)
    {
      *phase = quick_float(PyTuple_GET_ITEM(row_o, 0), &ok);
      *last = quick_float(PyTuple_GET_ITEM(row_o, 1), &ok);
    }
    if (ok != 0)
    {
      const double *f = *ff;

      *keeps = *keeps || (f[3] != 0.0) || (f[10] != 0.0) || (f[4] != 0.0) || (f[11] != 0.0);
      rc = 0;
    }
  }
  return rc;
}

/* Tail outputs laid in `ask` and `g`: 0 done, -1 error set. */
static int somatic_tail_store(PyObject *g, PyObject *ask, PyObject *had, PyObject *fists_o, PyObject *ed_t,
                              PyObject *c_res, PyObject *kr, PyObject *tw_out, PyObject *fr_out, PyObject *nr,
                              bool propped)
{
  const bool bad = (PyDict_SetItem(ask, quick_lk[LK_EDGE], ed_t) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_SLIDE], PyTuple_GET_ITEM(c_res, 1)) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_FZ_CAP], PyTuple_GET_ITEM(c_res, 2)) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_HAND_CAP], PyTuple_GET_ITEM(c_res, 3)) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_SLID_CAP], PyTuple_GET_ITEM(c_res, 4)) < 0)
                   || ((had == NULL) && (PyDict_SetItem(g, quick_lk[LK_FISTS], fists_o) < 0))
                   || ((kr != NULL) && ((PyDict_SetItem(ask, quick_lk[LK_POSTURE], PyTuple_GET_ITEM(kr, 0)) < 0)
                                        || (PyDict_SetItem(g, quick_lk[LK_FISTS], PyTuple_GET_ITEM(kr, 1)) < 0)))
                   || (PyDict_SetItem(ask, quick_lk[LK_PROPPED], propped ? Py_True : Py_False) < 0)
                   || (PyDict_SetItem(g, quick_lk[LK_ROW], nr) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_TWIST], tw_out) < 0)
                   || (PyDict_SetItem(ask, quick_lk[LK_FREE], fr_out) < 0);

  return bad ? -1 : 0;
}

/* The pass's end. All of it is read and checked before its first write: a miss (1) leaves `g` and `ask` as they
 * were for the reference to run on; 0 done, -1 an error set. */
static int somatic_tail(const som_t *st, PyObject *ed_t, PyObject *c_res, const double *way, const double *sl)
{
  PyObject     *g = st->args[0];
  PyObject     *s = st->args[1];
  PyObject     *ask = st->args[4];
  PyObject     *had = got(g, LK_FISTS);
  PyObject     *tw_o = got(g, LK_TWIST);
  const double *ff = NULL;
  double        prop0 = 0.0;
  double        phase = 0.0;
  double        last = 0.0;
  double        now = 0.0;
  bool          tw_on = false;
  bool          keeps = st->palmar > 0.0;
  int           rc = somatic_tail_read(g, s, had, st->args[13], &ff, &prop0, &phase, &last, &now, &tw_on, &keeps);
  PyObject     *kr = NULL;
  PyObject     *tw_out = NULL;
  PyObject     *fr_out = NULL;
  PyObject     *nr = NULL;

  if (rc == 0)
  {
    /* the reference's phase, operation for operation: Python's `%` gives +0.0 for a zero, [0, 1) below it */
    const double soles = (st->l0 + (0.0 + st->l1)) / st->weight;
    const double slide_along = ((sl[0] * way[0]) + (sl[1] * way[1])) + (sl[2] * way[2]);
    double       s_cl = 1.0 - (soles / st->two_rests);

    phase = tw_on ? fmod(phase + (((now - last) * st->row_bpm) / 60.0), 1.0) : 0.0;
    phase = (phase < 0.0) ? (phase + 1.0) : ((phase == 0.0) ? 0.0 : phase);
    s_cl = (s_cl < 0.0) ? 0.0 : ((s_cl > 1.0) ? 1.0 : s_cl);
    rc = -1;
    tw_out = tw_on ? Py_NewRef(tw_o) : quick_tuple3_f64(slide_along * s_cl, 0.0, 0.0);
    fr_out = (tw_out != NULL) ? PyTuple_New(2) : NULL;
    nr = (fr_out != NULL) ? quick_tuple2_f64(phase, now) : NULL;
    if (nr != NULL)
    {
      PyObject *k_args[6] = {NULL, st->fr_o, NULL, NULL, NULL, (had != NULL) ? had : st->args[13]};

      PyTuple_SET_ITEM(fr_out, 0, Py_NewRef((tw_on && (phase >= 0.5)) ? Py_True : Py_False));
      PyTuple_SET_ITEM(fr_out, 1, Py_NewRef((tw_on && (phase < 0.5)) ? Py_True : Py_False));
      rc = keeps ? somatic_kept(g, s, ask, st->args[10], k_args, st->palmar, &kr) : 0;
      if (rc == 0)
      {
        rc = somatic_tail_store(g, ask, had, st->args[13], ed_t, c_res, kr, tw_out, fr_out, nr, prop0 >= st->prop_on);
      }
    }
  }
  if (rc == 1)
  {
    PyErr_Clear();
  }
  Py_XDECREF(kr);
  Py_XDECREF(tw_out);
  Py_XDECREF(fr_out);
  Py_XDECREF(nr);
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

/* Read feet sole dicts, edge/load scalars, and build held input objects in `st`: false on miss (error cleared). */
static bool somatic_read_inputs(som_t *st, PyObject *ein, PyObject *ld_o, PyObject *feet_o, const double *out,
                                const double *told, const double *fr)
{
  PyObject *f0_d = (PyList_Check(feet_o) != 0) ? PyList_GET_ITEM(feet_o, 0) : PyTuple_GET_ITEM(feet_o, 0);
  PyObject *f1_d = (PyList_Check(feet_o) != 0) ? PyList_GET_ITEM(feet_o, 1) : PyTuple_GET_ITEM(feet_o, 1);
  bool      ready = false;

  if ((PyDict_Check(f0_d) != 0) && (PyDict_Check(f1_d) != 0))
  {
    int ok = 1;

    st->sole0 = got(f0_d, LK_SOLE);
    st->sole1 = got(f1_d, LK_SOLE);
    if ((st->sole0 != NULL) && (st->sole1 != NULL))
    {
      st->e0 = quick_float(PyTuple_GET_ITEM(ein, 0), &ok);
      st->e1 = quick_float(PyTuple_GET_ITEM(ein, 1), &ok);
      st->l0 = quick_float(PyList_GET_ITEM(ld_o, 0), &ok);
      st->l1 = quick_float(PyList_GET_ITEM(ld_o, 1), &ok);
      st->weight = fr[st->wt_idx];
      st->palmar = told[st->pal_idx];
      st->wt_o = (ok != 0) ? PyFloat_FromDouble(st->weight) : NULL;
      st->slid_o = (st->wt_o != NULL) ? PyFloat_FromDouble(out[st->slid_idx]) : NULL;
      ready = st->slid_o != NULL;
      if (!ready)
      {
        Py_XDECREF(st->wt_o);
        st->wt_o = NULL;
      }
    }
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

/* Check and unpack all arrays and dict entries into `st` before any write: false on miss (error cleared). */
static bool somatic_prep(som_t *st, const int *nc_ptr)
{
  PyObject *g = st->args[0];
  PyObject *s = st->args[1];
  PyObject *ask = st->args[4];
  bool      ok = somatic_consts(st, nc_ptr);

  if (ok)
  {
    double       *eb = quick_wf64(st->args[5], 2);
    const double *out = quick_cf64(st->args[2], st->slid_idx + 1);
    const double *told = quick_cf64(st->args[3], st->pal_idx + 1);
    const double *way = quick_cf64(st->args[6], 3);
    PyObject     *feet_o = got(s, LK_FEET);
    PyObject     *ein = got(ask, LK_EDGE);
    PyObject     *ld_o = got(g, LK_LOADS);
    const double *fr = NULL;
    bool          feet_ok;

    st->fr_o = got(g, LK_FR);
    st->hips_o = got(s, LK_HIPS);
    st->sat_o = got(g, LK_SAT);
    fr = quick_cf64(st->fr_o, st->wt_idx + 1);
    feet_ok = pair_laid(feet_o);
    if ((PyErr_Occurred() == NULL) && (eb != NULL) && (out != NULL) && (told != NULL) && (way != NULL) && (fr != NULL)
        && (st->hips_o != NULL) && feet_ok && (ein != NULL) && (ld_o != NULL) && (st->sat_o != NULL)
        && PyTuple_Check(ein) && (PyTuple_GET_SIZE(ein) == 2) && (PyList_Check(ld_o) != 0)
        && (PyList_GET_SIZE(ld_o) == 2) && somatic_read_inputs(st, ein, ld_o, feet_o, out, told, fr))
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
      ok = false;
    }
  }
  return ok;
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
    PyObject *l_args[3] = {st->args[1], st->args[6], st->wt_o};

    ln_res = PyObject_Vectorcall(st->args[9], l_args, 3, NULL);
    ok = (ln_res != NULL) && PyTuple_Check(ln_res) && (PyTuple_GET_SIZE(ln_res) == 2);
    if (ok)
    {
      lev_o = PyTuple_GET_ITEM(ln_res, 0);
      prp_o = PyTuple_GET_ITEM(ln_res, 1);
    }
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

/* Finish `somatic_asked` after `somatic_capped`, releasing `c_res` and `st->fr_o`: Py_True, Py_False, or NULL. */
static PyObject *somatic_call(som_t *st, const int *nc_ptr)
{
  PyObject *c_res = somatic_capped(st, nc_ptr);
  PyObject *ret = NULL;

  if ((c_res != NULL) && PyTuple_Check(c_res) && (PyTuple_GET_SIZE(c_res) == 5))
  {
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
    const int *nc_ptr = (const int *)PyLong_AsVoidPtr(args[11]);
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
