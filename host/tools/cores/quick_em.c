/** quick_em.c - CPython C-API glue for emancipation.step and emancipation.opened: their parts called directly via
 * PyObject_Vectorcall, no Python or numpy glue a pass. */
#define NO_IMPORT_ARRAY
#include "quick_glue.h"

#include <stdbool.h>
#include <string.h>

/* How many arguments the gated part takes, the release's, and the opening's. */
#define GATED_ARGS 7
#define REL_ARGS 4
#define OPEN_ARGS 6
/* How many values of the gait's dict the opening's part reads, and how many arguments quick_em_opened takes. */
#define OPEN_KEYS 11
#define OPENED_ARGS 11

/* em_step's arguments, in order (emancipation.step's glue). */
enum
{
  EM_G, EM_S, EM_OUT, EM_TOLD, EM_DT, EM_LOADS, EM_NO_REL, EM_ASKED, EM_GATED, EM_REL, EM_W, EM_FL, EM_LG, EM_LEGS,
  EM_MISS, EM_ARGS
};

/* An emancipation step's call: its arguments, what it reads of its dicts, the floats it makes and its parts'
 * results, each held across the parts' calls and let go after. */
typedef struct
{
  PyObject *const *args;
  PyObject        *fr_o;
  PyObject        *a_o;
  PyObject        *y_o;
  PyObject        *hr_o;
  PyObject        *ld_o;
  PyObject        *com_o;
  PyObject        *vcom_o;
  PyObject        *was_o;
  PyObject        *sat_o;
  PyObject        *fl_o;
  PyObject        *ask_res;
  PyObject        *g_res;
  PyObject        *rel_res;
  Py_ssize_t       lg_idx;
  double           sat;
  double           fl;
  double           wt_val;
} em_call_t;

/* Whether each of idx[0..n) is a place in an array of nout: checked before the first of them is written. */
static bool within(const npy_intp *idx, npy_intp n, npy_intp nout)
{
  bool in = true;

  for (npy_intp i = 0; in && (i < n); i++)
  {
    in = (idx[i] >= 0) && (idx[i] < nout);
  }
  return in;
}

/* Whether the legs' places `legs` are a C-contiguous array of places, three rows of them at least. */
static bool em_legs(PyObject *legs)
{
  return PyArray_Check(legs) && PyArray_IS_C_CONTIGUOUS(quick_as_arr(legs))
         && (PyArray_NDIM(quick_as_arr(legs)) == 2) && (PyArray_DIM(quick_as_arr(legs), 0) >= 3)
         && (PyArray_DESCR(quick_as_arr(legs))->type_num == (int)NPY_INTP);
}

/* `part` at rest, its call skipped: its working set's 0 in `g`, as composer.rested lays it. */
static int em_rested(PyObject *g, PyObject *part)
{
  int       laid = -1;
  PyObject *name = PyObject_GetAttrString(part, "part");
  PyObject *zero = (name != NULL) ? PyLong_FromLong(0L) : NULL;
  PyObject *w = (zero != NULL) ? PyDict_GetItemString(g, "working") : NULL; /* borrowed */
  PyObject *made = ((zero != NULL) && (w == NULL)) ? PyDict_New() : NULL;

  if ((made != NULL) && (PyDict_SetItemString(g, "working", made) == 0))
  {
    w = made; /* g holds it */
  }
  if ((name != NULL) && (zero != NULL) && (w != NULL))
  {
    laid = PyDict_SetItem(w, name, zero);
  }
  Py_XDECREF(made);
  Py_XDECREF(name);
  Py_XDECREF(zero);
  return laid;
}

/* The release's results laid in the gait's dict and its emancipation dict beside the asked part's and the gated one's
 * `parts_o` and `sup_o`: 0, -1 on an error. */
static int em_dicts(const em_call_t *c, PyObject *parts_o, PyObject *sup_o)
{
  PyObject  *g = c->args[EM_G];
  PyObject  *rel_res = c->rel_res;
  PyObject  *em_d = PyDict_New();
  const bool bad = (em_d == NULL) || (PyDict_SetItem(g, quick_lk[LK_SAT], c->sat_o) < 0)
                   || (PyDict_SetItem(em_d, quick_lk[LK_IOTA], PyTuple_GET_ITEM(c->ask_res, 1)) < 0)
                   || (PyDict_SetItem(em_d, quick_lk[LK_ETA], PyTuple_GET_ITEM(rel_res, 0)) < 0)
                   || (PyDict_SetItem(em_d, quick_lk[LK_PARTS], parts_o) < 0)
                   || (PyDict_SetItem(em_d, quick_lk[LK_XI], PyTuple_GET_ITEM(c->ask_res, 3)) < 0)
                   || (PyDict_SetItem(em_d, quick_lk[LK_OM], PyTuple_GET_ITEM(c->ask_res, 2)) < 0)
                   || (PyDict_SetItem(em_d, quick_lk[LK_SUPPORT], sup_o) < 0)
                   || (PyDict_SetItem(g, quick_lk[LK_EMANCIPATED], PyTuple_GET_ITEM(rel_res, 1)) < 0)
                   || (PyDict_SetItem(g, quick_lk[LK_UNANCHORED], PyTuple_GET_ITEM(rel_res, 3)) < 0)
                   || (PyDict_SetItem(g, quick_lk[LK_LET_CAP], PyTuple_GET_ITEM(rel_res, 4)) < 0)
                   || (PyDict_SetItem(g, quick_lk[LK_FREED], PyTuple_GET_ITEM(rel_res, 5)) < 0)
                   || (PyDict_SetItem(g, quick_lk[LK_EMANCIPATION], em_d) < 0);

  Py_XDECREF(em_d);
  return bad ? -1 : 0;
}

/* The release's results stored, `r_idx` the places in the step's output its three rows of `nleg` go to, each checked
 * before the first is written: the step's result, `miss` where an array is not as traced, NULL on an error. */
static PyObject *em_store(const em_call_t *c, const npy_intp *r_idx, npy_intp nleg, PyObject *parts_o, PyObject *sup_o)
{
  PyArrayObject *out_o = quick_as_arr(c->args[EM_OUT]);
  PyArrayObject *hr_o = quick_as_arr(c->hr_o);
  PyObject      *rel_res = c->rel_res;
  double        *out = quick_arr_f64(out_o);
  const npy_intp nout = PyArray_SIZE(out_o);
  double        *a_ptr = quick_arr_f64(quick_as_arr(c->a_o));
  double        *hr = quick_arr_f64(hr_o);
  const double  *lg = quick_cf64(PyTuple_GET_ITEM(rel_res, 2), 2);
  const double  *hd = quick_cf64(PyTuple_GET_ITEM(rel_res, 6), nleg);
  const double  *rt = quick_cf64(PyTuple_GET_ITEM(rel_res, 7), nleg);
  const double  *ac = quick_cf64(PyTuple_GET_ITEM(rel_res, 8), nleg);
  const double  *src[3] = {hd, rt, ac};
  PyObject      *ret = NULL;

  if ((lg != NULL) && (hd != NULL) && (rt != NULL) && (ac != NULL)
      && (PyArray_SIZE(hr_o) >= nleg) && within(r_idx, 3 * nleg, nout))
  {
    for (int k = 0; k < 3; k++)
    {
      for (npy_intp i = 0; i < nleg; i++)
      {
        out[r_idx[(k * nleg) + i]] = src[k][i];
      }
    }
    a_ptr[c->lg_idx] = lg[0];
    a_ptr[c->lg_idx + 1] = lg[1];
    (void)memcpy(hr, hd, (size_t)nleg * sizeof(double));
    if (em_dicts(c, parts_o, sup_o) == 0)
    {
      ret = Py_NewRef(PyTuple_GET_ITEM(rel_res, 1));
    }
  }
  else
  {
    ret = Py_NewRef(c->args[EM_MISS]);
  }
  return ret;
}

/* The release's results checked and stored (em_store), the gated part's `parts_o` and `sup_o` beside them: its
 * result, `miss` where an array is not as traced, NULL on an error. */
static PyObject *em_stored(const em_call_t *c, PyObject *parts_o, PyObject *sup_o)
{
  PyObject *const *args = c->args;
  PyObject        *legs = args[EM_LEGS];
  PyObject        *ret = NULL;

  if ((quick_wf64(c->a_o, c->lg_idx + 2) != NULL) && (quick_wf64(c->hr_o, 1) != NULL)
      && (quick_wf64(args[EM_OUT], 1) != NULL) && em_legs(legs))
  {
    ret = em_store(c, quick_arr_cintp(quick_as_arr(legs)), PyArray_DIM(quick_as_arr(legs), 1),
                   parts_o, sup_o);
  }
  else
  {
    ret = Py_NewRef(args[EM_MISS]);
  }
  return ret;
}

/* The release's part called on the gated part's activity (`given` 1) or at rest (0), its results stored: its result,
 * `miss` where an array is not as traced, NULL on an error. */
static PyObject *em_released(em_call_t *c, int given)
{
  PyObject *const *args = c->args;
  PyObject        *eta_in = (given > 0) ? PyTuple_GET_ITEM(c->g_res, 0) : args[EM_NO_REL];
  PyObject        *parts_o = (given > 0) ? PyTuple_GET_ITEM(c->g_res, 1) : Py_None;
  PyObject        *sup_o = (given > 0) ? PyTuple_GET_ITEM(c->g_res, 2) : Py_None;
  PyObject        *ret = NULL;

  if ((quick_wf64(c->a_o, c->lg_idx + 2) != NULL) && (quick_wf64(c->hr_o, 1) != NULL)
      && (quick_wf64(args[EM_OUT], 1) != NULL))
  {
    PyObject *g_in = PyTuple_Pack(5, c->was_o, PyTuple_GET_ITEM(c->ask_res, 1), eta_in,
                                  PyTuple_GET_ITEM(c->ask_res, 0), c->sat_o);
    PyObject *b_in = (g_in != NULL) ? PyTuple_Pack(5, args[EM_TOLD], c->a_o, c->y_o, c->com_o, args[EM_LOADS]) : NULL;
    PyObject *r_in = (b_in != NULL) ? PyTuple_Pack(3, c->fr_o, c->hr_o, args[EM_OUT]) : NULL;

    if (r_in != NULL)
    {
      PyObject *rel_args[REL_ARGS] = {g_in, b_in, r_in, args[EM_DT]};

      c->rel_res = PyObject_Vectorcall(args[EM_REL], rel_args, REL_ARGS, NULL);
    }
    Py_XDECREF(r_in);
    Py_XDECREF(b_in);
    Py_XDECREF(g_in);
    if ((c->rel_res != NULL) && PyTuple_Check(c->rel_res) && (PyTuple_GET_SIZE(c->rel_res) == 9))
    {
      ret = em_stored(c, parts_o, sup_o);
    }
  }
  else
  {
    ret = Py_NewRef(args[EM_MISS]);
  }
  return ret;
}

/* The gated part called where the asked `iota` is off zero, its activity; at rest its rest, 0 laid: 1 called, 0 at
 * rest, -1 on an error. */
static int em_gated(em_call_t *c, const double *iota)
{
  PyObject *const *args = c->args;
  int              given = -1;

  if ((iota[0] != 0.0) || (iota[1] != 0.0))
  {
    PyObject *wt_o = PyFloat_FromDouble(c->wt_val);
    PyObject *moving = (wt_o != NULL) ? PyTuple_Pack(3, PyTuple_GET_ITEM(c->ask_res, 3), c->vcom_o, wt_o) : NULL;
    PyObject *g_args[GATED_ARGS] = {args[EM_G], args[EM_S], args[EM_TOLD], c->fl_o, PyTuple_GET_ITEM(c->ask_res, 1),
                                    args[EM_LOADS], moving};

    c->g_res = (moving != NULL) ? PyObject_Vectorcall(args[EM_GATED], g_args, GATED_ARGS, NULL) : NULL;
    Py_XDECREF(moving);
    Py_XDECREF(wt_o);
    given = ((c->g_res != NULL) && PyTuple_Check(c->g_res) && (PyTuple_GET_SIZE(c->g_res) == 3)) ? 1 : -1;
  }
  else
  {
    given = (em_rested(args[EM_G], args[EM_GATED]) == 0) ? 0 : -1;
  }
  return given;
}

/* The asked part called, then the gated part and the release's: the step's result, `miss` where one is not as
 * traced, NULL with an error - or none set, which the caller takes for a miss. */
static PyObject *em_called(em_call_t *c)
{
  PyObject *const *args = c->args;
  PyObject        *ask_args[7] = {c->was_o, c->sat_o, args[EM_TOLD], args[EM_OUT], c->com_o, c->vcom_o, c->fl_o};
  PyObject        *ret = NULL;
  int              given = -1;

  c->ask_res = PyObject_Vectorcall(args[EM_ASKED], ask_args, 7, NULL);
  if ((c->ask_res != NULL) && PyTuple_Check(c->ask_res) && (PyTuple_GET_SIZE(c->ask_res) == 4))
  {
    const double *iota = quick_cf64(PyTuple_GET_ITEM(c->ask_res, 1), 2);

    if (iota != NULL)
    {
      given = em_gated(c, iota);
    }
    else
    {
      ret = Py_NewRef(args[EM_MISS]);
    }
  }
  if (given >= 0)
  {
    ret = em_released(c, given);
  }
  return ret;
}

/* The step's floats made and what it read held across its parts' calls (em_called), each let go after in the order
 * it was taken: its result, `miss` where none came and no error stands, NULL with an error. */
static PyObject *em_held(em_call_t *c)
{
  PyObject *ret = NULL;

  c->sat_o = PyFloat_FromDouble(c->sat);
  c->fl_o = (c->sat_o != NULL) ? PyFloat_FromDouble(c->fl) : NULL;
  c->was_o = (c->fl_o != NULL) ? PyDict_GetItemWithError(c->args[EM_G], quick_lk[LK_EMANCIPATED]) : NULL;
  if ((c->was_o == NULL) && (c->fl_o != NULL) && (PyErr_Occurred() == NULL))
  {
    c->was_o = c->args[EM_NO_REL];
  }
  if (c->was_o != NULL)
  {
    Py_INCREF(c->was_o);
    Py_INCREF(c->fr_o);
    Py_INCREF(c->a_o);
    Py_INCREF(c->y_o);
    Py_INCREF(c->hr_o);
    Py_INCREF(c->com_o);
    Py_INCREF(c->vcom_o);
    ret = em_called(c);
    Py_DECREF(c->vcom_o);
    Py_DECREF(c->com_o);
    Py_DECREF(c->hr_o);
    Py_DECREF(c->y_o);
    Py_DECREF(c->a_o);
    Py_DECREF(c->fr_o);
    Py_DECREF(c->was_o);
    Py_DECREF(c->sat_o);
    Py_DECREF(c->fl_o);
    Py_XDECREF(c->ask_res);
    Py_XDECREF(c->g_res);
    Py_XDECREF(c->rel_res);
    ret = ((ret == NULL) && (PyErr_Occurred() == NULL)) ? Py_NewRef(c->args[EM_MISS]) : ret;
  }
  else
  {
    Py_XDECREF(c->sat_o);
    Py_XDECREF(c->fl_o);
  }
  return ret;
}

/* The step's arrays and floats read and checked before the first write (false where one is not as traced, or an
 * error stands); its loads laid, its seat's `sat`, the floor's and the weight's rows read into `c`. */
static bool em_checked(em_call_t *c, Py_ssize_t w_idx, Py_ssize_t fl_idx)
{
  PyObject *const *args = c->args;
  double          *loads = quick_wf64(args[EM_LOADS], 2);
  const double    *fr = quick_cf64(c->fr_o, ((w_idx > fl_idx) ? w_idx : fl_idx) + 1);
  bool             ok = (PyErr_Occurred() == NULL) && (quick_wf64(args[EM_OUT], 1) != NULL) && (loads != NULL)
                        && (fr != NULL) && (quick_wf64(c->a_o, c->lg_idx + 2) != NULL)
                        && (quick_wf64(c->hr_o, 1) != NULL) && (c->y_o != NULL) && (quick_cf64(c->com_o, 3) != NULL)
                        && (quick_cf64(c->vcom_o, 3) != NULL) && (c->ld_o != NULL) && PyList_Check(c->ld_o)
                        && (PyList_GET_SIZE(c->ld_o) == 2) && em_legs(args[EM_LEGS]);

  if (ok)
  {
    int          read = 1;
    const double d0 = quick_float(PyList_GET_ITEM(c->ld_o, 0), &read);
    const double d1 = quick_float(PyList_GET_ITEM(c->ld_o, 1), &read);
    const double sat = dict_f64(args[EM_G], LK_SAT, 1, &read);
    const double s_on = dict_f64(args[EM_G], LK_SEAT_ON, 1, &read);
    const double stay = sat * dict_f64(args[EM_G], LK_SEAT_NEAR, 1, &read);

    ok = read != 0;
    if (ok)
    {
      loads[0] = d0;
      loads[1] = d1;
      c->sat = (stay > s_on) ? stay : s_on; /* Python's max: its first on a tie or a NaN */
      c->wt_val = fr[w_idx];
      c->fl = fr[fl_idx];
    }
  }
  return ok;
}

/* em_step's call, its two dicts checked: its reads, then its parts called; `miss` where a read is not as traced,
 * NULL with an error. */
static PyObject *em_stepped(PyObject *const *args)
{
  /* each read only where the one before it was: -1 is an error's, and no place in an array */
  const Py_ssize_t w_idx = PyLong_AsSsize_t(args[EM_W]);
  const Py_ssize_t fl_idx = (w_idx < 0) ? -1 : PyLong_AsSsize_t(args[EM_FL]);
  const Py_ssize_t lg_idx = (fl_idx < 0) ? -1 : PyLong_AsSsize_t(args[EM_LG]);
  PyObject        *ret = NULL;

  if (lg_idx >= 0)
  {
    em_call_t c = {args, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, lg_idx, 0.0,
                   0.0, 0.0};

    c.fr_o = got(args[EM_G], LK_FR);
    c.a_o = got(args[EM_G], LK_A);
    c.y_o = got(args[EM_G], LK_Y);
    c.hr_o = got(args[EM_G], LK_HELD_REF);
    c.ld_o = got(args[EM_G], LK_LOADS);
    c.com_o = got(args[EM_S], LK_COM);
    c.vcom_o = got(args[EM_S], LK_VCOM);
    if (em_checked(&c, w_idx, fl_idx))
    {
      ret = em_held(&c);
    }
    else
    {
      PyErr_Clear();
      ret = Py_NewRef(args[EM_MISS]);
    }
  }
  else
  {
    PyErr_Clear();
    ret = Py_NewRef(args[EM_MISS]);
  }
  return ret;
}

PyObject *quick_em_step(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *ret = NULL;

  (void)self;
  if (n == EM_ARGS)
  {
    ret = (PyDict_Check(args[EM_G]) && PyDict_Check(args[EM_S])) ? em_stepped(args) : Py_NewRef(args[EM_MISS]);
  }
  else
  {
    PyErr_SetString(PyExc_TypeError, "em_step(...) expects 15 arguments");
  }
  return ret;
}

/* ---- quick_em_opened: emancipation.opened in CPython C-API -------------------------- */

/* emancipation.opened's results `res` laid: the opening's posture and reference copied, the open's gains and the hang
 * asked; the hips' part called where a leg lets go. True, NULL on an error. */
static PyObject *em_open_laid(PyObject *const *args, PyObject *res, double *ap, double *qo, npy_intp nq,
                              const double *ref, const double *pos)
{
  PyObject *ret = NULL;
  PyObject *ot;

  (void)memcpy(qo, ref, (size_t)nq * sizeof(double));
  (void)memcpy(ap, pos, (size_t)nq * sizeof(double));
  ot = PyTuple_New(3);
  if (ot != NULL)
  {
    bool bad;

    PyTuple_SET_ITEM(ot, 0, Py_NewRef(args[7]));
    PyTuple_SET_ITEM(ot, 1, Py_NewRef(args[8]));
    PyTuple_SET_ITEM(ot, 2, Py_NewRef(PyTuple_GET_ITEM(res, 3)));
    bad = (PyDict_SetItem(args[0], quick_lk[LK_HIGH], PyTuple_GET_ITEM(res, 0)) < 0)
          || (PyDict_SetItem(args[2], quick_lk[LK_OPEN], ot) < 0)
          || (PyDict_SetItem(args[2], quick_lk[LK_LET_HOLD], PyTuple_GET_ITEM(res, 4)) < 0)
          || (PyDict_SetItem(args[2], quick_lk[LK_HANG], PyTuple_GET_ITEM(res, 5)) < 0)
          || (PyDict_SetItem(args[2], quick_lk[LK_HANG_RATE], args[9]) < 0);
    Py_DECREF(ot);
    ret = bad ? NULL : Py_True;
  }
  return ret;
}

/* The hips' part (args[5]) called where the opening lets a leg go: True, NULL on an error. */
static PyObject *em_hipped(PyObject *const *args)
{
  const double *lg = quick_cf64(args[6], 2);
  PyObject     *ret = Py_NewRef(Py_True);

  if ((lg != NULL) && ((lg[0] > 0.5) || (lg[1] > 0.5)))
  {
    PyObject *h_args[3] = {args[0], args[1], args[2]};
    PyObject *hr = PyObject_Vectorcall(args[5], h_args, 3, NULL);

    if (hr == NULL)
    {
      Py_CLEAR(ret);
    }
    else
    {
      Py_DECREF(hr);
    }
  }
  return ret;
}

/* The opening's part called on what the posture and the reference hold (`gv`, `sq_o`, `iota_o`), they held across
 * it: its results laid where they are as traced - True -, False where not, NULL on an error. */
static PyObject *em_open_called(PyObject *const *args, PyObject *sq_o, PyObject *iota_o, PyObject *ap_o,
                                PyObject *qo_o, PyObject *const *gv)
{
  PyObject *leg_in = PyTuple_Pack(4, args[6], iota_o, gv[4], gv[10]);
  PyObject *state_in = (leg_in != NULL) ? PyTuple_Pack(5, sq_o, gv[0], gv[1], gv[2], PyTuple_GET_ITEM(args[10], 0))
                                        : NULL;
  PyObject *env_in = (state_in != NULL) ? PyTuple_Pack(3, gv[3], PyTuple_GET_ITEM(args[10], 1), gv[5]) : NULL;
  PyObject *posture_in = (env_in != NULL) ? PyTuple_Pack(4, ap_o, gv[6], qo_o, gv[7]) : NULL;
  PyObject *bounds_in = (posture_in != NULL) ? PyTuple_Pack(2, gv[8], gv[9]) : NULL;
  PyObject *res = NULL;
  PyObject *ret = NULL;

  Py_INCREF(ap_o);
  Py_INCREF(qo_o);
  if (bounds_in != NULL)
  {
    PyObject *op_args[OPEN_ARGS] = {leg_in, state_in, env_in, posture_in, bounds_in, args[3]};

    res = PyObject_Vectorcall(args[4], op_args, OPEN_ARGS, NULL);
  }
  Py_XDECREF(bounds_in);
  Py_XDECREF(posture_in);
  Py_XDECREF(env_in);
  Py_XDECREF(state_in);
  Py_XDECREF(leg_in);
  if ((res != NULL) && PyTuple_Check(res) && (PyTuple_GET_SIZE(res) == 6))
  {
    double        *ap = quick_wf64(ap_o, 1);
    double        *qo = quick_wf64(qo_o, 1);
    const npy_intp nq = (qo != NULL) ? PyArray_SIZE(quick_as_arr(qo_o)) : -1;
    const double  *ref = (nq > 0) ? quick_cf64(PyTuple_GET_ITEM(res, 1), nq) : NULL;
    const double  *pos = (nq > 0) ? quick_cf64(PyTuple_GET_ITEM(res, 2), nq) : NULL;

    if ((ap != NULL) && (qo != NULL) && (ref != NULL) && (pos != NULL) && (PyArray_SIZE(quick_as_arr(ap_o)) == nq))
    {
      ret = em_open_laid(args, res, ap, qo, nq, ref, pos);
    }
    else
    {
      ret = Py_False;
    }
  }
  Py_DECREF(ap_o);
  Py_DECREF(qo_o);
  Py_XDECREF(res);
  return ((ret == NULL) && (PyErr_Occurred() == NULL)) ? Py_False : ret;
}

/* emancipation.opened's call, its arguments checked: True where it was laid, False where it was not as traced, NULL
 * with an error. */
static PyObject *em_opening(PyObject *const *args)
{
  static const int g_keys[OPEN_KEYS] = {
    LK_FR, LK_A, LK_Y, LK_HIGH, LK_FREED, LK_SAT, LK_BEND, LK_POSTURE, LK_Q_LO, LK_Q_HI, LK_EMANCIPATED
  };
  PyObject     *em_d = got(args[0], LK_EMANCIPATION);
  PyObject     *iota_o = ((em_d != NULL) && PyDict_Check(em_d)) ? got(em_d, LK_IOTA) : NULL;
  PyObject     *sq_o = got(args[1], LK_Q);
  PyObject     *ap_o = got(args[2], LK_POSTURE);
  PyObject     *qo_o = got(args[0], LK_Q_OPEN);
  const double *ap = quick_wf64(ap_o, 1);
  const double *qo = quick_wf64(qo_o, 1);
  const double *lg = quick_cf64(args[6], 2);
  PyObject     *gv[OPEN_KEYS];
  bool          ok = (PyErr_Occurred() == NULL) && (iota_o != NULL) && (sq_o != NULL) && (ap != NULL) && (qo != NULL)
                     && (lg != NULL);
  PyObject     *ret = Py_False;

  for (int i = 0; ok && (i < OPEN_KEYS); i++)
  {
    gv[i] = got(args[0], g_keys[i]);
    ok = gv[i] != NULL;
  }
  if (ok)
  {
    ret = em_open_called(args, sq_o, iota_o, ap_o, qo_o, gv);
    ret = (ret == Py_True) ? em_hipped(args) : ret;
  }
  else
  {
    PyErr_Clear();
  }
  return (ret == Py_False) ? Py_NewRef(Py_False) : ret;
}

PyObject *quick_em_opened(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *ret = NULL;

  (void)self;
  if ((n == OPENED_ARGS) && PyDict_Check(args[0]) && PyDict_Check(args[1]) && PyDict_Check(args[2])
      && PyTuple_Check(args[10]) && (PyTuple_GET_SIZE(args[10]) == 2))
  {
    ret = em_opening(args);
  }
  else
  {
    ret = Py_NewRef(Py_False);
  }
  return ret;
}
