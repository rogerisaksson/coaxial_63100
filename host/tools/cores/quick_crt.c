/** quick_crt.c - the CRT's phosphor scan in CPython C-API (terminal.ui.crt_fx.scan_trail_and_halo): each hot
 * Braille cell into the next frame's trail, a dot of halation beside each hot piece, as its twin lays them. */
#define NO_IMPORT_ARRAY
#include "quick_crt.h"

PyObject *quick_crt_put_name;
PyObject *quick_crt_blank_name;
static PyObject *segs_name;
static PyObject *single_name;

int quick_crt_ready(void)
{
  segs_name = PyUnicode_InternFromString("segs");
  quick_crt_put_name = (segs_name != NULL) ? PyUnicode_InternFromString("put") : NULL;
  single_name = (quick_crt_put_name != NULL) ? PyUnicode_InternFromString("single") : NULL;
  quick_crt_blank_name = (single_name != NULL) ? PyUnicode_InternFromString("blank") : NULL;
  return (quick_crt_blank_name == NULL) ? -1 : 0;
}

/* A hot segment's colours, its trail's and its halo's, and whether each is lit. */
typedef struct
{
  PyObject *t_rgb;
  PyObject *h_rgb;
  int       t_on;
  int       h_on;
} crt_hot_t;

/* A style's colours asked of `classify` and kept in the cache under its id: NULL on an error. */
static PyObject *crt_pair_asked(PyObject *classify, PyObject *style, PyObject *cache, PyObject *sid)
{
  PyObject *kept;
  int       set;
  PyObject *pair = (PyErr_Occurred() != NULL) ? NULL : PyObject_CallOneArg(classify, style);

  kept = (pair == NULL) ? NULL : PyTuple_Pack(2, style, pair);
  set = (kept == NULL) ? -1 : PyDict_SetItem(cache, sid, kept);
  Py_XDECREF(kept);
  if (set < 0)
  {
    Py_CLEAR(pair);
  }
  return pair;
}

/* A style's colours by its id `sid`: the cache's, or asked and kept there. */
static PyObject *crt_pair_by(PyObject *cache, PyObject *sid, PyObject *style, PyObject *classify)
{
  PyObject *pair = NULL;
  PyObject *hit = PyDict_GetItemWithError(cache, sid);

  if ((hit != NULL) && PyTuple_Check(hit) && (PyTuple_GET_SIZE(hit) == 2) && (PyTuple_GET_ITEM(hit, 0) == style))
  {
    pair = Py_NewRef(PyTuple_GET_ITEM(hit, 1));
  }
  else
  {
    pair = crt_pair_asked(classify, style, cache, sid);
  }
  Py_DECREF(sid);
  return pair;
}

/* A style's (trail, halo) colours: crt_fx's cache of them by the style's id, its classify asked on a miss. */
static PyObject *crt_pair(PyObject *style, PyObject *cache, PyObject *classify)
{
  PyObject *sid = PyLong_FromVoidPtr(style);
  PyObject *pair = NULL;

  if (sid != NULL)
  {
    pair = crt_pair_by(cache, sid, style, classify);
  }
  return pair;
}

/* A segment's text that is no str: 0 where Python takes it for false, else -1, an error set. */
static int crt_no_str(PyObject **text)
{
  const int some = PyObject_IsTrue(*text);

  if (some > 0)
  {
    PyErr_SetString(PyExc_TypeError, "a segment's text is not a str");
  }
  return (some != 0) ? -1 : 0;
}

/* A segment of three parts, its text and style told: 1, 0 where its text is one Python takes for false, -1 on an
   error. */
static int crt_seg_parts(PyObject **text, PyObject *seg, PyObject **style)
{
  int read = -1;

  *text = PyTuple_GET_ITEM(seg, 0);
  *style = PyTuple_GET_ITEM(seg, 1);
  if (PyUnicode_Check(*text) != 0)
  {
    read = 1;
  }
  else
  {
    read = crt_no_str(text);
  }
  return read;
}

/* A segment `seg`'s text and style where it is (text, style, control), its text a str: 1; 0 where its text is one
 * Python takes for false, -1 on an error. */
static int crt_seg_read(PyObject *seg, PyObject **text, PyObject **style)
{
  int read = -1;

  if (PyTuple_Check(seg) && (PyTuple_GET_SIZE(seg) == 3))
  {
    read = crt_seg_parts(text, seg, style);
  }
  else
  {
    PyErr_SetString(PyExc_ValueError, "a row's segment is not (text, style, control)");
  }
  return read;
}

/* Colours that are no (trail, halo): let go, an error set where none stands. */
static int crt_pair_refused(PyObject **pair)
{
  if (*pair != NULL)
  {
    PyErr_SetString(PyExc_TypeError, "a style's colours are not (trail, halo)");
  }
  Py_CLEAR(*pair);
  return -1;
}

/* The (trail, halo) colours of `style` into `*pair`: 0, -1 on an error. */
static int crt_style_pair(PyObject **pair, PyObject *style, PyObject *cache, const crt_scan_t *s)
{
  int ok = 0;

  *pair = crt_pair(style, cache, PyTuple_GET_ITEM(s->helps, CRT_CLASSIFY));
  if ((*pair == NULL) || !PyTuple_Check(*pair) || (PyTuple_GET_SIZE(*pair) != 2))
  {
    ok = crt_pair_refused(pair);
  }
  return ok;
}

/* The (trail, halo) colours of `style` into `*pair`, none where it is None: 0, -1 on an error. */
static int crt_seg_pair(const crt_scan_t *s, PyObject *style, PyObject *cache, PyObject **pair)
{
  int ok = 0;

  *pair = NULL;
  if (style != Py_None)
  {
    ok = crt_style_pair(pair, style, cache, s);
  }
  return ok;
}

/* A wide text's cells asked of the helpers: whether it is single-width (`single`) and the cells it takes (`w`);
 * 0, or -1 on an error. */
static int crt_measured(const crt_scan_t *s, PyObject *text, Py_ssize_t n, int *single, Py_ssize_t *w)
{
  PyObject *one = PyObject_CallOneArg(PyTuple_GET_ITEM(s->helps, CRT_SINGLE), text);

  *single = (one == NULL) ? -1 : PyObject_IsTrue(one);
  Py_XDECREF(one);
  *w = (*single > 0) ? n : ((*single == 0) ? crt_cells(text, 0, PyTuple_GET_ITEM(s->helps, CRT_WIDTH)) : -1);
  return ((*single < 0) || (*w < 0)) ? -1 : 0;
}

/* A hot segment's text `text` at cell `*at` of `row`, in the colours `hot`: its Braille into the trail and its halation
 * beside it, `*at` past its cells; -1 on an error, `ok_in` one already. */
static int crt_seg_hot(crt_scan_t *s, crt_row_t *row, PyObject *text, const crt_hot_t *hot, int ok_in, Py_ssize_t *at)
{
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  const bool       ascii = PyUnicode_IS_ASCII(text) != 0U;
  int              ok = ok_in;
  int              single = 1;
  Py_ssize_t       w = n;

  if ((ok == 0) && !((row->single != 0) || ascii || !crt_wide(text)))
  {
    ok = crt_measured(s, text, n, &single, &w);
  }
  if ((ok == 0) && (hot->t_on != 0) && (s->want_trail != 0) && !ascii && crt_any_lit(text))
  {
    ok = quick_crt_recorded(s, row->r, *at, text, single, hot->t_rgb);
  }
  if ((ok == 0) && (hot->h_on != 0) && (row->halo != 0) && !crt_space(text) && (crt_blanks(text, 0) < n))
  {
    const bool lean = (row->single != 0) || ascii;

    ok = quick_crt_halation(s, row, *at, w, lean ? crt_blanks(text, 0) : 0, lean ? crt_blanks(text, 1) : 0, hot->h_rgb);
  }
  *at += w;
  return ok;
}

/* A segment's text on its style's colours `pair`, let go here: 0, -1 on an error. */
static int crt_seg_coloured(PyObject *pair, crt_scan_t *s, crt_row_t *row, PyObject *text, Py_ssize_t *at)
{
  crt_hot_t hot = {Py_False, Py_False, 0, 0};

  if (pair != NULL)
  {
    hot.t_rgb = PyTuple_GET_ITEM(pair, 0);
    hot.h_rgb = PyTuple_GET_ITEM(pair, 1);
  }
  hot.t_on = PyObject_IsTrue(hot.t_rgb);
  hot.h_on = (hot.t_on < 0) ? -1 : PyObject_IsTrue(hot.h_rgb);
  int ok = (hot.h_on < 0) ? -1 : 0;

  if ((ok == 0) && ((hot.t_on == 0) || (s->want_trail == 0)) && ((hot.h_on == 0) || (row->halo == 0)))
  {
    const Py_ssize_t cells = crt_cells(text, row->single, PyTuple_GET_ITEM(s->helps, CRT_WIDTH));

    ok = (cells < 0) ? -1 : 0;
    *at += (cells < 0) ? 0 : cells;
  }
  else
  {
    ok = crt_seg_hot(s, row, text, &hot, ok, at);
  }
  Py_XDECREF(pair);
  return ok;
}

/* One segment `seg` of `row` at cell `*at`: its cells counted past, a hot one's Braille into the trail and its
 * halation beside it; -1 on an error. */
static int crt_segment(crt_scan_t *s, crt_row_t *row, PyObject *seg, Py_ssize_t *at, PyObject *cache)
{
  PyObject *text = NULL;
  PyObject *style = NULL;
  PyObject *pair = NULL;
  int       ok = crt_seg_read(seg, &text, &style);

  if ((ok > 0) && (PyUnicode_GET_LENGTH(text) != 0))
  {
    ok = crt_seg_pair(s, style, cache, &pair);
  }
  else
  {
    ok = (ok < 0) ? -1 : 1;
  }
  if (ok == 0)
  {
    ok = crt_seg_coloured(pair, s, row, text, at);
  }
  return (ok > 0) ? 0 : ok;
}

/* Row `r` of the frame's `rows`, `height` of them at the scan's start: its segments scanned; -1 on an error. */
static int crt_row(crt_scan_t *s, PyObject *rows, Py_ssize_t r, Py_ssize_t height, PyObject *cache)
{
  crt_row_t  row = {Py_NewRef(PyList_GET_ITEM(rows, r)), r, ((r + 1) * s->stride) + 1, 0,
                    ((s->want_halo != 0) && (r >= 1) && (r < (height - 1))) ? 1 : 0};
  PyObject  *single = PyObject_GetAttr(row.row, single_name);
  PyObject  *segs;
  PyObject  *fast;
  Py_ssize_t at = 0;
  int        ok;

  if ((single == NULL) && (PyErr_ExceptionMatches(PyExc_AttributeError) != 0))
  {
    PyErr_Clear();
  }
  else
  {
    row.single = (single == NULL) ? -1 : PyObject_IsTrue(single);
  }
  Py_XDECREF(single);
  segs = (row.single < 0) ? NULL : PyObject_GetAttr(row.row, segs_name);
  fast = (segs == NULL) ? NULL : PySequence_Fast(segs, "a row's segments are not a sequence");
  Py_XDECREF(segs);
  ok = (fast == NULL) ? -1 : 0;
  for (Py_ssize_t i = 0; (ok == 0) && (i < PySequence_Fast_GET_SIZE(fast)); ++i)
  {
    PyObject *seg = Py_NewRef(PySequence_Fast_GET_ITEM(fast, i));

    ok = crt_segment(s, &row, seg, &at, cache);
    Py_DECREF(seg);
  }
  Py_XDECREF(fast);
  Py_DECREF(row.row);
  return ok;
}

/* The frame's scan, quick_crt_scan's arguments `args` checked: the halo's dots put, NULL on an error. */
static PyObject *crt_frame(PyObject *const *args)
{
  crt_scan_t s = {args[1], args[3], args[4], args[9], 0, 0, 0, 0, 0, args[4] != Py_None, PyObject_IsTrue(args[6])};
  PyObject  *placed = NULL;

  s.stride = (s.want_halo >= 0) ? PyLong_AsSsize_t(args[2]) : -1;
  s.max_trail = (PyErr_Occurred() == NULL) ? PyLong_AsSsize_t(args[5]) : -1;
  s.width = (PyErr_Occurred() == NULL) ? PyLong_AsSsize_t(args[7]) : -1;
  s.max_halo = (PyErr_Occurred() == NULL) ? PyLong_AsSsize_t(PyTuple_GET_ITEM(args[9], CRT_MAX_HALO)) : -1;
  if ((PyErr_Occurred() == NULL) && (s.want_halo >= 0))
  {
    const Py_ssize_t height = PyList_GET_SIZE(args[0]);
    int              ok = 0;

    /* A row and a segment are held while Python runs over them, the rows counted again each pass: a call from here
     * may take either out of its list. */
    for (Py_ssize_t r = 0; (ok == 0) && (r < height) && (r < PyList_GET_SIZE(args[0]))
                           && ((s.want_trail != 0) || (s.want_halo != 0));
         ++r)
    {
      ok = crt_row(&s, args[0], r, height, args[8]);
    }
    placed = (ok < 0) ? NULL : PyLong_FromSsize_t(s.placed);
  }
  return placed;
}

PyObject *quick_crt_scan(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *done = NULL;

  (void)self;
  if ((n == 10) && PyList_CheckExact(args[0]) && PyByteArray_Check(args[1]) && PyLong_Check(args[2])
      && ((args[4] == Py_None) || PyDict_Check(args[4])) && PyLong_Check(args[5]) && PyLong_Check(args[7])
      && PyDict_Check(args[8]) && PyTuple_Check(args[9]) && (PyTuple_GET_SIZE(args[9]) == CRT_HELPS))
  {
    done = crt_frame(args);
  }
  else
  {
    done = Py_NewRef(Py_None);
  }
  return done;
}
