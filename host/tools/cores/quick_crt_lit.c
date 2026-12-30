/** quick_crt_lit.c - what a hot segment leaves in the CRT's phosphor (quick_crt.c): its lit Braille cells in the next frame's
 * trail, a dot of halation beside it where the cells there are free. */
#define NO_IMPORT_ARRAY
#include "quick_crt.h"

/* Whether the frame's cell at `o` of `room` (chrome's free cells) is free; -1 (IndexError) past its end. */
static int crt_room(PyObject *room, Py_ssize_t o)
{
  int free_cell = -1;

  if ((o >= 0) && (o < PyByteArray_GET_SIZE(room)))
  {
    free_cell = (((const unsigned char *)PyByteArray_AS_STRING(room))[o] != 0U) ? 1 : 0;
  }
  else
  {
    PyErr_SetString(PyExc_IndexError, "bytearray index out of range");
  }
  return free_cell;
}

/* Cell `c` of next frame's trail, row `r`: its dots (`oc` over U+2800) in colour `t_rgb`; -1 on an error. */
static inline int crt_trail(PyObject *nxt, Py_ssize_t r, Py_ssize_t c, Py_UCS4 oc, PyObject *t_rgb)
{
  PyObject *key = Py_BuildValue("(nn)", r, c);
  PyObject *val = (key == NULL) ? NULL : Py_BuildValue("(kOi)", (unsigned long)(oc - 0x2800u), t_rgb, 0);
  const int got = (val == NULL) ? -1 : PyDict_SetItem(nxt, key, val);

  Py_XDECREF(key);
  Py_XDECREF(val);
  return got;
}

/* Whether the cell at `o` of `room` and its neighbour `side` of it are both free; -1 (IndexError) past its end. */
static int crt_free(PyObject *room, Py_ssize_t o, Py_ssize_t side)
{
  int ok = crt_room(room, o);

  if (ok > 0)
  {
    ok = crt_room(room, o + side);
  }
  return ok;
}

/* `hug` on the halo's style of `h_rgb` put at the row's cell `at`: 0, -1 on an error. */
static int crt_put(PyObject *row, PyObject *at, PyObject *hug, PyObject *h_rgb, PyObject *prof, PyObject *halo_style)
{
  PyObject *style = PyObject_CallFunctionObjArgs(halo_style, h_rgb, prof, NULL);
  PyObject *cell = (style == NULL) ? NULL : PyTuple_Pack(2, hug, style);
  PyObject *put = (cell == NULL) ? NULL : PyObject_GetAttr(row, quick_crt_put_name);
  const int ok = (put == NULL) ? -1 : PyObject_SetItem(put, at, cell);

  Py_XDECREF(put);
  Py_XDECREF(cell);
  Py_XDECREF(style);
  return ok;
}

/* The frame's cell at `o` taken from `room`, found again first, Python having run since it was read: 1, -1
 * (IndexError) where the frame's cells are fewer by then. */
static int crt_taken(PyObject *room, Py_ssize_t o)
{
  const int there = crt_room(room, o);

  if (there >= 0)
  {
    ((unsigned char *)PyByteArray_AS_STRING(room))[o] = 0;
  }
  return (there < 0) ? -1 : 1;
}

/* crt_halo on a cell free of the frame's: 1 put, 0 where the row is not blank there, -1 on an error. */
static int crt_halo_free(Py_ssize_t c, const crt_row_t *row, PyObject *hug, PyObject *h_rgb, const crt_scan_t *s,
                         PyObject *room, Py_ssize_t o)
{
  PyObject *at = PyLong_FromSsize_t(c);
  PyObject *blank = (at == NULL) ? NULL : PyObject_CallMethodOneArg(row->row, quick_crt_blank_name, at);
  int       put = -1;
  int ok = (blank == NULL) ? -1 : PyObject_IsTrue(blank);

  Py_XDECREF(blank);
  if (ok > 0)
  {
    put = crt_put(row->row, at, hug, h_rgb, s->prof, PyTuple_GET_ITEM(s->helps, CRT_HALO_STYLE));
  }
  Py_XDECREF(at);
  if (ok > 0)
  {
    ok = (put < 0) ? -1 : crt_taken(room, o);
  }
  return ok;
}

/* A dot of halation at the row's cell `c`, free with its neighbour `side` of it and blank (row.blank): `hug` on the
 * halo's style of `h_rgb` put there, its cell taken from the frame's. 1 put, 0 not, -1 on an error. */
static int crt_halo(const crt_scan_t *s, const crt_row_t *row, Py_ssize_t c, Py_ssize_t side, PyObject *hug,
                    PyObject *h_rgb)
{
  PyObject        *room = s->room;
  const Py_ssize_t o = row->base + c;
  int              ok = crt_free(room, o, side);

  if (ok > 0)
  {
    ok = crt_halo_free(c, row, hug, h_rgb, s, room, o);
  }
  return ok;
}

/* A cluster `g` of `cw` cells: its lit cell into the trail, `*col` past it; 1 where the trail is full by it, -1 on an
   error. */
static int crt_cluster_by(Py_ssize_t cw, PyObject *g, Py_ssize_t *col, crt_scan_t *s, Py_ssize_t r, PyObject *t_rgb)
{
  int got = 0;

  if (!((cw == 1) && (PyUnicode_GET_LENGTH(g) == 1) && crt_lit(PyUnicode_READ_CHAR(g, 0)) && (*col < s->width)))
  {
    *col += cw;
  }
  else if (crt_trail(s->nxt, r, *col, PyUnicode_READ_CHAR(g, 0), t_rgb) < 0)
  {
    got = -1;
  }
  else if (PyDict_GET_SIZE(s->nxt) >= s->max_trail)
  {
    s->want_trail = 0;
    got = 1;
  }
  else
  {
    *col += cw;
  }
  return got;
}

/* One cluster `item` of row `r` at cell `*col`, (text, width): its lit Braille cell into the trail, `*col` past it;
 * 1 where the trail is full by it, -1 on an error. */
static int crt_cluster(crt_scan_t *s, Py_ssize_t r, Py_ssize_t *col, PyObject *item, PyObject *t_rgb)
{
  int got = -1;

  if (!PyTuple_Check(item) || (PyTuple_GET_SIZE(item) != 2) || !PyUnicode_Check(PyTuple_GET_ITEM(item, 0)))
  {
    PyErr_SetString(PyExc_TypeError, "a cluster is not (text, width)");
  }
  else
  {
    PyObject        *g = PyTuple_GET_ITEM(item, 0);
    const Py_ssize_t cw = PyLong_AsSsize_t(PyTuple_GET_ITEM(item, 1));

    got = ((cw != -1) || (PyErr_Occurred() == NULL)) ? crt_cluster_by(cw, g, col, s, r, t_rgb) : -1;
  }
  return got;
}

/* Lit Braille cells of `text` from cell `col` of row `r` into the trail, one cell a character, until the trail is
 * full; -1 on an error. */
static int crt_record_single(crt_scan_t *s, Py_ssize_t r, Py_ssize_t col, PyObject *text, PyObject *t_rgb)
{
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  int              ok = 0;
  bool             full = false;

  for (Py_ssize_t i = 0; (ok == 0) && !full && (i < n); ++i)
  {
    const Py_UCS4    c = PyUnicode_READ(kind, data, i);
    const Py_ssize_t at = col + i;

    if (crt_lit(c) && (at < s->width))
    {
      ok = (crt_trail(s->nxt, r, at, c, t_rgb) < 0) ? -1 : 0;
      full = (ok == 0) && (PyDict_GET_SIZE(s->nxt) >= s->max_trail);
    }
  }
  if (full)
  {
    s->want_trail = 0;
  }
  return ok;
}

/* `text`'s lit cells by its clusters into the trail, until that is full: -1 on an error. */
static int crt_record_clusters(crt_scan_t *s, PyObject *text, Py_ssize_t col, Py_ssize_t r, PyObject *t_rgb)
{
  int ok = -1;
  PyObject *items = PyObject_CallOneArg(PyTuple_GET_ITEM(s->helps, CRT_CLUSTERS), text);
  PyObject *fast = (items == NULL) ? NULL : PySequence_Fast(items, "clusters is not a sequence");

  Py_XDECREF(items);
  if (fast != NULL)
  {
    Py_ssize_t at = col;
    int        got = 0;

    /* Each cluster held while Python may run (a trail's key compared in Python), and the clusters counted again
     * each pass: that Python may shorten their list, as the twin's iteration of it sees. */
    for (Py_ssize_t i = 0; (got == 0) && (i < PySequence_Fast_GET_SIZE(fast)); ++i)
    {
      PyObject *item = Py_NewRef(PySequence_Fast_GET_ITEM(fast, i));

      got = crt_cluster(s, r, &at, item, t_rgb);
      Py_DECREF(item);
    }
    Py_DECREF(fast);
    ok = (got < 0) ? -1 : 0;
  }
  return ok;
}

/* Lit Braille cells of `text` from cell `col` of row `r` into the trail, one cell a character (`single`) or by its
 * clusters, until the trail is full; -1 on an error. */
int quick_crt_recorded(crt_scan_t *s, Py_ssize_t r, Py_ssize_t col, PyObject *text, int single, PyObject *t_rgb)
{
  int ok = -1;

  if (single != 0)
  {
    ok = crt_record_single(s, r, col, text, t_rgb);
  }
  else
  {
    ok = crt_record_clusters(s, text, col, r, t_rgb);
  }
  return ok;
}

/* A dot of halation put or not (`put`): the frame's count of them, the halo off for the frame and its row at its
 * most. */
static void crt_placed(crt_scan_t *s, int put, crt_row_t *row)
{
  s->placed += put;
  if ((put != 0) && (s->placed >= s->max_halo))
  {
    row->halo = 0;
    s->want_halo = 0;
  }
}

/* crt_halo at the row's cell `c`, its dot told the frame and the row (`crt_placed`): 1 put, 0 not, -1 on an error. */
static int crt_halo_told(crt_scan_t *s, crt_row_t *row, Py_ssize_t c, Py_ssize_t side, PyObject *hug, PyObject *h_rgb)
{
  const int put = crt_halo(s, row, c, side, hug, h_rgb);

  if (put >= 0)
  {
    crt_placed(s, put, row);
  }
  return put;
}

/* A hot piece's halation: a dot left of its first drawn cell, one right of its last (`lead`, `tail` its blank
 * ends), each where it and its outer neighbour are free and blank, until the frame's most; -1 on an error. */
int quick_crt_halation(crt_scan_t *s, crt_row_t *row, Py_ssize_t at, Py_ssize_t w, Py_ssize_t lead,
                       Py_ssize_t tail, PyObject *h_rgb)
{
  const Py_ssize_t lo = at + lead - 1;
  const Py_ssize_t hi = at + w - tail;
  int              put = 0;

  if (lo >= 1)
  {
    put = crt_halo_told(s, row, lo, -1, PyTuple_GET_ITEM(s->helps, CRT_HUG_L), h_rgb);
  }
  if ((put >= 0) && (row->halo != 0) && (hi < (s->width - 1)))
  {
    put = crt_halo_told(s, row, hi, 1, PyTuple_GET_ITEM(s->helps, CRT_HUG_R), h_rgb);
  }
  return (put < 0) ? -1 : 0;
}
