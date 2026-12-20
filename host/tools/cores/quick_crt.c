/** quick_crt.c - the CRT's phosphor scan in CPython C-API (terminal.ui.crt_fx.scan_trail_and_halo): each hot
 * Braille cell into the next frame's trail, a dot of halation beside each hot piece, as its twin lays them. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>

static PyObject *segs_name;
static PyObject *put_name;
static PyObject *single_name;
static PyObject *blank_name;

/* What the scan asks of Python (crt_fx's helps): a style's (trail, halo) colours, a halo's style, a text's
 * cells one each, its width, its clusters; the halo's most a frame and its two dots. */
enum
{
  CRT_CLASSIFY,
  CRT_HALO_STYLE,
  CRT_SINGLE,
  CRT_WIDTH,
  CRT_CLUSTERS,
  CRT_MAX_HALO,
  CRT_HUG_L,
  CRT_HUG_R,
  CRT_HELPS
};

int quick_crt_ready(void)
{
  segs_name = PyUnicode_InternFromString("segs");
  put_name = PyUnicode_InternFromString("put");
  single_name = PyUnicode_InternFromString("single");
  blank_name = PyUnicode_InternFromString("blank");
  return ((segs_name == NULL) || (put_name == NULL) || (single_name == NULL) || (blank_name == NULL)) ? -1 : 0;
}

/* A Braille cell with a dot lit (crt_fx.HAS_LIT_BR). */
static bool crt_lit(Py_UCS4 c)
{
  return (c >= 0x2801u) && (c <= 0x28FFu);
}

/* A blank cell's character (chrome_row.BLANK): a space, or Braille without a dot. */
static bool crt_blank(Py_UCS4 c)
{
  return (c == 0x20u) || (c == 0x2800u);
}

/* A character terminal.ui.marquee.HAS_WIDE finds: not ASCII, box or Braille. */
static bool crt_wide_char(Py_UCS4 c)
{
  return (c > 0x7Fu) && !((c >= 0x2500u) && (c <= 0x259Fu)) && !((c >= 0x2800u) && (c <= 0x28FFu));
}

/* Whether terminal.ui.marquee.HAS_WIDE finds anything in `text`: a character not ASCII, box or Braille. */
static bool crt_wide(PyObject *text)
{
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  Py_ssize_t       i = 0;

  while ((i < n) && !crt_wide_char(PyUnicode_READ(kind, data, i)))
  {
    ++i;
  }
  return i < n;
}

/* Whether `text` holds a lit Braille cell (HAS_LIT_BR). */
static bool crt_any_lit(PyObject *text)
{
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  Py_ssize_t       i = 0;

  while ((i < n) && !crt_lit(PyUnicode_READ(kind, data, i)))
  {
    ++i;
  }
  return i < n;
}

/* How many of `text`'s characters are blank from its start (`from_end` 0) or its end: what lstrip or rstrip
 * (a space and U+2800, the blank Braille cell) takes off it. */
static Py_ssize_t crt_blanks(PyObject *text, int from_end)
{
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  Py_ssize_t       k = 0;

  while ((k < n) && crt_blank(PyUnicode_READ(kind, data, (from_end != 0) ? (n - 1 - k) : k)))
  {
    ++k;
  }
  return k;
}

/* str.isspace: every character of non-empty `text` whitespace. */
static bool crt_space(PyObject *text)
{
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  Py_ssize_t       i = 0;

  while ((i < n) && (Py_UNICODE_ISSPACE(PyUnicode_READ(kind, data, i)) != 0))
  {
    ++i;
  }
  return (i == n) && (n > 0);
}

/* `text`'s cells as the scan counts them past a piece not hot: its length on a row of one cell a character, ASCII or
 * no wide character in it, else hud_locale.display_width's; -1 on an error. */
static Py_ssize_t crt_cells(PyObject *text, int row_s, PyObject *width)
{
  Py_ssize_t cells = -1;

  if ((row_s != 0) || (PyUnicode_IS_ASCII(text) != 0U) || !crt_wide(text))
  {
    cells = PyUnicode_GET_LENGTH(text);
  }
  else
  {
    PyObject *w = PyObject_CallOneArg(width, text);

    if (w != NULL)
    {
      cells = PyLong_AsSsize_t(w);
      Py_DECREF(w);
      cells = ((cells == -1) && (PyErr_Occurred() != NULL)) ? -1 : cells;
    }
  }
  return cells;
}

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
  PyObject *put = (cell == NULL) ? NULL : PyObject_GetAttr(row, put_name);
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

/* The scan's state across a frame: what it still records, the halo's dots put. */
typedef struct
{
  PyObject  *room;
  PyObject  *prof;
  PyObject  *nxt;
  PyObject  *helps;
  Py_ssize_t stride;
  Py_ssize_t max_trail;
  Py_ssize_t max_halo;
  Py_ssize_t width;
  Py_ssize_t placed;
  int        want_trail;
  int        want_halo;
} crt_scan_t;

/* A row as its scan goes: itself, its number, its first cell in the frame's, whether it is one cell a character, and
 * whether halation is still put beside its hot pieces. */
typedef struct
{
  PyObject  *row;
  Py_ssize_t r;
  Py_ssize_t base;
  int        single;
  int        halo;
} crt_row_t;

/* A hot segment's colours, its trail's and its halo's, and whether each is lit. */
typedef struct
{
  PyObject *t_rgb;
  PyObject *h_rgb;
  int       t_on;
  int       h_on;
} crt_hot_t;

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
    PyObject *at = PyLong_FromSsize_t(c);
    PyObject *blank = (at == NULL) ? NULL : PyObject_CallMethodOneArg(row->row, blank_name, at);
    int       put = -1;

    ok = (blank == NULL) ? -1 : PyObject_IsTrue(blank);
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
  }
  return ok;
}

/* A style's (trail, halo) colours: crt_fx's cache of them by the style's id, its classify asked on a miss. */
static PyObject *crt_pair(PyObject *style, PyObject *cache, PyObject *classify)
{
  PyObject *sid = PyLong_FromVoidPtr(style);
  PyObject *pair = NULL;

  if (sid != NULL)
  {
    PyObject *hit = PyDict_GetItemWithError(cache, sid);

    if ((hit != NULL) && PyTuple_Check(hit) && (PyTuple_GET_SIZE(hit) == 2) && (PyTuple_GET_ITEM(hit, 0) == style))
    {
      pair = Py_NewRef(PyTuple_GET_ITEM(hit, 1));
    }
    else
    {
      PyObject *kept;
      int       set;

      pair = (PyErr_Occurred() != NULL) ? NULL : PyObject_CallOneArg(classify, style);
      kept = (pair == NULL) ? NULL : PyTuple_Pack(2, style, pair);
      set = (kept == NULL) ? -1 : PyDict_SetItem(cache, sid, kept);
      Py_XDECREF(kept);
      if (set < 0)
      {
        Py_CLEAR(pair);
      }
    }
    Py_DECREF(sid);
  }
  return pair;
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

    if ((cw != -1) || (PyErr_Occurred() == NULL))
    {
      got = 0;
      if ((cw == 1) && (PyUnicode_GET_LENGTH(g) == 1) && crt_lit(PyUnicode_READ_CHAR(g, 0)) && (*col < s->width))
      {
        if (crt_trail(s->nxt, r, *col, PyUnicode_READ_CHAR(g, 0), t_rgb) < 0)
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
      }
      else
      {
        *col += cw;
      }
    }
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

/* Lit Braille cells of `text` from cell `col` of row `r` into the trail, one cell a character (`single`) or by its
 * clusters, until the trail is full; -1 on an error. */
static int crt_record(crt_scan_t *s, Py_ssize_t r, Py_ssize_t col, PyObject *text, int single, PyObject *t_rgb)
{
  int ok = -1;

  if (single != 0)
  {
    ok = crt_record_single(s, r, col, text, t_rgb);
  }
  else
  {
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

/* A hot piece's halation: a dot left of its first drawn cell, one right of its last (`lead`, `tail` its blank
 * ends), each where it and its outer neighbour are free and blank, until the frame's most; -1 on an error. */
static int crt_halation(crt_scan_t *s, crt_row_t *row, Py_ssize_t at, Py_ssize_t w, Py_ssize_t lead,
                        Py_ssize_t tail, PyObject *h_rgb)
{
  const Py_ssize_t lo = at + lead - 1;
  const Py_ssize_t hi = at + w - tail;
  int              put = 0;

  if (lo >= 1)
  {
    put = crt_halo(s, row, lo, -1, PyTuple_GET_ITEM(s->helps, CRT_HUG_L), h_rgb);
    if (put >= 0)
    {
      crt_placed(s, put, row);
    }
  }
  if ((put >= 0) && (row->halo != 0) && (hi < (s->width - 1)))
  {
    put = crt_halo(s, row, hi, 1, PyTuple_GET_ITEM(s->helps, CRT_HUG_R), h_rgb);
    if (put >= 0)
    {
      crt_placed(s, put, row);
    }
  }
  return (put < 0) ? -1 : 0;
}

/* A segment `seg`'s text and style where it is (text, style, control), its text a str: 1; 0 where its text is one
 * Python takes for false, -1 on an error. */
static int crt_seg_read(PyObject *seg, PyObject **text, PyObject **style)
{
  int read = -1;

  if (PyTuple_Check(seg) && (PyTuple_GET_SIZE(seg) == 3))
  {
    *text = PyTuple_GET_ITEM(seg, 0);
    *style = PyTuple_GET_ITEM(seg, 1);
    if (PyUnicode_Check(*text) != 0)
    {
      read = 1;
    }
    else
    {
      const int some = PyObject_IsTrue(*text);

      if (some > 0)
      {
        PyErr_SetString(PyExc_TypeError, "a segment's text is not a str");
      }
      read = (some != 0) ? -1 : 0;
    }
  }
  else
  {
    PyErr_SetString(PyExc_ValueError, "a row's segment is not (text, style, control)");
  }
  return read;
}

/* The (trail, halo) colours of `style` into `*pair`, none where it is None: 0, -1 on an error. */
static int crt_seg_pair(const crt_scan_t *s, PyObject *style, PyObject *cache, PyObject **pair)
{
  int ok = 0;

  *pair = NULL;
  if (style != Py_None)
  {
    *pair = crt_pair(style, cache, PyTuple_GET_ITEM(s->helps, CRT_CLASSIFY));
    if ((*pair == NULL) || !PyTuple_Check(*pair) || (PyTuple_GET_SIZE(*pair) != 2))
    {
      if (*pair != NULL)
      {
        PyErr_SetString(PyExc_TypeError, "a style's colours are not (trail, halo)");
      }
      Py_CLEAR(*pair);
      ok = -1;
    }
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
    ok = crt_record(s, row->r, *at, text, single, hot->t_rgb);
  }
  if ((ok == 0) && (hot->h_on != 0) && (row->halo != 0) && !crt_space(text) && (crt_blanks(text, 0) < n))
  {
    const bool lean = (row->single != 0) || ascii;

    ok = crt_halation(s, row, *at, w, lean ? crt_blanks(text, 0) : 0, lean ? crt_blanks(text, 1) : 0, hot->h_rgb);
  }
  *at += w;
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
    crt_hot_t hot = {Py_False, Py_False, 0, 0};

    if (pair != NULL)
    {
      hot.t_rgb = PyTuple_GET_ITEM(pair, 0);
      hot.h_rgb = PyTuple_GET_ITEM(pair, 1);
    }
    hot.t_on = PyObject_IsTrue(hot.t_rgb);
    hot.h_on = (hot.t_on < 0) ? -1 : PyObject_IsTrue(hot.h_rgb);
    ok = (hot.h_on < 0) ? -1 : 0;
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

  s.stride = PyLong_AsSsize_t(args[2]);
  s.max_trail = PyLong_AsSsize_t(args[5]);
  s.width = PyLong_AsSsize_t(args[7]);
  s.max_halo = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[9], CRT_MAX_HALO));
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
