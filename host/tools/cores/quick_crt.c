/** quick_crt.c - the CRT's phosphor scan in CPython C-API (terminal.ui.crt_fx.scan_trail_and_halo): each hot
 * Braille cell into the next frame's trail, a dot of halation beside each hot piece, as its twin lays them. */
#define NO_IMPORT_ARRAY
#include "quick.h"

static PyObject *segs_name, *put_name, *single_name, *blank_name;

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
  return (segs_name == NULL || put_name == NULL || single_name == NULL || blank_name == NULL) ? -1 : 0;
}

/* A Braille cell with a dot lit (crt_fx.HAS_LIT_BR). */
static int crt_lit(Py_UCS4 c)
{
  return c >= 0x2801u && c <= 0x28FFu;
}

/* A blank cell's character (chrome_row.BLANK): a space, or Braille without a dot. */
static int crt_blank(Py_UCS4 c)
{
  return c == 0x20u || c == 0x2800u;
}

/* Whether terminal.ui.marquee.HAS_WIDE finds anything in `text`: a character not ASCII, box or Braille. */
static int crt_wide(PyObject *text)
{
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  for (Py_ssize_t i = 0; i < n; ++i)
  {
    const Py_UCS4 c = PyUnicode_READ(kind, data, i);
    if (c > 0x7Fu && !(c >= 0x2500u && c <= 0x259Fu) && !(c >= 0x2800u && c <= 0x28FFu))
      return 1;
  }
  return 0;
}

/* Whether `text` holds a lit Braille cell (HAS_LIT_BR). */
static int crt_any_lit(PyObject *text)
{
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  for (Py_ssize_t i = 0; i < n; ++i)
    if (crt_lit(PyUnicode_READ(kind, data, i)))
      return 1;
  return 0;
}

/* How many of `text`'s characters are blank from its start (`from_end` 0) or its end: what lstrip or rstrip
 * (a space and U+2800, the blank Braille cell) takes off it. */
static Py_ssize_t crt_blanks(PyObject *text, int from_end)
{
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  Py_ssize_t       k = 0;
  while (k < n && crt_blank(PyUnicode_READ(kind, data, from_end ? n - 1 - k : k)))
    ++k;
  return k;
}

/* str.isspace: every character of non-empty `text` whitespace. */
static int crt_space(PyObject *text)
{
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  for (Py_ssize_t i = 0; i < n; ++i)
    if (!Py_UNICODE_ISSPACE(PyUnicode_READ(kind, data, i)))
      return 0;
  return n > 0;
}

/* `text`'s cells as the scan counts them past a piece not hot: its length on a row of one cell a character, ASCII or
 * no wide character in it, else hud_locale.display_width's; -1 on an error. */
static Py_ssize_t crt_cells(PyObject *text, int row_s, PyObject *width)
{
  if (row_s || PyUnicode_IS_ASCII(text) || !crt_wide(text))
    return PyUnicode_GET_LENGTH(text);
  PyObject *w = PyObject_CallOneArg(width, text);
  if (w == NULL)
    return -1;
  const Py_ssize_t cells = PyLong_AsSsize_t(w);
  Py_DECREF(w);
  return (cells == -1 && PyErr_Occurred()) ? -1 : cells;
}

/* Whether the frame's cell at `o` of `room` (chrome's free cells) is free; -1 (IndexError) past its end. */
static int crt_room(PyObject *room, Py_ssize_t o)
{
  if (o < 0 || o >= PyByteArray_GET_SIZE(room))
  {
    PyErr_SetString(PyExc_IndexError, "bytearray index out of range");
    return -1;
  }
  return ((const unsigned char *)PyByteArray_AS_STRING(room))[o] != 0;
}

/* Cell `c` of next frame's trail, row `r`: its dots (`oc` over U+2800) in colour `t_rgb`; -1 on an error. */
static int crt_trail(PyObject *nxt, Py_ssize_t r, Py_ssize_t c, Py_UCS4 oc, PyObject *t_rgb)
{
  PyObject *key = Py_BuildValue("(nn)", r, c);
  PyObject *val = key == NULL ? NULL : Py_BuildValue("(kOi)", (unsigned long)(oc - 0x2800u), t_rgb, 0);
  const int got = val == NULL ? -1 : PyDict_SetItem(nxt, key, val);
  Py_XDECREF(key);
  Py_XDECREF(val);
  return got;
}

/* A dot of halation at the row's cell `c`, free with its neighbour `side` of it and blank (row.blank): `hug` on the
 * halo's style of `h_rgb` put there, its cell taken from `room` - found again first, Python having run since the
 * cell was read (IndexError where the frame's cells are fewer by then). 1 put, 0 not, -1 on an error. */
static int crt_halo(PyObject *row, PyObject *room, Py_ssize_t o, Py_ssize_t side, Py_ssize_t c, PyObject *hug,
                    PyObject *h_rgb, PyObject *prof, PyObject *halo_style)
{
  int ok = crt_room(room, o);
  if (ok > 0)
    ok = crt_room(room, o + side);
  if (ok <= 0)
    return ok;
  PyObject *at = PyLong_FromSsize_t(c);
  PyObject *blank = at == NULL ? NULL : PyObject_CallMethodOneArg(row, blank_name, at);
  ok = blank == NULL ? -1 : PyObject_IsTrue(blank);
  Py_XDECREF(blank);
  if (ok <= 0)
  {
    Py_XDECREF(at);
    return ok;
  }
  PyObject *style = PyObject_CallFunctionObjArgs(halo_style, h_rgb, prof, NULL);
  PyObject *cell = style == NULL ? NULL : PyTuple_Pack(2, hug, style);
  PyObject *put = cell == NULL ? NULL : PyObject_GetAttr(row, put_name);
  ok = put == NULL ? -1 : PyObject_SetItem(put, at, cell);
  Py_XDECREF(put);
  Py_XDECREF(cell);
  Py_XDECREF(style);
  Py_DECREF(at);
  if (ok < 0 || crt_room(room, o) < 0)
    return -1;
  ((unsigned char *)PyByteArray_AS_STRING(room))[o] = 0;
  return 1;
}

/* A style's (trail, halo) colours: crt_fx's cache of them by the style's id, its classify asked on a miss. */
static PyObject *crt_pair(PyObject *style, PyObject *cache, PyObject *classify)
{
  PyObject *sid = PyLong_FromVoidPtr(style);
  if (sid == NULL)
    return NULL;
  PyObject *hit = PyDict_GetItemWithError(cache, sid);
  if (hit != NULL && PyTuple_Check(hit) && PyTuple_GET_SIZE(hit) == 2 && PyTuple_GET_ITEM(hit, 0) == style)
  {
    Py_DECREF(sid);
    return Py_NewRef(PyTuple_GET_ITEM(hit, 1));
  }
  PyObject *pair = PyErr_Occurred() ? NULL : PyObject_CallOneArg(classify, style);
  PyObject *kept = pair == NULL ? NULL : PyTuple_Pack(2, style, pair);
  const int set = kept == NULL ? -1 : PyDict_SetItem(cache, sid, kept);
  Py_XDECREF(kept);
  Py_DECREF(sid);
  if (set < 0)
    Py_CLEAR(pair);
  return pair;
}

/* The scan's state across a frame: what it still records, the halo's dots put. */
typedef struct
{
  PyObject  *room, *prof, *nxt, *helps;
  Py_ssize_t stride, max_trail, max_halo, width, placed;
  int        want_trail, want_halo;
} crt_scan_t;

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

/* Lit Braille cells of `text` from cell `col` of row `r` into the trail, one cell a character (`single`) or by its
 * clusters, until the trail is full; -1 on an error. */
static int crt_record(crt_scan_t *s, Py_ssize_t r, Py_ssize_t col, PyObject *text, int single, PyObject *t_rgb)
{
  if (single)
  {
    const int        kind = PyUnicode_KIND(text);
    const void      *data = PyUnicode_DATA(text);
    const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
    for (Py_ssize_t i = 0; i < n; ++i, ++col)
    {
      const Py_UCS4 c = PyUnicode_READ(kind, data, i);
      if (crt_lit(c) && col < s->width)
      {
        if (crt_trail(s->nxt, r, col, c, t_rgb) < 0)
          return -1;
        if (PyDict_GET_SIZE(s->nxt) >= s->max_trail)
        {
          s->want_trail = 0;
          break;
        }
      }
    }
    return 0;
  }
  PyObject *items = PyObject_CallOneArg(PyTuple_GET_ITEM(s->helps, CRT_CLUSTERS), text);
  PyObject *fast = items == NULL ? NULL : PySequence_Fast(items, "clusters is not a sequence");
  Py_XDECREF(items);
  if (fast == NULL)
    return -1;
  int ok = 0;
  /* Each cluster held while Python may run (a trail's key compared in Python), and the clusters counted again each
   * pass: that Python may shorten their list, as the twin's iteration of it sees. */
  for (Py_ssize_t i = 0; ok == 0 && i < PySequence_Fast_GET_SIZE(fast); ++i)
  {
    PyObject *item = Py_NewRef(PySequence_Fast_GET_ITEM(fast, i));
    ok = crt_cluster(s, r, &col, item, t_rgb);
    Py_DECREF(item);
  }
  Py_DECREF(fast);
  return (ok < 0) ? -1 : 0;
}

/* A hot piece's halation: a dot left of its first drawn cell, one right of its last (`lead`, `tail` its blank
 * ends), each where it and its outer neighbour are free and blank, until the frame's most; -1 on an error. */
static int crt_halation(crt_scan_t *s, PyObject *row, Py_ssize_t base, Py_ssize_t at, Py_ssize_t w,
                        Py_ssize_t lead, Py_ssize_t tail, PyObject *h_rgb, int *row_halo)
{
  PyObject        *style = PyTuple_GET_ITEM(s->helps, CRT_HALO_STYLE);
  const Py_ssize_t lo = at + lead - 1, hi = at + w - tail;
  int              put = 0;
  if (lo >= 1)
  {
    put = crt_halo(row, s->room, base + lo, -1, lo, PyTuple_GET_ITEM(s->helps, CRT_HUG_L), h_rgb, s->prof, style);
    if (put < 0)
      return -1;
    s->placed += put;
    if (put && s->placed >= s->max_halo)
      s->want_halo = *row_halo = 0;
  }
  if (*row_halo && hi < s->width - 1)
  {
    put = crt_halo(row, s->room, base + hi, 1, hi, PyTuple_GET_ITEM(s->helps, CRT_HUG_R), h_rgb, s->prof, style);
    if (put < 0)
      return -1;
    s->placed += put;
    if (put && s->placed >= s->max_halo)
      s->want_halo = *row_halo = 0;
  }
  return 0;
}

/* One segment `seg` of row `r` at cell `*at`: its cells counted past, a hot one's Braille into the trail and its
 * halation beside it; -1 on an error. */
static int crt_segment(crt_scan_t *s, PyObject *row, Py_ssize_t r, Py_ssize_t base, int row_s, int *row_halo,
                       PyObject *seg, Py_ssize_t *at, PyObject *cache)
{
  if (!PyTuple_Check(seg) || PyTuple_GET_SIZE(seg) != 3)
  {
    PyErr_SetString(PyExc_ValueError, "a row's segment is not (text, style, control)");
    return -1;
  }
  PyObject *text = PyTuple_GET_ITEM(seg, 0), *style = PyTuple_GET_ITEM(seg, 1);
  if (!PyUnicode_Check(text))
  {
    const int some = PyObject_IsTrue(text);
    if (some > 0)
      PyErr_SetString(PyExc_TypeError, "a segment's text is not a str");
    return some != 0 ? -1 : 0;
  }
  PyObject        *width = PyTuple_GET_ITEM(s->helps, CRT_WIDTH);
  const Py_ssize_t n = PyUnicode_GET_LENGTH(text);
  if (n == 0)
    return 0;
  PyObject *pair = style == Py_None ? NULL : crt_pair(style, cache, PyTuple_GET_ITEM(s->helps, CRT_CLASSIFY));
  if (style != Py_None && (pair == NULL || !PyTuple_Check(pair) || PyTuple_GET_SIZE(pair) != 2))
  {
    if (pair != NULL)
      PyErr_SetString(PyExc_TypeError, "a style's colours are not (trail, halo)");
    Py_XDECREF(pair);
    return -1;
  }
  PyObject *t_rgb = pair == NULL ? Py_False : PyTuple_GET_ITEM(pair, 0);
  PyObject *h_rgb = pair == NULL ? Py_False : PyTuple_GET_ITEM(pair, 1);
  const int t_on = PyObject_IsTrue(t_rgb), h_on = t_on < 0 ? -1 : PyObject_IsTrue(h_rgb);
  int       ok = h_on < 0 ? -1 : 0;
  if (ok == 0 && (!t_on || !s->want_trail) && (!h_on || !*row_halo))
  {
    const Py_ssize_t cells = crt_cells(text, row_s, width);
    ok = cells < 0 ? -1 : 0;
    *at += cells < 0 ? 0 : cells;
    Py_XDECREF(pair);
    return ok;
  }
  const int  ascii = PyUnicode_IS_ASCII(text) != 0;
  int        single = 1;
  Py_ssize_t w = n;
  if (ok == 0 && !(row_s || ascii || !crt_wide(text)))
  {
    PyObject *one = PyObject_CallOneArg(PyTuple_GET_ITEM(s->helps, CRT_SINGLE), text);
    single = one == NULL ? -1 : PyObject_IsTrue(one);
    Py_XDECREF(one);
    w = single > 0 ? n : (single == 0 ? crt_cells(text, 0, width) : -1);
    ok = (single < 0 || w < 0) ? -1 : 0;
  }
  if (ok == 0 && t_on && s->want_trail && !ascii && crt_any_lit(text))
    ok = crt_record(s, r, *at, text, single, t_rgb);
  if (ok == 0 && h_on && *row_halo && !crt_space(text) && crt_blanks(text, 0) < n)
  {
    const int lean = row_s || ascii;
    ok = crt_halation(s, row, base, *at, w, lean ? crt_blanks(text, 0) : 0, lean ? crt_blanks(text, 1) : 0, h_rgb,
                      row_halo);
  }
  *at += w;
  Py_XDECREF(pair);
  return ok;
}

PyObject *quick_crt_scan(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 10 || !PyList_CheckExact(args[0]) || !PyByteArray_Check(args[1]) || !PyLong_Check(args[2])
      || (args[4] != Py_None && !PyDict_Check(args[4])) || !PyLong_Check(args[5]) || !PyLong_Check(args[7])
      || !PyDict_Check(args[8]) || !PyTuple_Check(args[9]) || PyTuple_GET_SIZE(args[9]) != CRT_HELPS)
    Py_RETURN_NONE;
  crt_scan_t s = {args[1], args[3], args[4], args[9], 0, 0, 0, 0, 0, args[4] != Py_None, PyObject_IsTrue(args[6])};
  s.stride = PyLong_AsSsize_t(args[2]);
  s.max_trail = PyLong_AsSsize_t(args[5]);
  s.width = PyLong_AsSsize_t(args[7]);
  s.max_halo = PyLong_AsSsize_t(PyTuple_GET_ITEM(args[9], CRT_MAX_HALO));
  if (PyErr_Occurred() || s.want_halo < 0)
    return NULL;
  const Py_ssize_t height = PyList_GET_SIZE(args[0]);
  /* A row and a segment are held while Python runs over them, the rows counted again each pass: a call from here
   * may take either out of its list. */
  for (Py_ssize_t r = 0; r < height && r < PyList_GET_SIZE(args[0]) && (s.want_trail || s.want_halo); ++r)
  {
    PyObject  *row = Py_NewRef(PyList_GET_ITEM(args[0], r));
    int        row_halo = s.want_halo && r >= 1 && r < height - 1, row_s = 0;
    PyObject  *single = PyObject_GetAttr(row, single_name);
    if (single == NULL && PyErr_ExceptionMatches(PyExc_AttributeError))
      PyErr_Clear();
    else
      row_s = single == NULL ? -1 : PyObject_IsTrue(single);
    Py_XDECREF(single);
    PyObject *segs = row_s < 0 ? NULL : PyObject_GetAttr(row, segs_name);
    PyObject *fast = segs == NULL ? NULL : PySequence_Fast(segs, "a row's segments are not a sequence");
    Py_XDECREF(segs);
    Py_ssize_t at = 0;
    int        ok = fast == NULL ? -1 : 0;
    for (Py_ssize_t i = 0; ok == 0 && i < PySequence_Fast_GET_SIZE(fast); ++i)
    {
      PyObject *seg = Py_NewRef(PySequence_Fast_GET_ITEM(fast, i));
      ok = crt_segment(&s, row, r, (r + 1) * s.stride + 1, row_s, &row_halo, seg, &at, args[8]);
      Py_DECREF(seg);
    }
    Py_XDECREF(fast);
    Py_DECREF(row);
    if (ok < 0)
      return NULL;
  }
  return PyLong_FromSsize_t(s.placed);
}
