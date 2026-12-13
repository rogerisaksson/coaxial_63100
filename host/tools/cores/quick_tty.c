/** quick_tty.c - a terminal frame's rows laid as flat cell planes in CPython C-API (terminal.ui.tty_plane): each
 * cell's character and its style's key, a style interned once by its address. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <string.h>

/* A source style's keys (tty_plane.KINDS): its vignette band (0..2) by two, and its row's parity. */
#define TTY_KINDS 8u
/* A lay's answer where the plane's styles are full: tty_plane lets them go and lays again. */
#define TTY_FULL (-2)
/* 2^64 over the golden ratio: a style's address spread over the slots (Fibonacci hashing). */
#define TTY_GOLDEN 0x9E3779B97F4A7C15ull

static PyObject *segs_name, *put_name, *single_name, *bgcolor_name, *nothing;

/* A frame's planes and the plane's styles, as tty_plane lays them. */
typedef struct
{
  const uint8_t *bands;  /* each cell's vignette band (phosphor.vignette_bands) */
  const int32_t *bounds; /* each row's (lo, hi): a piece whose ends share a band inside them takes it whole */
  uint64_t      *slots;  /* a style's address a slot, 0 none */
  int32_t       *sids;   /* the slot's style's id: its place in `styles` */
  uint64_t       mask;
  unsigned       shift;
  PyObject      *styles;
  Py_ssize_t     cap;
  Py_ssize_t     width;
  uint32_t       spinner; /* the spinner's profile: a bare segment is never graded */
  uint32_t      *glyph;
  uint32_t      *key;
  uint8_t       *mark; /* the row's cells a put covers */
} tty_lay_t;

int quick_tty_ready(void)
{
  segs_name = PyUnicode_InternFromString("segs");
  put_name = PyUnicode_InternFromString("put");
  single_name = PyUnicode_InternFromString("single");
  bgcolor_name = PyUnicode_InternFromString("_bgcolor");
  nothing = PyUnicode_FromString("");
  return (segs_name == NULL || put_name == NULL || single_name == NULL || bgcolor_name == NULL || nothing == NULL)
           ? -1
           : 0;
}

/* Whether `c` is drawn as box or Braille: one cell on any terminal. */
static int tty_drawn(Py_UCS4 c)
{
  return (c >= 0x2500u && c <= 0x259Fu) || (c >= 0x2800u && c <= 0x28FFu);
}

/* Whether segment text `text` is one cell a character as chrome_row reads a segment: all of it ASCII, all of it
 * what terminal.ui.marquee.HAS_WIDE finds nothing of (ASCII, box, Braille), or all of it what
 * machine.rig.hud_locale.is_single_cell holds single (printable ASCII, box, Braille, halfwidth kana). */
static int tty_one_cell(PyObject *text)
{
  if (PyUnicode_IS_ASCII(text))
    return 1;
  const int        kind = PyUnicode_KIND(text);
  const void      *data = PyUnicode_DATA(text);
  const Py_ssize_t len = PyUnicode_GET_LENGTH(text);
  int              unwide = 1, single = 1;
  for (Py_ssize_t k = 0; k < len && (unwide || single); k++)
  {
    const Py_UCS4 c = PyUnicode_READ(kind, data, k);
    unwide = unwide && (c < 0x80u || tty_drawn(c));
    single = single && ((c >= 0x20u && c <= 0x7Eu) || tty_drawn(c) || (c >= 0xFF61u && c <= 0xFF9Fu));
  }
  return unwide || single;
}

/* 1 where segment `seg`'s style has a background of its own, 0 where not, -1 where its style keeps no `_bgcolor`
 * (rich's slot behind `bgcolor`: the row's own reading then). */
static int tty_backed(PyObject *seg)
{
  PyObject *style = PyTuple_GET_ITEM(seg, 1);
  if (style == Py_None)
    return 0;
  PyObject *bg = PyObject_GetAttr(style, bgcolor_name);
  if (bg == NULL)
  {
    PyErr_Clear();
    return -1;
  }
  const int backed = bg != Py_None;
  Py_DECREF(bg);
  return backed;
}

/* row(line): a line rich rendered as (its segments past its controls, their text, each cell's background - 1 under
 * a segment whose style has one, bytes of nothing where none has), each character one cell
 * (terminal.ui.chrome_row._Row's own reading of it, bit for bit); None where a character may be wide or a style
 * keeps no `_bgcolor`, for the row to read itself. */
PyObject *quick_tty_row(PyObject *self, PyObject *line)
{
  (void)self;
  PyObject *seq = PySequence_Fast(line, "a row's segments");
  if (seq == NULL)
    return NULL;
  const Py_ssize_t n = PySequence_Fast_GET_SIZE(seq);
  PyObject       **items = PySequence_Fast_ITEMS(seq);
  PyObject        *segs = PyList_New(0), *texts = PyList_New(0), *out = NULL;
  Py_ssize_t       cells = 0;
  int              backed = 0, ok = segs != NULL && texts != NULL;
  for (Py_ssize_t i = 0; ok && i < n; i++)
  {
    PyObject *seg = items[i];
    if (!PyTuple_Check(seg) || PyTuple_GET_SIZE(seg) < 3 || !PyUnicode_Check(PyTuple_GET_ITEM(seg, 0)))
    {
      ok = 0;
      break;
    }
    if (PyTuple_GET_ITEM(seg, 2) != Py_None)
      continue;
    PyObject        *text = PyTuple_GET_ITEM(seg, 0);
    const Py_ssize_t len = PyUnicode_GET_LENGTH(text);
    ok = tty_one_cell(text);
    const int back = ok ? tty_backed(seg) : 0;
    ok = ok && back >= 0 && PyList_Append(segs, seg) == 0 && PyList_Append(texts, text) == 0;
    backed |= back > 0;
    cells += len;
  }
  if (ok)
  {
    PyObject *joined = PyUnicode_Join(nothing, texts);
    PyObject *bg = backed ? PyByteArray_FromStringAndSize(NULL, cells) : PyBytes_FromStringAndSize(NULL, cells);
    if (joined != NULL && bg != NULL)
    {
      char      *cell = backed ? PyByteArray_AS_STRING(bg) : PyBytes_AS_STRING(bg);
      Py_ssize_t at = 0;
      memset(cell, 0, (size_t)cells);
      for (Py_ssize_t i = 0; backed && i < PyList_GET_SIZE(segs); i++)
      {
        PyObject        *seg = PyList_GET_ITEM(segs, i);
        const Py_ssize_t len = PyUnicode_GET_LENGTH(PyTuple_GET_ITEM(seg, 0));
        if (tty_backed(seg) > 0)
          memset(cell + at, 1, (size_t)len);
        at += len;
      }
      out = PyTuple_Pack(3, segs, joined, bg);
    }
    Py_XDECREF(joined);
    Py_XDECREF(bg);
  }
  Py_XDECREF(segs);
  Py_XDECREF(texts);
  Py_DECREF(seq);
  if (out == NULL && !PyErr_Occurred())
    Py_RETURN_NONE;
  return out;
}

/* An ndarray's data where it is C-contiguous, writeable, native, of `type_num` and `min_len` items at the least. */
static int tty_buffer(PyObject *o, int type_num, Py_ssize_t min_len, void **out)
{
  if (quick_ndarray == NULL || !PyObject_TypeCheck(o, quick_ndarray))
    return 0;
  PyArrayObject *a = (PyArrayObject *)o;
  if (!PyArray_IS_C_CONTIGUOUS(a) || !PyArray_ISWRITEABLE(a) || PyArray_TYPE(a) != type_num
      || !PyArray_ISNOTSWAPPED(a) || PyArray_SIZE(a) < min_len)
    return 0;
  *out = PyArray_DATA(a);
  return 1;
}

/* `style`'s id: found by its address in the slots (open addressing), else appended to the styles and slotted;
 * TTY_FULL where the styles hold `cap`, -1 where Python fails. */
static int32_t tty_sid(const tty_lay_t *p, PyObject *style)
{
  const uint64_t key = (uint64_t)(uintptr_t)style;
  uint64_t       at = (key * TTY_GOLDEN) >> p->shift;
  while (p->slots[at] != 0u && p->slots[at] != key)
    at = (at + 1u) & p->mask;
  if (p->slots[at] == key)
    return p->sids[at];
  const Py_ssize_t sid = PyList_GET_SIZE(p->styles);
  if (sid >= p->cap)
    return TTY_FULL;
  if (PyList_Append(p->styles, style) < 0)
    return -1;
  p->slots[at] = key;
  p->sids[at] = (int32_t)sid;
  return (int32_t)sid;
}

/* A bare piece's id, text[a:e]: none (0) where the spinner grades none or the piece is whitespace alone
 * (str.isspace), a bare Style on ink (1) else - as phosphor.grade_lines takes a segment of no style. */
static uint32_t tty_bare(uint32_t spinner, int kind, const void *data, Py_ssize_t a, Py_ssize_t e)
{
  uint32_t space = 1u;
  for (Py_ssize_t i = a; i < e; i++)
    space &= (uint32_t)(Py_UNICODE_ISSPACE(PyUnicode_READ(kind, data, i)) != 0);
  return (uint32_t)!(spinner | space);
}

/* Cells [a, e) of row `r` from text[a - at:e - at] in style `sid`: a piece as _Row.segments cuts it between puts,
 * banded as phosphor.grade_lines bands a segment - whole where its ends share a band that is none or lies inside
 * the row's bounds, cell by cell else. */
static void tty_piece(const tty_lay_t *p, Py_ssize_t r, int kind, const void *data, Py_ssize_t at, Py_ssize_t a,
                      Py_ssize_t e, uint32_t sid)
{
  const Py_ssize_t w = p->width;
  const uint8_t   *band = p->bands + r * w;
  const Py_ssize_t lo = p->bounds[2 * r], hi = p->bounds[2 * r + 1];
  const uint32_t   b0 = band[a], b1 = band[e - 1], odd = (uint32_t)(r & 1);
  const uint32_t   whole = (uint32_t)((e - a >= 2) & (b0 == b1) & ((b0 == 0u) | ((a >= lo) & (e <= hi))));
  const uint32_t   base = sid * TTY_KINDS + odd;
  uint32_t        *glyph = p->glyph + r * w, *key = p->key + r * w;
  for (Py_ssize_t c = a; c < e; c++)
  {
    const uint32_t b = whole ? b0 : (uint32_t)band[c];
    glyph[c] = (uint32_t)PyUnicode_READ(kind, data, c - at);
    key[c] = base + 2u * b;
  }
}

/* A put's (char, style), checked: a str of one character; NULL else. */
static PyObject *tty_put_char(PyObject *v)
{
  if (!PyTuple_Check(v) || PyTuple_GET_SIZE(v) != 2)
    return NULL;
  PyObject *ch = PyTuple_GET_ITEM(v, 0);
  return (PyUnicode_Check(ch) && PyUnicode_GET_LENGTH(ch) == 1) ? ch : NULL;
}

/* Row `r`'s cells from its segments and its puts over them: 1 laid; 0 where the row is not a cell a character
 * (Python's twin lays it); TTY_FULL, or -1 with Python's error set. */
static int tty_cells(const tty_lay_t *p, PyObject *segs, PyObject *put, Py_ssize_t r)
{
  const Py_ssize_t w = p->width;
  uint8_t         *mark = p->mark;
  memset(mark, 0, (size_t)w);
  Py_ssize_t pos = 0;
  PyObject  *k = NULL, *v = NULL;
  while (PyDict_Next(put, &pos, &k, &v))
  {
    const Py_ssize_t c = PyLong_AsSsize_t(k);
    if (c < 0 || tty_put_char(v) == NULL)
      return PyErr_Occurred() ? -1 : 0;
    if (c < w)
      mark[c] = 1u;
  }
  Py_ssize_t       at = 0;
  const Py_ssize_t count = PyList_GET_SIZE(segs);
  for (Py_ssize_t s = 0; s < count; s++)
  {
    PyObject *seg = PyList_GET_ITEM(segs, s);
    if (!PyTuple_Check(seg) || PyTuple_GET_SIZE(seg) != 3 || PyTuple_GET_ITEM(seg, 2) != Py_None
        || !PyUnicode_Check(PyTuple_GET_ITEM(seg, 0)))
      return 0;
    PyObject        *text = PyTuple_GET_ITEM(seg, 0), *style = PyTuple_GET_ITEM(seg, 1);
    const Py_ssize_t len = PyUnicode_GET_LENGTH(text), end = at + len;
    if (end > w)
      return 0;
    int32_t sid = 0;
    if (style != Py_None && (sid = tty_sid(p, style)) < 0)
      return sid;
    const int   kind = PyUnicode_KIND(text);
    const void *data = PyUnicode_DATA(text);
    Py_ssize_t  c = at;
    while (c < end)
    {
      if (mark[c])
      {
        c++;
        continue;
      }
      const Py_ssize_t a = c;
      while (c < end && !mark[c])
        c++;
      const uint32_t id = (style == Py_None) ? tty_bare(p->spinner, kind, data, a - at, c - at) : (uint32_t)sid;
      tty_piece(p, r, kind, data, at, a, c, id);
    }
    at = end;
  }
  if (at != w)
    return 0;
  const uint8_t *band = p->bands + r * w;
  uint32_t      *glyph = p->glyph + r * w, *key = p->key + r * w;
  pos = 0;
  while (PyDict_Next(put, &pos, &k, &v))
  {
    const Py_ssize_t c = PyLong_AsSsize_t(k);
    if (c >= w)
      continue;
    PyObject   *ch = tty_put_char(v), *style = PyTuple_GET_ITEM(v, 1);
    const int   kind = PyUnicode_KIND(ch);
    const void *data = PyUnicode_DATA(ch);
    int32_t     sid = 0;
    if (style != Py_None && (sid = tty_sid(p, style)) < 0)
      return sid;
    const uint32_t id = (style == Py_None) ? tty_bare(p->spinner, kind, data, 0, 1) : (uint32_t)sid;
    glyph[c] = (uint32_t)PyUnicode_READ(kind, data, 0);
    key[c] = id * TTY_KINDS + 2u * (uint32_t)band[c] + (uint32_t)(r & 1);
  }
  return 1;
}

/* Row `r` (a _Row): laid where it is single (a cell a character), as tty_cells answers. */
static int tty_row(const tty_lay_t *p, PyObject *row, Py_ssize_t r)
{
  PyObject *single = PyObject_GetAttr(row, single_name);
  PyObject *segs = PyObject_GetAttr(row, segs_name);
  PyObject *put = PyObject_GetAttr(row, put_name);
  int       laid = (single == NULL || segs == NULL || put == NULL) ? -1 : 0;
  if (laid == 0 && PyList_CheckExact(segs) && PyDict_CheckExact(put) && PyObject_IsTrue(single) == 1)
    laid = tty_cells(p, segs, put, r);
  Py_XDECREF(single);
  Py_XDECREF(segs);
  Py_XDECREF(put);
  return laid;
}

/* lay(rows, width, bands, bounds, slots, sids, styles, spinner, glyph, key, ok, mark): each row's cells into
 * `glyph` and `key` (a style's id by KINDS, its band by two, its row's parity), ok[r] 1 where row r is laid. The
 * rows laid; -1 where the arguments are not as laid by tty_plane; TTY_FULL where the styles are full. */
PyObject *quick_tty_lay(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 12 || !PyList_CheckExact(args[0]) || !PyList_CheckExact(args[6]))
    return PyLong_FromLong(-1);
  const Py_ssize_t h = PyList_GET_SIZE(args[0]);
  const Py_ssize_t w = PyLong_AsSsize_t(args[1]);
  const int        spinner = PyObject_IsTrue(args[7]);
  void            *bands, *bounds, *slots, *sids, *glyph, *key, *ok, *mark;
  if (PyErr_Occurred() || h <= 0 || w <= 0 || spinner < 0 || !tty_buffer(args[4], NPY_UINT64, 2, &slots))
  {
    PyErr_Clear();
    return PyLong_FromLong(-1);
  }
  const npy_intp nslots = PyArray_SIZE((PyArrayObject *)args[4]);
  if ((nslots & (nslots - 1)) != 0 || !tty_buffer(args[2], NPY_UINT8, h * w, &bands)
      || !tty_buffer(args[3], NPY_INT32, 2 * h, &bounds) || !tty_buffer(args[5], NPY_INT32, nslots, &sids)
      || !tty_buffer(args[8], NPY_UINT32, h * w, &glyph) || !tty_buffer(args[9], NPY_UINT32, h * w, &key)
      || !tty_buffer(args[10], NPY_UINT8, h, &ok) || !tty_buffer(args[11], NPY_UINT8, w, &mark))
    return PyLong_FromLong(-1);
  const tty_lay_t p = {(const uint8_t *)bands, (const int32_t *)bounds, (uint64_t *)slots, (int32_t *)sids,
                       (uint64_t)nslots - 1u, 64u - (unsigned)__builtin_ctzll((unsigned long long)nslots),
                       args[6], (Py_ssize_t)(nslots / 2), w, (uint32_t)spinner, (uint32_t *)glyph,
                       (uint32_t *)key, (uint8_t *)mark};
  uint8_t   *laid = (uint8_t *)ok;
  Py_ssize_t count = 0;
  for (Py_ssize_t r = 0; r < h; r++)
  {
    const int got = tty_row(&p, PyList_GET_ITEM(args[0], r), r);
    if (got == TTY_FULL)
      return PyLong_FromLong(TTY_FULL);
    if (got < 0)
      PyErr_Clear();
    laid[r] = (uint8_t)(got == 1);
    count += (got == 1);
  }
  return PyLong_FromSsize_t(count);
}

/* A run array as read: a buffer of 4- or 8-byte signed integers, or a list of ints (the drawing's, pickled). */
typedef struct
{
  Py_buffer buf;
  PyObject *list;
} tty_ints_t;

/* Element `i` of `a`; -1 with an exception where a list's is no int. */
static Py_ssize_t tty_at(const tty_ints_t *a, Py_ssize_t i)
{
  if (a->list != NULL)
    return PyLong_AsSsize_t(PyList_GET_ITEM(a->list, i));
  return a->buf.itemsize == 8 ? (Py_ssize_t)((const int64_t *)a->buf.buf)[i]
                              : (Py_ssize_t)((const int32_t *)a->buf.buf)[i];
}

/* `o` read as a run array of `n` integers at the least: a list, or a C-contiguous buffer of 4- or 8-byte signed
 * integers; 0 where it is neither. */
static int tty_ints(PyObject *o, Py_ssize_t n, tty_ints_t *a)
{
  a->list = NULL;
  if (PyList_CheckExact(o))
  {
    a->list = o;
    return PyList_GET_SIZE(o) >= n;
  }
  if (!PyObject_CheckBuffer(o) || PyObject_GetBuffer(o, &a->buf, PyBUF_C_CONTIGUOUS | PyBUF_FORMAT) < 0)
  {
    PyErr_Clear();
    return 0;
  }
  const char f = a->buf.format != NULL ? a->buf.format[strspn(a->buf.format, "@=<>!")] : '\0';
  if ((a->buf.itemsize != 4 && a->buf.itemsize != 8) || (f != 'i' && f != 'l' && f != 'q')
      || a->buf.len / a->buf.itemsize < n)
  {
    PyBuffer_Release(&a->buf);
    return 0;
  }
  return 1;
}

/* A run array let go: a buffer's released, a list's borrowed. */
static void tty_free(tty_ints_t *a)
{
  if (a->list == NULL)
    PyBuffer_Release(&a->buf);
}

/* A segment of `type` (rich's Segment, a tuple of three): `text` and `style` its, no control - as tuple.__new__
 * lays one, the reference to `text` taken. */
static PyObject *tty_segment(PyTypeObject *type, PyObject *text, PyObject *style)
{
  PyObject *seg = type->tp_alloc(type, 3);
  if (seg == NULL)
  {
    Py_DECREF(text);
    return NULL;
  }
  Py_INCREF(style);
  Py_INCREF(Py_None);
  PyTuple_SET_ITEM(seg, 0, text);
  PyTuple_SET_ITEM(seg, 1, style);
  PyTuple_SET_ITEM(seg, 2, Py_None);
  return seg;
}

/* runs(rows, row_off, r_at, r_end, r_key, segment, key_styles, style_for_key): a laid drawing's rows as lists of
 * `segment`s - row r's runs row_off[r] .. row_off[r + 1], each its row's text r_at .. r_end on the style of key
 * r_key (none below 0; key_styles' or style_for_key's) -, as terminal.ui.marquee.Marquee.of reads them; None where
 * the runs are neither lists nor buffers of integers. */
PyObject *quick_tty_runs(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  (void)self;
  if (n != 8 || !PyList_CheckExact(args[0]) || !PyType_Check(args[5]) || !PyDict_CheckExact(args[6])
      || !PyType_IsSubtype((PyTypeObject *)args[5], &PyTuple_Type))
    Py_RETURN_NONE;
  const Py_ssize_t h = PyList_GET_SIZE(args[0]);
  PyTypeObject    *type = (PyTypeObject *)args[5];
  tty_ints_t       off, at, end, key;
  if (!tty_ints(args[1], h + 1, &off))
    Py_RETURN_NONE;
  const Py_ssize_t m = h > 0 ? tty_at(&off, h) : 0;
  if (PyErr_Occurred() || !tty_ints(args[2], m, &at))
  {
    PyErr_Clear();                          /* an offset no int: None is the answer, no exception beside it */
    tty_free(&off);
    Py_RETURN_NONE;
  }
  if (!tty_ints(args[3], m, &end))
  {
    tty_free(&at);
    tty_free(&off);
    Py_RETURN_NONE;
  }
  if (!tty_ints(args[4], m, &key))
  {
    tty_free(&end);
    tty_free(&at);
    tty_free(&off);
    Py_RETURN_NONE;
  }
  PyObject *lines = PyList_New(h);
  for (Py_ssize_t r = 0; lines != NULL && r < h; r++)
  {
    PyObject        *line = PyList_GET_ITEM(args[0], r);
    const Py_ssize_t lo = tty_at(&off, r), hi = tty_at(&off, r + 1);
    /* a row's runs inside the run arrays (0 <= lo <= hi <= m): offsets that fall or leave them lay no row */
    PyObject *segs = !PyErr_Occurred() && PyUnicode_Check(line) && lo >= 0 && lo <= hi && hi <= m
                         ? PyList_New(lo == hi ? 1 : hi - lo) : NULL;
    for (Py_ssize_t i = lo; segs != NULL && i < hi; i++)
    {
      const Py_ssize_t k = tty_at(&key, i), from = tty_at(&at, i), to = tty_at(&end, i);
      PyObject        *style = PyErr_Occurred() ? NULL : Py_None, *kept = NULL;
      if (style != NULL && k >= 0)
      {
        PyObject *name = PyLong_FromSsize_t(k);
        kept = name != NULL ? PyDict_GetItemWithError(args[6], name) : NULL;
        Py_XINCREF(kept);
        if (kept == NULL && name != NULL && !PyErr_Occurred())
          kept = PyObject_CallOneArg(args[7], name);
        Py_XDECREF(name);
        style = kept;
      }
      PyObject *text = style != NULL ? PyUnicode_Substring(line, from, to) : NULL;
      PyObject *seg = text != NULL ? tty_segment(type, text, style) : NULL;
      Py_XDECREF(kept);
      if (seg == NULL)
        Py_CLEAR(segs);
      else
        PyList_SET_ITEM(segs, i - lo, seg);
    }
    if (segs != NULL && lo == hi)
    {
      Py_INCREF(line);
      PyObject *seg = tty_segment(type, line, Py_None);
      if (seg == NULL)
        Py_CLEAR(segs);
      else
        PyList_SET_ITEM(segs, 0, seg);
    }
    if (segs == NULL)
      Py_CLEAR(lines);
    else
      PyList_SET_ITEM(lines, r, segs);
  }
  tty_free(&key);
  tty_free(&end);
  tty_free(&at);
  tty_free(&off);
  if (lines == NULL && !PyErr_Occurred())
    Py_RETURN_NONE;
  return lines;
}
