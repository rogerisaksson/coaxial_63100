/** quick_tty_runs.c - a laid drawing's runs read into its rows' segments in CPython C-API
 * (terminal.ui.marquee.Marquee.of), one each a style's run. */
#define NO_IMPORT_ARRAY
#include "quick.h"

#include <stdbool.h>
#include <string.h>

/* A run array as read: a buffer of 4- or 8-byte signed integers, or a list of ints (the drawing's, pickled). */
typedef struct
{
  Py_buffer buf;
  PyObject *list;
} tty_ints_t;

/* Element `i` of `a`; -1 with an exception where a list's is no int. */
static Py_ssize_t tty_at(const tty_ints_t *a, Py_ssize_t i)
{
  Py_ssize_t at;

  if (a->list != NULL)
  {
    at = PyLong_AsSsize_t(PyList_GET_ITEM(a->list, i));
  }
  else if (a->buf.itemsize == 8)
  {
    at = (Py_ssize_t)((const int64_t *)a->buf.buf)[i];
  }
  else
  {
    at = (Py_ssize_t)((const int32_t *)a->buf.buf)[i];
  }
  return at;
}

/* `o` read as a run array of `n` integers at the least: a list, or a C-contiguous buffer of 4- or 8-byte signed
 * integers; false where it is neither. */
static bool tty_ints(PyObject *o, Py_ssize_t n, tty_ints_t *a)
{
  bool read = false;

  a->list = NULL;
  if (PyList_CheckExact(o) != 0)
  {
    a->list = o;
    read = PyList_GET_SIZE(o) >= n;
  }
  else if ((PyObject_CheckBuffer(o) != 0) && (PyObject_GetBuffer(o, &a->buf, PyBUF_C_CONTIGUOUS | PyBUF_FORMAT) >= 0))
  {
    const char f = (a->buf.format != NULL) ? a->buf.format[strspn(a->buf.format, "@=<>!")] : '\0';

    read = ((a->buf.itemsize == 4) || (a->buf.itemsize == 8)) && ((f == 'i') || (f == 'l') || (f == 'q'))
           && ((a->buf.len / a->buf.itemsize) >= n);
    if (!read)
    {
      PyBuffer_Release(&a->buf);
    }
  }
  else
  {
    PyErr_Clear();
  }
  return read;
}

/* A run array let go: a buffer's released, a list's borrowed. */
static void tty_free(tty_ints_t *a)
{
  if (a->list == NULL)
  {
    PyBuffer_Release(&a->buf);
  }
}

/* A segment of `type` (rich's Segment, a tuple of three): `text` and `style` its, no control - as tuple.__new__
 * lays one, the reference to `text` taken. */
static PyObject *tty_segment(PyTypeObject *type, PyObject *text, PyObject *style)
{
  PyObject *seg = type->tp_alloc(type, 3);

  if (seg != NULL)
  {
    Py_INCREF(style);
    Py_INCREF(Py_None);
    PyTuple_SET_ITEM(seg, 0, text);
    PyTuple_SET_ITEM(seg, 1, style);
    PyTuple_SET_ITEM(seg, 2, Py_None);
  }
  else
  {
    Py_DECREF(text);
  }
  return seg;
}

/* A drawing's runs as read: each one's first character, the one past its last, its style's key. */
typedef struct
{
  tty_ints_t at;
  tty_ints_t end;
  tty_ints_t key;
} tty_runs_t;

/* One row `line` of `tty_runs` into segments over `[lo, hi)` of its `runs`. */
static PyObject *tty_row_segs(PyObject *const *args, PyTypeObject *type, PyObject *line, Py_ssize_t lo, Py_ssize_t hi,
                              const tty_runs_t *runs)
{
  PyObject *segs = PyList_New((lo == hi) ? 1 : (hi - lo));

  for (Py_ssize_t i = lo; (segs != NULL) && (i < hi); i++)
  {
    const Py_ssize_t k = tty_at(&runs->key, i);
    PyObject        *style = (PyErr_Occurred() != NULL) ? NULL : Py_None;
    PyObject        *kept = NULL;

    if ((style != NULL) && (k >= 0))
    {
      PyObject *name = PyLong_FromSsize_t(k);

      kept = (name != NULL) ? PyDict_GetItemWithError(args[6], name) : NULL;
      Py_XINCREF(kept);
      if ((kept == NULL) && (name != NULL) && (PyErr_Occurred() == NULL))
      {
        kept = PyObject_CallOneArg(args[7], name);
      }
      Py_XDECREF(name);
      style = kept;
    }
    PyObject *text = (style != NULL) ? PyUnicode_Substring(line, tty_at(&runs->at, i), tty_at(&runs->end, i)) : NULL;
    PyObject *seg = (text != NULL) ? tty_segment(type, text, style) : NULL;

    Py_XDECREF(kept);
    if (seg != NULL)
    {
      PyList_SET_ITEM(segs, i - lo, seg);
    }
    else
    {
      Py_CLEAR(segs);
    }
  }
  if ((segs != NULL) && (lo == hi))
  {
    Py_INCREF(line);
    PyObject *seg = tty_segment(type, line, Py_None);

    if (seg != NULL)
    {
      PyList_SET_ITEM(segs, 0, seg);
    }
    else
    {
      Py_CLEAR(segs);
    }
  }
  return segs;
}

/* runs' rows (`args`, `type` its segment's), each one's of the `m` `runs` told by `off`. */
static PyObject *tty_lines(PyObject *const *args, PyTypeObject *type, Py_ssize_t m, const tty_ints_t *off,
                           const tty_runs_t *runs)
{
  const Py_ssize_t h = PyList_GET_SIZE(args[0]);
  PyObject        *lines = PyList_New(h);

  for (Py_ssize_t r = 0; (lines != NULL) && (r < h); r++)
  {
    PyObject        *line = PyList_GET_ITEM(args[0], r);
    const Py_ssize_t lo = tty_at(off, r);
    const Py_ssize_t hi = tty_at(off, r + 1);
    const bool ok = (PyErr_Occurred() == NULL) && PyUnicode_Check(line) && (lo >= 0) && (lo <= hi) && (hi <= m);
    PyObject  *segs = ok ? tty_row_segs(args, type, line, lo, hi, runs) : NULL;

    if (segs != NULL)
    {
      PyList_SET_ITEM(lines, r, segs);
    }
    else
    {
      Py_CLEAR(lines);
    }
  }
  return lines;
}

/* runs' rows, their `m` runs' three arrays (args[2..4]) read and let go: NULL where one is no array of integers, or
 * with an exception set. */
static PyObject *tty_read_lines(PyObject *const *args, Py_ssize_t m, const tty_ints_t *off)
{
  PyObject  *lines = NULL;
  tty_runs_t runs;

  if (tty_ints(args[2], m, &runs.at))
  {
    if (tty_ints(args[3], m, &runs.end))
    {
      if (tty_ints(args[4], m, &runs.key))
      {
        lines = tty_lines(args, (PyTypeObject *)args[5], m, off, &runs);
        tty_free(&runs.key);
      }
      tty_free(&runs.end);
    }
    tty_free(&runs.at);
  }
  return lines;
}

/* runs(rows, row_off, r_at, r_end, r_key, segment, key_styles, style_for_key): a laid drawing's rows as lists of
 * `segment`s - row r's runs row_off[r] .. row_off[r + 1], each its row's text r_at .. r_end on the style of key
 * r_key (none below 0; key_styles' or style_for_key's) -, as terminal.ui.marquee.Marquee.of reads them; None where
 * the runs are neither lists nor buffers of integers. */
PyObject *quick_tty_runs(PyObject *self, PyObject *const *args, Py_ssize_t n)
{
  PyObject *lines = NULL;

  (void)self;
  if ((n == 8) && PyList_CheckExact(args[0]) && PyType_Check(args[5]) && PyDict_CheckExact(args[6])
      && (PyType_IsSubtype((PyTypeObject *)args[5], &PyTuple_Type) != 0))
  {
    const Py_ssize_t h = PyList_GET_SIZE(args[0]);
    tty_ints_t       off;

    if (tty_ints(args[1], h + 1, &off))
    {
      const Py_ssize_t m = (h > 0) ? tty_at(&off, h) : 0;

      if (PyErr_Occurred() == NULL)
      {
        lines = tty_read_lines(args, m, &off);
      }
      else
      {
        PyErr_Clear(); /* an offset no int: None is the answer, no exception beside it */
      }
      tty_free(&off);
    }
  }
  if ((lines == NULL) && (PyErr_Occurred() == NULL))
  {
    lines = Py_None;
  }
  return lines;
}
