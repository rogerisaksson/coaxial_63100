/** quick_crt.h - what the CRT's phosphor scan's files share (quick_crt.c, quick_crt_lit.c): a frame's state and a row's, what
 * the scan asks of Python, and what it reads of a text. The host's alone. */
#ifndef QUICK_CRT_H
#define QUICK_CRT_H

#include "quick.h"

#include <stdbool.h>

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

/* The names of a row's methods the halation asks by (quick_crt_ready). */
extern PyObject *quick_crt_put_name;
extern PyObject *quick_crt_blank_name;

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

/* A Braille cell with a dot lit (crt_fx.HAS_LIT_BR). */
static inline bool crt_lit(Py_UCS4 c)
{
  return (c >= 0x2801u) && (c <= 0x28FFu);
}

/* A blank cell's character (chrome_row.BLANK): a space, or Braille without a dot. */
#define CRT_SPACE   0x20u
#define CRT_BRAILLE 0x2800u

static inline bool crt_blank(Py_UCS4 c)
{
  return (c == CRT_SPACE) || (c == CRT_BRAILLE);
}

/* A character terminal.ui.marquee.HAS_WIDE finds: not ASCII, box or Braille. */
static inline bool crt_wide_char(Py_UCS4 c)
{
  return (c > 0x7Fu) && !((c >= 0x2500u) && (c <= 0x259Fu)) && !((c >= 0x2800u) && (c <= 0x28FFu));
}

/* Whether terminal.ui.marquee.HAS_WIDE finds anything in `text`: a character not ASCII, box or Braille. */
static inline bool crt_wide(PyObject *text)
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
static inline bool crt_any_lit(PyObject *text)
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
static inline Py_ssize_t crt_blanks(PyObject *text, int from_end)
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
static inline bool crt_space(PyObject *text)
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

/* `text`'s cells as hud_locale.display_width tells them: -1 on an error. */
static inline Py_ssize_t crt_cells_asked(PyObject *width, PyObject *text)
{
  Py_ssize_t cells = -1;
  PyObject *w = PyObject_CallOneArg(width, text);

  if (w != NULL)
  {
    cells = PyLong_AsSsize_t(w);
    Py_DECREF(w);
    cells = ((cells == -1) && (PyErr_Occurred() != NULL)) ? -1 : cells;
  }
  return cells;
}

/* `text`'s cells as the scan counts them past a piece not hot: its length on a row of one cell a character, ASCII or
 * no wide character in it, else hud_locale.display_width's; -1 on an error. */
static inline Py_ssize_t crt_cells(PyObject *text, int row_s, PyObject *width)
{
  Py_ssize_t cells = -1;

  if ((row_s != 0) || (PyUnicode_IS_ASCII(text) != 0U) || !crt_wide(text))
  {
    cells = PyUnicode_GET_LENGTH(text);
  }
  else
  {
    cells = crt_cells_asked(width, text);
  }
  return cells;
}

/* Lit Braille cells of `text` from cell `col` of row `r` into the trail, one cell a character (`single`) or by its
 * clusters, until the trail is full; -1 on an error. */
int quick_crt_recorded(crt_scan_t *s, Py_ssize_t r, Py_ssize_t col, PyObject *text, int single, PyObject *t_rgb);

/* A hot piece's halation: a dot left of its first drawn cell, one right of its last (`lead`, `tail` its blank
 * ends), each where it and its outer neighbour are free and blank, until the frame's most; -1 on an error. */
int quick_crt_halation(crt_scan_t *s, crt_row_t *row, Py_ssize_t at, Py_ssize_t w, Py_ssize_t lead,
                       Py_ssize_t tail, PyObject *h_rgb);

#endif
