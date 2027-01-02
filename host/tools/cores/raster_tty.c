/** raster_tty.c - SIMD C11 terminal frame planes: each cell's look graded by a table, a row's changed cells against
 * the frame before, and the frame written as UTF-8 and SGR - whole, or its changed spans alone. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* A look the table has none for yet (terminal.ui.tty_plane fills it). */
#define TT_UNKNOWN (-1)
/* How a row is sent (tty_plane): its changed spans, whole from its first cell, or by Python's twin. */
#define TT_SPANS 0u
#define TT_WHOLE 1u
#define TT_TWIN 2u
/* A cursor's sequence past its two numbers' digits: ESC [ ; H. */
#define TT_CURSOR 4

/* An SGR reset (tty_out.SGR_RESET). */
static const uint8_t TT_RESET[4] = {0x1Bu, 0x5Bu, 0x30u, 0x6Du};

/* The looks' SGR: each one's opening bytes in `blob` at `at`, `len` long; whether it sets a foreground alone. */
typedef struct
{
  const uint8_t *blob;
  const int32_t *at;
  const int32_t *len;
  const uint8_t *plain;
} tt_looks_t;

/* The library's entries, as tools.cores.raster_tty calls them. */
int64_t rs_tty_grade(const uint32_t *restrict key, const int32_t *restrict table, int32_t *restrict look, int64_t n);
int64_t rs_tty_encode(int32_t width, int32_t height, const uint32_t *restrict glyph, const int32_t *restrict look,
                      const uint32_t *restrict was_glyph, const int32_t *restrict was_look, uint8_t *restrict mode,
                      int32_t full, const uint8_t *restrict blob, const int32_t *restrict at,
                      const int32_t *restrict len, const uint8_t *restrict plain, int32_t room,
                      uint8_t *restrict changed, uint8_t *restrict out, int64_t cap, int64_t *restrict ends);

/** Each cell's look `look[i] = table[key[i]]`, branchless; the cells whose key the table has no look for, counted. */
int64_t rs_tty_grade(const uint32_t *restrict key, const int32_t *restrict table, int32_t *restrict look, int64_t n)
{
  int64_t unknown = 0;
  for (int64_t i = 0; i < n; i++)
  {
    const int32_t g = table[key[i]];
    look[i] = g;
    unknown += (g == TT_UNKNOWN) ? 1 : 0;
  }
  return unknown;
}

static inline int64_t tt_utf8_len(uint32_t u)
{
  return 1 + ((u >= 0x80u) ? 1 : 0) + ((u >= 0x800u) ? 1 : 0) + ((u >= 0x10000u) ? 1 : 0);
}

/* `u` as UTF-8 at `o`: four bytes written, its length kept. */
static inline uint8_t *tt_utf8(uint8_t *o, uint32_t u)
{
  static const uint8_t lead[4] = {0x00u, 0xC0u, 0xE0u, 0xF0u};
  const uint32_t       n = (uint32_t)tt_utf8_len(u);
  o[0] = (uint8_t)(lead[n - 1u] | (u >> (6u * (n - 1u))));
  for (uint32_t k = 1u; k < 4u; k++)
  {
    const uint32_t sh = (k < n) ? (6u * (n - 1u - k)) : 0u;
    o[k] = (uint8_t)(0x80u | ((u >> sh) & 0x3Fu));
  }
  return &o[n];
}

/* The bytes that take the terminal's style from look `from` to look `to`, as tty_out._encode_row sends them: a
 * reset where a look is left for none, or a look that sets more than a foreground is left; the new look's SGR. */
static inline int64_t tt_move_len(int32_t from, int32_t to, const tt_looks_t *s)
{
  const int64_t reset = (((from != 0) & ((s->len[to] == 0) | (s->plain[from] == 0u))) != 0) ? 1 : 0;
  const int64_t moved = (from != to) ? 1 : 0;
  return moved * ((4 * reset) + (int64_t)s->len[to]);
}

/* From one look to another: a reset where the one before leaves something the next does not set, then the next's. */
static inline uint8_t *tt_moved(int32_t from, const tt_looks_t *s, int32_t to, uint8_t *p_was)
{
  uint8_t *p = p_was;

  if (((from != 0) & ((s->len[to] == 0) | (s->plain[from] == 0u))) != 0)
  {
    (void)memcpy(p, TT_RESET, sizeof TT_RESET);
    p = &p[sizeof TT_RESET];
  }
  (void)memcpy(p, &s->blob[s->at[to]], (size_t)s->len[to]);
  p = &p[s->len[to]];
  return p;
}

static inline uint8_t *tt_move(uint8_t *o, int32_t from, int32_t to, const tt_looks_t *s)
{
  uint8_t *p = o;
  if (from != to)
  {
    p = tt_moved(from, s, to, p);
  }
  return p;
}

static inline int64_t tt_digits(int32_t v)
{
  return 1 + ((v >= 10) ? 1 : 0) + ((v >= 100) ? 1 : 0) + ((v >= 1000) ? 1 : 0) + ((v >= 10000) ? 1 : 0);
}

static uint8_t *tt_number(uint8_t *o, int32_t v)
{
  const int64_t n = tt_digits(v);
  int32_t       left = v;
  for (int64_t i = n - 1; i >= 0; i--)
  {
    o[i] = (uint8_t)('0' + (left % 10));
    left /= 10;
  }
  return &o[n];
}

/* The cursor to row `r`, cell `c` (from 0): ESC [ r+1 ; c+1 H. */
static uint8_t *tt_cursor(uint8_t *o, int32_t r, int32_t c)
{
  o[0] = 0x1Bu;
  o[1] = 0x5Bu;
  uint8_t *p = tt_number(&o[2], r + 1);
  p[0] = 0x3Bu;
  p = tt_number(&p[1], c + 1);
  p[0] = 0x48u;
  return &p[1];
}

static inline uint8_t *tt_cell(uint8_t *o, int32_t *cur, uint32_t glyph, int32_t look, const tt_looks_t *s)
{
  uint8_t *p = tt_move(o, *cur, look, s);
  *cur = look;
  return tt_utf8(p, glyph);
}

static uint8_t *tt_left(uint8_t *o, int32_t cur)
{
  uint8_t *p = o;
  if (cur != 0)
  {
    (void)memcpy(p, TT_RESET, sizeof TT_RESET);
    p = &p[sizeof TT_RESET];
  }
  return p;
}

/* A row's cells whole, from no style, left at none: tty_out._encode_row's bytes for one look a run. */
static uint8_t *tt_whole(uint8_t *o, const uint32_t *g, const int32_t *k, int32_t w, const tt_looks_t *s)
{
  int32_t  cur = 0;
  uint8_t *p = o;
  for (int32_t c = 0; c < w; c++)
  {
    p = tt_cell(p, &cur, g[c], k[c], s);
  }
  return tt_left(p, cur);
}

/* Row `r`'s changed cells from the first, `c`. */
static uint8_t *tt_spans_from(int32_t r, int32_t c_was, int32_t w, const uint8_t *changed, const uint32_t *g,
                              const int32_t *k, const tt_looks_t *s, uint8_t *p_was)
{
  uint8_t *p = p_was;
  int32_t c = c_was;

  p = tt_cursor(p, r, c);
  int32_t cur = 0;
  for (;;)
  {
    while ((c < w) && (changed[c] != 0u))
    {
      p = tt_cell(p, &cur, g[c], k[c], s);
      c++;
    }
    int32_t e = c;
    while ((e < w) && (changed[e] == 0u))
    {
      e++;
    }
    if (e == w)
    {
      break;
    }
    const int64_t jump = ((cur != 0) ? 4 : 0) + TT_CURSOR + tt_digits(r + 1) + tt_digits(e + 1)
                         + tt_move_len(0, k[e], s);
    int64_t       bridge = 0;
    int32_t       was = cur;
    for (int32_t i = c; (i < e) && (bridge <= jump); i++)
    {
      bridge += tt_move_len(was, k[i], s) + tt_utf8_len(g[i]);
      was = k[i];
    }
    bridge += tt_move_len(was, k[e], s);
    if (bridge <= jump)
    {
      for (; c < e; c++)
      {
        p = tt_cell(p, &cur, g[c], k[c], s);
      }
    }
    else
    {
      p = tt_left(p, cur);
      cur = 0;
      p = tt_cursor(p, r, e);
    }
    c = e;
  }
  p = tt_left(p, cur);
  return p;
}

/* Row `r`'s changed cells (`changed`), a span from each cursor: an unchanged gap between two is sent as it is or
 * stepped over by the cursor, whichever is fewer bytes. Each span starts at no style and is left at none. */
static uint8_t *tt_spans(uint8_t *o, int32_t r, const uint32_t *g, const int32_t *k, const uint8_t *changed,
                         int32_t w, const tt_looks_t *s)
{
  uint8_t *p = o;
  int32_t  c = 0;
  while ((c < w) && (changed[c] == 0u))
  {
    c++;
  }
  if (c < w)
  {
    p = tt_spans_from(r, c, w, changed, g, k, s, p);
  }
  return p;
}

/* Row cells' changes against the frame before into `changed`, branchless: any cell changed, or a look < 0 (a
 * link's: the twin's) in the row - its sign bit. */
static uint32_t tt_scan(const uint32_t *restrict g, const int32_t *restrict k, const uint32_t *restrict was_g,
                        const int32_t *restrict was_k, uint8_t *restrict changed, int32_t w, uint32_t *linked)
{
  uint32_t any = 0u;
  uint32_t neg = 0u;
  for (int32_t c = 0; c < w; c++)
  {
    const uint32_t d = (g[c] ^ was_g[c]) | ((uint32_t)k[c] ^ (uint32_t)was_k[c]);
    changed[c] = (d != 0u) ? 1u : 0u;
    any |= d;
    neg |= (uint32_t)k[c];
  }
  *linked = neg >> 31;
  return any;
}

static uint32_t tt_linked(const int32_t *restrict k, int32_t w)
{
  uint32_t neg = 0u;
  for (int32_t c = 0; c < w; c++)
  {
    neg |= (uint32_t)k[c];
  }
  return neg >> 31;
}

/* Row `r`'s cells `g`/`k` at `o` as its mode says - whole where `full`, from its first cell, or its changed cells
 * against the frame before at `base` -, its mode set to the twin's where a look < 0 stands in it. Where its bytes
 * end. */
static uint8_t *tt_row(uint8_t *o, int32_t r, const uint32_t *g, const int32_t *k, const uint32_t *was_glyph,
                       const int32_t *was_look, size_t base, uint8_t *mode, int32_t full, uint8_t *changed, int32_t w,
                       const tt_looks_t *s)
{
  uint8_t  *p = o;
  uint32_t  linked = 0u;
  uint32_t  any = 1u;
  if ((full != 0) || (mode[r] == TT_WHOLE))
  {
    linked = tt_linked(k, w);
  }
  else
  {
    any = tt_scan(g, k, &was_glyph[base], &was_look[base], changed, w, &linked);
  }
  if (linked != 0u)
  {
    mode[r] = (uint8_t)TT_TWIN;
  }
  else if (full != 0)
  {
    p = tt_whole(p, g, k, w, s);
  }
  else if (mode[r] == TT_WHOLE)
  {
    p = tt_whole(tt_cursor(p, r, 0), g, k, w, s);
  }
  else if (any != 0u)
  {
    p = tt_spans(p, r, g, k, changed, w, s);
  }
  else
  {
    /* No cell changed: the row sends nothing. */
  }
  return p;
}

/** The frame's payload into `out`, `cap` bytes: where `full`, the cursor's home and every row whole, rows apart by a
 * newline; else each row as `mode` says - its changed cells against `was_glyph`/`was_look`, whole from its first
 * cell, or none (the twin's). A row with a look < 0 is the twin's: its mode set so. `ends[r]` the payload's length
 * after row r. `room` a cell's bytes at the most past its look's SGR (its UTF-8, a reset), `changed` a row's
 * scratch. The payload's length; -1 where `out` could fall short. */
int64_t rs_tty_encode(int32_t width, int32_t height, const uint32_t *restrict glyph, const int32_t *restrict look,
                      const uint32_t *restrict was_glyph, const int32_t *restrict was_look, uint8_t *restrict mode,
                      int32_t full, const uint8_t *restrict blob, const int32_t *restrict at,
                      const int32_t *restrict len, const uint8_t *restrict plain, int32_t room,
                      uint8_t *restrict changed, uint8_t *restrict out, int64_t cap, int64_t *restrict ends)
{
  /* The cursor's home (tty_out.CURSOR_HOME). */
  static const uint8_t TT_HOME[3] = {0x1Bu, 0x5Bu, 0x48u};
  const bool           sized = (width > 0) && (height > 0) && (room > 0)
                               && ((full != 0) ? (cap >= (int64_t)sizeof TT_HOME) : ((was_glyph != NULL) && (was_look != NULL)));
  const int32_t        rows = sized ? height : 0;
  const tt_looks_t s = {blob, at, len, plain};
  const int64_t    row_room = (int64_t)width * (int64_t)room + (2 * (TT_CURSOR + 10)) + 1;
  uint8_t         *o = out;
  int64_t          n = 0;
  int32_t          r = 0;
  if (sized && (full != 0))
  {
    (void)memcpy(o, TT_HOME, sizeof TT_HOME);
    o = &o[sizeof TT_HOME];
    n = (int64_t)sizeof TT_HOME;
  }
  for (; r < rows; r++)
  {
    if ((cap - n) < row_room)
    {
      break;
    }
    if ((full != 0) && (r > 0))
    {
      o[0] = 0x0Au;
      o = &o[1];
    }
    if (mode[r] != TT_TWIN)
    {
      const size_t base = (size_t)r * (size_t)width;
      o = tt_row(o, r, &glyph[base], &look[base], was_glyph, was_look, base, mode, full, changed, width, &s);
    }
    /* The payload's length is how far its writer moved: an index carried beside the writer cost tt_whole 11
     * instructions of 109 and rs_tty_encode 61 of 1211. misra-deviation(18.4): the pointers' distance. */
    n = o - out;
    ends[r] = n;
  }
  return (sized && (r == height)) ? n : -1;
}
