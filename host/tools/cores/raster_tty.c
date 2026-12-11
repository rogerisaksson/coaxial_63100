/** raster_tty.c - SIMD C11 terminal frame planes: each cell's look graded by a table, a row's changed cells against
 * the frame before, and the frame written as UTF-8 and SGR - whole, or its changed spans alone. */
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

/* An SGR reset (tty_out.SGR_RESET) and the cursor's home (tty_out.CURSOR_HOME). */
static const uint8_t TT_RESET[4] = {0x1Bu, 0x5Bu, 0x30u, 0x6Du};
static const uint8_t TT_HOME[3] = {0x1Bu, 0x5Bu, 0x48u};

/* The looks' SGR: each one's opening bytes in `blob` at `at`, `len` long; whether it sets a foreground alone. */
typedef struct
{
  const uint8_t *blob;
  const int32_t *at;
  const int32_t *len;
  const uint8_t *plain;
} tt_looks_t;

/** Each cell's look `look[i] = table[key[i]]`, branchless; the cells whose key the table has no look for, counted. */
int64_t rs_tty_grade(const uint32_t *restrict key, const int32_t *restrict table, int32_t *restrict look, int64_t n)
{
  int64_t unknown = 0;
  for (int64_t i = 0; i < n; i++)
  {
    const int32_t g = table[key[i]];
    look[i] = g;
    unknown += (int64_t)(g == TT_UNKNOWN);
  }
  return unknown;
}

static inline int64_t tt_utf8_len(uint32_t u)
{
  return 1 + (int64_t)(u >= 0x80u) + (int64_t)(u >= 0x800u) + (int64_t)(u >= 0x10000u);
}

/* `u` as UTF-8 at `o`: four bytes written, its length kept. */
static inline uint8_t *tt_utf8(uint8_t *o, uint32_t u)
{
  static const uint8_t lead[4] = {0x00u, 0xC0u, 0xE0u, 0xF0u};
  const uint32_t       n = (uint32_t)tt_utf8_len(u);
  o[0] = (uint8_t)(lead[n - 1u] | (u >> (6u * (n - 1u))));
  for (uint32_t k = 1u; k < 4u; k++)
  {
    const uint32_t live = (uint32_t)(k < n);
    o[k] = (uint8_t)(0x80u | ((u >> (6u * ((n - 1u - k) * live))) & 0x3Fu));
  }
  return o + n;
}

/* The bytes that take the terminal's style from look `from` to look `to`, as tty_out._encode_row sends them: a
 * reset where a look is left for none, or a look that sets more than a foreground is left; the new look's SGR. */
static inline int64_t tt_move_len(int32_t from, int32_t to, const tt_looks_t *s)
{
  const int64_t reset = (int64_t)((from != 0) & ((s->len[to] == 0) | (s->plain[from] == 0u)));
  return (int64_t)(from != to) * (4 * reset + (int64_t)s->len[to]);
}

static inline uint8_t *tt_move(uint8_t *o, int32_t from, int32_t to, const tt_looks_t *s)
{
  if (from == to)
    return o;
  if ((from != 0) & ((s->len[to] == 0) | (s->plain[from] == 0u)))
  {
    memcpy(o, TT_RESET, sizeof TT_RESET);
    o += sizeof TT_RESET;
  }
  memcpy(o, s->blob + s->at[to], (size_t)s->len[to]);
  return o + s->len[to];
}

static inline int64_t tt_digits(int32_t v)
{
  return 1 + (int64_t)(v >= 10) + (int64_t)(v >= 100) + (int64_t)(v >= 1000) + (int64_t)(v >= 10000);
}

static uint8_t *tt_number(uint8_t *o, int32_t v)
{
  const int64_t n = tt_digits(v);
  for (int64_t i = n - 1; i >= 0; i--)
  {
    o[i] = (uint8_t)('0' + v % 10);
    v /= 10;
  }
  return o + n;
}

/* The cursor to row `r`, cell `c` (from 0): ESC [ r+1 ; c+1 H. */
static uint8_t *tt_cursor(uint8_t *o, int32_t r, int32_t c)
{
  *o++ = 0x1Bu;
  *o++ = 0x5Bu;
  o = tt_number(o, r + 1);
  *o++ = 0x3Bu;
  o = tt_number(o, c + 1);
  *o++ = 0x48u;
  return o;
}

static inline uint8_t *tt_cell(uint8_t *o, int32_t *cur, uint32_t glyph, int32_t look, const tt_looks_t *s)
{
  o = tt_move(o, *cur, look, s);
  *cur = look;
  return tt_utf8(o, glyph);
}

static uint8_t *tt_left(uint8_t *o, int32_t cur)
{
  if (cur != 0)
  {
    memcpy(o, TT_RESET, sizeof TT_RESET);
    o += sizeof TT_RESET;
  }
  return o;
}

/* A row's cells whole, from no style, left at none: tty_out._encode_row's bytes for one look a run. */
static uint8_t *tt_whole(uint8_t *o, const uint32_t *g, const int32_t *k, int32_t w, const tt_looks_t *s)
{
  int32_t cur = 0;
  for (int32_t c = 0; c < w; c++)
    o = tt_cell(o, &cur, g[c], k[c], s);
  return tt_left(o, cur);
}

/* Row `r`'s changed cells (`changed`), a span from each cursor: an unchanged gap between two is sent as it is or
 * stepped over by the cursor, whichever is fewer bytes. Each span starts at no style and is left at none. */
static uint8_t *tt_spans(uint8_t *o, int32_t r, const uint32_t *g, const int32_t *k, const uint8_t *changed,
                         int32_t w, const tt_looks_t *s)
{
  int32_t c = 0;
  while (c < w && !changed[c])
    c++;
  if (c == w)
    return o;
  o = tt_cursor(o, r, c);
  int32_t cur = 0;
  for (;;)
  {
    while (c < w && changed[c])
    {
      o = tt_cell(o, &cur, g[c], k[c], s);
      c++;
    }
    int32_t e = c;
    while (e < w && !changed[e])
      e++;
    if (e == w)
      break;
    const int64_t jump = 4 * (int64_t)(cur != 0) + TT_CURSOR + tt_digits(r + 1) + tt_digits(e + 1)
                         + tt_move_len(0, k[e], s);
    int64_t bridge = 0;
    int32_t was = cur;
    for (int32_t i = c; i < e && bridge <= jump; i++)
    {
      bridge += tt_move_len(was, k[i], s) + tt_utf8_len(g[i]);
      was = k[i];
    }
    bridge += tt_move_len(was, k[e], s);
    if (bridge <= jump)
    {
      for (; c < e; c++)
        o = tt_cell(o, &cur, g[c], k[c], s);
    }
    else
    {
      o = tt_left(o, cur);
      cur = 0;
      o = tt_cursor(o, r, e);
    }
    c = e;
  }
  return tt_left(o, cur);
}

/* Row cells' changes against the frame before into `changed`, branchless: any cell changed, or a look < 0 (a
 * link's: the twin's) in the row - its sign bit. */
static uint32_t tt_scan(const uint32_t *restrict g, const int32_t *restrict k, const uint32_t *restrict was_g,
                        const int32_t *restrict was_k, uint8_t *restrict changed, int32_t w, uint32_t *linked)
{
  uint32_t any = 0u, neg = 0u;
  for (int32_t c = 0; c < w; c++)
  {
    const uint32_t d = (g[c] ^ was_g[c]) | ((uint32_t)k[c] ^ (uint32_t)was_k[c]);
    changed[c] = (uint8_t)(d != 0u);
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
    neg |= (uint32_t)k[c];
  return neg >> 31;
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
  if (width <= 0 || height <= 0 || room <= 0 || (!full && (was_glyph == NULL || was_look == NULL)))
    return -1;
  const tt_looks_t s = {blob, at, len, plain};
  const int64_t    row_room = (int64_t)width * (int64_t)room + 2 * (TT_CURSOR + 10) + 1;
  uint8_t         *o = out;
  if (full)
  {
    memcpy(o, TT_HOME, sizeof TT_HOME);
    o += sizeof TT_HOME;
  }
  for (int32_t r = 0; r < height; r++)
  {
    if (cap - (int64_t)(o - out) < row_room)
      return -1;
    const size_t    base = (size_t)r * (size_t)width;
    const uint32_t *g = glyph + base;
    const int32_t  *k = look + base;
    if (full && r > 0)
      *o++ = 0x0Au;
    if (mode[r] != TT_TWIN)
    {
      uint32_t linked = 0u, any = 1u;
      if (full || mode[r] == TT_WHOLE)
        linked = tt_linked(k, width);
      else
        any = tt_scan(g, k, was_glyph + base, was_look + base, changed, width, &linked);
      if (linked)
        mode[r] = (uint8_t)TT_TWIN;
      else if (full)
        o = tt_whole(o, g, k, width, &s);
      else if (mode[r] == TT_WHOLE)
        o = tt_whole(tt_cursor(o, r, 0), g, k, width, &s);
      else if (any)
        o = tt_spans(o, r, g, k, changed, width, &s);
    }
    ends[r] = (int64_t)(o - out);
  }
  return (int64_t)(o - out);
}
