/** raster_draw_cells.c - C11 ascii3d's cells: a supersampled picture folded into the terminal's, its outline, its shades. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_draw.h"

/* The step in depth between neighbouring cells the wire is drawn at, a share of the depth (ascii3d.py WIRE_STEP). */
#define RD_WIRE_STEP 0.018
/* An outline's step of depth, a share of the cell's own. */
#define RD_INK_STEP 0.10
#define RD_COLOURS  256   /* the terminal's colours a shade is kept of */

/* The library's entry, as tools.cores.raster_draw calls it. */
void rs_ascii3d_resolve(const double *restrict depth, const double *restrict value,
                        const int32_t *restrict who, int width, int height, int cols,
                        int cell_rows, int supersample, const int32_t *restrict ramp_codes,
                        int ramp_len, int invert, int has_ink, int32_t ink_code,
                        int32_t ink_colour, int has_shades, const int32_t *restrict shades_lut,
                        int wire, double *restrict shade, double *restrict near_b,
                        int32_t *restrict paintbox, int32_t *restrict band,
                        int32_t *restrict out_code, int32_t *restrict out_tone,
                        int32_t *restrict out_len);

/* A cell's four neighbours - left, right, up, down - by their places in the picture, -1 off it: the first
 * RD_NBRS_ACROSS beside it, the rest over and under. */
#define RD_NBRS_ACROSS 2

/* Whether the cell `other` stands apart from one at `here` of band `mine`: nothing there, a step of depth behind it or two
 * bands off. */
static inline bool rd_ink_step(const double *near_b, const int32_t *band, int other, double here, int32_t mine)
{
  const double  there = near_b[other];
  const int64_t jump = (int64_t)mine - (int64_t)band[other];

  return (there == 0.0) || ((here - there) > (RD_INK_STEP * here)) || (jump >= 2) || (jump <= -2);
}

static bool rd_ascii3d_inked(const double *near_b, const int32_t *band, int at, int c, int r,
                             int width, int height)
{
  const double  here = near_b[at];
  const int32_t mine = band[at];
  const int     nb[4] = {(c > 0) ? (at - 1) : -1, ((c + 1) < width) ? (at + 1) : -1,
                         (r > 0) ? (at - width) : -1, ((r + 1) < height) ? (at + width) : -1};
  bool          inked = false;
  for (int k = 0; !inked && (k < 4); k++)
  {
    inked = (nb[k] >= 0) && rd_ink_step(near_b, band, nb[k], here, mine);
  }
  return inked;
}

static inline void rd_cell_nbrs(int at, int c, int r, int width, int height, int nb[4])
{
  nb[0] = (c > 0) ? (at - 1) : -1;
  nb[1] = ((c + 1) < width) ? (at + 1) : -1;
  nb[2] = (r > 0) ? (at - width) : -1;
  nb[3] = ((r + 1) < height) ? (at + width) : -1;
}

static void rd_ascii3d_wire(const double *near_b, const int32_t *paintbox, int has_shades,
                            const int32_t *shades_lut, int32_t ink_colour, int at, int c, int r,
                            int width, int height, double z_lo, double z_hi,
                            int32_t *out_code, int32_t *out_tone)
{
  const double here = near_b[at];
  int          steps[2] = {0, 0};          /* the neighbours a step beyond the cell, those across and those along */
  int          nb[4];
  rd_cell_nbrs(at, c, r, width, height, nb);
  for (int k = 0; k < 4; k++)
  {
    const double there = (nb[k] >= 0) ? near_b[nb[k]] : here;
    const bool   edge = (nb[k] >= 0) && ((there == 0.0) || ((here - there) > (RD_WIRE_STEP * here)));

    steps[k / RD_NBRS_ACROSS] += edge ? 1 : 0;
  }
  const bool horiz = steps[0] > 0;
  const bool vert = steps[1] > 0;
  if (horiz || vert)
  {
    *out_code = (horiz && vert) ? (int32_t)'+' : (horiz ? (int32_t)'|' : (int32_t)'-');
    const int32_t wearing = ((paintbox != NULL) && (paintbox[at] != 0)) ? (paintbox[at] - 1) : ink_colour;
    const bool    shaded = (wearing >= 0) && (wearing < RD_COLOURS) && (has_shades != 0);
    const double  span = ((z_hi - z_lo) != 0.0) ? (z_hi - z_lo) : 1.0;
    const int     third = rd_clamp_int(3.0 * (here - z_lo) / span, 0, 2);

    *out_tone = shaded ? shades_lut[(wearing * 3) + third] : wearing;
  }
  else
  {
    *out_code = 0x20;
    *out_tone = -1;
  }
}

static inline int rd_cell_samples(const double *restrict depth, const double *restrict value,
                                  const int32_t *restrict who, int r, int c, int cols, int cell_rows,
                                  int supersample, double *total_out, double *deep_out, int32_t *wore_out)
{
  double  total = 0.0;
  double  deep = 0.0;
  int     seen = 0;
  int32_t wore = 0;
  for (int dr = 0; dr < cell_rows; dr++)
  {
    const int base = (((r * cell_rows) + dr) * cols) + (c * supersample);
    for (int dc = 0; dc < supersample; dc++)
    {
      const double d = depth[base + dc];
      if (d != 0.0)
      {
        total += value[base + dc];
        seen++;
      }
      if (d > deep)
      {
        deep = d;
        wore = (who != NULL) ? who[base + dc] : 0;
      }
    }
  }
  *total_out = total;
  *deep_out = deep;
  *wore_out = wore;
  return seen;
}

/* Samples folded to cells: mean shade, nearest depth and paint, ink band; the depth span into `z_span`. */
static void rd_fold(const double *restrict depth, const double *restrict value, const int32_t *restrict who,
                    int width, int height, int cols, int cell_rows, int supersample, int invert, int has_ink,
                    int steps, double *restrict shade, double *restrict near_b, int32_t *restrict paintbox,
                    int32_t *restrict band, double *z_span)
{
  double z_lo = RD_FAR;
  double z_hi = 0.0;
  for (int r = 0; r < height; r++)
  {
    const int row = r * width;
    for (int c = 0; c < width; c++)
    {
      double    total = 0.0;
      double    deep = 0.0;
      int32_t   wore = 0;
      const int seen = rd_cell_samples(depth, value, who, r, c, cols, cell_rows, supersample, &total, &deep, &wore);
      const int at = row + c;
      shade[at] = (seen > 0) ? (total / (double)seen) : 0.0;
      near_b[at] = (seen > 0) ? deep : 0.0;
      if (paintbox != NULL)
      {
        paintbox[at] = (seen > 0) ? wore : 0;
      }
      if (seen > 0)
      {
        z_lo = (deep < z_lo) ? deep : z_lo;
        z_hi = (deep > z_hi) ? deep : z_hi;
      }
      if ((has_ink != 0) && (seen > 0))
      {
        const double lit = (invert != 0) ? (1.0 - shade[at]) : shade[at];
        /* Held to an `int`'s range ahead of its cast; the bands' steps are taken in 64 bits below. */
        band[at] = (int32_t)rd_clamp_int((1.0 - lit) * (double)steps, INT32_MIN, INT32_MAX);
      }
      else
      {
        band[at] = 0;
      }
    }
  }
  z_span[0] = z_lo;
  z_span[1] = z_hi;
}

/* A lit cell's glyph by its shade, its tone by its paint and its band. */
static inline void rd_resolve_shaded(const double *restrict shade, int at, int steps, int invert, int32_t *out_code,
                                     const int32_t *restrict ramp_codes, const int32_t *restrict paintbox,
                                     int has_shades, const int32_t *restrict band, const int32_t *restrict shades_lut,
                                     int32_t *out_tone)
{
  const double cl = (shade[at] < 0.0) ? 0.0 : ((shade[at] > 1.0) ? 1.0 : shade[at]);
  int          ridx = rd_clamp_int((1.0 - cl) * (double)steps, 0, steps);
  ridx = (invert != 0) ? (steps - ridx) : ridx;
  *out_code = ramp_codes[ridx];
  int32_t wear = ((paintbox != NULL) && (paintbox[at] != 0)) ? (paintbox[at] - 1) : -1;
  if ((wear >= 0) && (has_shades != 0) && (wear < RD_COLOURS))
  {
    const int64_t denom = (steps > 1) ? (int64_t)steps : 1;
    const int64_t deep3 = ((int64_t)band[at] * 3) / denom;
    const int     third = (deep3 < 0) ? 0 : ((deep3 > 2) ? 2 : (int)deep3);
    wear = shades_lut[(wear * 3) + third];
  }
  *out_tone = wear;
}

/* The law every cell of a picture is drawn by, asked once a picture and never of a cell. */
typedef enum
{
  RD_LAW_SHADED = 0,        /* by its shade alone */
  RD_LAW_INKED,             /* by its shade, an outline in ink over it */
  RD_LAW_WIRED              /* its outline alone */
} rd_law_t;

/* What a picture's cells are drawn by, one for them all. */
typedef struct
{
  const int32_t *ramp;      /* `steps` + 1 glyphs, from full light to none */
  const int32_t *shades;    /* a paint's tones, where `shaded` */
  int            steps;
  int            invert;
  int            shaded;
  int32_t        ground;    /* the glyph where nothing stands, of no tone */
  int32_t        ink;       /* an outline's glyph, and its paint */
  int32_t        ink_colour;
  double         z_lo;      /* the nearness of the farthest cell, and of the nearest */
  double         z_hi;
} rd_look_t;

/* The cells of a row by their shade alone: the loop a target that gathers under a mask runs side by side. */
static void rd_row_shaded(const rd_look_t *by, int width, const double *restrict shade, const double *restrict near_b,
                          const int32_t *restrict paintbox, const int32_t *restrict band, int32_t *restrict out_code,
                          int32_t *restrict out_tone)
{ /* measured(FN_LOOP): every blank cell told too and the ground laid over it, 180 x 60 cells took 99 us on x86 for 80 */
  const int32_t *ramp = by->ramp;
  const int32_t *shades = by->shades;
  const int      steps = by->steps;
  const int      invert = by->invert;
  const int      shaded = by->shaded;
  const int32_t  ground = by->ground;

  for (int c = 0; c < width; c++)
  {
    if (near_b[c] == 0.0)
    {
      out_code[c] = ground;
      out_tone[c] = -1;
    }
    else
    {
      rd_resolve_shaded(shade, c, steps, invert, &out_code[c], ramp, paintbox, shaded, band, shades, &out_tone[c]);
    }
  }
}

/* The cells of row `r` by their shade, those an outline runs through in ink. */
static void rd_row_inked(const rd_look_t *by, int r, int width, int height, const double *restrict shade,
                         const double *restrict near_b, const int32_t *restrict paintbox, const int32_t *restrict band,
                         int32_t *restrict out_code, int32_t *restrict out_tone)
{
  for (int c = 0; c < width; c++)
  {
    const int at = (r * width) + c;

    if (near_b[at] == 0.0)
    {
      out_code[at] = by->ground;
      out_tone[at] = -1;
    }
    else if (rd_ascii3d_inked(near_b, band, at, c, r, width, height))
    {
      out_code[at] = by->ink;
      out_tone[at] = by->ink_colour;
    }
    else
    {
      rd_resolve_shaded(shade, at, by->steps, by->invert, &out_code[at], by->ramp, paintbox, by->shaded, band, by->shades,
                        &out_tone[at]);
    }
  }
}

/* The cells of row `r` by their outline alone. */
static void rd_row_wired(const rd_look_t *by, int r, int width, int height, const double *restrict near_b,
                         const int32_t *restrict paintbox, int32_t *restrict out_code, int32_t *restrict out_tone)
{
  for (int c = 0; c < width; c++)
  {
    const int at = (r * width) + c;

    if (near_b[at] == 0.0)
    {
      out_code[at] = by->ground;
      out_tone[at] = -1;
    }
    else
    {
      rd_ascii3d_wire(near_b, paintbox, by->shaded, by->shades, by->ink_colour, at, c, r, width, height, by->z_lo, by->z_hi,
                      &out_code[at], &out_tone[at]);
    }
  }
}

/* How many of a row's cells are drawn: past the last that is not the ground. */
static int32_t rd_drawn(int width, int32_t ground, const int32_t *restrict code, const int32_t *restrict tone)
{
  int32_t end = width;

  while ((end > 0) && (code[end - 1] == ground) && (tone[end - 1] == -1))
  {
    end--;
  }
  return end;
}

void rs_ascii3d_resolve(const double *restrict depth, const double *restrict value,
                        const int32_t *restrict who, int width, int height, int cols,
                        int cell_rows, int supersample, const int32_t *restrict ramp_codes,
                        int ramp_len, int invert, int has_ink, int32_t ink_code,
                        int32_t ink_colour, int has_shades, const int32_t *restrict shades_lut,
                        int wire, double *restrict shade, double *restrict near_b,
                        int32_t *restrict paintbox, int32_t *restrict band,
                        int32_t *restrict out_code, int32_t *restrict out_tone,
                        int32_t *restrict out_len)
{
  /* A sample and a cell are placed in an `int`: a cell row wider than the framebuffer's, or a
   * framebuffer of more samples than an `int` counts, is refused. */
  bool fits = (width > 0) && (height > 0) && (cols > 0) && (cell_rows > 0) && (supersample > 0) && (ramp_len > 0);
  if (fits)
  {
    const int cell_max = INT32_MAX / cols;
    fits = (((int64_t)width * (int64_t)supersample) <= (int64_t)cols)
           && (((int64_t)height * (int64_t)cell_rows) <= (int64_t)cell_max);
  }
  const int      rows = fits ? height : 0;
  const rd_law_t law = (wire != 0) ? RD_LAW_WIRED : ((has_ink != 0) ? RD_LAW_INKED : RD_LAW_SHADED);
  double         z_ends[2] = {0.0, 0.0};
  rd_look_t      look = {.ramp = ramp_codes, .shades = shades_lut, .steps = ramp_len - 1, .invert = invert,
                         .shaded = has_shades, .ink = ink_code, .ink_colour = ink_colour};

  if (fits)
  {
    rd_fold(depth, value, who, width, height, cols, cell_rows, supersample, invert, has_ink, ramp_len - 1, shade,
            near_b, paintbox, band, z_ends);
    look.ground = (invert != 0) ? ramp_codes[0] : ramp_codes[ramp_len - 1];
    look.z_lo = z_ends[0];
    look.z_hi = z_ends[1];
  }
  for (int r = 0; r < rows; r++)
  {
    const int      row = r * width;
    const int32_t *painted = (paintbox != NULL) ? &paintbox[row] : NULL;

    switch (law)
    {
      case RD_LAW_WIRED:
        rd_row_wired(&look, r, width, height, near_b, paintbox, out_code, out_tone);
        break;
      case RD_LAW_INKED:
        rd_row_inked(&look, r, width, height, shade, near_b, paintbox, band, out_code, out_tone);
        break;
      default:
        rd_row_shaded(&look, width, &shade[row], &near_b[row], painted, &band[row], &out_code[row], &out_tone[row]);
        break;
    }
    out_len[r] = rd_drawn(width, look.ground, &out_code[row], &out_tone[row]);
  }
}
