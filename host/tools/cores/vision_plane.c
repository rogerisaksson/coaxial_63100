/** vision_plane.c - C11 of the points a stereo look keeps of one surface (machine.eyes.surfaces' twin, bit for bit): the
    disparities kept round each, whole grains of a pixel, their scatter about their own plane; their sums are whole
    numbers, the same in any order. */
#include "vision.h"

#include <math.h>
#include <stddef.h>

/* The sums of the disparities round a point: how many are kept, their places across and down from it, their grains. */
typedef struct
{
  int64_t n;
  int64_t x;
  int64_t y;
  int64_t xx;
  int64_t yy;
  int64_t xy;
  int64_t g;
  int64_t xg;
  int64_t yg;
  int64_t gg;
} vs_patch_t;

/* A picture's disparities as grains, 0 where none is kept, and which are; its height and width, and how far round a
 * point its patch reaches down and across. */
typedef struct
{
  const int32_t *grains;
  const uint8_t *kept;
  int32_t        height;
  int32_t        width;
  int32_t        down;
  int32_t        across;
} vs_grains_t;

/* The disparities `disp` kept as grains, `grain` a pixel, into `out`: rounded to the nearest, 0 where none is kept. */
static void vs_grained(const uint8_t *kept, const double *disp, size_t npix, double grain, int32_t *out)
{
  for (size_t i = 0U; i < npix; i++)
  {
    out[i] = (kept[i] != 0U) ? (int32_t)floor((disp[i] * grain) + 0.5) : 0;
  }
}

/* A row of a patch into its sums `p`: its pixels from `lo` up to `hi`, the row `dy` down of the point in column `col`. */
static void vs_patch_row(const int32_t *grains, const uint8_t *kept, int32_t lo, int32_t hi, int32_t col, int32_t dy,
                         vs_patch_t *p)
{
  int64_t n = 0;
  int64_t x = 0;
  int64_t xx = 0;
  int64_t g = 0;
  int64_t xg = 0;
  int64_t gg = 0;

  for (int32_t c = lo; c < hi; c++)
  {
    const int32_t dx = c - col;
    const int32_t on = (kept[c] != 0U) ? 1 : 0;
    const int32_t onx = on * dx;
    const int32_t onxx = onx * dx;
    const int32_t at = grains[c];
    n += (int64_t)on;
    x += (int64_t)onx;
    xx += (int64_t)onxx;
    g += (int64_t)at;
    xg += (int64_t)dx * (int64_t)at;
    gg += (int64_t)at * (int64_t)at;
  }
  p->n += n;
  p->x += x;
  p->xx += xx;
  p->g += g;
  p->xg += xg;
  p->gg += gg;
  p->y += (int64_t)dy * n;
  p->yy += ((int64_t)dy * (int64_t)dy) * n;
  p->xy += (int64_t)dy * x;
  p->yg += (int64_t)dy * g;
}

/* n times the sum of products `ab`, less the sums' own `a` and `b`: n^2 times a patch's covariance, whole. */
static double vs_patch_about(int64_t n, int64_t ab, int64_t a, int64_t b)
{
  const int64_t about = (n * ab) - (a * b);

  return (double)about;
}

/* The scatter (rms, grains) of a patch's disparities about their own best plane; 0 where they lie on one line. */
static double vs_patch_scatter(const vs_patch_t *p)
{
  const double n = (double)p->n;
  const double cxx = vs_patch_about(p->n, p->xx, p->x, p->x);
  const double cyy = vs_patch_about(p->n, p->yy, p->y, p->y);
  const double cxy = vs_patch_about(p->n, p->xy, p->x, p->y);
  const double cxg = vs_patch_about(p->n, p->xg, p->x, p->g);
  const double cyg = vs_patch_about(p->n, p->yg, p->y, p->g);
  const double cgg = vs_patch_about(p->n, p->gg, p->g, p->g);
  const double det = (cxx * cyy) - (cxy * cxy);
  double       out = 0.0;

  if (det > 0.0)
  {
    const double across = ((cxg * cyy) - (cyg * cxy)) / det;
    const double down = ((cyg * cxx) - (cxg * cxy)) / det;
    const double off = (cgg - (across * cxg)) - (down * cyg);
    out = sqrt((off > 0.0) ? off : 0.0) / n;
  }
  return out;
}

/* The scatter of the disparities round the point (`row`, `col`) of `v`, grains. */
static double vs_scatter_at(const vs_grains_t *v, int32_t row, int32_t col)
{
  const int32_t top = ((row - v->down) > 0) ? (row - v->down) : 0;
  const int32_t end = ((row + v->down) < (v->height - 1)) ? (row + v->down + 1) : v->height;
  const int32_t lo = ((col - v->across) > 0) ? (col - v->across) : 0;
  const int32_t hi = ((col + v->across) < (v->width - 1)) ? (col + v->across + 1) : v->width;
  vs_patch_t    p = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

  for (int32_t r = top; r < end; r++)
  {
    const size_t base = (size_t)r * (size_t)v->width;
    vs_patch_row(&v->grains[base], &v->kept[base], lo, hi, col, r - row, &p);
  }
  return vs_patch_scatter(&p);
}

/* How many of `span` rows or columns every `every`th is, the first among them. */
static int32_t vs_plane_steps(int32_t span, int32_t every)
{
  return ((span - 1) / every) + 1;
}

/* The points on every `shape[4]`th row and column of `out`, `rows` by `cols` of them with their scatters `scatter` in row
 * order, let go where past `most`. */
static void vs_plane_cut(const double *scatter, double most, const int32_t *shape, int32_t rows, int32_t cols, uint8_t *out)
{
  for (int32_t i = 0; i < rows; i++)
  {
    const size_t  first = (size_t)i * (size_t)cols;
    const int32_t r = i * shape[4];
    uint8_t      *row = &out[(size_t)r * (size_t)shape[1]];
    for (int32_t j = 0; j < cols; j++)
    {
      const int32_t c = j * shape[4];
      row[c] = (scatter[first + (size_t)j] <= most) ? row[c] : 0U;
    }
  }
}

void vs_plane_kept(const uint8_t *restrict kept, const double *restrict disp, const int32_t *restrict shape,
                   const double *restrict told, int32_t *restrict grains, double *restrict room, uint8_t *restrict out)
{
  const vs_grains_t v = {grains, kept, shape[0], shape[1], shape[2], shape[3]};
  const size_t      npix = (size_t)shape[0] * (size_t)shape[1];
  const int32_t     rows = vs_plane_steps(shape[0], shape[4]);
  const int32_t     cols = vs_plane_steps(shape[1], shape[4]);
  double           *own = &room[npix];
  int32_t           n = 0;

  vs_grained(kept, disp, npix, told[0], grains);
  for (size_t i = 0U; i < npix; i++)
  {
    out[i] = kept[i];
  }
  for (int32_t i = 0; i < rows; i++)
  {
    const int32_t r = i * shape[4];
    for (int32_t j = 0; j < cols; j++)
    {
      const int32_t c = j * shape[4];
      const size_t  at = ((size_t)i * (size_t)cols) + (size_t)j;
      room[at] = 0.0;
      if (kept[((size_t)r * (size_t)shape[1]) + (size_t)c] != 0U)
      {
        room[at] = vs_scatter_at(&v, r, c);
        own[n] = room[at];
        n++;
      }
    }
  }
  if (n > 0)
  {
    vs_plane_cut(room, told[1] * vs_noise_median(own, n), shape, rows, cols, out);
  }
}
