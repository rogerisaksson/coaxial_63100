/** vision_squint.c - C11 squint kernels: a look's tiles matched by normalised correlation, their windows followed by
    Lucas-Kanade. Each sum goes in numpy's own pairwise order, so `squint`'s twins are their bit-exact oracles. */
#include "vision.h"

#include <math.h>
#include <stddef.h>

/* The most pixels a window holds: numpy sums this many or fewer as one block of eight lanes. */
#define VS_SQ_BLOCK 128U
/* The lanes of numpy's pairwise sum. */
#define VS_SQ_LANES 8U
/* The least a correlation is divided by (`squint._ncc`). */
#define VS_SQ_LEAST 1e-12

/* A picture and the window read on it: its width, its last whole row and column, the furthest a window's pixel lies on
 * it down and across, the window's side and its pixels. */
typedef struct
{
  const double *px;
  size_t        width;
  double        last_row;
  double        last_col;
  double        most_row;
  double        most_col;
  size_t        side;
  size_t        count;
} vs_sq_pic_t;

/* numpy's add.reduce of a[0..n), VS_SQ_LANES <= n <= VS_SQ_BLOCK: eight lanes, paired, the rest in turn. */
static inline double vs_sq_sum(const double *restrict a, size_t n)
{
  const size_t whole = n - (n % VS_SQ_LANES);
  double       lane[VS_SQ_LANES];
  double       sum;
  for (size_t j = 0U; j < VS_SQ_LANES; j++)
  {
    lane[j] = a[j];
  }
  for (size_t i = VS_SQ_LANES; i < whole; i += VS_SQ_LANES)
  {
    for (size_t j = 0U; j < VS_SQ_LANES; j++)
    {
      lane[j] += a[i + j];
    }
  }
  sum = ((lane[0] + lane[1]) + (lane[2] + lane[3])) + ((lane[4] + lane[5]) + (lane[6] + lane[7]));
  for (size_t i = whole; i < n; i++)
  {
    sum += a[i];
  }
  return 0.0 + sum;
}

/* numpy's (a * b).sum() over n, the products laid in `held` first. */
static inline double vs_sq_dot(const double *restrict a, const double *restrict b, size_t n, double *restrict held)
{
  for (size_t i = 0U; i < n; i++)
  {
    held[i] = a[i] * b[i];
  }
  return vs_sq_sum(held, n);
}

/* numpy's (a * a).sum() over n, the squares laid in `held` first. */
static inline double vs_sq_square(const double *restrict a, size_t n, double *restrict held)
{
  for (size_t i = 0U; i < n; i++)
  {
    held[i] = a[i] * a[i];
  }
  return vs_sq_sum(held, n);
}

/* The window whose first pixel is `first` of a picture `width` wide, its mean off, into `out`. */
static inline void vs_sq_window(const double *restrict px, size_t width, size_t first, size_t side, double *restrict out)
{
  const size_t count = side * side;
  double       mean;
  for (size_t i = 0U; i < side; i++)
  {
    for (size_t j = 0U; j < side; j++)
    {
      out[(i * side) + j] = px[first + (i * width) + j];
    }
  }
  mean = vs_sq_sum(out, count) / (double)count;
  for (size_t p = 0U; p < count; p++)
  {
    out[p] -= mean;
  }
}

/* Left window `lw`'s best place on the right picture among `tall` rows of `wide` columns from pixel `first` on: the
 * first of its greatest normalised correlations, rows before columns. */
static inline int32_t vs_sq_best(const vs_sq_pic_t *pic, const double *restrict lw, size_t first, size_t tall, size_t wide)
{
  double       rw[VS_SQ_BLOCK] = {0};
  double       held[VS_SQ_BLOCK] = {0};
  const double left = vs_sq_square(lw, pic->count, held);
  double       most = 0.0;
  int32_t      best = 0;
  int32_t      place = 0;
  for (size_t a = 0U; a < tall; a++)
  {
    for (size_t b = 0U; b < wide; b++)
    {
      double over;
      double ncc;
      vs_sq_window(pic->px, pic->width, first + (a * pic->width) + b, pic->side, rw);
      over = vs_sq_dot(rw, lw, pic->count, held);
      ncc = sqrt(vs_sq_square(rw, pic->count, held) * left);
      ncc = over / ((ncc > VS_SQ_LEAST) ? ncc : VS_SQ_LEAST);
      best = ((place == 0) || (ncc > most)) ? place : best;
      most = ((place == 0) || (ncc > most)) ? ncc : most;
      place++;
    }
  }
  return best;
}

void vs_squint_ncc(const double *restrict gl, const double *restrict gr, int32_t width, const int64_t *restrict rows,
                   const int64_t *restrict cols, const int64_t *restrict right, int32_t n, const int32_t *restrict reach,
                   double *restrict lw_out, int32_t *restrict best_out)
{
  const size_t      side = (size_t)reach[0];
  const size_t      up = (size_t)reach[1];
  const size_t      back = (size_t)reach[2];
  const size_t      half = side / 2U;
  const vs_sq_pic_t pic = {gr, (size_t)width, 0.0, 0.0, 0.0, 0.0, side, side * side};
  for (int32_t e = 0; e < n; e++)
  {
    const size_t row = (size_t)rows[e] - half;
    const size_t col = (size_t)cols[e] - half;
    const size_t far = (size_t)right[e] - half;
    double      *lw = &lw_out[(size_t)e * pic.count];
    vs_sq_window(gl, pic.width, (row * pic.width) + col, side, lw);
    best_out[e] = vs_sq_best(&pic, lw, ((row - up) * pic.width) + (far - back), (2U * up) + 1U, (2U * back) + 1U);
  }
}

/* A window read where it stands at `at` (row, column), leant along `slope`: `w` its greys bilinear between the
 * picture's pixels, `gx`, `gy` their slopes across and down; whether every pixel of it lies on the picture. */
static inline uint32_t vs_sq_read(const vs_sq_pic_t *pic, const double at[2], const double slope[2], double *restrict w,
                                  double *restrict gx, double *restrict gy)
{
  const size_t reach = pic->side / 2U;
  const double half = (double)reach;
  uint32_t     inside = 1U;
  for (size_t i = 0U; i < pic->side; i++)
  {
    const double oi = (double)i - half;
    for (size_t j = 0U; j < pic->side; j++)
    {
      const double lean = ((-slope[0]) * oi) + ((1.0 - slope[1]) * ((double)j - half));
      const double yy = (at[0] + oi) + (0.0 * lean);
      const double xx = at[1] + lean;
      const double fl_y = floor(yy);
      const double fl_x = floor(xx);
      const double lo_y = (fl_y > 0.0) ? fl_y : 0.0;
      const double lo_x = (fl_x > 0.0) ? fl_x : 0.0;
      const double iy = (lo_y < pic->last_row) ? lo_y : pic->last_row;
      const double ix = (lo_x < pic->last_col) ? lo_x : pic->last_col;
      const double fy = yy - iy;
      const double fx = xx - ix;
      const size_t p = ((size_t)iy * pic->width) + (size_t)ix;
      const double across = pic->px[p + 1U] - pic->px[p];
      const double under = pic->px[p + pic->width + 1U] - pic->px[p + pic->width];
      const double top = pic->px[p] + (across * fx);
      const double low = pic->px[p + pic->width] + (under * fx);
      const size_t q = (i * pic->side) + j;
      w[q] = top + ((low - top) * fy);
      gx[q] = (across * (1.0 - fy)) + (under * fy);
      gy[q] = low - top;
      inside &= ((yy >= 0.0) ? 1U : 0U) & ((yy <= pic->most_row) ? 1U : 0U) & ((xx >= 0.0) ? 1U : 0U)
                & ((xx <= pic->most_col) ? 1U : 0U);
    }
  }
  return inside;
}

/* One Lucas-Kanade step of a window from `at` against left window `lw`: `move` (down, across) its step, nought where
 * its slopes span no plane or it leaves the picture; whether they do span one on it. */
static inline uint32_t vs_sq_step(const vs_sq_pic_t *pic, const double *restrict lw, const double at[2],
                                  const double slope[2], double move[2])
{
  double         w[VS_SQ_BLOCK] = {0};
  double         gx[VS_SQ_BLOCK] = {0};
  double         gy[VS_SQ_BLOCK] = {0};
  double         held[VS_SQ_BLOCK] = {0};
  const uint32_t inside = vs_sq_read(pic, at, slope, w, gx, gy);
  const double   mean = vs_sq_sum(w, pic->count) / (double)pic->count;
  double         sxx;
  double         syy;
  double         sxy;
  double         bx;
  double         by;
  double         det;
  uint32_t       flat;
  for (size_t p = 0U; p < pic->count; p++)
  {
    w[p] = lw[p] - (w[p] - mean);
  }
  sxx = vs_sq_square(gx, pic->count, held);
  syy = vs_sq_square(gy, pic->count, held);
  sxy = vs_sq_dot(gx, gy, pic->count, held);
  bx = vs_sq_dot(gx, w, pic->count, held);
  by = vs_sq_dot(gy, w, pic->count, held);
  det = (sxx * syy) - (sxy * sxy);
  flat = ((det > 0.0) ? 1U : 0U) & inside;
  det = (flat != 0U) ? det : 1.0;
  move[0] = (flat != 0U) ? (((sxx * by) - (sxy * bx)) / det) : 0.0;
  move[1] = (flat != 0U) ? (((syy * bx) - (sxy * by)) / det) : 0.0;
  return flat;
}

/* `v` held between `lo` and `hi`, as numpy's clip holds it. */
static inline double vs_sq_clip(double v, double lo, double hi)
{
  const double raised = (v > lo) ? v : lo;
  return (raised < hi) ? raised : hi;
}

/* Every window stepped once from where it stands, held within a pixel of where it began (`start`): whether any moved
 * past `still` squared. */
static inline uint32_t vs_sq_pass(const vs_sq_pic_t *pic, const double *restrict lw, const double *restrict slope,
                                  int32_t n, double still, double *restrict yx, const double *restrict start,
                                  uint8_t *restrict held)
{
  uint32_t moving = 0U;
  for (int32_t e = 0; e < n; e++)
  {
    const size_t   at = (size_t)e * 2U;
    double         move[2] = {0};
    const uint32_t flat = vs_sq_step(pic, &lw[(size_t)e * pic->count], &yx[at], &slope[at], move);
    yx[at] = vs_sq_clip(yx[at] + move[0], start[at] - 1.0, start[at] + 1.0);
    yx[at + 1U] = vs_sq_clip(yx[at + 1U] + move[1], start[at + 1U] - 1.0, start[at + 1U] + 1.0);
    moving |= (((move[1] * move[1]) + (move[0] * move[0])) <= still) ? 0U : 1U;
    held[e] = (uint8_t)flat;
  }
  return moving;
}

int32_t vs_squint_follow(const double *restrict g, const int32_t *restrict shape, const double *restrict lw,
                         const double *restrict slope, int32_t n, const double *restrict lim, double *restrict yx,
                         double *restrict start, uint8_t *restrict held)
{
  const size_t      side = (size_t)shape[2];
  const vs_sq_pic_t pic = {g,      (size_t)shape[1], (double)shape[0] - 2.0, (double)shape[1] - 2.0,
                           lim[0], lim[1],           side,                   side * side};
  int32_t           steps = 0;
  uint32_t          moving = 1U;
  for (size_t p = 0U; p < ((size_t)n * 2U); p++)
  {
    start[p] = yx[p];
  }
  while ((steps < shape[2]) && (moving != 0U))
  {
    moving = vs_sq_pass(&pic, lw, slope, n, lim[2], yx, start, held);
    steps++;
  }
  for (int32_t e = 0; e < n; e++)
  {
    const size_t   at = (size_t)e * 2U;
    const uint32_t near = ((fabs(yx[at] - start[at]) < 1.0) ? 1U : 0U) & ((fabs(yx[at + 1U] - start[at + 1U]) < 1.0) ? 1U : 0U);
    held[e] = (uint8_t)((uint32_t)held[e] & near);
  }
  return steps;
}
