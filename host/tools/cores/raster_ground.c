/** raster_ground.c - C11 2D line segments and polyline ground raster + haze shading kernels. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "raster_sort.h"

/* The fan's grey at its near end, and the share of it left a reach further (ground.FAN_GREY, FAN_HAZE). */
#define RG_FAN_GREY 118.0
#define RG_FAN_HAZE 0.4

/* The library's entries, as tools.cores.raster and tools.cores.raster_board call them. */
void rs_lines(uint8_t *restrict dots, int height, int width, int n, const double *restrict ax,
              const double *restrict ay, const double *restrict bx, const double *restrict by);
int  rs_ground_shaded(int nseg, const double *restrict fx, const double *restrict fy,
                      const double *restrict fd, const int32_t *restrict seg_s,
                      const int32_t *restrict seg_line, const double *restrict seg_fade,
                      int horizon_id, int width, int height, double near_depth, double reach,
                      double *restrict ts_buf, int ts_cap, int32_t *restrict cell_slot,
                      uint64_t *restrict line_bits, int64_t *restrict out_cell,
                      int64_t *restrict out_mask, int64_t *restrict out_grey,
                      double *restrict acc_depth, double *restrict acc_fade,
                      int32_t *restrict acc_dots, uint8_t *restrict acc_hz);

/* A stroke's part inside an edge it runs across, `t0` to `t1` drawn in to it: 0 where none of it is. */
static inline int rg_clip_edge(double q, double p, double *t1, double *t0)
{
  const double r = q / p;
  int          ok;
  if (p < 0.0)
  {
    ok = (r > *t1) ? 0 : 1;
    *t0 = ((ok != 0) && (r > *t0)) ? r : *t0;
  }
  else
  {
    ok = (r < *t0) ? 0 : 1;
    *t1 = ((ok != 0) && (r < *t1)) ? r : *t1;
  }
  return ok;
}

/* A finite stroke clipped to the picture, its ends told: 0 where none of it is on that. */
static inline int rg_clip_finite(double bx, double ax, double by, double ay, double w_lim, double h_lim, double *x0,
                                 double *y0, double *x1, double *y1)
{
  const double dx = bx - ax;
  const double dy = by - ay;
  const double ps[4] = {-dx, dx, -dy, dy};
  const double qs[4] = {ax, w_lim - ax, ay, h_lim - ay};
  double       t0 = 0.0;
  double       t1 = 1.0;
  int ok = 1;

  for (int e = 0; (e < 4) && (ok != 0); e++)
  {
    const double p = ps[e];
    const double q = qs[e];
    if (p != 0.0)
    {
      ok = rg_clip_edge(q, p, &t1, &t0);
    }
    else if (q < 0.0)
    {
      ok = 0;
    }
    else
    {
      /* Along the edge, inside it. */
    }
  }
  if (ok != 0)
  {
    *x0 = ax + (t0 * dx);
    *y0 = ay + (t0 * dy);
    *x1 = ax + (t1 * dx);
    *y1 = ay + (t1 * dy);
  }
  return ok;
}

static inline int rg_clip_2d(double ax, double ay, double bx, double by, double w_lim, double h_lim,
                             double *x0, double *y0, double *x1, double *y1)
{
  int ok = 0;
  if (isfinite(((((ax + ay) + bx) + by) + w_lim) + h_lim) != 0)
  {
    ok = rg_clip_finite(bx, ax, by, ay, w_lim, h_lim, x0, y0, x1, y1);
  }
  return ok;
}

/** Rasterize `n` 2D segments into `(height, width)` `dots` matching `callouts.lines`. */
void rs_lines(uint8_t *restrict dots, int height, int width, int n, const double *restrict ax,
              const double *restrict ay, const double *restrict bx, const double *restrict by)
{
  const int    strokes = ((height > 0) && (width > 0)) ? n : 0;
  const int    wm1 = width - 1;
  const int    hm1 = height - 1;
  const double w_lim = (double)wm1;
  const double h_lim = (double)hm1;
  for (int i = 0; i < strokes; i++)
  {
    double x0 = 0.0;
    double y0 = 0.0;
    double x1 = 0.0;
    double y1 = 0.0;
    if (rg_clip_2d(ax[i], ay[i], bx[i], by[i], w_lim, h_lim, &x0, &y0, &x1, &y1) == 0)
    {
      continue;
    }
    const double adx = fabs(x1 - x0);
    const double ady = fabs(y1 - y0);
    const int    cnt = (int)((adx >= ady) ? adx : ady) + 1;
    const int    cm1 = cnt - 1;
    const double div = (cm1 > 1) ? (double)cm1 : 1.0;
    const double sx = (x1 - x0) / div;
    const double sy = (y1 - y0) / div;
    for (int k = 0; k < cnt; k++)
    {
      const bool   end = (k == (cnt - 1)) && (cnt > 1);
      const double px = end ? x1 : (((double)k * sx) + x0);
      const double py = end ? y1 : (((double)k * sy) + y0);
      int          ix = (int)rint(px);
      int          iy = (int)rint(py);
      ix = (ix < 0) ? 0 : ((ix >= width) ? (width - 1) : ix);
      iy = (iy < 0) ? 0 : ((iy >= height) ? (height - 1) : iy);
      dots[((size_t)iy * (size_t)width) + (size_t)ix] = 1u;
    }
  }
}

/* Where a stroke that runs along the axis crosses its cells' edges, after the `out_nt` there: how many then. */
static int rg_axis_crossed(double p0, double scale, double p1, double lim, int ts_cap, double *restrict ts_buf,
                           double dp, int out_nt_was)
{
  int out_nt = out_nt_was;
  const double s0 = p0 * scale;
  const double s1 = p1 * scale;
  const double a = (s0 < s1) ? s0 : s1;
  const double b = (s0 > s1) ? s0 : s1;
  double       lo = floor(a) + 1.0;
  double       hi = ceil(b);
  lo = (lo < 0.0) ? 0.0 : lo;
  hi = (hi > lim) ? lim : hi;
  if ((isfinite(lo) != 0) && (isfinite(hi) != 0) && (lo < hi))
  {
    const int64_t i_lo = (int64_t)lo;
    const int64_t i_hi = (int64_t)hi;
    for (int64_t i = i_lo; (i < i_hi) && (out_nt < ts_cap); i++)
    {
      ts_buf[out_nt] = (((double)i / scale) - p0) / dp;
      out_nt++;
    }
  }
  return out_nt;
}

static int rg_axis_ts(double p0, double p1, double dp, double scale, double lim, double *restrict ts_buf,
                      int nt, int ts_cap)
{
  int out_nt = nt;
  if (dp != 0.0)
  {
    out_nt = rg_axis_crossed(p0, scale, p1, lim, ts_cap, ts_buf, dp, out_nt);
  }
  return out_nt;
}

static inline int rg_pick_slot(int py, int px, int width, int32_t lid, double fade, int m,
                               int32_t *restrict cell_slot, uint64_t *restrict line_bits,
                               int64_t *restrict out_cell, int64_t *restrict out_mask,
                               double *restrict acc_depth, double *restrict acc_fade,
                               int32_t *restrict acc_dots, uint8_t *restrict acc_hz)
{
  const int at = (py * width) + px;
  int       slot = (int)cell_slot[at];
  if (slot < 0)
  {
    slot = m;
    cell_slot[at] = (int32_t)slot;
    out_cell[slot] = (int64_t)at;
    out_mask[slot] = 0;
    acc_hz[slot] = 0u;
    acc_depth[slot] = 0.0;
    acc_dots[slot] = 0;
    line_bits[slot] = 0ULL;
    acc_fade[slot] = fade;
  }
  else if (fade < 0.5)
  {
    slot = -1;
  }
  else
  {
    /* Existing foreground slot merges this segment. */
  }
  (void)lid;
  return slot;
}

static int rg_seg_cells(double x0, double y0, double d0, double dx, double dy, double dd,
                        const double *restrict ts_buf, int nt, int32_t lid, double fade,
                        int horizon_id, int width, int height, int m, int32_t *restrict cell_slot,
                        uint64_t *restrict line_bits, int64_t *restrict out_cell,
                        int64_t *restrict out_mask, double *restrict acc_depth,
                        double *restrict acc_fade, int32_t *restrict acc_dots, uint8_t *restrict acc_hz)
{
  static const int64_t BBITS[2][4] = {{0x01, 0x02, 0x04, 0x40}, {0x08, 0x10, 0x20, 0x80}};
  int                  out_m = m;
  for (int k = 0; (k + 1) < nt; k++)
  {
    const double t = 0.5 * (ts_buf[k] + ts_buf[k + 1]);
    const double gx = x0 + (dx * t);
    const double gy = y0 + (dy * t);
    const double gd = d0 + (dd * t);
    if (!((gx >= 0.0) && (gx < (double)width) && (gy >= 0.0) && (gy < (double)height)))
    {
      continue;
    }
    const int px = (int)gx;
    const int py = (int)gy;
    if ((px < 0) || (px >= width) || (py < 0) || (py >= height))
    {
      continue;
    }
    const int slot = rg_pick_slot(py, px, width, lid, fade, out_m, cell_slot, line_bits, out_cell,
                                  out_mask, acc_depth, acc_fade, acc_dots, acc_hz);
    if (slot < 0)
    {
      continue;
    }
    out_m += (slot == out_m) ? 1 : 0;
    const int    col = ((gx - (double)px) >= 0.5) ? 1 : 0;
    const double fy = (gy - (double)py) * 4.0;
    int          row = (int)fy;
    if (row > 3)
    {
      row = 3;
    }
    out_mask[slot] |= BBITS[col][row];
    if (lid == horizon_id)
    {
      acc_hz[slot] = 1u;
    }
    acc_depth[slot] += gd;
    acc_dots[slot] += 1;
    const uint32_t ulid = ((lid >= 0) && (lid < 64)) ? (uint32_t)lid : 63u;
    line_bits[slot] |= (1ULL << ulid);
    if (fade > acc_fade[slot])
    {
      acc_fade[slot] = fade;
    }
  }
  return out_m;
}

static void rg_shade_cells(int m, double near_depth, double reach, const uint64_t *restrict line_bits,
                           const double *restrict acc_depth, const double *restrict acc_fade,
                           const int32_t *restrict acc_dots, const uint8_t *restrict acc_hz,
                           int64_t *restrict out_grey)
{
  const double r_safe = (reach > 1e-9) ? reach : 1e-9;
  for (int s = 0; s < m; s++)
  {
    uint64_t bits = line_bits[s];
    int      nlines = 0;
    while (bits != 0ULL)
    {
      bits &= (bits - 1ULL);
      nlines++;
    }
    if (nlines < 1)
    {
      nlines = 1;
    }
    const double g = (acc_hz[s] != 0u)
                       ? 128.0
                       : (RG_FAN_GREY * pow(RG_FAN_HAZE, ((acc_depth[s] / (double)acc_dots[s]) - near_depth) / r_safe));
    const double raw_g = (g * acc_fade[s]) / sqrt((double)nlines);
    const double cl_g = ((isfinite(raw_g) == 0) || (raw_g < 0.0)) ? 0.0 : ((raw_g > 255.0) ? 255.0 : raw_g);
    out_grey[s] = (int64_t)(cl_g + 0.5);
  }
}

/** Direct polyline raster + haze shading matching `ground.runs_laid` + `ground._shaded` (0-ULP). */
int rs_ground_shaded(int nseg, const double *restrict fx, const double *restrict fy,
                     const double *restrict fd, const int32_t *restrict seg_s,
                     const int32_t *restrict seg_line, const double *restrict seg_fade,
                     int horizon_id, int width, int height, double near_depth, double reach,
                     double *restrict ts_buf, int ts_cap, int32_t *restrict cell_slot,
                     uint64_t *restrict line_bits, int64_t *restrict out_cell,
                     int64_t *restrict out_mask, int64_t *restrict out_grey,
                     double *restrict acc_depth, double *restrict acc_fade,
                     int32_t *restrict acc_dots, uint8_t *restrict acc_hz)
{
  /* The cells are counted in an `int`: no frame, or one of more, lays none. */
  const bool fits = (width > 0) && (height > 0) && (((int64_t)width * (int64_t)height) <= (int64_t)INT32_MAX);
  const int  ncells = fits ? (width * height) : 0;
  const int  segments = fits ? nseg : 0;
  int        m = 0;

  for (int i = 0; i < ncells; i++)
  {
    cell_slot[i] = -1;
  }
  const double x_lim = (2.0 * (double)width) + 1.0;
  const double y_lim = (4.0 * (double)height) + 1.0;
  for (int g = 0; g < segments; g++)
  {
    const int s = (int)seg_s[g];
    if (s < 0)
    {
      continue;
    }
    const double x0 = fx[s];
    const double y0 = fy[s];
    const double d0 = fd[s];
    const double dx = fx[s + 1] - x0;
    const double dy = fy[s + 1] - y0;
    const double dd = fd[s + 1] - d0;
    int          nt = 2;
    ts_buf[0] = 0.0;
    ts_buf[1] = 1.0;
    nt = rg_axis_ts(x0, fx[s + 1], dx, 2.0, x_lim, ts_buf, nt, ts_cap);
    nt = rg_axis_ts(y0, fy[s + 1], dy, 4.0, y_lim, ts_buf, nt, ts_cap);
    rs_sort_unique(ts_buf, &nt);
    m = rg_seg_cells(x0, y0, d0, dx, dy, dd, ts_buf, nt, seg_line[g], seg_fade[g], horizon_id,
                     width, height, m, cell_slot, line_bits, out_cell, out_mask, acc_depth,
                     acc_fade, acc_dots, acc_hz);
  }
  rg_shade_cells(m, near_depth, reach, line_bits, acc_depth, acc_fade, acc_dots, acc_hz, out_grey);
  return m;
}
