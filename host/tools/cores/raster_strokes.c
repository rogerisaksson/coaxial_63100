/** raster_strokes.c - C11 3D clipped line strokes, the ground's lines, and multi-part mesh pose. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* A ground line's brightness: far off, and what the nearest has over it (scenery.ground_twin). */
#define RS_FAR_GREY 0.2
#define RS_NEAR_GREY 0.8

/* The library's entries, as tools.cores.raster and tools.cores.raster_board call them. */
void rs_strokes_prep(int nseg, const double *restrict ends, const double *restrict m9,
                     const double *restrict c3, double distance, double near_m, double scale,
                     double cx, double cy, double aspect, int width, int height,
                     double *restrict scratch, int64_t *restrict out_counts);
void rs_strokes_emit(int64_t kept, const double *restrict scratch, int width, int height,
                     int64_t *restrict ys, int64_t *restrict xs, double *restrict w_out,
                     int64_t *restrict which_out);
void rs_ground(int nseg, const double *restrict ends, const double *restrict m9,
               const double *restrict c3, double distance, double near_m, double scale, double cx,
               double cy, double aspect, int width, int height, double *restrict out);
void rs_pose_parts(int nparts, const double *const *restrict pts_ptrs,
                   const double *const *restrict nrm_ptrs, const int32_t *restrict counts,
                   const double *restrict turns9, const double *restrict spots3,
                   double *restrict out_p, double *restrict out_n);

/* A stroke of finite ends clipped to the screen: 1 and its ten numbers told, 0 where none of it shows. */
static inline int rs_clip_finite(double x0, double y0, double x1, double y1, double w_top, double h_top, double *out10,
                                 double w0, double w1, int32_t idx)
{
  int kept = 0;
  const double ps[2] = {x0, y0};
  const double ds[2] = {x1 - x0, y1 - y0};
  const double tops[2] = {w_top, h_top};
  double       lo = 0.0;
  double       hi = 1.0;
  for (int a = 0; a < 2; a++)
  {
    const double p = ps[a];
    const double d = ds[a];
    const double top = tops[a];
    if (fabs(d) < 1e-12)
    {
      const bool   inside = (p >= 0.0) && (p <= top);
      const double cl = inside ? 0.0 : 1.0;
      const double ch = inside ? 1.0 : 0.0;
      lo = (cl > lo) ? cl : lo;
      hi = (ch < hi) ? ch : hi;
    }
    else
    {
      const double t0 = (0.0 - p) / d;
      const double t1 = (top - p) / d;
      const double tmin = (t0 < t1) ? t0 : t1;
      const double tmax = (t0 > t1) ? t0 : t1;
      lo = (tmin > lo) ? tmin : lo;
      hi = (tmax < hi) ? tmax : hi;
    }
  }
  const double adx = fabs(x1 - x0);
  const double ady = fabs(y1 - y0);
  const double span = ((adx >= ady) ? adx : ady) * (hi - lo);
  if ((lo < hi) && (isfinite(span) != 0) && (span >= 0.0) && (span <= 1e7))
  {
    out10[0] = x0;
    out10[1] = y0;
    out10[2] = w0;
    out10[3] = x1;
    out10[4] = y1;
    out10[5] = w1;
    out10[6] = lo;
    out10[7] = hi;
    const int32_t span_cnt = (int32_t)span + 2;
    out10[8] = (double)span_cnt;
    out10[9] = (double)idx;
    kept = 1;
  }
  return kept;
}

static inline int rs_clip_screen(double x0, double y0, double w0, double x1, double y1, double w1,
                                 int32_t idx, double w_top, double h_top, double *out10)
{
  int kept = 0;
  if (isfinite(((((x0 + y0) + x1) + y1) + w0) + w1) != 0)
  {
    kept = rs_clip_finite(x0, y0, x1, y1, w_top, h_top, out10, w0, w1, idx);
  }
  return kept;
}

/* A stroke with an end ahead of the near plane cut there, projected and clipped to the screen. */
static inline int rs_clip_ahead(double az, double limit, double bz, double ax, double bx, double ay, double by,
                                double distance, double cx, double scale, double cy, double aspect, int32_t idx,
                                double w_top, double h_top, double *out10)
{
  double a[3] = {ax, ay, az};
  double b[3] = {bx, by, bz};
  if (a[2] > limit)
  {
    const double t = (limit - a[2]) / (b[2] - a[2]);
    a[0] += (b[0] - a[0]) * t;
    a[1] += (b[1] - a[1]) * t;
    a[2] += (b[2] - a[2]) * t;
  }
  if (b[2] > limit)
  {
    const double t = (limit - b[2]) / (a[2] - b[2]);
    b[0] += (a[0] - b[0]) * t;
    b[1] += (a[1] - b[1]) * t;
    b[2] += (a[2] - b[2]) * t;
  }
  const double w0 = 1.0 / (distance - a[2]);
  const double w1 = 1.0 / (distance - b[2]);
  const double x0 = cx + ((scale * w0) * a[0]);
  const double y0 = cy - (((scale * aspect) * w0) * a[1]);
  const double x1 = cx + ((scale * w1) * b[0]);
  const double y1 = cy - (((scale * aspect) * w1) * b[1]);
  return rs_clip_screen(x0, y0, w0, x1, y1, w1, idx, w_top, h_top, out10);
}

static inline int rs_clip_stroke(const double *restrict ends6, int32_t idx,
                                 const double *restrict m9, const double *restrict c3,
                                 double distance, double near_m, double scale, double cx, double cy,
                                 double aspect, double w_top, double h_top, double *out10)
{
  const double d0x = ends6[0] - c3[0];
  const double d0y = ends6[1] - c3[1];
  const double d0z = ends6[2] - c3[2];
  const double d1x = ends6[3] - c3[0];
  const double d1y = ends6[4] - c3[1];
  const double d1z = ends6[5] - c3[2];
  double       ax = ((d0x * m9[0]) + (d0y * m9[1])) + (d0z * m9[2]);
  double       ay = ((d0x * m9[3]) + (d0y * m9[4])) + (d0z * m9[5]);
  double       az = ((d0x * m9[6]) + (d0y * m9[7])) + (d0z * m9[8]);
  double       bx = ((d1x * m9[0]) + (d1y * m9[1])) + (d1z * m9[2]);
  double       by = ((d1x * m9[3]) + (d1y * m9[4])) + (d1z * m9[5]);
  double       bz = ((d1x * m9[6]) + (d1y * m9[7])) + (d1z * m9[8]);
  const double limit = distance - near_m;
  int          kept = 0;
  if ((az < limit) || (bz < limit))
  {
    kept = rs_clip_ahead(az, limit, bz, ax, bx, ay, by, distance, cx, scale, cy, aspect, idx, w_top, h_top, out10);
  }
  return kept;
}

/** Clip `nseg` 3D segments into `scratch` (`10 * nseg` doubles), returning `[kept, dots]`. */
void rs_strokes_prep(int nseg, const double *restrict ends, const double *restrict m9,
                     const double *restrict c3, double distance, double near_m, double scale,
                     double cx, double cy, double aspect, int width, int height,
                     double *restrict scratch, int64_t *restrict out_counts)
{
  int64_t      kept = 0;
  int64_t      total = 0;
  const double w_top = (double)width - 1.0;
  const double h_top = (double)height - 1.0;
  for (int i = 0; i < nseg; i++)
  {
    double *slot = &scratch[(size_t)kept * 10u];
    if (rs_clip_stroke(&ends[(size_t)i * 6u], (int32_t)i, m9, c3, distance, near_m, scale, cx, cy,
                       aspect, w_top, h_top, slot) != 0)
    {
      total += (int64_t)(int32_t)slot[8];
      kept++;
    }
  }
  out_counts[0] = kept;
  out_counts[1] = total;
}

/** Emit `kept` prepared strokes from `scratch` into `(ys, xs, w, which)`. */
void rs_strokes_emit(int64_t kept, const double *restrict scratch, int width, int height,
                     int64_t *restrict ys, int64_t *restrict xs, double *restrict w_out,
                     int64_t *restrict which_out)
{
  size_t at = 0u;
  for (int64_t s = 0; s < kept; s++)
  {
    const double *g = &scratch[(size_t)s * 10u];
    const double  dx = g[3] - g[0];
    const double  dy = g[4] - g[1];
    const double  dw = g[5] - g[2];
    const double  lo = g[6];
    const double  span = g[7] - lo;
    const int32_t count = (int32_t)g[8];
    const int64_t which = (int64_t)g[9];
    const double  denom = (double)count - 1.0;
    for (int32_t step = 0; step < count; step++)
    {
      const double t = lo + ((span * (double)step) / denom);
      int          ix = (int)rint(g[0] + (dx * t));
      int          iy = (int)rint(g[1] + (dy * t));
      ix = (ix < 0) ? 0 : ((ix >= width) ? (width - 1) : ix);
      iy = (iy < 0) ? 0 : ((iy >= height) ? (height - 1) : iy);
      xs[at] = (int64_t)ix;
      ys[at] = (int64_t)iy;
      w_out[at] = g[2] + (dw * t);
      which_out[at] = which;
      at++;
    }
  }
}

/** Fused `scenery.ground` brightness rasterizer without intermediate dot arrays. */
void rs_ground(int nseg, const double *restrict ends, const double *restrict m9,
               const double *restrict c3, double distance, double near_m, double scale, double cx,
               double cy, double aspect, int width, int height, double *restrict out)
{
  const bool sized = (width > 0) && (height > 0);
  const int  strokes = sized ? nseg : 0;

  if (sized)
  {
    (void)memset(out, 0, ((size_t)width * (size_t)height) * sizeof(double));
  }
  const double w_top = (double)width - 1.0;
  const double h_top = (double)height - 1.0;
  for (int i = 0; i < strokes; i++)
  {
    double g[10];
    if (rs_clip_stroke(&ends[(size_t)i * 6u], (int32_t)i, m9, c3, distance, near_m, scale, cx,
                       cy, aspect, w_top, h_top, g) == 0)
    {
      continue;
    }
    const double  dx = g[3] - g[0];
    const double  dy = g[4] - g[1];
    const double  dw = g[5] - g[2];
    const double  lo = g[6];
    const double  span = g[7] - lo;
    const int32_t count = (int32_t)g[8];
    const double  denom = (double)count - 1.0;
    for (int32_t step = 0; step < count; step++)
    {
      const double t = lo + ((span * (double)step) / denom);
      int          ix = (int)rint(g[0] + (dx * t));
      int          iy = (int)rint(g[1] + (dy * t));
      ix = (ix < 0) ? 0 : ((ix >= width) ? (width - 1) : ix);
      iy = (iy < 0) ? 0 : ((iy >= height) ? (height - 1) : iy);
      const double wd = (g[2] + (dw * t)) * distance;
      const double cl = (wd < 0.0) ? 0.0 : ((wd > 1.0) ? 1.0 : wd);
      const double val = RS_FAR_GREY + (RS_NEAR_GREY * cl);
      const size_t pix = ((size_t)iy * (size_t)width) + (size_t)ix;
      out[pix] = (val > out[pix]) ? val : out[pix];
    }
  }
}

/** Transform `nparts` separate `(points, normals)` arrays into contiguous `(out_p, out_n)`. */
void rs_pose_parts(int nparts, const double *const *restrict pts_ptrs,
                   const double *const *restrict nrm_ptrs, const int32_t *restrict counts,
                   const double *restrict turns9, const double *restrict spots3,
                   double *restrict out_p, double *restrict out_n)
{
  size_t base = 0u;
  for (int p = 0; p < nparts; p++)
  {
    const int n = (int)counts[p];
    if (n <= 0)
    {
      continue;
    }
    const double *restrict pts = pts_ptrs[p];
    const double *restrict nrm = nrm_ptrs[p];
    const double *t = &turns9[(size_t)p * 9u];
    const double *sp = &spots3[(size_t)p * 3u];
    const double  t0 = t[0];
    const double  t1 = t[1];
    const double  t2 = t[2];
    const double  t3 = t[3];
    const double  t4 = t[4];
    const double  t5 = t[5];
    const double  t6 = t[6];
    const double  t7 = t[7];
    const double  t8 = t[8];
    const double  sx = sp[0];
    const double  sy = sp[1];
    const double  sz = sp[2];
    for (int i = 0; i < n; i++)
    {
      const size_t src = (size_t)i * 3u;
      const size_t dst = (base + (size_t)i) * 3u;
      const double px = pts[src];
      const double py = pts[src + 1u];
      const double pz = pts[src + 2u];
      const double nx = nrm[src];
      const double ny = nrm[src + 1u];
      const double nz = nrm[src + 2u];
      out_p[dst] = (((px * t0) + (py * t1)) + (pz * t2)) + sx;
      out_p[dst + 1u] = (((px * t3) + (py * t4)) + (pz * t5)) + sy;
      out_p[dst + 2u] = (((px * t6) + (py * t7)) + (pz * t8)) + sz;
      out_n[dst] = ((nx * t0) + (ny * t1)) + (nz * t2);
      out_n[dst + 1u] = ((nx * t3) + (ny * t4)) + (nz * t5);
      out_n[dst + 2u] = ((nx * t6) + (ny * t7)) + (nz * t8);
    }
    base += (size_t)n;
  }
}
