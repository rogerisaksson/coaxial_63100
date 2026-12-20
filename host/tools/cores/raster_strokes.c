/** raster_strokes.c - C11 3D clipped line strokes, ground step, and multi-part mesh pose. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_sort.h"

/* A ground line's brightness: far off, and what the nearest has over it (scenery.ground_twin). */
#define RS_FAR_GREY 0.2
#define RS_NEAR_GREY 0.8
/* The ground's cross lines, this far apart in the world (ground.RUNG_SPACING): the fan's own pitch. */
#define RS_RUNG_SPACING 1.65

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
void rs_ground_step(int width, double far_depth, const double *restrict sky_y, int n_fan,
                    const double *restrict fan_pts, const int32_t *restrict fan_starts,
                    const int32_t *restrict fan_lids, double south, double phase, double solid,
                    int n_rungs, const double *restrict rung6, const int32_t *restrict rung_lids,
                    double *restrict out_fx, double *restrict out_fy, double *restrict out_fd,
                    int32_t *restrict seg_s, int32_t *restrict seg_line, double *restrict seg_fade,
                    int max_pts, int32_t *restrict out_counts);

static inline int rs_clip_screen(double x0, double y0, double w0, double x1, double y1, double w1,
                                 int32_t idx, double w_top, double h_top, double *out10)
{
  int kept = 0;
  if (isfinite(((((x0 + y0) + x1) + y1) + w0) + w1) != 0)
  {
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
  }
  return kept;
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
    if (az > limit)
    {
      const double t = (limit - az) / (bz - az);
      ax += (bx - ax) * t;
      ay += (by - ay) * t;
      az += (bz - az) * t;
    }
    if (bz > limit)
    {
      const double t = (limit - bz) / (az - bz);
      bx += (ax - bx) * t;
      by += (ay - by) * t;
      bz += (az - bz) * t;
    }
    const double w0 = 1.0 / (distance - az);
    const double w1 = 1.0 / (distance - bz);
    const double x0 = cx + ((scale * w0) * ax);
    const double y0 = cy - (((scale * aspect) * w0) * ay);
    const double x1 = cx + ((scale * w1) * bx);
    const double y1 = cy - (((scale * aspect) * w1) * by);
    kept = rs_clip_screen(x0, y0, w0, x1, y1, w1, idx, w_top, h_top, out10);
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
  if ((width > 0) && (height > 0))
  {
    (void)memset(out, 0, ((size_t)width * (size_t)height) * sizeof(double));
    const double w_top = (double)width - 1.0;
    const double h_top = (double)height - 1.0;
    for (int i = 0; i < nseg; i++)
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
        if (val > out[pix])
        {
          out[pix] = val;
        }
      }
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

static int rs_fan_edges(double u0, double u1, double us, double *edges)
{
  int ecnt = 2;
  edges[0] = u0;
  edges[1] = u1;
  const double f_lo = floor(u0);
  const double f_hi = ceil(u1);
  if ((f_lo >= -1e9) && (f_hi <= 1e9))
  {
    const int64_t n_lo = (int64_t)f_lo;
    const int64_t n_hi = (int64_t)f_hi;
    for (int64_t n = n_lo; (n <= n_hi) && (ecnt < 60); n++)
    {
      const double ea = (double)n;
      const double eb = (double)n + 0.5;
      if ((u0 < ea) && (ea < u1))
      {
        edges[ecnt] = ea;
        ecnt++;
      }
      if ((u0 < eb) && (eb < u1))
      {
        edges[ecnt] = eb;
        ecnt++;
      }
    }
  }
  if ((u0 < us) && (us < u1) && (ecnt < 63))
  {
    edges[ecnt] = us;
    ecnt++;
  }
  rs_sort_unique(edges, &ecnt);
  return ecnt;
}

static int rs_fan_step(double e0, double e1, double u0, double u1, double us, double wy_a,
                       double wy_b, int ocnt, double *out_t0, double *out_t1)
{
  int          out_cnt = ocnt;
  const double mid = 0.5 * (e0 + e1);
  double       m_mod = fmod(mid, 1.0);
  m_mod += (m_mod < 0.0) ? 1.0 : 0.0;
  if ((mid >= us) || (m_mod < 0.5))
  {
    double ta = (e0 - u0) / (u1 - u0);
    double tb = (e1 - u0) / (u1 - u0);
    if (wy_b < wy_a)
    {
      const double tmp = 1.0 - tb;
      tb = 1.0 - ta;
      ta = tmp;
    }
    if ((out_cnt > 0) && (fabs(out_t1[out_cnt - 1] - ta) < 1e-9))
    {
      out_t1[out_cnt - 1] = tb;
    }
    else if (out_cnt < 32)
    {
      out_t0[out_cnt] = ta;
      out_t1[out_cnt] = tb;
      out_cnt++;
    }
    else
    {
      /* Output buffer full at 32 spans. */
    }
  }
  return out_cnt;
}

static int rs_fan_lit(double wy_a, double wy_b, double south, double phase, double solid,
                      double *out_t0, double *out_t1)
{
  int ocnt = 0;
  if ((wy_b == wy_a) || ((wy_a >= solid) && (wy_b >= solid)))
  {
    out_t0[0] = 0.0;
    out_t1[0] = 1.0;
    ocnt = 1;
  }
  else
  {
    const double lo_w = (wy_a < wy_b) ? wy_a : wy_b;
    const double hi_w = (wy_a < wy_b) ? wy_b : wy_a;
    const double u0 = ((lo_w - south) / RS_RUNG_SPACING) + phase;
    const double u1 = ((hi_w - south) / RS_RUNG_SPACING) + phase;
    if (isfinite(u0 + u1) != 0)
    {
      double       edges[64];
      const double us = ((solid - south) / RS_RUNG_SPACING) + phase;
      const int    ecnt = rs_fan_edges(u0, u1, us, edges);
      for (int i = 0; i < (ecnt - 1); i++)
      {
        ocnt = rs_fan_step(edges[i], edges[i + 1], u0, u1, us, wy_a, wy_b, ocnt, out_t0, out_t1);
      }
      if ((wy_b < wy_a) && (ocnt > 1))
      {
        for (int i = 0; i < (ocnt / 2); i++)
        {
          const double a0 = out_t0[i];
          const double a1 = out_t1[i];
          out_t0[i] = out_t0[(ocnt - 1) - i];
          out_t1[i] = out_t1[(ocnt - 1) - i];
          out_t0[(ocnt - 1) - i] = a0;
          out_t1[(ocnt - 1) - i] = a1;
        }
      }
    }
  }
  return ocnt;
}

static int rs_flush_run(int *p_cnt, int *s_cnt, int max_pts, int run_start, int *run_len,
                        int32_t lid, double fade, int32_t *seg_s, int32_t *seg_line,
                        double *seg_fade)
{
  int ok = 1;
  if (*run_len > 1)
  {
    if ((*s_cnt + (*run_len - 1)) > max_pts)
    {
      ok = 0;
    }
    else
    {
      for (int j = 0; j < (*run_len - 1); j++)
      {
        seg_s[*s_cnt] = (int32_t)(run_start + j);
        seg_line[*s_cnt] = lid;
        seg_fade[*s_cnt] = fade;
        *s_cnt += 1;
      }
    }
  }
  else
  {
    *p_cnt = run_start;
  }
  if (ok != 0)
  {
    *run_len = 0;
  }
  return ok;
}

static int rs_step_fan_seg(const double *p, const double *q, double ta, double tb, int32_t lid,
                           int *p_cnt, int *s_cnt, int max_pts, int *run_start, int *run_len,
                           double *restrict out_fx, double *restrict out_fy,
                           double *restrict out_fd, int32_t *restrict seg_s,
                           int32_t *restrict seg_line, double *restrict seg_fade)
{
  int ok = 1;
  if ((*run_len > 0) && (ta > 0.0))
  {
    ok = rs_flush_run(p_cnt, s_cnt, max_pts, *run_start, run_len, lid, 1.0, seg_s, seg_line,
                      seg_fade);
  }
  if ((ok != 0) && ((*p_cnt + 2) > max_pts))
  {
    ok = 0;
  }
  if (ok != 0)
  {
    if (*run_len == 0)
    {
      *run_start = *p_cnt;
      out_fx[*p_cnt] = p[0] + ((q[0] - p[0]) * ta);
      out_fy[*p_cnt] = p[1] + ((q[1] - p[1]) * ta);
      out_fd[*p_cnt] = p[2] + ((q[2] - p[2]) * ta);
      *p_cnt += 1;
      *run_len = 1;
    }
    out_fx[*p_cnt] = p[0] + ((q[0] - p[0]) * tb);
    out_fy[*p_cnt] = p[1] + ((q[1] - p[1]) * tb);
    out_fd[*p_cnt] = p[2] + ((q[2] - p[2]) * tb);
    *p_cnt += 1;
    *run_len += 1;
    if (tb < 1.0)
    {
      ok = rs_flush_run(p_cnt, s_cnt, max_pts, *run_start, run_len, lid, 1.0, seg_s, seg_line,
                        seg_fade);
    }
  }
  return ok;
}

static int rs_step_fans(int n_fan, const double *restrict fan_pts, const int32_t *restrict fan_starts,
                        const int32_t *restrict fan_lids, double south, double phase, double solid,
                        int *p_cnt, int *s_cnt, int max_pts, double *restrict out_fx,
                        double *restrict out_fy, double *restrict out_fd, int32_t *restrict seg_s,
                        int32_t *restrict seg_line, double *restrict seg_fade)
{
  double t0_buf[32];
  double t1_buf[32];
  int    ok = 1;
  for (int f = 0; (f < n_fan) && (ok != 0); f++)
  {
    const int     lo = (int)fan_starts[f];
    const int     hi = (int)fan_starts[f + 1];
    const int32_t lid = fan_lids[f];
    int           run_start = *p_cnt;
    int           run_len = 0;
    for (int i = lo; (i < (hi - 1)) && (ok != 0); i++)
    {
      const double *p = &fan_pts[(size_t)i * 4u];
      const double *q = &p[4];
      const int     nl = rs_fan_lit(p[3], q[3], south, phase, solid, t0_buf, t1_buf);
      for (int k = 0; (k < nl) && (ok != 0); k++)
      {
        ok = rs_step_fan_seg(p, q, t0_buf[k], t1_buf[k], lid, p_cnt, s_cnt, max_pts, &run_start,
                             &run_len, out_fx, out_fy, out_fd, seg_s, seg_line, seg_fade);
      }
    }
    if ((ok != 0) && (run_len > 0))
    {
      ok = rs_flush_run(p_cnt, s_cnt, max_pts, run_start, &run_len, lid, 1.0, seg_s, seg_line,
                        seg_fade);
    }
  }
  return ok;
}

static int rs_step_rungs(int width, const double *restrict sky_y, int n_rungs,
                         const double *restrict rung6, const int32_t *restrict rung_lids,
                         int *p_cnt, int *s_cnt, int max_pts, double *restrict out_fx,
                         double *restrict out_fy, double *restrict out_fd, int32_t *restrict seg_s,
                         int32_t *restrict seg_line, double *restrict seg_fade)
{
  int ok = 1;
  for (int r = 0; (r < n_rungs) && (ok != 0); r++)
  {
    const double *rg = &rung6[(size_t)r * 6u];
    const double  x0 = rg[0];
    const double  py0 = rg[1];
    const double  x1 = rg[2];
    const double  py1 = rg[3];
    const double  inv_w = rg[4];
    const double  fade = rg[5];
    const int32_t lid = rung_lids[r];
    if (x1 == x0)
    {
      continue;
    }
    int run_start = *p_cnt;
    int run_len = 0;
    for (int col = 0; (col <= width) && (ok != 0); col++)
    {
      const double t = ((double)col - x0) / (x1 - x0);
      const double fy = py0 + ((py1 - py0) * t);
      if ((0.0 <= t) && (t <= 1.0) && (sky_y[col] <= fy))
      {
        if ((*p_cnt + 1) > max_pts)
        {
          ok = 0;
        }
        else
        {
          run_start = (run_len == 0) ? *p_cnt : run_start;
          out_fx[*p_cnt] = (double)col;
          out_fy[*p_cnt] = fy;
          out_fd[*p_cnt] = inv_w;
          *p_cnt += 1;
          run_len++;
        }
      }
      else if (run_len > 0)
      {
        ok = rs_flush_run(p_cnt, s_cnt, max_pts, run_start, &run_len, lid, fade, seg_s, seg_line,
                          seg_fade);
      }
      else
      {
        /* Gap along rung outside sky or span. */
      }
    }
    if ((ok != 0) && (run_len > 0))
    {
      ok = rs_flush_run(p_cnt, s_cnt, max_pts, run_start, &run_len, lid, fade, seg_s, seg_line,
                        seg_fade);
    }
  }
  return ok;
}

/** Build `ground._runs` + `packed_runs` flat arrays directly in C for `step`. */
void rs_ground_step(int width, double far_depth, const double *restrict sky_y, int n_fan,
                    const double *restrict fan_pts, const int32_t *restrict fan_starts,
                    const int32_t *restrict fan_lids, double south, double phase, double solid,
                    int n_rungs, const double *restrict rung6, const int32_t *restrict rung_lids,
                    double *restrict out_fx, double *restrict out_fy, double *restrict out_fd,
                    int32_t *restrict seg_s, int32_t *restrict seg_line, double *restrict seg_fade,
                    int max_pts, int32_t *restrict out_counts)
{
  int p_cnt = -1;
  int s_cnt = -1;
  if ((width + 1) <= max_pts)
  {
    for (int col = 0; col <= width; col++)
    {
      out_fx[col] = (double)col;
      out_fy[col] = sky_y[col];
      out_fd[col] = far_depth;
      if (col < width)
      {
        seg_s[col] = (int32_t)col;
        seg_line[col] = 0;
        seg_fade[col] = 1.0;
      }
    }
    p_cnt = width + 1;
    s_cnt = width;
    int ok = rs_step_fans(n_fan, fan_pts, fan_starts, fan_lids, south, phase, solid, &p_cnt, &s_cnt,
                          max_pts, out_fx, out_fy, out_fd, seg_s, seg_line, seg_fade);
    if (ok != 0)
    {
      ok = rs_step_rungs(width, sky_y, n_rungs, rung6, rung_lids, &p_cnt, &s_cnt, max_pts, out_fx,
                         out_fy, out_fd, seg_s, seg_line, seg_fade);
    }
    if (ok == 0)
    {
      p_cnt = -1;
      s_cnt = -1;
    }
  }
  out_counts[0] = (int32_t)p_cnt;
  out_counts[1] = (int32_t)s_cnt;
}
