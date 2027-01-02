/** raster_ground_step.c - C11 step of the ground's lines: its fan and its rungs cut into the segments a frame draws. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_sort.h"

/* The ground's cross lines, this far apart in the world (ground_fan.RUNG_SPACING): the fan's own pitch. */
#define RS_RUNG_SPACING 1.65

/* The library's entry, as tools.cores.raster_board calls it. */
void rs_ground_step(int width, double far_depth, const double *restrict sky_y, int n_fan,
                    const double *restrict fan_pts, const int32_t *restrict fan_starts,
                    const int32_t *restrict fan_lids, double south, double phase, double solid,
                    int n_rungs, const double *restrict rung6, const int32_t *restrict rung_lids,
                    double *restrict out_fx, double *restrict out_fy, double *restrict out_fd,
                    int32_t *restrict seg_s, int32_t *restrict seg_line, double *restrict seg_fade,
                    int max_pts, int32_t *restrict out_counts);

/* Each whole and half rung strictly between `u0` and `u1` laid after the `ecnt` edges there: how many edges then. */
static int rs_fan_halves(double f_lo, double f_hi, double u0, double u1, double *edges)
{
  int ecnt = 2;
  const int64_t n_lo = (int64_t)f_lo;
  const int64_t n_hi = (int64_t)f_hi;
  for (int64_t n = n_lo; (n <= n_hi) && (ecnt < 60); n++)
  {
    const double ea = (double)n;
    const double eb = (double)n + 0.5;
    const int    a_over = (u0 < ea) ? 1 : 0;
    const int    a_under = (ea < u1) ? 1 : 0;
    const int    b_over = (u0 < eb) ? 1 : 0;
    const int    b_under = (eb < u1) ? 1 : 0;

    /* each laid at the end, and kept where it stands between */
    edges[ecnt] = ea;
    ecnt += a_over * a_under;
    edges[ecnt] = eb;
    ecnt += b_over * b_under;
  }
  return ecnt;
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
    ecnt = rs_fan_halves(f_lo, f_hi, u0, u1, edges);
  }
  if ((u0 < us) && (us < u1) && (ecnt < 63))
  {
    edges[ecnt] = us;
    ecnt++;
  }
  rs_sort_unique(edges, &ecnt);
  return ecnt;
}

/* A lit stretch laid after the `out_cnt` there, or joined to the last where that ends on it: how many then. */
static int rs_fan_kept(double e0, double u0, double u1, double e1, double wy_b, double wy_a, double *out_t1,
                       double *out_t0, int out_cnt_was)
{
  int out_cnt = out_cnt_was;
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
  return out_cnt;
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
    out_cnt = rs_fan_kept(e0, u0, u1, e1, wy_b, wy_a, out_t1, out_t0, out_cnt);
  }
  return out_cnt;
}

/* The lit stretches between two finite heights, in the order the line runs: how many. */
static int rs_fan_steps(double solid, double south, double phase, double u0, double u1, double wy_a, double wy_b,
                        double *out_t0, double *out_t1)
{
  int          ocnt = 0;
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
  return ocnt;
}

/* The lit stretches of a line across the rungs: how many. */
static int rs_fan_rungs(double wy_a, double wy_b, double south, double phase, double solid, double *out_t0,
                        double *out_t1)
{
  int ocnt = 0;
  const double lo_w = (wy_a < wy_b) ? wy_a : wy_b;
  const double hi_w = (wy_a < wy_b) ? wy_b : wy_a;
  const double u0 = ((lo_w - south) / RS_RUNG_SPACING) + phase;
  const double u1 = ((hi_w - south) / RS_RUNG_SPACING) + phase;
  if (isfinite(u0 + u1) != 0)
  {
    ocnt = rs_fan_steps(solid, south, phase, u0, u1, wy_a, wy_b, out_t0, out_t1);
  }
  return ocnt;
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
    ocnt = rs_fan_rungs(wy_a, wy_b, south, phase, solid, out_t0, out_t1);
  }
  return ocnt;
}

static int rs_flush_run(int *p_cnt, int *s_cnt, int max_pts, int run_start, int *run_len,
                        int32_t lid, double fade, int32_t *seg_s, int32_t *seg_line,
                        double *seg_fade)
{
  int ok = 1;
  if (*run_len <= 1)
  {
    *p_cnt = run_start;
  }
  else if ((*s_cnt + (*run_len - 1)) > max_pts)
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
  if (ok != 0)
  {
    *run_len = 0;
  }
  return ok;
}

/* A lit stretch's points laid, its run begun where none is open and flushed where it ends short: 0 where there is no
   room. */
static int rs_fan_seg_laid(int *run_len, int *run_start, int *p_cnt, double *restrict out_fx, const double *p,
                           const double *q, double ta, double *restrict out_fy, double *restrict out_fd, double tb,
                           int *s_cnt, int max_pts, int32_t lid, int32_t *restrict seg_s, int32_t *restrict seg_line,
                           double *restrict seg_fade, int ok)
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
  return (tb < 1.0)
           ? rs_flush_run(p_cnt, s_cnt, max_pts, *run_start, run_len, lid, 1.0, seg_s, seg_line, seg_fade)
           : ok;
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
    ok = rs_fan_seg_laid(run_len, run_start, p_cnt, out_fx, p, q, ta, out_fy, out_fd, tb, s_cnt, max_pts, lid, seg_s,
                         seg_line, seg_fade, ok);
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

/* A rung's dot at `col` laid, its run begun where none is open: 0 where there is no room. */
static void rs_rung_dot(int max_pts, double *restrict out_fx, int col, double *restrict out_fy, double fy,
                        double *restrict out_fd, double inv_w, int *p_cnt, int *ok, int *run_start, int *run_len)
{
  if ((*p_cnt + 1) > max_pts)
  {
    *ok = 0;
  }
  else
  {
    *run_start = (*run_len == 0) ? *p_cnt : *run_start;
    out_fx[*p_cnt] = (double)col;
    out_fy[*p_cnt] = fy;
    out_fd[*p_cnt] = inv_w;
    *p_cnt += 1;
    (*run_len)++;
  }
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
        rs_rung_dot(max_pts, out_fx, col, out_fy, fy, out_fd, inv_w, p_cnt, &ok, &run_start, &run_len);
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
  const bool fits = (width >= 0) && ((width + 1) <= max_pts);
  const int  skyline = fits ? (width + 1) : 0;
  const int  spans = fits ? width : 0;
  int        p_cnt = skyline;
  int        s_cnt = spans;

  for (int col = 0; col < skyline; col++)
  {
    out_fx[col] = (double)col;
    out_fy[col] = sky_y[col];
    out_fd[col] = far_depth;
  }
  for (int col = 0; col < spans; col++)
  {
    seg_s[col] = (int32_t)col;
    seg_line[col] = 0;
    seg_fade[col] = 1.0;
  }
  const bool laid = fits
                    && (rs_step_fans(n_fan, fan_pts, fan_starts, fan_lids, south, phase, solid, &p_cnt, &s_cnt, max_pts,
                                     out_fx, out_fy, out_fd, seg_s, seg_line, seg_fade) != 0)
                    && (rs_step_rungs(width, sky_y, n_rungs, rung6, rung_lids, &p_cnt, &s_cnt, max_pts, out_fx, out_fy,
                                      out_fd, seg_s, seg_line, seg_fade) != 0);

  out_counts[0] = laid ? (int32_t)p_cnt : -1;
  out_counts[1] = laid ? (int32_t)s_cnt : -1;
}
