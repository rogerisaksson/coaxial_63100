/** vision_hull.c - C11 2D convex hull of a cloud's points. */
#include "vision.h"

#include <math.h>
#include <stdbool.h>

static inline bool vs_xy_less(double ax, double ay, double bx, double by)
{
  return (ax < bx) || ((ax == bx) && (ay < by));
}

static void vs_sift_xy(double *xy, int32_t root, int32_t end)
{
  int32_t at = root;

  while (((2 * at) + 1) < end)
  {
    int32_t child = (2 * at) + 1;
    if (((child + 1) < end)
        && vs_xy_less(xy[2 * child], xy[(2 * child) + 1], xy[2 * (child + 1)], xy[(2 * (child + 1)) + 1]))
    {
      child++;
    }
    if (!vs_xy_less(xy[2 * at], xy[(2 * at) + 1], xy[2 * child], xy[(2 * child) + 1]))
    {
      break;
    }
    const double tx = xy[2 * at];
    const double ty = xy[(2 * at) + 1];
    xy[2 * at] = xy[2 * child];
    xy[(2 * at) + 1] = xy[(2 * child) + 1];
    xy[2 * child] = tx;
    xy[(2 * child) + 1] = ty;
    at = child;
  }
}

static inline double vs_cross_xy(const double *o, const double *a, const double *b)
{
  return ((a[0] - o[0]) * (b[1] - o[1])) - ((a[1] - o[1]) * (b[0] - o[0]));
}

/* `n_pts` points sorted in place by the heap, their repeats dropped: how many are left. */
static int32_t vs_sorted_xy(int32_t n_pts, double *work_xy)
{
  for (int32_t start = (n_pts - 2) / 2; start >= 0; start--)
  {
    vs_sift_xy(work_xy, start, n_pts);
  }
  for (int32_t end = n_pts - 1; end > 0; end--)
  {
    const double tx = work_xy[0];
    const double ty = work_xy[1];
    work_xy[0] = work_xy[2 * end];
    work_xy[1] = work_xy[(2 * end) + 1];
    work_xy[2 * end] = tx;
    work_xy[(2 * end) + 1] = ty;
    vs_sift_xy(work_xy, 0, end);
  }
  int32_t u = 1;
  for (int32_t i = 1; i < n_pts; i++)
  {
    if ((work_xy[2 * i] != work_xy[2 * (u - 1)]) || (work_xy[(2 * i) + 1] != work_xy[(2 * (u - 1)) + 1]))
    {
      work_xy[2 * u] = work_xy[2 * i];
      work_xy[(2 * u) + 1] = work_xy[(2 * i) + 1];
      u++;
    }
  }
  return u;
}

/* The hull of `n_pts` finite points laid in `work_xy`: sorted there, its repeats dropped, its corners counter-clockwise
   into `out_xy`; how many (all of them where under three are left). */
static int32_t vs_hull_xy(int32_t n_pts, double *restrict work_xy, double *restrict out_xy)
{
  int32_t       kept;
  const int32_t u = vs_sorted_xy(n_pts, work_xy);

  if (u < 3)
  {
    for (int32_t i = 0; i < (2 * u); i++)
    {
      out_xy[i] = work_xy[i];
    }
    kept = u;
  }
  else
  {
    int32_t k = 0;
    for (int32_t i = 0; i < u; i++)
    {
      const double *p = &work_xy[2 * i];
      while ((k >= 2) && (vs_cross_xy(&out_xy[2 * (k - 2)], &out_xy[2 * (k - 1)], p) <= 0.0))
      {
        k--;
      }
      out_xy[2 * k] = p[0];
      out_xy[(2 * k) + 1] = p[1];
      k++;
    }
    const int32_t lower_top = k;
    for (int32_t i = u - 1; i >= 0; i--)
    {
      const double *p = &work_xy[2 * i];
      while ((k >= (lower_top + 2)) && (vs_cross_xy(&out_xy[2 * (k - 2)], &out_xy[2 * (k - 1)], p) <= 0.0))
      {
        k--;
      }
      out_xy[2 * k] = p[0];
      out_xy[(2 * k) + 1] = p[1];
      k++;
    }
    const int32_t lower_keep = lower_top - 1;
    const int32_t upper_keep = k - lower_top - 1;
    for (int32_t i = 0; i < upper_keep; i++)
    {
      out_xy[2 * (lower_keep + i)] = out_xy[2 * (lower_top + i)];
      out_xy[(2 * (lower_keep + i)) + 1] = out_xy[(2 * (lower_top + i)) + 1];
    }
    kept = lower_keep + upper_keep;
  }
  return kept;
}

/* The points copied to be worked on, a zero of either sign the one: whether every one of them is a point. */
static bool vs_points_laid(const double *restrict pts_in, int32_t n_pts, double *restrict work_xy)
{
  int32_t none = 0;

  for (int32_t i = 0; i < (2 * n_pts); i++)
  {
    const double v = pts_in[i];

    none += (isfinite(v) != 0) ? 0 : 1;
    work_xy[i] = (v == 0.0) ? 0.0 : v;
  }
  return none == 0;
}

int32_t vs_convex_f64(const double *restrict pts_in, int32_t n_pts, double *restrict work_xy, double *restrict out_xy)
{
  int32_t kept = 0;

  if (n_pts > 0x3FFFFFFF)
  {
    kept = -1;
  }
  else if ((n_pts > 0) && (pts_in != NULL) && (work_xy != NULL) && (out_xy != NULL))
  {
    kept = vs_points_laid(pts_in, n_pts, work_xy) ? vs_hull_xy(n_pts, work_xy, out_xy) : -1;
  }
  else
  {
    /* no points, or nowhere to lay them: none kept */
  }
  return kept;
}
