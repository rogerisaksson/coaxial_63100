/** raster_draw.c - C11 ascii3d triangles, rastered into a supersampled picture (raster_draw_cells.c folds it into cells). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_draw.h"

/* The library's entry, as tools.cores.raster_draw calls it. */
void rs_ascii3d_raster(int n_verts, const double *restrict pos, int n_tris,
                       const int32_t *restrict idx, const double *restrict nrm,
                       const double *restrict m, const double *restrict cam8,
                       int cols, int top, int bottom, int cull, const int32_t *restrict tints,
                       double *restrict sx, double *restrict sy, double *restrict ooz,
                       double *restrict vx, double *restrict vy, double *restrict vz,
                       double *restrict depth, double *restrict value, int32_t *restrict who);

static void rd_ascii3d_fill(double *restrict depth, double *restrict value, int32_t *restrict who,
                            int32_t wear, double lit, const double *tri9, double area,
                            int first, int last, int left, int right, int top, int cols)
{
  const double x0 = tri9[0];
  const double py0 = tri9[1];
  const double x1 = tri9[2];
  const double py1 = tri9[3];
  const double x2 = tri9[4];
  const double py2 = tri9[5];
  const double oa = tri9[6];
  const double ob = tri9[7];
  const double og = tri9[8];
  const double inv = 1.0 / area;
  const double e0x = x2 - x1;
  const double e0y = py2 - py1;
  const double e1x = x0 - x2;
  const double e1y = py0 - py2;
  const double e2x = x1 - x0;
  const double e2y = py1 - py0;

  for (int py = first; py < last; py++)
  {
    const int    rel = py - top;
    const size_t row = (size_t)rel * (size_t)cols;
    const double dy1 = (double)py - py1;
    const double dy2 = (double)py - py2;
    const double dy0 = (double)py - py0;
    for (int px = left; px < right; px++)
    {
      const double w0 = ((e0x * dy1) - (e0y * ((double)px - x1))) * inv;
      if (w0 < 0.0)
      {
        continue;
      }
      const double w1 = ((e1x * dy2) - (e1y * ((double)px - x2))) * inv;
      if (w1 < 0.0)
      {
        continue;
      }
      const double w2 = ((e2x * dy0) - (e2y * ((double)px - x0))) * inv;
      if (w2 < 0.0)
      {
        continue;
      }
      const double here = ((w0 * oa) + (w1 * ob)) + (w2 * og);
      const size_t at = row + (size_t)px;
      if (here <= depth[at])
      {
        continue;
      }
      depth[at] = here;
      value[at] = lit;
      if (who != NULL)
      {
        who[at] = wear;
      }
    }
  }
}

/* The vertices seen from `cam8` (distance, scale, centre): screen x, y, nearness and view x, y, z; 0 behind. */
static void rd_project(int n_verts, const double *restrict pos, const double *restrict m, const double *restrict cam8,
                       double *restrict sx, double *restrict sy, double *restrict ooz, double *restrict vx,
                       double *restrict vy, double *restrict vz)
{
  const double distance = cam8[0];
  const double scale = cam8[1];
  const double cx = cam8[2];
  const double cy = cam8[3];
  for (int v = 0; v < n_verts; v++)
  {
    const size_t i = (size_t)v * 3u;
    const double px = pos[i];
    const double py = pos[i + 1u];
    const double pz = pos[i + 2u];
    const double z = ((m[6] * px) + (m[7] * py)) + (m[8] * pz);
    const double behind = distance - z;
    if (behind <= 1e-6)
    {
      sx[v] = 0.0;
      sy[v] = 0.0;
      ooz[v] = 0.0;
      vx[v] = 0.0;
      vy[v] = 0.0;
      vz[v] = 0.0;
      continue;
    }
    const double x = ((m[0] * px) + (m[1] * py)) + (m[2] * pz);
    const double y = ((m[3] * px) + (m[4] * py)) + (m[5] * pz);
    const double near_v = 1.0 / behind;
    ooz[v] = near_v;
    vx[v] = x;
    vy[v] = y;
    vz[v] = z;
    sx[v] = cx + ((scale * near_v) * x);
    sy[v] = cy - ((scale * near_v) * y);
  }
}

/* Lambert light on a face of normal `n3` at `pt3`, turned to the eye, from the lamp at `cam8[4..6]`. */
static double rd_tri_lit(const double *restrict m, const double *restrict n3, const double *restrict cam8,
                         const double *pt3)
{
  const double n0 = n3[0];
  const double n1 = n3[1];
  const double n2 = n3[2];
  double       nx = ((m[0] * n0) + (m[1] * n1)) + (m[2] * n2);
  double       ny = ((m[3] * n0) + (m[4] * n1)) + (m[5] * n2);
  double       nz = ((m[6] * n0) + (m[7] * n1)) + (m[8] * n2);
  double       ex = -pt3[0];
  double       ey = -pt3[1];
  double       ez = cam8[0] - pt3[2];
  double       elen = sqrt(((ex * ex) + (ey * ey)) + (ez * ez));
  if (elen == 0.0)
  {
    elen = 1.0;
  }
  ex /= elen;
  ey /= elen;
  ez /= elen;
  if ((((nx * ex) + (ny * ey)) + (nz * ez)) < 0.0)
  {
    nx = -nx;
    ny = -ny;
    nz = -nz;
  }
  double lx = cam8[4] - pt3[0];
  double ly = cam8[5] - pt3[1];
  double lz = cam8[6] - pt3[2];
  double llen = sqrt(((lx * lx) + (ly * ly)) + (lz * lz));
  if (llen == 0.0)
  {
    llen = 1.0;
  }
  lx /= llen;
  ly /= llen;
  lz /= llen;
  const double lam = ((nx * lx) + (ny * ly)) + (nz * lz);
  return (lam > 0.0) ? lam : 0.0;
}

static inline double rd_tri_span(double a, double b, double c, double *hi_out)
{
  double lo = (a < b) ? a : b;
  double hi = (a > b) ? a : b;
  *hi_out = (c > hi) ? c : hi;
  return (c < lo) ? c : lo;
}

/* A triangle of one dot laid where it is the nearest there. */
static void rd_raster_dot(double oa, double ob, int c_first, int top, int cols, int left, double og,
                          double *restrict depth, int32_t *restrict who, const int32_t *restrict tints, int32_t wear,
                          double *restrict value, double lit)
{
  double       near_z = (oa > ob) ? oa : ob;
  const size_t at = (((size_t)c_first - (size_t)top) * (size_t)cols) + (size_t)left;
  near_z = (og > near_z) ? og : near_z;

  const bool nearest = near_z > depth[at];

  if (nearest && (who != NULL) && (tints != NULL))
  {
    who[at] = wear;
  }
  if (nearest)
  {
    depth[at] = near_z;
    value[at] = lit;
  }
}

/* A triangle across the columns laid, lit on its middle: a dot, or its rows filled. */
static void rd_raster_shown(int right, int left, int last, int first, const double *restrict vx, int a, int b, int c,
                            const double *restrict vy, const double *restrict vz, const double *restrict m,
                            const double *restrict nrm, size_t t, const double *restrict cam8, int32_t *restrict who,
                            const int32_t *restrict tints, int32_t tri, int top, int bottom, int cols, double oa,
                            double ob, double og, double *restrict depth, double *restrict value,
                            const double *restrict sx, const double *restrict sy, double x1, double py1, double x2,
                            double py2, double area)
{
  const bool    tiny = ((right - left) == 1) && ((last - first) == 1);
  const double  pt3[3] = {((vx[a] + vx[b]) + vx[c]) / 3.0, ((vy[a] + vy[b]) + vy[c]) / 3.0,
                          ((vz[a] + vz[b]) + vz[c]) / 3.0};
  const double  lit = rd_tri_lit(m, &nrm[t], cam8, pt3);
  const int32_t wear = ((who != NULL) && (tints != NULL)) ? (tints[tri] + 1) : 0;
  const int     c_first = (first < top) ? top : first;
  const int     c_last = (last > bottom) ? bottom : last;
  const int     from = (left < 0) ? 0 : left;
  const int     to = (right > cols) ? cols : right;
  if (tiny)
  {
    rd_raster_dot(oa, ob, c_first, top, cols, from, og, depth, who, tints, wear, value, lit);
  }
  else
  {
    const double tri9[9] = {sx[a], sy[a], x1, py1, x2, py2, oa, ob, og};
    rd_ascii3d_fill(depth, value, who, wear, lit, tri9, area, c_first, c_last, from, to, top, cols);
  }
}

static void rd_raster_emit_tri(size_t t, int a, int b, int c, int cols, int top, int bottom, int first, int last,
                               double x1, double py1, double x2, double py2, double oa, double ob, double og,
                               double area, const int32_t *restrict tints, const double *restrict nrm,
                               const double *restrict m, const double *restrict cam8, const double *restrict sx,
                               const double *restrict sy, const double *restrict vx, const double *restrict vy,
                               const double *restrict vz, int32_t tri, double *restrict depth, double *restrict value,
                               int32_t *restrict who)
{
  double       max_x = 0.0;
  const double min_x = rd_tri_span(sx[a], x1, x2, &max_x);
  int          left = rd_clamp_int(min_x, -2, cols + 2);
  int          right = rd_clamp_int(max_x, -2, cols + 2) + 1;
  if ((right > 0) && (left < cols))
  {
    rd_raster_shown(right, left, last, first, vx, a, b, c, vy, vz, m, nrm, t, cam8, who, tints, tri, top, bottom, cols,
                    oa, ob, og, depth, value, sx, sy, x1, py1, x2, py2, area);
  }
}

/* A triangle turned to the eye, its corners the other way round where they run so, laid. */
static void rd_raster_facing(double area, double x1, double py1, double ob, double x2, double py2, double og, size_t t,
                             int a, int b, int c, int cols, int top, int bottom, int first, int last, double oa,
                             const int32_t *restrict tints, const double *restrict nrm, const double *restrict m,
                             const double *restrict cam8, const double *restrict sx, const double *restrict sy,
                             const double *restrict vx, const double *restrict vy, const double *restrict vz, int tri,
                             double *restrict depth, double *restrict value, int32_t *restrict who)
{
  const bool back = area <= 0.0;   /* its second and third corners change places */

  rd_raster_emit_tri(t, a, b, c, cols, top, bottom, first, last, back ? x2 : x1, back ? py2 : py1, back ? x1 : x2,
                     back ? py1 : py2, oa, back ? og : ob, back ? ob : og, back ? -area : area,
                     tints, nrm, m, cam8, sx, sy, vx, vy, vz, tri, depth, value, who);
}

/* A triangle ahead of the eye by all three corners laid on the rows it spans, where it faces the eye. */
static void rd_raster_ahead(const double *restrict sy, int a, int b, int c, int top, int bottom,
                            const double *restrict sx, int cull, double ob, double og, size_t t, int cols, double oa,
                            const int32_t *restrict tints, const double *restrict nrm, const double *restrict m,
                            const double *restrict cam8, const double *restrict vx, const double *restrict vy,
                            const double *restrict vz, int tri, double *restrict depth, double *restrict value,
                            int32_t *restrict who)
{
  double       high = 0.0;
  const double low = rd_tri_span(sy[a], sy[b], sy[c], &high);
  const int    first = rd_clamp_int(low, top - 2, bottom + 2);
  const int    last = rd_clamp_int(high, top - 2, bottom + 2) + 1;
  double       x1 = sx[b];
  double       py1 = sy[b];
  double       x2 = sx[c];
  double       py2 = sy[c];
  double       area = ((x1 - sx[a]) * (py2 - sy[a])) - ((py1 - sy[a]) * (x2 - sx[a]));
  if ((first < bottom) && (last > top) && !((area <= 0.0) && ((cull != 0) || (area == 0.0))))
  {
    rd_raster_facing(area, x1, py1, ob, x2, py2, og, t, a, b, c, cols, top, bottom, first, last, oa, tints, nrm, m,
                     cam8, sx, sy, vx, vy, vz, tri, depth, value, who);
  }
}

static void rd_raster_tri(int tri, int n_verts, const int32_t *restrict idx, const double *restrict nrm,
                          const double *restrict m, const double *restrict cam8, int cols, int top, int bottom,
                          int cull, const int32_t *restrict tints, const double *restrict sx,
                          const double *restrict sy, const double *restrict ooz, const double *restrict vx,
                          const double *restrict vy, const double *restrict vz, double *restrict depth,
                          double *restrict value, int32_t *restrict who)
{
  const size_t t = (size_t)tri * 3u;
  const int    a = (int)idx[t];
  const int    b = (int)idx[t + 1u];
  const int    c = (int)idx[t + 2u];
  const bool   held = (a >= 0) && (a < n_verts) && (b >= 0) && (b < n_verts) && (c >= 0) && (c < n_verts);
  const double oa = held ? ooz[a] : 0.0;
  const double ob = held ? ooz[b] : 0.0;
  const double og = held ? ooz[c] : 0.0;

  if ((oa != 0.0) && (ob != 0.0) && (og != 0.0))
  {
    rd_raster_ahead(sy, a, b, c, top, bottom, sx, cull, ob, og, t, cols, oa, tints, nrm, m, cam8, vx, vy, vz, tri,
                    depth, value, who);
  }
}

/** Rasterise `n_tris` triangles into `(depth, value, who)` matching `ascii3d.rasterise` (0-ULP). */
void rs_ascii3d_raster(int n_verts, const double *restrict pos, int n_tris,
                       const int32_t *restrict idx, const double *restrict nrm,
                       const double *restrict m, const double *restrict cam8,
                       int cols, int top, int bottom, int cull, const int32_t *restrict tints,
                       double *restrict sx, double *restrict sy, double *restrict ooz,
                       double *restrict vx, double *restrict vy, double *restrict vz,
                       double *restrict depth, double *restrict value, int32_t *restrict who)
{
  const bool   laid = (cols > 0) && (bottom > top) && (n_verts >= 0) && (n_tris >= 0);
  const size_t deep = laid ? (((size_t)bottom - (size_t)top) * (size_t)cols) : 0U;
  const int    tris = laid ? n_tris : 0;

  if (laid)
  {
    (void)memset(depth, 0, deep * sizeof(double));
    (void)memset(value, 0, deep * sizeof(double));
    rd_project(n_verts, pos, m, cam8, sx, sy, ooz, vx, vy, vz);
  }
  if (laid && (who != NULL))
  {
    (void)memset(who, 0, deep * sizeof(int32_t));
  }
  for (int tri = 0; tri < tris; tri++)
  {
    rd_raster_tri(tri, n_verts, idx, nrm, m, cam8, cols, top, bottom, cull, tints, sx, sy, ooz, vx, vy, vz,
                  depth, value, who);
  }
}
