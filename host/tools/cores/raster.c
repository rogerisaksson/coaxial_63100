/** raster.c - C11 3D mesh transform, projection, 2x2 dot-splat, and triangle rasterizer kernels. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_blend.h"

/* The cosine of the board's own z from which a face is its flat top or bottom (engine.py FLAT_Z). */
#define RS_FLAT_Z 0.9
/* A prop's weight over the mesh's ink in a cell they share (raster_braille.py OVER_LEAST..., TINT_GAIN): the least,
 * what its share of the dots adds, the most; and how much over its share a tint weighs. */
#define RS_OVER_LEAST 0.35
#define RS_OVER_SHARE 0.55
#define RS_OVER_MOST  0.88
#define RS_TINT_GAIN  1.6

/* The library's entries, as tools.cores.raster and tools.cores.raster_braille call them. */
void rs_moved(int n, const double *restrict pts, const double *restrict nrm, int nspans,
              const int32_t *restrict spans, const double *restrict turns,
              const double *restrict spots, double *restrict out_p, double *restrict out_n);
void rs_project(int n, const double *restrict pts, const double *restrict m9,
                const double *restrict centre, double distance, double scale, double cx, double cy,
                double aspect, double *restrict sx, double *restrict sy, double *restrict w);
void rs_splat(int n, const double *restrict pos, const uint32_t *restrict materials,
              const double *restrict m9, const double *restrict centre, double distance,
              double scale, double cx, double cy, double aspect, int width, int height,
              uint32_t under_bit, double layer_m, double *restrict best_sc,
              double *restrict best_w, int32_t *restrict best_idx, int32_t *restrict best_ix,
              int32_t *restrict best_iy, double *restrict depth, int32_t *restrict win);
void rs_triangles(int nverts, const double *restrict pos, int ntris, const int32_t *restrict idx,
                  const double *restrict nrm, const double *restrict m9, double distance,
                  double scale, double cx, double cy, double aspect, double lx, double ly,
                  double lz, double sun_min, int width, int first, int last, double *restrict sx,
                  double *restrict sy, double *restrict ooz, double *restrict depth,
                  uint8_t *restrict top, uint8_t *restrict sun);
void rs_braille_prop(const uint8_t *restrict dots, const double *restrict prop_rgb, int is_3d,
                     int mode, const uint8_t *restrict cells, const uint8_t *restrict hits,
                     double *restrict ink, int width, int height);

/** Transform `(n, 3)` vertices and normals by per-part `(turn, spot)` spans in one pass. */
void rs_moved(int n, const double *restrict pts, const double *restrict nrm, int nspans,
              const int32_t *restrict spans, const double *restrict turns,
              const double *restrict spots, double *restrict out_p, double *restrict out_n)
{
  if ((n > 0) && (nspans > 0))
  {
    for (int s = 0; s < nspans; s++)
    {
      const int lo = (int)spans[2 * s];
      const int hi = (int)spans[(2 * s) + 1];
      if ((hi <= lo) || (lo < 0) || (hi > n))
      {
        continue;
      }
      const double *t = &turns[(size_t)s * 9u];
      const double *sp = &spots[(size_t)s * 3u];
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
      for (int i = lo; i < hi; i++)
      {
        const size_t o = (size_t)i * 3u;
        const double px = pts[o];
        const double py = pts[o + 1u];
        const double pz = pts[o + 2u];
        const double nx = nrm[o];
        const double ny = nrm[o + 1u];
        const double nz = nrm[o + 2u];
        out_p[o] = (((px * t0) + (py * t1)) + (pz * t2)) + sx;
        out_p[o + 1u] = (((px * t3) + (py * t4)) + (pz * t5)) + sy;
        out_p[o + 2u] = (((px * t6) + (py * t7)) + (pz * t8)) + sz;
        out_n[o] = ((nx * t0) + (ny * t1)) + (nz * t2);
        out_n[o + 1u] = ((nx * t3) + (ny * t4)) + (nz * t5);
        out_n[o + 2u] = ((nx * t6) + (ny * t7)) + (nz * t8);
      }
    }
  }
}

static void rs_project_small(int n, const double *restrict pts, const double *restrict m9,
                             const double *restrict centre, double distance, double scale,
                             double cx, double cy, double aspect, double *restrict sx,
                             double *restrict sy, double *restrict w)
{
  const double c0 = centre[0];
  const double c1 = centre[1];
  const double c2 = centre[2];
  for (int i = 0; i < n; i++)
  {
    const size_t o = (size_t)i * 3u;
    const double dx = pts[o] - c0;
    const double dy = pts[o + 1u] - c1;
    const double dz0 = pts[o + 2u] - c2;
    const double qx = ((dx * m9[0]) + (dy * m9[1])) + (dz0 * m9[2]);
    const double qy = ((dx * m9[3]) + (dy * m9[4])) + (dz0 * m9[5]);
    const double qz = ((dx * m9[6]) + (dy * m9[7])) + (dz0 * m9[8]);
    const double dz = distance - qz;
    const double safe_dz = (dz != 0.0) ? dz : 1.0;
    const double inv_dz = 1.0 / safe_dz;
    const double wk = (dz != 0.0) ? inv_dz : 0.0;
    const double sw = scale * wk;
    sx[i] = cx + (sw * qx);
    sy[i] = cy - ((sw * aspect) * qy);
    w[i] = wk;
  }
}

/** Project `(n, 3)` world points into screen dot coordinates `(sx, sy, w)`. */
void rs_project(int n, const double *restrict pts, const double *restrict m9,
                const double *restrict centre, double distance, double scale, double cx, double cy,
                double aspect, double *restrict sx, double *restrict sy, double *restrict w)
{
  if (n > 64)
  {
    const double m0 = m9[0];
    const double m1 = m9[1];
    const double m2 = m9[2];
    const double m3 = m9[3];
    const double m4 = m9[4];
    const double m5 = m9[5];
    const double m6 = m9[6];
    const double m7 = m9[7];
    const double m8 = m9[8];
    const double cr0 = ((centre[0] * m0) + (centre[1] * m1)) + (centre[2] * m2);
    const double cr1 = ((centre[0] * m3) + (centre[1] * m4)) + (centre[2] * m5);
    const double cr2 = ((centre[0] * m6) + (centre[1] * m7)) + (centre[2] * m8);
    for (int i = 0; i < n; i++)
    {
      const size_t o = (size_t)i * 3u;
      const double px = pts[o];
      const double py = pts[o + 1u];
      const double pz = pts[o + 2u];
      const double qx = (((px * m0) + (py * m1)) + (pz * m2)) - cr0;
      const double qy = (((px * m3) + (py * m4)) + (pz * m5)) - cr1;
      const double qz = (((px * m6) + (py * m7)) + (pz * m8)) - cr2;
      const double dz = distance - qz;
      const double safe_dz = (dz != 0.0) ? dz : 1.0;
      const double inv_dz = 1.0 / safe_dz;
      const double wk = (dz != 0.0) ? inv_dz : 0.0;
      const double sw = scale * wk;
      sx[i] = cx + (sw * qx);
      sy[i] = cy - ((sw * aspect) * qy);
      w[i] = wk;
    }
  }
  else if (n > 0)
  {
    rs_project_small(n, pts, m9, centre, distance, scale, cx, cy, aspect, sx, sy, w);
  }
  else
  {
    /* Zero points: nothing to project. */
  }
}

static void rs_splat_bin_pts(int n, const double *restrict pos, const uint32_t *restrict materials,
                             const double *restrict m9, const double *restrict centre,
                             double distance, double scale, double cx, double cy, double aspect,
                             int width, int height, uint32_t under_bit, double layer_m,
                             double *restrict best_sc, double *restrict best_w,
                             int32_t *restrict best_idx, int32_t *restrict best_ix,
                             int32_t *restrict best_iy)
{
  const double cr0 = ((centre[0] * m9[0]) + (centre[1] * m9[1])) + (centre[2] * m9[2]);
  const double cr1 = ((centre[0] * m9[3]) + (centre[1] * m9[4])) + (centre[2] * m9[5]);
  const double cr2 = ((centre[0] * m9[6]) + (centre[1] * m9[7])) + (centre[2] * m9[8]);
  const bool   large = n > 64;
  for (int k = 0; k < n; k++)
  {
    const size_t o = (size_t)k * 3u;
    const double dx = pos[o] - centre[0];
    const double dy = pos[o + 1u] - centre[1];
    const double dz0 = pos[o + 2u] - centre[2];
    const double qx = large ? ((((pos[o] * m9[0]) + (pos[o + 1u] * m9[1])) + (pos[o + 2u] * m9[2])) - cr0)
                            : (((dx * m9[0]) + (dy * m9[1])) + (dz0 * m9[2]));
    const double qy = large ? ((((pos[o] * m9[3]) + (pos[o + 1u] * m9[4])) + (pos[o + 2u] * m9[5])) - cr1)
                            : (((dx * m9[3]) + (dy * m9[4])) + (dz0 * m9[5]));
    const double qz = large ? ((((pos[o] * m9[6]) + (pos[o + 1u] * m9[7])) + (pos[o + 2u] * m9[8])) - cr2)
                            : (((dx * m9[6]) + (dy * m9[7])) + (dz0 * m9[8]));
    const double dz = distance - qz;
    const double wk = (dz != 0.0) ? (1.0 / dz) : 0.0;
    if (!(wk > 0.0))
    {
      continue;
    }
    const double  sw = scale * wk;
    const double  sx_raw = cx + (sw * qx);
    const double  sy_raw = cy - ((sw * aspect) * qy);
    const double  sx_clp = (!(sx_raw >= -2.0)) ? -2.0 : ((sx_raw > (double)width) ? (double)width : sx_raw);
    const double  sy_clp = (!(sy_raw >= -2.0)) ? -2.0 : ((sy_raw > (double)height) ? (double)height : sy_raw);
    const int32_t ix = (int32_t)rint(sx_clp);
    const int32_t iy = (int32_t)rint(sy_clp);
    if ((ix < -1) || (ix >= width) || (iy < -1) || (iy >= height))
    {
      continue;
    }
    const int    cell = (((int)iy + 1) * (width + 1)) + ((int)ix + 1);
    const double under = ((materials[k] & under_bit) != 0u) ? 1.0 : 0.0;
    const double sc = wk / (1.0 + ((layer_m * wk) * under));
    if ((best_idx[cell] < 0) || (sc >= best_sc[cell]))
    {
      best_sc[cell] = sc;
      best_w[cell] = wk;
      best_idx[cell] = (int32_t)k;
      best_ix[cell] = ix;
      best_iy[cell] = iy;
    }
  }
}

static void rs_splat_emit(int ncells, int width, int height, double *restrict best_w,
                          int32_t *restrict best_idx, int32_t *restrict best_ix,
                          int32_t *restrict best_iy, double *restrict depth, int32_t *restrict win)
{
  int ntop = 0;
  for (int c = 0; c < ncells; c++)
  {
    if (best_idx[c] >= 0)
    {
      best_idx[ntop] = best_idx[c];
      best_w[ntop] = best_w[c];
      best_ix[ntop] = best_ix[c];
      best_iy[ntop] = best_iy[c];
      ntop++;
    }
  }
  for (int pass = 0; pass < 4; pass++)
  {
    const uint32_t up = (uint32_t)pass;
    const uint32_t dx_u = up & 1u;
    const uint32_t dy_u = up >> 1u;
    const int      dx = (int)dx_u;
    const int      dy = (int)dy_u;
    for (int t = 0; t < ntop; t++)
    {
      const int x = (int)best_ix[t] + dx;
      const int y = (int)best_iy[t] + dy;
      if ((x >= 0) && (x < width) && (y >= 0) && (y < height))
      {
        const size_t pix = ((size_t)y * (size_t)width) + (size_t)x;
        depth[pix] = best_w[t];
        win[pix] = best_idx[t];
      }
    }
  }
}

/** Single-pass O(N) z-buffered 2x2 dot splat matching `lit.splat` without O(N log N) sorting. */
void rs_splat(int n, const double *restrict pos, const uint32_t *restrict materials,
              const double *restrict m9, const double *restrict centre, double distance,
              double scale, double cx, double cy, double aspect, int width, int height,
              uint32_t under_bit, double layer_m, double *restrict best_sc,
              double *restrict best_w, int32_t *restrict best_idx, int32_t *restrict best_ix,
              int32_t *restrict best_iy, double *restrict depth, int32_t *restrict win)
{
  /* The padded cells are counted, and a cell placed, in an `int`: a frame of more is refused. */
  if ((width > 0) && (height > 0) && ((((int64_t)width + 1) * ((int64_t)height + 1)) <= (int64_t)INT32_MAX))
  {
    const int    ncells = (height + 1) * (width + 1);
    const size_t npix = (size_t)width * (size_t)height;
    for (int c = 0; c < ncells; c++)
    {
      best_idx[c] = -1;
    }
    (void)memset(depth, 0, npix * sizeof(double));
    for (size_t p = 0u; p < npix; p++)
    {
      win[p] = -1;
    }
    if (n > 0)
    {
      rs_splat_bin_pts(n, pos, materials, m9, centre, distance, scale, cx, cy, aspect, width,
                       height, under_bit, layer_m, best_sc, best_w, best_idx, best_ix, best_iy);
      rs_splat_emit(ncells, width, height, best_w, best_idx, best_ix, best_iy, depth, win);
    }
  }
}

static void rs_project_solid(int nverts, const double *restrict pos, const double *restrict m9,
                             double distance, double scale, double cx, double cy, double aspect,
                             double *restrict sx, double *restrict sy, double *restrict ooz)
{
  const double m0 = m9[0];
  const double m1 = m9[1];
  const double m2 = m9[2];
  const double m3 = m9[3];
  const double m4 = m9[4];
  const double m5 = m9[5];
  const double m6 = m9[6];
  const double m7 = m9[7];
  const double m8 = m9[8];
  for (int i = 0; i < nverts; i++)
  {
    const size_t o = (size_t)i * 3u;
    const double x = pos[o];
    const double y = pos[o + 1u];
    const double z = pos[o + 2u];
    const double tx = ((m0 * x) + (m1 * y)) + (m2 * z);
    const double ty = ((m3 * x) + (m4 * y)) + (m5 * z);
    const double tz = ((m6 * x) + (m7 * y)) + (m8 * z);
    const double dz = distance - tz;
    const double safe_dz = (fabs(dz) > 1e-9) ? dz : ((dz >= 0.0) ? 1e-9 : -1e-9);
    const double w = 1.0 / safe_dz;
    sx[i] = cx + ((scale * w) * tx);
    sy[i] = cy - (((scale * aspect) * w) * ty);
    ooz[i] = w;
  }
}

static inline void rs_scan_row(int py, int lo_x, int hi_x, double y1, double y2, double x1,
                               double x2, double e0x, double e0y, double e1x, double e1y,
                               double inv, double oa, double ob, double og, uint8_t flat,
                               uint8_t lit, int width, int first, double *restrict depth,
                               uint8_t *restrict top, uint8_t *restrict sun)
{
  const size_t row = ((size_t)py - (size_t)first) * (size_t)width;
  const double r0 = e0x * ((double)py - y1);
  const double r1 = e1x * ((double)py - y2);
  bool         inside = false;
  for (int px = lo_x; px <= hi_x; px++)
  {
    const double w0 = (r0 - (e0y * ((double)px - x1))) * inv;
    const double w1 = (r1 - (e1y * ((double)px - x2))) * inv;
    const double w2 = (1.0 - w0) - w1;
    if ((w0 < 0.0) || (w1 < 0.0) || (w2 < 0.0))
    {
      if (inside)
      {
        break;
      }
      continue;
    }
    inside = true;
    const double here = ((w0 * oa) + (w1 * ob)) + (w2 * og);
    const size_t at = row + (size_t)px;
    if (here > depth[at])
    {
      depth[at] = here;
      top[at] = flat;
      sun[at] = lit;
    }
  }
}

/* The least and the most of three. */
static inline double rs_least3(double a, double b, double c)
{
  return (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c);
}

static inline double rs_most3(double a, double b, double c)
{
  return (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
}

static void rs_scan_triangle(double x0, double y0, double x1, double y1, double x2, double y2,
                             double oa, double ob, double og, double area, uint8_t flat,
                             uint8_t lit, int width, int first, int last, double *restrict depth,
                             uint8_t *restrict top, uint8_t *restrict sun)
{
  if ((isfinite((((((x0 + y0) + x1) + y1) + x2) + y2) + area) != 0) && (area > 0.0))
  {
    const double w_lim = (double)width;
    const double y_lo_lim = (double)first - 2.0;
    const double y_hi_lim = (double)last;
    const double min_x = rs_least3(x0, x1, x2);
    const double max_x = rs_most3(x0, x1, x2);
    const double min_y = rs_least3(y0, y1, y2);
    const double max_y = rs_most3(y0, y1, y2);
    const double cx_max = (max_x < -2.0) ? -2.0 : ((max_x > w_lim) ? w_lim : max_x);
    const double cy_max = (max_y < y_lo_lim) ? y_lo_lim : ((max_y > y_hi_lim) ? y_hi_lim : max_y);
    const int    lo_x = (min_x <= 0.0) ? 0 : ((min_x >= w_lim) ? width : (int)min_x);
    const int    rx_hi = (int)cx_max + 1;
    const int    hi_x = (rx_hi < width) ? rx_hi : (width - 1);
    const int    lo_y = (min_y <= (double)first) ? first : ((min_y >= y_hi_lim) ? last : (int)min_y);
    const int    ry_hi = (int)cy_max + 1;
    const int    hi_y = (ry_hi < last) ? ry_hi : (last - 1);
    if ((hi_x >= lo_x) && (hi_y >= lo_y))
    {
      const double inv = 1.0 / area;
      const double e0x = x2 - x1;
      const double e0y = y2 - y1;
      const double e1x = x0 - x2;
      const double e1y = y0 - y2;
      for (int py = lo_y; py <= hi_y; py++)
      {
        rs_scan_row(py, lo_x, hi_x, y1, y2, x1, x2, e0x, e0y, e1x, e1y, inv, oa, ob, og, flat, lit,
                    width, first, depth, top, sun);
      }
    }
  }
}

static inline void rs_tri_one(int t, int nverts, const int32_t *restrict idx,
                              const double *restrict nrm, const double *restrict m9, double lx,
                              double ly, double lz, double sun_min, int width, int first, int last,
                              const double *restrict sx, const double *restrict sy,
                              const double *restrict ooz, double *restrict depth,
                              uint8_t *restrict top, uint8_t *restrict sun)
{
  const size_t to = (size_t)t * 3u;
  const int    a = (int)idx[to];
  const int    b = (int)idx[to + 1u];
  const int    c = (int)idx[to + 2u];
  if ((a >= 0) && (a < nverts) && (b >= 0) && (b < nverts) && (c >= 0) && (c < nverts))
  {
    const double bx = nrm[to];
    const double by = nrm[to + 1u];
    const double bz = nrm[to + 2u];
    double       nx = ((m9[0] * bx) + (m9[1] * by)) + (m9[2] * bz);
    double       ny = ((m9[3] * bx) + (m9[4] * by)) + (m9[5] * bz);
    double       nz = ((m9[6] * bx) + (m9[7] * by)) + (m9[8] * bz);
    if (nz < 0.0)
    {
      nx = -nx;
      ny = -ny;
      nz = -nz;
    }
    const uint8_t lit = ((bz > 0.0) && ((((nx * lx) + (ny * ly)) + (nz * lz)) > sun_min)) ? 1u : 0u;
    const uint8_t flat = ((bz > RS_FLAT_Z) || (bz < -RS_FLAT_Z)) ? 1u : 0u;
    const double  x0 = sx[a];
    const double  y0 = sy[a];
    const double  x1 = sx[b];
    const double  y1 = sy[b];
    const double  x2 = sx[c];
    const double  y2 = sy[c];
    const double  area = ((x1 - x0) * (y2 - y0)) - ((y1 - y0) * (x2 - x0));
    if (area < 0.0)
    {
      rs_scan_triangle(x0, y0, x2, y2, x1, y1, ooz[a], ooz[c], ooz[b], -area, flat, lit, width,
                       first, last, depth, top, sun);
    }
    else if (area > 0.0)
    {
      rs_scan_triangle(x0, y0, x1, y1, x2, y2, ooz[a], ooz[b], ooz[c], area, flat, lit, width,
                       first, last, depth, top, sun);
    }
    else
    {
      /* Zero-area triangle: nothing to scan. */
    }
  }
}

/** Rasterize indexed triangles onto `[first, last)` rows matching `engine.raster` bit-for-bit. */
void rs_triangles(int nverts, const double *restrict pos, int ntris, const int32_t *restrict idx,
                  const double *restrict nrm, const double *restrict m9, double distance,
                  double scale, double cx, double cy, double aspect, double lx, double ly,
                  double lz, double sun_min, int width, int first, int last, double *restrict sx,
                  double *restrict sy, double *restrict ooz, double *restrict depth,
                  uint8_t *restrict top, uint8_t *restrict sun)
{
  const int rows = last - first;
  if ((width > 0) && (rows > 0))
  {
    const size_t npix = (size_t)width * (size_t)rows;
    (void)memset(depth, 0, npix * sizeof(double));
    (void)memset(top, 0, npix);
    (void)memset(sun, 0, npix);
    if ((nverts > 0) && (ntris > 0))
    {
      rs_project_solid(nverts, pos, m9, distance, scale, cx, cy, aspect, sx, sy, ooz);
      for (int t = 0; t < ntris; t++)
      {
        rs_tri_one(t, nverts, idx, nrm, m9, lx, ly, lz, sun_min, width, first, last, sx, sy, ooz,
                   depth, top, sun);
      }
    }
  }
}

/* Whether a dot of `span` columns is lit, four rows `fine_w` apart from `r0`: 0 none. */
static inline uint8_t rs_prop_blk(const uint8_t *restrict r0, size_t fine_w, int span)
{
  const uint8_t *r1 = &r0[fine_w];
  const uint8_t *r2 = &r1[fine_w];
  const uint8_t *r3 = &r2[fine_w];
  uint8_t        blk = 0u;
  for (int k = 0; k < span; k++)
  {
    blk = (uint8_t)(blk | r0[k] | r1[k] | r2[k] | r3[k]);
  }
  return blk;
}

/* How many of a cell's dots, two by four from `r0`, `fine_w` to a row, a prop lights. */
static inline int rs_prop_lit(const uint8_t *restrict r0, size_t fine_w)
{
  const uint8_t *r1 = &r0[fine_w];
  const uint8_t *r2 = &r1[fine_w];
  const uint8_t *r3 = &r2[fine_w];
  return ((r0[0] != 0u) ? 1 : 0) + ((r0[1] != 0u) ? 1 : 0) + ((r1[0] != 0u) ? 1 : 0) + ((r1[1] != 0u) ? 1 : 0)
         + ((r2[0] != 0u) ? 1 : 0) + ((r2[1] != 0u) ? 1 : 0) + ((r3[0] != 0u) ? 1 : 0) + ((r3[1] != 0u) ? 1 : 0);
}

/* What share of a cell's dots, the bits of `cb`, a prop's `pn` are. */
static inline double rs_prop_share(uint8_t cb, int pn)
{
  static const uint8_t RS_POP4[16] = {0u, 1u, 1u, 2u, 1u, 2u, 2u, 3u, 1u, 2u, 2u, 3u, 2u, 3u, 3u, 4u};
  const int            pop = (int)RS_POP4[(uint32_t)cb & 15u] + (int)RS_POP4[(uint32_t)cb >> 4u];
  return (double)pn / (double)((pop > 0) ? pop : 1);
}

/* `w` of the colour `src` in `dst`. */
static inline void rs_prop_mix(double w, const double *restrict src, double *restrict dst)
{
  dst[0] = rs_fma(w, src[0] - dst[0], dst[0]);
  dst[1] = rs_fma(w, src[1] - dst[1], dst[1]);
  dst[2] = rs_fma(w, src[2] - dst[2], dst[2]);
}

static inline void rs_prop_cell(int mode, uint8_t cb, uint8_t hit_i, int pn,
                                const double *restrict src, double *restrict dst)
{
  if (pn == 0)
  {
    /* None of the prop's dots here: the cell stands. */
  }
  else if (mode == 1)
  {
    const double sh = rs_prop_share(cb, pn) * RS_TINT_GAIN;
    const double s16 = (sh < 1.0) ? sh : 1.0;
    rs_prop_mix((hit_i == 0u) ? 1.0 : s16, src, dst);
  }
  else if (mode == 4)
  {
    if (hit_i == 0u)
    {
      double mx = (dst[0] > dst[1]) ? dst[0] : dst[1];
      mx = (dst[2] > mx) ? dst[2] : mx;
      const double blend_sh = RS_OVER_LEAST + (RS_OVER_SHARE * rs_prop_share(cb, pn));
      const double wb = (blend_sh < RS_OVER_MOST) ? blend_sh : RS_OVER_MOST;
      rs_prop_mix((mx > 1.0) ? wb : 1.0, src, dst);
    }
  }
  else if ((mode == 2) || (hit_i == 0u))
  {
    dst[0] = src[0];
    dst[1] = src[1];
    dst[2] = src[2];
  }
  else
  {
    /* Normal mode on a lit mesh cell keeps the mesh ink. */
  }
}

/** Composite one bool Braille prop layer (`mode`: 0 normal, 1 over, 2 ALONE, 4 BLEND) into `ink`. */
void rs_braille_prop(const uint8_t *restrict dots, const double *restrict prop_rgb, int is_3d,
                     int mode, const uint8_t *restrict cells, const uint8_t *restrict hits,
                     double *restrict ink, int width, int height)
{
  if ((width > 0) && (height > 0))
  {
    const size_t fine_w = (size_t)width * 2u;
    const size_t stride3 = (is_3d != 0) ? 3u : 0u;
    for (int cy = 0; cy < height; cy++)
    {
      const uint8_t *restrict r0 = &dots[((size_t)cy * 4u) * fine_w];
      const size_t            row_off = (size_t)cy * (size_t)width;
      for (int cx0 = 0; cx0 < width; cx0 += 16)
      {
        const int end = ((cx0 + 16) < width) ? (cx0 + 16) : width;
        if (rs_prop_blk(&r0[(size_t)cx0 * 2u], fine_w, (end - cx0) * 2) == 0u)
        {
          continue;
        }
        for (int cx = cx0; cx < end; cx++)
        {
          const size_t idx = row_off + (size_t)cx;
          const int    pn = rs_prop_lit(&r0[(size_t)cx * 2u], fine_w);
          rs_prop_cell(mode, cells[idx], hits[idx], pn, &prop_rgb[idx * stride3], &ink[idx * 3u]);
        }
      }
    }
  }
}
