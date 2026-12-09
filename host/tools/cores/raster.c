/** raster.c - C11 3D mesh transform, projection, 2x2 dot-splat, and triangle rasterizer kernels. */
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/** Transform `(n, 3)` vertices and normals by per-part `(turn, spot)` spans in one pass. */
void rs_moved(int n, const double *restrict pts, const double *restrict nrm, int nspans,
              const int32_t *restrict spans, const double *restrict turns,
              const double *restrict spots, double *restrict out_p, double *restrict out_n)
{
  if (n <= 0 || nspans <= 0)
  {
    return;
  }
  for (int s = 0; s < nspans; s++)
  {
    const int lo = (int)spans[2 * s];
    const int hi = (int)spans[2 * s + 1];
    if (hi <= lo || lo < 0 || hi > n)
    {
      continue;
    }
    const double *t = turns + 9 * s;
    const double *sp = spots + 3 * s;
    const double  t0 = t[0], t1 = t[1], t2 = t[2];
    const double  t3 = t[3], t4 = t[4], t5 = t[5];
    const double  t6 = t[6], t7 = t[7], t8 = t[8];
    const double  sx = sp[0], sy = sp[1], sz = sp[2];

    for (int i = lo; i < hi; i++)
    {
      const size_t o = (size_t)i * 3u;
      const double px = pts[o], py = pts[o + 1u], pz = pts[o + 2u];
      const double nx = nrm[o], ny = nrm[o + 1u], nz = nrm[o + 2u];

      out_p[o] = ((px * t0 + py * t1) + pz * t2) + sx;
      out_p[o + 1u] = ((px * t3 + py * t4) + pz * t5) + sy;
      out_p[o + 2u] = ((px * t6 + py * t7) + pz * t8) + sz;
      out_n[o] = (nx * t0 + ny * t1) + nz * t2;
      out_n[o + 1u] = (nx * t3 + ny * t4) + nz * t5;
      out_n[o + 2u] = (nx * t6 + ny * t7) + nz * t8;
    }
  }
}

/** Project `(n, 3)` world points into screen dot coordinates `(sx, sy, w)`. */
void rs_project(int n, const double *restrict pts, const double *restrict m9,
                const double *restrict centre, double distance, double scale, double cx, double cy,
                double aspect, double *restrict sx, double *restrict sy, double *restrict w)
{
  if (n <= 0)
  {
    return;
  }
  const double m0 = m9[0], m1 = m9[1], m2 = m9[2];
  const double m3 = m9[3], m4 = m9[4], m5 = m9[5];
  const double m6 = m9[6], m7 = m9[7], m8 = m9[8];
  const double c0 = centre[0], c1 = centre[1], c2 = centre[2];
  const double cr0 = (c0 * m0 + c1 * m1) + c2 * m2;
  const double cr1 = (c0 * m3 + c1 * m4) + c2 * m5;
  const double cr2 = (c0 * m6 + c1 * m7) + c2 * m8;
  if (n > 64)
  {
    for (int i = 0; i < n; i++)
    {
      const size_t o = (size_t)i * 3u;
      const double px = pts[o], py = pts[o + 1u], pz = pts[o + 2u];
      const double qx = ((px * m0 + py * m1) + pz * m2) - cr0;
      const double qy = ((px * m3 + py * m4) + pz * m5) - cr1;
      const double qz = ((px * m6 + py * m7) + pz * m8) - cr2;
      const double dz = distance - qz;
      const double safe_dz = (dz != 0.0) ? dz : 1.0;
      const double inv_dz = 1.0 / safe_dz;
      const double wk = (dz != 0.0) ? inv_dz : 0.0;
      const double sw = scale * wk;
      sx[i] = cx + sw * qx;
      sy[i] = cy - sw * aspect * qy;
      w[i] = wk;
    }
  }
  else
  {
    for (int i = 0; i < n; i++)
    {
      const size_t o = (size_t)i * 3u;
      const double dx = pts[o] - c0, dy = pts[o + 1u] - c1, dz0 = pts[o + 2u] - c2;
      const double qx = (dx * m0 + dy * m1) + dz0 * m2;
      const double qy = (dx * m3 + dy * m4) + dz0 * m5;
      const double qz = (dx * m6 + dy * m7) + dz0 * m8;
      const double dz = distance - qz;
      const double safe_dz = (dz != 0.0) ? dz : 1.0;
      const double inv_dz = 1.0 / safe_dz;
      const double wk = (dz != 0.0) ? inv_dz : 0.0;
      const double sw = scale * wk;
      sx[i] = cx + sw * qx;
      sy[i] = cy - sw * aspect * qy;
      w[i] = wk;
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
  if (width <= 0 || height <= 0)
  {
    return;
  }
  const int    stride = width + 1;
  const int    ncells = (height + 1) * stride;
  const size_t npix = (size_t)width * (size_t)height;

  for (int c = 0; c < ncells; c++)
  {
    best_idx[c] = -1;
  }
  memset(depth, 0, npix * sizeof(double));
  for (size_t p = 0; p < npix; p++)
  {
    win[p] = -1;
  }
  if (n <= 0)
  {
    return;
  }

  const double m0 = m9[0], m1 = m9[1], m2 = m9[2];
  const double m3 = m9[3], m4 = m9[4], m5 = m9[5];
  const double m6 = m9[6], m7 = m9[7], m8 = m9[8];
  const double c0 = centre[0], c1 = centre[1], c2 = centre[2];
  const double cr0 = (c0 * m0 + c1 * m1) + c2 * m2;
  const double cr1 = (c0 * m3 + c1 * m4) + c2 * m5;
  const double cr2 = (c0 * m6 + c1 * m7) + c2 * m8;
  const double w_max = (double)width;
  const double h_max = (double)height;
  const int    large = (n > 64);

  for (int k = 0; k < n; k++)
  {
    const size_t o = (size_t)k * 3u;
    double       qx, qy, qz;
    if (large)
    {
      const double px = pos[o], py = pos[o + 1u], pz = pos[o + 2u];
      qx = ((px * m0 + py * m1) + pz * m2) - cr0;
      qy = ((px * m3 + py * m4) + pz * m5) - cr1;
      qz = ((px * m6 + py * m7) + pz * m8) - cr2;
    }
    else
    {
      const double dx = pos[o] - c0, dy = pos[o + 1u] - c1, dz0 = pos[o + 2u] - c2;
      qx = (dx * m0 + dy * m1) + dz0 * m2;
      qy = (dx * m3 + dy * m4) + dz0 * m5;
      qz = (dx * m6 + dy * m7) + dz0 * m8;
    }
    const double dz = distance - qz;
    const double wk = (dz != 0.0) ? (1.0 / dz) : 0.0;
    if (!(wk > 0.0))
    {
      continue;
    }
    const double  sw = scale * wk;
    const double  sx_raw = cx + sw * qx;
    const double  sy_raw = cy - sw * aspect * qy;
    const double  sx_clp = (sx_raw < -2.0) ? -2.0 : ((sx_raw > w_max) ? w_max : sx_raw);
    const double  sy_clp = (sy_raw < -2.0) ? -2.0 : ((sy_raw > h_max) ? h_max : sy_raw);
    const int32_t ix = (int32_t)rint(sx_clp);
    const int32_t iy = (int32_t)rint(sy_clp);
    if (ix < -1 || ix >= width || iy < -1 || iy >= height)
    {
      continue;
    }
    const int    cell = ((int)iy + 1) * stride + ((int)ix + 1);
    const double under = ((materials[k] & under_bit) != 0u) ? 1.0 : 0.0;
    const double sc = wk / (1.0 + layer_m * wk * under);
    if (best_idx[cell] < 0 || sc >= best_sc[cell])
    {
      best_sc[cell] = sc;
      best_w[cell] = wk;
      best_idx[cell] = (int32_t)k;
      best_ix[cell] = ix;
      best_iy[cell] = iy;
    }
  }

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
    const int dx = pass & 1;
    const int dy = pass >> 1;
    for (int t = 0; t < ntop; t++)
    {
      const int x = (int)best_ix[t] + dx;
      const int y = (int)best_iy[t] + dy;
      if (x >= 0 && x < width && y >= 0 && y < height)
      {
        const size_t pix = (size_t)y * (size_t)width + (size_t)x;
        depth[pix] = best_w[t];
        win[pix] = best_idx[t];
      }
    }
  }
}

static void rs_project_solid(int nverts, const double *restrict pos, const double *restrict m9,
                             double distance, double scale, double cx, double cy, double aspect,
                             double *restrict sx, double *restrict sy, double *restrict ooz)
{
  const double m0 = m9[0], m1 = m9[1], m2 = m9[2];
  const double m3 = m9[3], m4 = m9[4], m5 = m9[5];
  const double m6 = m9[6], m7 = m9[7], m8 = m9[8];
  for (int i = 0; i < nverts; i++)
  {
    const size_t o = (size_t)i * 3u;
    const double x = pos[o], y = pos[o + 1u], z = pos[o + 2u];
    const double tx = (m0 * x + m1 * y) + m2 * z;
    const double ty = (m3 * x + m4 * y) + m5 * z;
    const double tz = (m6 * x + m7 * y) + m8 * z;
    const double w = 1.0 / (distance - tz);
    sx[i] = cx + (scale * w) * tx;
    sy[i] = cy - ((scale * aspect) * w) * ty;
    ooz[i] = w;
  }
}

static void rs_scan_triangle(double x0, double y0, double x1, double y1, double x2, double y2,
                             double oa, double ob, double og, double area, uint8_t flat,
                             uint8_t lit, int width, int first, int last, double *restrict depth,
                             uint8_t *restrict top, uint8_t *restrict sun)
{
  const double w_lim = (double)width;
  const double y_lo_lim = (double)first - 2.0;
  const double y_hi_lim = (double)last;
  const double min_x = (x0 < x1) ? ((x0 < x2) ? x0 : x2) : ((x1 < x2) ? x1 : x2);
  const double max_x = (x0 > x1) ? ((x0 > x2) ? x0 : x2) : ((x1 > x2) ? x1 : x2);
  const double min_y = (y0 < y1) ? ((y0 < y2) ? y0 : y2) : ((y1 < y2) ? y1 : y2);
  const double max_y = (y0 > y1) ? ((y0 > y2) ? y0 : y2) : ((y1 > y2) ? y1 : y2);
  const double cx_max = (max_x < -2.0) ? -2.0 : ((max_x > w_lim) ? w_lim : max_x);
  const double cy_max = (max_y < y_lo_lim) ? y_lo_lim : ((max_y > y_hi_lim) ? y_hi_lim : max_y);
  const int    lo_x = (min_x <= 0.0) ? 0 : ((min_x >= w_lim) ? width : (int)min_x);
  const int    rx_hi = (int)cx_max + 1;
  const int    hi_x = (rx_hi < width) ? rx_hi : (width - 1);
  const int    lo_y = (min_y <= (double)first) ? first : ((min_y >= y_hi_lim) ? last : (int)min_y);
  const int    ry_hi = (int)cy_max + 1;
  const int    hi_y = (ry_hi < last) ? ry_hi : (last - 1);
  if (hi_x < lo_x || hi_y < lo_y)
  {
    return;
  }
  const double inv = 1.0 / area;
  const double e0x = x2 - x1, e0y = y2 - y1;
  const double e1x = x0 - x2, e1y = y0 - y2;
  for (int py = lo_y; py <= hi_y; py++)
  {
    const size_t row = (size_t)(py - first) * (size_t)width;
    const double r0 = e0x * ((double)py - y1);
    const double r1 = e1x * ((double)py - y2);
    int          inside = 0;
    for (int px = lo_x; px <= hi_x; px++)
    {
      const double w0 = (r0 - e0y * ((double)px - x1)) * inv;
      const double w1 = (r1 - e1y * ((double)px - x2)) * inv;
      const double w2 = (1.0 - w0) - w1;
      if (w0 < 0.0 || w1 < 0.0 || w2 < 0.0)
      {
        if (inside)
        {
          break;
        }
        continue;
      }
      inside = 1;
      const double here = (w0 * oa + w1 * ob) + w2 * og;
      const size_t at = row + (size_t)px;
      if (here > depth[at])
      {
        depth[at] = here;
        top[at] = flat;
        sun[at] = lit;
      }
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
  if (width <= 0 || rows <= 0)
  {
    return;
  }
  const size_t npix = (size_t)width * (size_t)rows;
  memset(depth, 0, npix * sizeof(double));
  memset(top, 0, npix);
  memset(sun, 0, npix);
  if (nverts <= 0 || ntris <= 0)
  {
    return;
  }
  rs_project_solid(nverts, pos, m9, distance, scale, cx, cy, aspect, sx, sy, ooz);

  const double m0 = m9[0], m1 = m9[1], m2 = m9[2];
  const double m3 = m9[3], m4 = m9[4], m5 = m9[5];
  const double m6 = m9[6], m7 = m9[7], m8 = m9[8];
  for (int t = 0; t < ntris; t++)
  {
    const size_t to = (size_t)t * 3u;
    const int    a = (int)idx[to], b = (int)idx[to + 1u], c = (int)idx[to + 2u];
    const double bx = nrm[to], by = nrm[to + 1u], bz = nrm[to + 2u];
    double       nx = (m0 * bx + m1 * by) + m2 * bz;
    double       ny = (m3 * bx + m4 * by) + m5 * bz;
    double       nz = (m6 * bx + m7 * by) + m8 * bz;
    if (nz < 0.0)
    {
      nx = -nx;
      ny = -ny;
      nz = -nz;
    }
    const uint8_t lit = ((bz > 0.0) && (((nx * lx + ny * ly) + nz * lz) > sun_min)) ? 1u : 0u;
    const uint8_t flat = ((bz > 0.9) || (bz < -0.9)) ? 1u : 0u;
    double        x0 = sx[a], y0 = sy[a], x1 = sx[b], y1 = sy[b], x2 = sx[c], y2 = sy[c];
    double        area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
    if (area == 0.0)
    {
      continue;
    }
    double oa = ooz[a], ob = ooz[b], og = ooz[c];
    if (area < 0.0)
    {
      rs_scan_triangle(x0, y0, x2, y2, x1, y1, oa, og, ob, -area, flat, lit, width, first, last,
                       depth, top, sun);
    }
    else
    {
      rs_scan_triangle(x0, y0, x1, y1, x2, y2, oa, ob, og, area, flat, lit, width, first, last,
                       depth, top, sun);
    }
  }
}

static const uint8_t RS_POP4[16] = {0u, 1u, 1u, 2u, 1u, 2u, 2u, 3u,
                                    1u, 2u, 2u, 3u, 2u, 3u, 3u, 4u};

static inline double rs_fma(double a, double b, double c)
{
#if defined(__FMA__) || defined(__ARM_FEATURE_FMA)
  return fma(a, b, c);
#else
  return a * b + c;
#endif
}

static inline uint8_t rs_prop_blk(const uint8_t *restrict dots, size_t o0, size_t o1, size_t o2,
                                  size_t o3, size_t xb, int span)
{
  uint8_t blk = 0u;
  for (int k = 0; k < span; k++)
  {
    blk |= (uint8_t)(dots[o0 + xb + (size_t)k] | dots[o1 + xb + (size_t)k] |
                     dots[o2 + xb + (size_t)k] | dots[o3 + xb + (size_t)k]);
  }
  return blk;
}

/** Composite one bool Braille prop layer (`mode`: 0 normal, 1 over, 2 ALONE, 4 BLEND) into `ink`. */
void rs_braille_prop(const uint8_t *restrict dots, const double *restrict prop_rgb, int is_3d,
                     int mode, const uint8_t *restrict cells, const uint8_t *restrict hits,
                     double *restrict ink, int width, int height)
{
  const size_t fine_w = (size_t)width * 2u;
  const size_t stride3 = is_3d ? 3u : 0u;
  for (int cy = 0; cy < height; cy++)
  {
    const size_t o0 = (size_t)cy * 4u * fine_w;
    const size_t o1 = o0 + fine_w, o2 = o1 + fine_w, o3 = o2 + fine_w;
    const size_t row_off = (size_t)cy * (size_t)width;
    for (int cx0 = 0; cx0 < width; cx0 += 16)
    {
      const int end = (cx0 + 16 < width) ? (cx0 + 16) : width;
      if (rs_prop_blk(dots, o0, o1, o2, o3, (size_t)cx0 * 2u, (end - cx0) * 2) == 0u)
      {
        continue;
      }
      for (int cx = cx0; cx < end; cx++)
      {
        const size_t x0 = (size_t)cx * 2u;
        const int    pn = (dots[o0 + x0] != 0u) + (dots[o0 + x0 + 1u] != 0u) +
                          (dots[o1 + x0] != 0u) + (dots[o1 + x0 + 1u] != 0u) +
                          (dots[o2 + x0] != 0u) + (dots[o2 + x0 + 1u] != 0u) +
                          (dots[o3 + x0] != 0u) + (dots[o3 + x0 + 1u] != 0u);
        if (pn == 0)
        {
          continue;
        }
        const size_t  idx = row_off + (size_t)cx;
        double       *dst = ink + idx * 3u;
        const double *src = prop_rgb + idx * stride3;
        if (mode == 1)
        {
          const uint8_t cb = cells[idx];
          const int     pop = (int)RS_POP4[cb & 15u] + (int)RS_POP4[cb >> 4u];
          const double  sh = (double)pn / (double)(pop > 0 ? pop : 1);
          const double  s16 = (sh * 1.6 < 1.0) ? (sh * 1.6) : 1.0;
          const double  w = (hits[idx] == 0u) ? 1.0 : s16;
          dst[0] = rs_fma(w, src[0] - dst[0], dst[0]);
          dst[1] = rs_fma(w, src[1] - dst[1], dst[1]);
          dst[2] = rs_fma(w, src[2] - dst[2], dst[2]);
        }
        else if (mode == 4)
        {
          if (hits[idx] != 0u)
          {
            continue;
          }
          const uint8_t cb = cells[idx];
          const int     pop = (int)RS_POP4[cb & 15u] + (int)RS_POP4[cb >> 4u];
          const double  sh = (double)pn / (double)(pop > 0 ? pop : 1);
          double        mx = (dst[0] > dst[1]) ? dst[0] : dst[1];
          mx = (dst[2] > mx) ? dst[2] : mx;
          const double wb = (0.35 + 0.55 * sh < 0.88) ? (0.35 + 0.55 * sh) : 0.88;
          const double w = (mx > 1.0) ? wb : 1.0;
          dst[0] = rs_fma(w, src[0] - dst[0], dst[0]);
          dst[1] = rs_fma(w, src[1] - dst[1], dst[1]);
          dst[2] = rs_fma(w, src[2] - dst[2], dst[2]);
        }
        else if (mode == 2 || hits[idx] == 0u)
        {
          dst[0] = src[0];
          dst[1] = src[1];
          dst[2] = src[2];
        }
      }
    }
  }
}

/** Fused DOD Braille colour-key pack, carry-across-blanks, and flat SoA run-length encoder. */
int64_t rs_braille_runs(const uint8_t *restrict cells, const double *restrict ink, int ink_step,
                        int width, int height, int n_ov, const int32_t *restrict ov_r,
                        const int32_t *restrict ov_c, const int64_t *restrict ov_k,
                        int64_t *restrict key_buf, int32_t *restrict row_off,
                        int32_t *restrict run_at, int32_t *restrict run_end,
                        int64_t *restrict run_key)
{
  const size_t  n = (size_t)width * (size_t)height;
  const int64_t step = (ink_step > 1) ? (int64_t)ink_step : 1;
  if (step == 1)
  {
    for (size_t i = 0u; i < n; i++)
    {
      const size_t  o = i * 3u;
      const int32_t r = (int32_t)ink[o];
      const int32_t g = (int32_t)ink[o + 1u];
      const int32_t b = (int32_t)ink[o + 2u];
      const int32_t pk = (r << 16) | (g << 8) | b;
      key_buf[i] = (int64_t)((cells[i] > 0u) ? pk : -1);
    }
  }
  else
  {
    for (size_t i = 0u; i < n; i++)
    {
      const size_t  o = i * 3u;
      const int64_t r = ((int64_t)ink[o] / step) * step;
      const int64_t g = ((int64_t)ink[o + 1u] / step) * step;
      const int64_t b = ((int64_t)ink[o + 2u] / step) * step;
      key_buf[i] = (cells[i] > 0u) ? ((r << 16) | (g << 8) | b) : -1;
    }
  }
  for (int j = 0; j < n_ov; j++)
  {
    key_buf[(size_t)ov_r[j] * (size_t)width + (size_t)ov_c[j]] = ov_k[j];
  }
  int32_t total = 0;
  for (int r = 0; r < height; r++)
  {
    row_off[r] = total;
    const int64_t *row_k = key_buf + (size_t)r * (size_t)width;
    int64_t        carry = -1;
    int32_t        start = total;
    int64_t        cur_k = -1;
    int32_t        cur_at = 0;
    for (int c = 0; c < width; c++)
    {
      const int64_t raw = row_k[c];
      carry = (raw >= 0) ? raw : carry;
      const int64_t eff = (raw >= 0) ? raw : ((carry >= 0) ? (carry & 0xFFFFFFLL) : -1LL);
      if (c == 0)
      {
        cur_k = eff;
        cur_at = 0;
      }
      else if (eff != cur_k)
      {
        run_at[total] = cur_at;
        run_end[total] = c;
        run_key[total] = cur_k;
        total++;
        cur_k = eff;
        cur_at = c;
      }
    }
    if (carry < 0)
    {
      total = start;
    }
    else
    {
      run_at[total] = cur_at;
      run_end[total] = width;
      run_key[total] = cur_k;
      total++;
    }
  }
  row_off[height] = total;
  return (int64_t)total;
}

/** Mark 4-neighbor-thinned swept rotor rim dots `(px[i], py[i])` into `rim` (`height x width`). */
void rs_rim_dots(const int32_t *restrict px, const int32_t *restrict py, int n,
                 int width, int height, uint8_t *restrict rim)
{
  const size_t sw = (size_t)width;
  for (int i = 0; i < n; i++)
  {
    const int x = px[i], y = py[i];
    if (x < 0 || x >= width || y < 0 || y >= height)
    {
      continue;
    }
    const size_t o = (size_t)y * sw + (size_t)x;
    if (rim[o] || (y > 0 && rim[o - sw]) || (y + 1 < height && rim[o + sw]) ||
        (x > 0 && rim[o - 1u]) || (x + 1 < width && rim[o + 1u]))
    {
      continue;
    }
    rim[o] = 1u;
  }
}

/** Fused DOD swept-rotor ring projection, arc-length resample, and 4-neighbor thinning (`n_pts <= 256`). */
void rs_swept_rings(int n_rings, int n_pts, const double *restrict rings,
                    const double *restrict spots, const double *restrict turn9,
                    const double *restrict at3, const double *restrict m9,
                    const double *restrict c3, double distance, double scale, double cx, double cy,
                    double aspect, double rim_every, int width, int height, uint8_t *restrict rim)
{
  if (n_rings <= 0 || n_pts <= 1 || n_pts > 256 || width <= 0 || height <= 0)
  {
    return;
  }
  const double t0 = turn9[0], t1 = turn9[1], t2 = turn9[2];
  const double t3 = turn9[3], t4 = turn9[4], t5 = turn9[5];
  const double t6 = turn9[6], t7 = turn9[7], t8 = turn9[8];
  const double m0 = m9[0], m1 = m9[1], m2 = m9[2];
  const double m3 = m9[3], m4 = m9[4], m5 = m9[5];
  const double m6 = m9[6], m7 = m9[7], m8 = m9[8];
  const double c0 = c3[0], c1 = c3[1], c2 = c3[2];
  const double cr0 = (c0 * m0 + c1 * m1) + c2 * m2;
  const double cr1 = (c0 * m3 + c1 * m4) + c2 * m5;
  const double cr2 = (c0 * m6 + c1 * m7) + c2 * m8;
  const size_t sw_row = (size_t)width;
  double       sx[257], sy[257], sw[257], ds[256], knots[257];
  uint8_t      seg[256];

  for (int r = 0; r < n_rings; r++)
  {
    const double *ring = rings + (size_t)r * (size_t)n_pts * 3u;
    const double *sp = spots + (size_t)r * 3u;
    const double  hx = at3[0] + ((t0 * sp[0] + t1 * sp[1]) + t2 * sp[2]);
    const double  hy = at3[1] + ((t3 * sp[0] + t4 * sp[1]) + t5 * sp[2]);
    const double  hz = at3[2] + ((t6 * sp[0] + t7 * sp[1]) + t8 * sp[2]);
    for (int i = 0; i < n_pts; i++)
    {
      const size_t o = (size_t)i * 3u;
      const double rx = ring[o], ry = ring[o + 1u], rz = ring[o + 2u];
      const double px = ((t0 * rx + t1 * ry) + t2 * rz) + hx;
      const double py = ((t3 * rx + t4 * ry) + t5 * rz) + hy;
      const double pz = ((t6 * rx + t7 * ry) + t8 * rz) + hz;
      const double qx = ((px * m0 + py * m1) + pz * m2) - cr0;
      const double qy = ((px * m3 + py * m4) + pz * m5) - cr1;
      const double qz = ((px * m6 + py * m7) + pz * m8) - cr2;
      const double dd = distance - qz;
      const double safe_dd = (dd != 0.0) ? dd : 1.0;
      const double inv_dd = 1.0 / safe_dd;
      const double w = (dd != 0.0) ? inv_dd : 0.0;
      const double sw_k = scale * w;
      sx[i] = cx + sw_k * qx;
      sy[i] = cy - sw_k * aspect * qy;
      sw[i] = w;
    }
    sx[n_pts] = sx[0];
    sy[n_pts] = sy[0];
    sw[n_pts] = sw[0];
    knots[0] = 0.0;
    for (int i = 0; i < n_pts; i++)
    {
      const int    ok = (sw[i] > 0.0) & (sw[i + 1] > 0.0);
      const double d = ok ? hypot(sx[i + 1] - sx[i], sy[i + 1] - sy[i]) : 0.0;
      seg[i] = (uint8_t)ok;
      ds[i] = d;
      knots[i + 1] = knots[i] + d;
    }
    const double total = knots[n_pts];
    if (total < 1.0)
    {
      continue;
    }
    int n_dot = (int)rint(total / rim_every);
    n_dot = (n_dot < 1) ? 1 : n_dot;
    const double step = total / (double)n_dot;
    int          k = 0;
    for (int i = 0; i < n_dot; i++)
    {
      const double ask = (double)i * step;
      while (k + 1 < n_pts && knots[k + 1] <= ask)
      {
        k++;
      }
      if (!seg[k] || ds[k] <= 1e-9)
      {
        continue;
      }
      const int    j = (k + 1 < n_pts) ? (k + 1) : 0;
      const double t = (ask - knots[k]) / ds[k];
      const int    px = (int)rint(sx[k] + (sx[j] - sx[k]) * t);
      const int    py = (int)rint(sy[k] + (sy[j] - sy[k]) * t);
      if (px < 0 || px >= width || py < 0 || py >= height)
      {
        continue;
      }
      const size_t o = (size_t)py * sw_row + (size_t)px;
      if (rim[o] || (py > 0 && rim[o - sw_row]) || (py + 1 < height && rim[o + sw_row]) ||
          (px > 0 && rim[o - 1u]) || (px + 1 < width && rim[o + 1u]))
      {
        continue;
      }
      rim[o] = 1u;
    }
  }
}
