/** raster_fsaa.c - C11 16x Super-RGSS Gaussian FSAA indexed lit triangle rasterizer and shader. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_blend.h"
#include "raster_fsaa.h"

/* The rook pattern's farthest sample off a dot's middle, dots (fsaa.py ROOKS_16). */
#define RF_ROOK_FAR (15.0 / 32.0)

/* The library's entries, as tools.cores.raster_draw calls them. */
void rs_lit_mesh_fsaa(int nverts, const double *restrict pos, const double *restrict nrm,
                      const double *restrict uv, const uint32_t *restrict materials, int ntris,
                      const int32_t *restrict idx, const double *restrict m9,
                      const double *restrict centre, const double *restrict cam7,
                      uint32_t under_bit, int width, int height, int fsaa,
                      const double *restrict key3, const double *restrict fill3,
                      const double *restrict half3, const double *restrict pal12,
                      double *restrict vbuf, float *restrict zbuf, float *restrict obuf,
                      int32_t *restrict tbuf, float *restrict bbuf, double *restrict out_depth,
                      uint8_t *restrict out_rgba);

static void rf_project_lit(int nverts, const double *restrict pos, const double *restrict nrm,
                           const uint32_t *restrict materials, const double *restrict m9,
                           const double *restrict centre, double distance, double scale, double cx,
                           double cy, double aspect, uint32_t under_bit, double layer_m,
                           double *restrict vbuf)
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
  const double c0 = centre[0];
  const double c1 = centre[1];
  const double c2 = centre[2];

  const double sa = scale * aspect;
  const size_t nv = (size_t)nverts;
  double *restrict vx = vbuf;
  double *restrict vy = &vx[nv];
  double *restrict vw = &vy[nv];
  double *restrict vuw = &vw[nv];
  double *restrict vnx = &vuw[nv];
  double *restrict vny = &vnx[nv];
  double *restrict vnz = &vny[nv];

  for (size_t i = 0u; i < nv; i++)
  {
    const size_t o = i * 3u;
    const double qx = pos[o] - c0;
    const double qy = pos[o + 1u] - c1;
    const double qz = pos[o + 2u] - c2;
    const double tx = rs_fma(m2, qz, rs_fma(m1, qy, m0 * qx));
    const double ty = rs_fma(m5, qz, rs_fma(m4, qy, m3 * qx));
    const double tz = rs_fma(m8, qz, rs_fma(m7, qy, m6 * qx));
    const double dz = distance - tz;
    const bool   fin = ((tx - tx) == 0.0) & ((ty - ty) == 0.0);
    const bool   ok = (dz > 1e-6) & fin;
    const double safe_dz = ok ? dz : 1.0;
    const double u_add = ((materials[i] & under_bit) != 0u) ? layer_m : 0.0;
    const double inv_dz = 1.0 / safe_dz;
    const double inv_uz = 1.0 / (safe_dz + u_add);
    const double w = ok ? inv_dz : 0.0;
    const double uw = ok ? inv_uz : 0.0;
    vx[i] = ok ? rs_fma(scale * w, tx, cx) : 0.0;
    vy[i] = ok ? rs_fma(-sa * w, ty, cy) : 0.0;
    vw[i] = w;
    vuw[i] = uw;
  }
  for (size_t i = 0u; i < nv; i++)
  {
    const size_t o = i * 3u;
    const double nx = nrm[o];
    const double ny = nrm[o + 1u];
    const double nz = nrm[o + 2u];
    const double vm = (vw[i] > 0.0) ? 1.0 : 0.0;
    vnx[i] = vm * rs_fma(m2, nz, rs_fma(m1, ny, m0 * nx));
    vny[i] = vm * rs_fma(m5, nz, rs_fma(m4, ny, m3 * nx));
    vnz[i] = vm * rs_fma(m8, nz, rs_fma(m7, ny, m6 * nx));
  }
}

/* The least and the most of three. */
static inline double rf_least3(double a, double b, double c)
{
  return (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c);
}

static inline double rf_most3(double a, double b, double c)
{
  return (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
}

/* Triangle `va`, `vb`, `vc`'s box padded by `pad`, in the `width` x `height` frame's pixels, into `box` (x from, x
 * to, y from, y to): whether the box meets the frame. */
static bool rf_tri_box(const double *va, const double *vb, const double *vc, double pad, int width, int height,
                       int *box)
{
  const int    w_hi = width - 1;
  const int    h_hi = height - 1;
  const double w_lim = (double)w_hi;
  const double h_lim = (double)h_hi;
  const double x0 = va[0];
  const double py0 = va[1];
  const double x1 = vb[0];
  const double py1 = vb[1];
  const double x2 = vc[0];
  const double py2 = vc[1];
  double       min_x = rf_least3(x0, x1, x2);
  double       max_x = rf_most3(x0, x1, x2);
  double       min_y = rf_least3(py0, py1, py2);
  double       max_y = rf_most3(py0, py1, py2);
  min_x -= pad;
  max_x += pad;
  min_y -= pad;
  max_y += pad;
  const bool seen = (max_x >= 0.0) && (min_x <= w_lim) && (max_y >= 0.0) && (min_y <= h_lim);
  if (seen)
  {
    box[0] = (min_x <= 0.0) ? 0 : (int)ceil(min_x);
    box[1] = (max_x >= w_lim) ? w_hi : (int)floor(max_x);
    box[2] = (min_y <= 0.0) ? 0 : (int)ceil(min_y);
    box[3] = (max_y >= h_lim) ? h_hi : (int)floor(max_y);
  }
  return seen;
}

/* Row `py`'s 16 rooks' edge terms: `e0x` times their height over corner 1's (`py1`), `e1x` over corner 2's. */
static void rf_rows16(int py, double e0x, double py1, double e1x, double py2, double *r0s, double *r1s)
{
  static const double RS_ROOK_Y[16] = {
    -9.0 / 32.0,  -1.0 / 32.0, 7.0 / 32.0,  15.0 / 32.0, -11.0 / 32.0, -3.0 / 32.0,
    5.0 / 32.0,   13.0 / 32.0, -13.0 / 32.0, -5.0 / 32.0, 3.0 / 32.0,   11.0 / 32.0,
    -15.0 / 32.0, -7.0 / 32.0, 1.0 / 32.0,  9.0 / 32.0};
  for (int s = 0; s < 16; s++)
  {
    const double qy = (double)py + RS_ROOK_Y[s];
    r0s[s] = e0x * (qy - py1);
    r1s[s] = e1x * (qy - py2);
  }
}

/* A pixel's 16 samples at `base` that `hit` and stand nearer than the buffers hold: their depth (the corners' 4th
 * value weighted), order (the 3rd), triangle `tri_id` and first two weights taken. */
static void rf_take16(size_t base, int tri_id, const double *va, const double *vb, const double *vc,
                      const double *w0v, const double *w1v, const double *w2v, const uint8_t *hit,
                      float *restrict zbuf, float *restrict obuf, int32_t *restrict tbuf, float *restrict bbuf)
{
  const double oa = va[2];
  const double ob = vb[2];
  const double oc = vc[2];
  const double ua = va[3];
  const double ub = vb[3];
  const double uc = vc[3];
  for (int s = 0; s < 16; s++)
  {
    const size_t si = base + (size_t)s;
    const float  zt = (float)rs_fma(w2v[s], uc, rs_fma(w1v[s], ub, w0v[s] * ua));
    const float  ot = (float)rs_fma(w2v[s], oc, rs_fma(w1v[s], ob, w0v[s] * oa));
    const bool   take = (hit[s] != 0u) & (zt > zbuf[si]);
    zbuf[si] = take ? zt : zbuf[si];
    obuf[si] = take ? ot : obuf[si];
    tbuf[si] = take ? (int32_t)tri_id : tbuf[si];
    bbuf[si * 2u] = take ? (float)w0v[s] : bbuf[si * 2u];
    bbuf[(si * 2u) + 1u] = take ? (float)w1v[s] : bbuf[(si * 2u) + 1u];
  }
}

static inline bool rf_cell_skip(double rc0, double rc1, double e0y, double e1y, int px,
                                double x1, double x2, double inv, double pad0, double pad1, double pad2)
{
  const double wc0 = (rc0 - (e0y * ((double)px - x1))) * inv;
  const double wc1 = (rc1 - (e1y * ((double)px - x2))) * inv;
  const double wc2 = (1.0 - wc0) - wc1;
  return (wc0 < -pad0) || (wc1 < -pad1) || (wc2 < -pad2);
}

static void rf_scan_1x(int tri_id, const double *va, const double *vb, const double *vc,
                       const int *box, double e0x, double e0y, double e1x, double e1y, double inv,
                       int width, float *restrict zbuf, float *restrict obuf,
                       int32_t *restrict tbuf, float *restrict bbuf)
{
  const double x1 = vb[0];
  const double py1 = vb[1];
  const double x2 = vc[0];
  const double py2 = vc[1];
  for (int py = box[2]; py <= box[3]; py++)
  {
    const size_t row = (size_t)py * (size_t)width;
    const double rc0 = e0x * ((double)py - py1);
    const double rc1 = e1x * ((double)py - py2);
    for (int px = box[0]; px <= box[1]; px++)
    {
      const double w0 = (rc0 - (e0y * ((double)px - x1))) * inv;
      const double w1 = (rc1 - (e1y * ((double)px - x2))) * inv;
      const double w2 = (1.0 - w0) - w1;
      if ((w0 >= 0.0) && (w1 >= 0.0) && (w2 >= 0.0))
      {
        const double z_val = ((w0 * va[3]) + (w1 * vb[3])) + (w2 * vc[3]);
        const float  zt = (float)z_val;
        const size_t si = row + (size_t)px;
        if (zt > zbuf[si])
        {
          const double o_val = ((w0 * va[2]) + (w1 * vb[2])) + (w2 * vc[2]);
          zbuf[si] = zt;
          obuf[si] = (float)o_val;
          tbuf[si] = (int32_t)tri_id;
          bbuf[si * 2u] = (float)w0;
          bbuf[(si * 2u) + 1u] = (float)w1;
        }
      }
    }
  }
}

/* Pixel `px` of the row whose rooks' parts are `r0` and `r1` (`rf_rows16`), its middle's `rc0` and `rc1`: passed whole
 * where that is farther outside an edge than its pad, else its sixteen samples at `base` inside the triangle taken. */
static inline void rf_scan_px(size_t base, int px, int tri_id, const double *va, const double *vb, const double *vc,
                              double rc0, double rc1, const double *r0, const double *r1, double e0y, double e1y,
                              double inv, double pad0, double pad1, double pad2, float *restrict zbuf,
                              float *restrict obuf, int32_t *restrict tbuf, float *restrict bbuf)
{
  static const double RS_ROOK_X[16] = {
    -15.0 / 32.0, -13.0 / 32.0, -11.0 / 32.0, -9.0 / 32.0, -7.0 / 32.0, -5.0 / 32.0, -3.0 / 32.0, -1.0 / 32.0,
    1.0 / 32.0, 3.0 / 32.0, 5.0 / 32.0, 7.0 / 32.0, 9.0 / 32.0, 11.0 / 32.0, 13.0 / 32.0, 15.0 / 32.0};
  if (!rf_cell_skip(rc0, rc1, e0y, e1y, px, vb[0], vc[0], inv, pad0, pad1, pad2))
  {
    double  wv[3][16];
    uint8_t hit[16];
    uint8_t any = 0u;
    for (int s = 0; s < 16; s++)
    {
      const double w0 = (r0[s] - (e0y * (((double)px + RS_ROOK_X[s]) - vb[0]))) * inv;
      const double w1 = (r1[s] - (e1y * (((double)px + RS_ROOK_X[s]) - vc[0]))) * inv;
      const double w2 = (1.0 - w0) - w1;
      wv[0][s] = w0;
      wv[1][s] = w1;
      wv[2][s] = w2;
      const uint8_t ok = (((w0 >= 0.0) & (w1 >= 0.0) & (w2 >= 0.0)) != 0) ? 1u : 0u;
      hit[s] = ok;
      any |= ok;
    }
    if (any != 0u)
    {
      rf_take16(base, tri_id, va, vb, vc, wv[0], wv[1], wv[2], hit, zbuf, obuf, tbuf, bbuf);
    }
  }
}

static void rf_scan_tri(int tri_id, const double *va, const double *vb, const double *vc,
                        double area, int width, int height, int fsaa, float *restrict zbuf,
                        float *restrict obuf, int32_t *restrict tbuf, float *restrict bbuf)
{
  const double pad = (fsaa != 0) ? RF_ROOK_FAR : 0.0;
  int          box[4] = {0, 0, 0, 0};
  if (rf_tri_box(va, vb, vc, pad, width, height, box))
  {
    const double inv = 1.0 / area;
    const double e0x = vc[0] - vb[0];
    const double e0y = vc[1] - vb[1];
    const double e1x = va[0] - vc[0];
    const double e1y = va[1] - vc[1];
    if (fsaa == 0)
    {
      rf_scan_1x(tri_id, va, vb, vc, box, e0x, e0y, e1x, e1y, inv, width, zbuf, obuf, tbuf, bbuf);
    }
    else
    {
      const double pad0 = ((fabs(e0x) + fabs(e0y)) * pad * inv) + 1e-9;
      const double pad1 = ((fabs(e1x) + fabs(e1y)) * pad * inv) + 1e-9;
      const double pad2 = ((fabs(e0x + e1x) + fabs(e0y + e1y)) * pad * inv) + 1e-9;
      double       rs[2][16];
      for (int py = box[2]; py <= box[3]; py++)
      {
        const size_t row = (size_t)py * (size_t)width;
        rf_rows16(py, e0x, vb[1], e1x, vc[1], rs[0], rs[1]);
        for (int px = box[0]; px <= box[1]; px++)
        {
          const double rc0 = e0x * ((double)py - vb[1]);
          const double rc1 = e1x * ((double)py - vc[1]);
          rf_scan_px((row + (size_t)px) * 16u, px, tri_id, va, vb, vc, rc0, rc1, rs[0], rs[1], e0y, e1y, inv, pad0,
                     pad1, pad2, zbuf, obuf, tbuf, bbuf);
        }
      }
    }
  }
}

/* The frame's pixels the projected vertices' box meets, padded by `pad`, into `box` (x from, x to, y from, y to):
 * whether any. */
static bool rf_mesh_box(const double *restrict vbuf, size_t nv, double pad, int width, int height, int *box)
{
  const double *vx = vbuf;
  const double *vy = &vbuf[nv];
  const double *vw = &vbuf[nv * 2u];
  double        bmin_x = INFINITY;
  double        bmax_x = -INFINITY;
  double        bmin_y = INFINITY;
  double        bmax_y = -INFINITY;
  for (size_t i = 0u; i < nv; i++)
  {
    if (vw[i] > 0.0)
    {
      const double x = vx[i];
      const double y = vy[i];
      bmin_x = (x < bmin_x) ? x : bmin_x;
      bmax_x = (x > bmax_x) ? x : bmax_x;
      bmin_y = (y < bmin_y) ? y : bmin_y;
      bmax_y = (y > bmax_y) ? y : bmax_y;
    }
  }
  const int    w_hi = width - 1;
  const int    h_hi = height - 1;
  const double w_lim = (double)w_hi;
  const double h_lim = (double)h_hi;
  bool         seen = ((bmax_x + pad) >= 0.0) && ((bmin_x - pad) <= w_lim) && ((bmax_y + pad) >= 0.0)
                      && ((bmin_y - pad) <= h_lim);
  if (seen)
  {
    box[0] = ((bmin_x - pad) <= 0.0) ? 0 : (int)ceil(bmin_x - pad);
    box[1] = ((bmax_x + pad) >= w_lim) ? w_hi : (int)floor(bmax_x + pad);
    box[2] = ((bmin_y - pad) <= 0.0) ? 0 : (int)ceil(bmin_y - pad);
    box[3] = ((bmax_y + pad) >= h_lim) ? h_hi : (int)floor(bmax_y + pad);
    seen = (box[0] <= box[1]) && (box[2] <= box[3]);
  }
  return seen;
}

/* Each of `ntris` triangles (`idx`) with all three corners in front scanned into the sample buffers, wound so its
 * area is positive: its id its index shifted left, the low bit set where its corners b and c were swapped. */
static void rf_draw_tris(int ntris, const int32_t *restrict idx, int nverts, const double *restrict vbuf,
                         int width, int height, int fsaa, float *restrict zbuf, float *restrict obuf,
                         int32_t *restrict tbuf, float *restrict bbuf)
{
  const size_t  nv = (size_t)nverts;
  const double *vx = vbuf;
  const double *vy = &vbuf[nv];
  const double *vw = &vbuf[nv * 2u];
  const double *vuw = &vbuf[nv * 3u];
  for (int t = 0; t < ntris; t++)
  {
    if ((uint32_t)t >= 0x40000000u)
    {
      break;
    }
    const size_t to = (size_t)t * 3u;
    const int    ia = (int)idx[to];
    const int    ib = (int)idx[to + 1u];
    const int    ic = (int)idx[to + 2u];
    if ((ia < 0) || (ia >= nverts) || (ib < 0) || (ib >= nverts) || (ic < 0) || (ic >= nverts))
    {
      continue;
    }
    if ((vw[ia] == 0.0) || (vw[ib] == 0.0) || (vw[ic] == 0.0))
    {
      continue;
    }
    const double va[4] = {vx[ia], vy[ia], vw[ia], vuw[ia]};
    const double vb[4] = {vx[ib], vy[ib], vw[ib], vuw[ib]};
    const double vc[4] = {vx[ic], vy[ic], vw[ic], vuw[ic]};
    const double area = ((vb[0] - va[0]) * (vc[1] - va[1])) - ((vb[1] - va[1]) * (vc[0] - va[0]));
    if ((isfinite(area) == 0) || (area == 0.0))
    {
      continue;
    }
    const uint32_t ut = (uint32_t)t;
    if (area < 0.0)
    {
      const uint32_t tid = (ut << 1u) | 1u;
      rf_scan_tri((int)tid, va, vc, vb, -area, width, height, fsaa, zbuf, obuf, tbuf, bbuf);
    }
    else
    {
      const uint32_t tid = ut << 1u;
      rf_scan_tri((int)tid, va, vb, vc, area, width, height, fsaa, zbuf, obuf, tbuf, bbuf);
    }
  }
}

/* The pixels of `box` resolved, row by row, from the `ns` samples each of them holds (`rf_resolve_pixel`). */
static void rf_resolve_box(const int *box, int width, int ns, int nverts, const int32_t *restrict idx,
                           const uint32_t *restrict materials, const double *restrict uv, const double *restrict vbuf,
                           const float *restrict obuf, const int32_t *restrict tbuf, const float *restrict bbuf,
                           const double *restrict key3, const double *restrict fill3, const double *restrict half3,
                           const double *restrict pal12, double *restrict out_depth, uint8_t *restrict out_rgba)
{
  static const double RS_ROOK_W[16] = {
    0x1.19a6a1a539286p-1, 0x1.6f578f41e1a9ep-1, 0x1.6f578f41e1a9ep-1, 0x1.19a6a1a539286p-1,
    0x1.6f578f41e1a9ep-1, 0x1.df1ab529fdd42p-1, 0x1.df1ab529fdd42p-1, 0x1.6f578f41e1a9ep-1,
    0x1.6f578f41e1a9ep-1, 0x1.df1ab529fdd42p-1, 0x1.df1ab529fdd42p-1, 0x1.6f578f41e1a9ep-1,
    0x1.19a6a1a539286p-1, 0x1.6f578f41e1a9ep-1, 0x1.6f578f41e1a9ep-1, 0x1.19a6a1a539286p-1};
  for (int py = box[2]; py <= box[3]; py++)
  {
    const size_t row = (size_t)py * (size_t)width;
    for (int px = box[0]; px <= box[1]; px++)
    {
      rf_resolve_pixel(row + (size_t)px, ns, RS_ROOK_W, nverts, idx, materials, uv, vbuf, obuf, tbuf, bbuf, key3,
                       fill3, half3, pal12, out_depth, out_rgba);
    }
  }
}

/** Rasterize indexed lit mesh with 16x Super-RGSS FSAA matching `gpu_lit.LitRaster`. */
void rs_lit_mesh_fsaa(int nverts, const double *restrict pos, const double *restrict nrm,
                      const double *restrict uv, const uint32_t *restrict materials, int ntris,
                      const int32_t *restrict idx, const double *restrict m9,
                      const double *restrict centre, const double *restrict cam7,
                      uint32_t under_bit, int width, int height, int fsaa,
                      const double *restrict key3, const double *restrict fill3,
                      const double *restrict half3, const double *restrict pal12,
                      double *restrict vbuf, float *restrict zbuf, float *restrict obuf,
                      int32_t *restrict tbuf, float *restrict bbuf, double *restrict out_depth,
                      uint8_t *restrict out_rgba)
{
  if ((width > 0) && (height > 0))
  {
    const int    ns = (fsaa != 0) ? 16 : 1;
    const size_t npix = (size_t)width * (size_t)height;
    int          box[4] = {0, 0, 0, 0};
    (void)memset(out_depth, 0, npix * sizeof(double));
    (void)memset(out_rgba, 0, npix * 4u);
    if ((nverts > 0) && (ntris > 0))
    {
      rf_project_lit(nverts, pos, nrm, materials, m9, centre, cam7[0], cam7[1], cam7[2], cam7[3],
                     cam7[4], under_bit, cam7[5], vbuf);
      if (rf_mesh_box(vbuf, (size_t)nverts, (fsaa != 0) ? RF_ROOK_FAR : 0.0, width, height, box))
      {
        const int    span_px = (box[1] - box[0]) + 1;
        const size_t span_sub = (size_t)span_px * (size_t)ns;
        for (int py = box[2]; py <= box[3]; py++)
        {
          const size_t off = (((size_t)py * (size_t)width) + (size_t)box[0]) * (size_t)ns;
          (void)memset(&zbuf[off], 0, span_sub * sizeof(float));
          (void)memset(&tbuf[off], 0xFF, span_sub * sizeof(int32_t));
        }
        rf_draw_tris(ntris, idx, nverts, vbuf, width, height, fsaa, zbuf, obuf, tbuf, bbuf);
        rf_resolve_box(box, width, ns, nverts, idx, materials, uv, vbuf, obuf, tbuf, bbuf, key3, fill3, half3, pal12,
                       out_depth, out_rgba);
      }
    }
  }
}
