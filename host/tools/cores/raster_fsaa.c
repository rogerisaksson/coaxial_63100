/** raster_fsaa.c - C11 16x Super-RGSS Gaussian FSAA of an indexed lit mesh: projected, drawn (raster_fsaa_scan.c), its
 * pixels resolved (raster_fsaa_shade.c). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_blend.h"
#include "raster_fsaa.h"
#include "raster_fsaa_scan.h"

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

/* The mesh drawn and resolved on the pixels of its `box`, its samples there bare first. */
static void rf_draw_box(int box[4], int ns, int width, float *restrict zbuf, int32_t *restrict tbuf, int ntris,
                        const int32_t *restrict idx, int nverts, double *restrict vbuf, int height, int fsaa,
                        float *restrict obuf, float *restrict bbuf, const uint32_t *restrict materials,
                        const double *restrict uv, const double *restrict key3, const double *restrict fill3,
                        const double *restrict half3, const double *restrict pal12, double *restrict out_depth,
                        uint8_t *restrict out_rgba)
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

/* The mesh projected, and drawn where any of it is on the picture. */
static void rf_draw_mesh(int nverts, const double *restrict pos, const double *restrict nrm,
                         const uint32_t *restrict materials, const double *restrict m9, const double *restrict centre,
                         const double *restrict cam7, uint32_t under_bit, double *restrict vbuf, int fsaa, int width,
                         int height, int ns, float *restrict zbuf, int32_t *restrict tbuf, int ntris,
                         const int32_t *restrict idx, float *restrict obuf, float *restrict bbuf,
                         const double *restrict uv, const double *restrict key3, const double *restrict fill3,
                         const double *restrict half3, const double *restrict pal12, double *restrict out_depth,
                         uint8_t *restrict out_rgba)
{
  int box[4] = {0, 0, 0, 0};

  rf_project_lit(nverts, pos, nrm, materials, m9, centre, cam7[0], cam7[1], cam7[2], cam7[3],
                 cam7[4], under_bit, cam7[5], vbuf);
  if (rf_mesh_box(vbuf, (size_t)nverts, (fsaa != 0) ? RF_ROOK_FAR : 0.0, width, height, box))
  {
    rf_draw_box(box, ns, width, zbuf, tbuf, ntris, idx, nverts, vbuf, height, fsaa, obuf, bbuf, materials, uv, key3,
                fill3, half3, pal12, out_depth, out_rgba);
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
  const bool   sized = (width > 0) && (height > 0);
  const int    ns = (fsaa != 0) ? 16 : 1;
  const size_t npix = sized ? ((size_t)width * (size_t)height) : 0u;

  if (sized)
  {
    (void)memset(out_depth, 0, npix * sizeof(double));
    (void)memset(out_rgba, 0, npix * 4u);
  }
  if (sized && (nverts > 0) && (ntris > 0))
  {
    rf_draw_mesh(nverts, pos, nrm, materials, m9, centre, cam7, under_bit, vbuf, fsaa, width, height, ns, zbuf,
                 tbuf, ntris, idx, obuf, bbuf, uv, key3, fill3, half3, pal12, out_depth, out_rgba);
  }
}
