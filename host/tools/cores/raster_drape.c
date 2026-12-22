/** raster_drape.c - SIMD C11 SoA cloth and garment vertex drape skinning kernels (`raster.py`). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RS_DRAPE_TILE 64
/* The sum of a vertex's weights under which nothing holds it: it keeps where it stood. */
#define RS_DRAPE_BARE 1e-30

/* The library's entries, as tools.cores.raster_drape calls them. */
void rs_drape_row(int nfull, const int64_t *restrict full_idx, const double *restrict there,
                  const double *restrict facing, const double *restrict turn9,
                  const double *restrict spot3, int nmid, const int64_t *restrict mid_idx,
                  const double *restrict share, const double *restrict at_pts,
                  const double *restrict out_nrm, const double *restrict about3, int nrot,
                  const int32_t *restrict rot_axes, const double *restrict rot_rads,
                  const double *restrict base9, const double *restrict hinge3,
                  const int64_t *restrict slot_full, const double *restrict w_full,
                  const int64_t *restrict slot_mid, const double *restrict w_mid,
                  double *restrict pos, double *restrict norm, double *restrict sums);
void rs_drape_finish(int nheld, const int64_t *restrict held_idx, const double *restrict sums,
                     double *restrict pos, double *restrict norm);

static inline void rs_drape_scatter(int n, const int64_t *restrict dst_idx,
                                    const int64_t *restrict slot_idx, const double *restrict wt,
                                    const double *restrict qx, const double *restrict qy,
                                    const double *restrict qz, const double *restrict fx,
                                    const double *restrict fy, const double *restrict fz,
                                    const double *restrict hinge3, double *restrict pos,
                                    double *restrict norm, double *restrict sums)
{
  if (sums == NULL)
  {
    for (int j = 0; j < n; j++)
    {
      const size_t dst = (size_t)dst_idx[j] * 3u;
      pos[dst] = qx[j];
      pos[dst + 1u] = qy[j];
      pos[dst + 2u] = qz[j];
      norm[dst] = fx[j];
      norm[dst + 1u] = fy[j];
      norm[dst + 2u] = fz[j];
    }
  }
  else
  {
    const double hx = hinge3[0];
    const double hy = hinge3[1];
    const double hz = hinge3[2];
    for (int j = 0; j < n; j++)
    {
      const size_t so = (size_t)slot_idx[j] * 10u;
      const double w = wt[j];
      sums[so] += qx[j] * w;
      sums[so + 1u] += qy[j] * w;
      sums[so + 2u] += qz[j] * w;
      sums[so + 3u] += fx[j] * w;
      sums[so + 4u] += fy[j] * w;
      sums[so + 5u] += fz[j] * w;
      sums[so + 6u] += hx * w;
      sums[so + 7u] += hy * w;
      sums[so + 8u] += hz * w;
      sums[so + 9u] += w;
    }
  }
}

static inline void rs_drape_rot(const double *restrict p3, const double *restrict n3, const double *restrict about3,
                                double sh, int nrot, const int32_t *restrict rot_axes,
                                const double *restrict rot_rads, double *px, double *py, double *pz,
                                double *nx, double *ny, double *nz)
{
  const double ax = (about3 != NULL) ? about3[0] : 0.0;
  const double ay = (about3 != NULL) ? about3[1] : 0.0;
  const double az = (about3 != NULL) ? about3[2] : 0.0;
  double       p[3] = {p3[0] - ax, p3[1] - ay, p3[2] - az};
  double       nv[3] = {n3[0], n3[1], n3[2]};
  for (int r = 0; r < nrot; r++)
  {
    const int ia = (int)rot_axes[2 * r];
    const int ib = (int)rot_axes[(2 * r) + 1];
    if (((unsigned)ia < 3u) && ((unsigned)ib < 3u))
    {
      const double ang = rot_rads[r] * sh;
      const double c = cos(ang);
      const double s = sin(ang);
      const double pi = p[ia];
      const double pj = p[ib];
      const double ni = nv[ia];
      const double nj = nv[ib];
      p[ia] = (c * pi) - (s * pj);
      p[ib] = (s * pi) + (c * pj);
      nv[ia] = (c * ni) - (s * nj);
      nv[ib] = (s * ni) + (c * nj);
    }
  }
  *px = p[0] + ax;
  *py = p[1] + ay;
  *pz = p[2] + az;
  *nx = nv[0];
  *ny = nv[1];
  *nz = nv[2];
}

static void rs_drape_mid(int nmid, const int64_t *restrict mid_idx, const double *restrict share,
                         const double *restrict at_pts, const double *restrict out_nrm,
                         const double *restrict about3, int nrot, const int32_t *restrict rot_axes,
                         const double *restrict rot_rads, const double *restrict base9,
                         const double *restrict hinge3, const int64_t *restrict slot_mid,
                         const double *restrict w_mid, double *restrict pos, double *restrict norm,
                         double *restrict sums)
{
  double px[RS_DRAPE_TILE];
  double py[RS_DRAPE_TILE];
  double pz[RS_DRAPE_TILE];
  double nx[RS_DRAPE_TILE];
  double ny[RS_DRAPE_TILE];
  double nz[RS_DRAPE_TILE];
  double qx[RS_DRAPE_TILE] = {0};
  double qy[RS_DRAPE_TILE] = {0};
  double qz[RS_DRAPE_TILE] = {0};
  double fx[RS_DRAPE_TILE] = {0};
  double fy[RS_DRAPE_TILE] = {0};
  double fz[RS_DRAPE_TILE] = {0};

  for (int base = 0; base < nmid; base += RS_DRAPE_TILE)
  {
    const int n = ((nmid - base) < RS_DRAPE_TILE) ? (nmid - base) : RS_DRAPE_TILE;
    for (int j = 0; j < n; j++)
    {
      const size_t o = ((size_t)base + (size_t)j) * 3u;
      rs_drape_rot(&at_pts[o], &out_nrm[o], about3, share[base + j], nrot, rot_axes, rot_rads,
                   &px[j], &py[j], &pz[j], &nx[j], &ny[j], &nz[j]);
    }
    for (int j = 0; j < n; j++)
    {
      qx[j] = (((px[j] * base9[0]) + (py[j] * base9[1])) + (pz[j] * base9[2])) + hinge3[0];
      qy[j] = (((px[j] * base9[3]) + (py[j] * base9[4])) + (pz[j] * base9[5])) + hinge3[1];
      qz[j] = (((px[j] * base9[6]) + (py[j] * base9[7])) + (pz[j] * base9[8])) + hinge3[2];
      fx[j] = ((nx[j] * base9[0]) + (ny[j] * base9[1])) + (nz[j] * base9[2]);
      fy[j] = ((nx[j] * base9[3]) + (ny[j] * base9[4])) + (nz[j] * base9[5]);
      fz[j] = ((nx[j] * base9[6]) + (ny[j] * base9[7])) + (nz[j] * base9[8]);
    }
    rs_drape_scatter(n, &mid_idx[base], (sums != NULL) ? &slot_mid[base] : NULL,
                     (sums != NULL) ? &w_mid[base] : NULL, qx, qy, qz, fx, fy, fz, hinge3, pos,
                     norm, sums);
  }
}

/** Skin one garment row's `full` and `mid` vertices via SoA tiles into `(pos, norm)` or `sums`. */
void rs_drape_row(int nfull, const int64_t *restrict full_idx, const double *restrict there,
                  const double *restrict facing, const double *restrict turn9,
                  const double *restrict spot3, int nmid, const int64_t *restrict mid_idx,
                  const double *restrict share, const double *restrict at_pts,
                  const double *restrict out_nrm, const double *restrict about3, int nrot,
                  const int32_t *restrict rot_axes, const double *restrict rot_rads,
                  const double *restrict base9, const double *restrict hinge3,
                  const int64_t *restrict slot_full, const double *restrict w_full,
                  const int64_t *restrict slot_mid, const double *restrict w_mid,
                  double *restrict pos, double *restrict norm, double *restrict sums)
{
  double px[RS_DRAPE_TILE];
  double py[RS_DRAPE_TILE];
  double pz[RS_DRAPE_TILE];
  double nx[RS_DRAPE_TILE];
  double ny[RS_DRAPE_TILE];
  double nz[RS_DRAPE_TILE];
  double qx[RS_DRAPE_TILE] = {0};
  double qy[RS_DRAPE_TILE] = {0};
  double qz[RS_DRAPE_TILE] = {0};
  double fx[RS_DRAPE_TILE] = {0};
  double fy[RS_DRAPE_TILE] = {0};
  double fz[RS_DRAPE_TILE] = {0};

  for (int base = 0; base < nfull; base += RS_DRAPE_TILE)
  {
    const int n = ((nfull - base) < RS_DRAPE_TILE) ? (nfull - base) : RS_DRAPE_TILE;
    for (int j = 0; j < n; j++)
    {
      const size_t o = ((size_t)base + (size_t)j) * 3u;
      px[j] = there[o];
      py[j] = there[o + 1u];
      pz[j] = there[o + 2u];
      nx[j] = facing[o];
      ny[j] = facing[o + 1u];
      nz[j] = facing[o + 2u];
    }
    for (int j = 0; j < n; j++)
    {
      qx[j] = (((px[j] * turn9[0]) + (py[j] * turn9[1])) + (pz[j] * turn9[2])) + spot3[0];
      qy[j] = (((px[j] * turn9[3]) + (py[j] * turn9[4])) + (pz[j] * turn9[5])) + spot3[1];
      qz[j] = (((px[j] * turn9[6]) + (py[j] * turn9[7])) + (pz[j] * turn9[8])) + spot3[2];
      fx[j] = ((nx[j] * turn9[0]) + (ny[j] * turn9[1])) + (nz[j] * turn9[2]);
      fy[j] = ((nx[j] * turn9[3]) + (ny[j] * turn9[4])) + (nz[j] * turn9[5]);
      fz[j] = ((nx[j] * turn9[6]) + (ny[j] * turn9[7])) + (nz[j] * turn9[8]);
    }
    rs_drape_scatter(n, &full_idx[base], (sums != NULL) ? &slot_full[base] : NULL,
                     (sums != NULL) ? &w_full[base] : NULL, qx, qy, qz, fx, fy, fz, hinge3, pos,
                     norm, sums);
  }
  rs_drape_mid(nmid, mid_idx, share, at_pts, out_nrm, about3, nrot, rot_axes, rot_rads, base9, hinge3,
               slot_mid, w_mid, pos, norm, sums);
}

static inline void rs_drape_load10(int base, int n, const int64_t *restrict held_idx,
                                   const double *restrict sums, const double *restrict pos,
                                   double *restrict s0, double *restrict s1, double *restrict s2,
                                   double *restrict s3, double *restrict s4, double *restrict s5,
                                   double *restrict s6, double *restrict s7, double *restrict s8,
                                   double *restrict sw, double *restrict p0, double *restrict p1,
                                   double *restrict p2)
{
  for (int j = 0; j < n; j++)
  {
    const size_t so = ((size_t)base + (size_t)j) * 10u;
    const size_t dst = (size_t)held_idx[base + j] * 3u;
    s0[j] = sums[so];
    s1[j] = sums[so + 1u];
    s2[j] = sums[so + 2u];
    s3[j] = sums[so + 3u];
    s4[j] = sums[so + 4u];
    s5[j] = sums[so + 5u];
    s6[j] = sums[so + 6u];
    s7[j] = sums[so + 7u];
    s8[j] = sums[so + 8u];
    sw[j] = sums[so + 9u];
    p0[j] = pos[dst];
    p1[j] = pos[dst + 1u];
    p2[j] = pos[dst + 2u];
  }
}

static inline void rs_drape_store6(int base, int n, const int64_t *restrict held_idx, const uint8_t *restrict ok,
                                   const double *restrict ox, const double *restrict oy, const double *restrict oz,
                                   const double *restrict fx, const double *restrict fy, const double *restrict fz,
                                   double *restrict pos, double *restrict norm)
{
  for (int j = 0; j < n; j++)
  {
    if (ok[j] != 0u)
    {
      const size_t dst = (size_t)held_idx[base + j] * 3u;
      pos[dst] = ox[j];
      pos[dst + 1u] = oy[j];
      pos[dst + 2u] = oz[j];
      norm[dst] = fx[j];
      norm[dst + 1u] = fy[j];
      norm[dst + 2u] = fz[j];
    }
  }
}

/** Finalize two-sided weighted garment `sums` into `(pos, norm)` at `held_idx` via SoA SIMD. */
void rs_drape_finish(int nheld, const int64_t *restrict held_idx, const double *restrict sums,
                     double *restrict pos, double *restrict norm)
{
  double  tile[20][RS_DRAPE_TILE];
  uint8_t ok[RS_DRAPE_TILE];

  for (int base = 0; base < nheld; base += RS_DRAPE_TILE)
  {
    const int n = ((nheld - base) < RS_DRAPE_TILE) ? (nheld - base) : RS_DRAPE_TILE;
    rs_drape_load10(base, n, held_idx, sums, pos, tile[0], tile[1], tile[2], tile[3], tile[4], tile[5],
                    tile[6], tile[7], tile[8], tile[9], tile[10], tile[11], tile[12]);
    for (int j = 0; j < n; j++)
    {
      const double w_sum = tile[9][j];
      const bool   valid = fabs(w_sum) > RS_DRAPE_BARE;
      const double inv_w = valid ? (1.0 / w_sum) : 0.0;
      const double jx = tile[6][j] * inv_w;
      const double jy = tile[7][j] * inv_w;
      const double jz = tile[8][j] * inv_w;
      const double rx = tile[10][j] - jx;
      const double ry = tile[11][j] - jy;
      const double rz = tile[12][j] - jz;
      const double reach = sqrt(((rx * rx) + (ry * ry)) + (rz * rz));
      const double ax = (tile[0][j] * inv_w) - jx;
      const double ay = (tile[1][j] * inv_w) - jy;
      const double az = (tile[2][j] * inv_w) - jz;
      const double anrm = sqrt(((ax * ax) + (ay * ay)) + (az * az));
      const double scale = reach / ((anrm > 1e-12) ? anrm : 1e-12);
      tile[13][j] = jx + (ax * scale);
      tile[14][j] = jy + (ay * scale);
      tile[15][j] = jz + (az * scale);
      tile[16][j] = tile[3][j] * inv_w;
      tile[17][j] = tile[4][j] * inv_w;
      tile[18][j] = tile[5][j] * inv_w;
      ok[j] = valid ? 1u : 0u;
    }
    rs_drape_store6(base, n, held_idx, ok, tile[13], tile[14], tile[15], tile[16], tile[17], tile[18], pos, norm);
  }
}
