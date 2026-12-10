/** raster_drape.c - SIMD C11 SoA cloth and garment vertex drape skinning kernels (`raster.py`). */
#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define RS_DRAPE_TILE 64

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
    const double hx = hinge3[0], hy = hinge3[1], hz = hinge3[2];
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
  const double t0 = turn9[0], t1 = turn9[1], t2 = turn9[2];
  const double t3 = turn9[3], t4 = turn9[4], t5 = turn9[5];
  const double t6 = turn9[6], t7 = turn9[7], t8 = turn9[8];
  const double sx = spot3[0], sy = spot3[1], sz = spot3[2];
  double       px[RS_DRAPE_TILE], py[RS_DRAPE_TILE], pz[RS_DRAPE_TILE];
  double       nx[RS_DRAPE_TILE], ny[RS_DRAPE_TILE], nz[RS_DRAPE_TILE];
  double       qx[RS_DRAPE_TILE], qy[RS_DRAPE_TILE], qz[RS_DRAPE_TILE];
  double       fx[RS_DRAPE_TILE], fy[RS_DRAPE_TILE], fz[RS_DRAPE_TILE];

  for (int base = 0; base < nfull; base += RS_DRAPE_TILE)
  {
    const int n = (nfull - base < RS_DRAPE_TILE) ? (nfull - base) : RS_DRAPE_TILE;
    for (int j = 0; j < n; j++)
    {
      const size_t o = (size_t)(base + j) * 3u;
      px[j] = there[o];
      py[j] = there[o + 1u];
      pz[j] = there[o + 2u];
      nx[j] = facing[o];
      ny[j] = facing[o + 1u];
      nz[j] = facing[o + 2u];
    }
    for (int j = 0; j < n; j++)
    {
      qx[j] = ((px[j] * t0 + py[j] * t1) + pz[j] * t2) + sx;
      qy[j] = ((px[j] * t3 + py[j] * t4) + pz[j] * t5) + sy;
      qz[j] = ((px[j] * t6 + py[j] * t7) + pz[j] * t8) + sz;
      fx[j] = (nx[j] * t0 + ny[j] * t1) + nz[j] * t2;
      fy[j] = (nx[j] * t3 + ny[j] * t4) + nz[j] * t5;
      fz[j] = (nx[j] * t6 + ny[j] * t7) + nz[j] * t8;
    }
    rs_drape_scatter(n, full_idx + base, (sums != NULL) ? (slot_full + base) : NULL,
                     (sums != NULL) ? (w_full + base) : NULL, qx, qy, qz, fx, fy, fz, hinge3, pos,
                     norm, sums);
  }

  const double b0 = base9[0], b1 = base9[1], b2 = base9[2];
  const double b3 = base9[3], b4 = base9[4], b5 = base9[5];
  const double b6 = base9[6], b7 = base9[7], b8 = base9[8];
  const double hx = hinge3[0], hy = hinge3[1], hz = hinge3[2];
  const double ax = (about3 != NULL) ? about3[0] : 0.0;
  const double ay = (about3 != NULL) ? about3[1] : 0.0;
  const double az = (about3 != NULL) ? about3[2] : 0.0;

  for (int base = 0; base < nmid; base += RS_DRAPE_TILE)
  {
    const int n = (nmid - base < RS_DRAPE_TILE) ? (nmid - base) : RS_DRAPE_TILE;
    for (int j = 0; j < n; j++)
    {
      const size_t o = (size_t)(base + j) * 3u;
      double       p[3] = {at_pts[o] - ax, at_pts[o + 1u] - ay, at_pts[o + 2u] - az};
      double       nv[3] = {out_nrm[o], out_nrm[o + 1u], out_nrm[o + 2u]};
      const double sh = share[base + j];
      for (int r = 0; r < nrot; r++)
      {
        const int ia = (int)rot_axes[2 * r], ib = (int)rot_axes[2 * r + 1];
        if ((unsigned)ia >= 3u || (unsigned)ib >= 3u)
        {
          continue;
        }
        const double ang = rot_rads[r] * sh;
        const double c = cos(ang), s = sin(ang);
        const double pi = p[ia], pj = p[ib], ni = nv[ia], nj = nv[ib];
        p[ia] = c * pi - s * pj;
        p[ib] = s * pi + c * pj;
        nv[ia] = c * ni - s * nj;
        nv[ib] = s * ni + c * nj;
      }
      px[j] = p[0] + ax;
      py[j] = p[1] + ay;
      pz[j] = p[2] + az;
      nx[j] = nv[0];
      ny[j] = nv[1];
      nz[j] = nv[2];
    }
    for (int j = 0; j < n; j++)
    {
      qx[j] = ((px[j] * b0 + py[j] * b1) + pz[j] * b2) + hx;
      qy[j] = ((px[j] * b3 + py[j] * b4) + pz[j] * b5) + hy;
      qz[j] = ((px[j] * b6 + py[j] * b7) + pz[j] * b8) + hz;
      fx[j] = (nx[j] * b0 + ny[j] * b1) + nz[j] * b2;
      fy[j] = (nx[j] * b3 + ny[j] * b4) + nz[j] * b5;
      fz[j] = (nx[j] * b6 + ny[j] * b7) + nz[j] * b8;
    }
    rs_drape_scatter(n, mid_idx + base, (sums != NULL) ? (slot_mid + base) : NULL,
                     (sums != NULL) ? (w_mid + base) : NULL, qx, qy, qz, fx, fy, fz, hinge3, pos,
                     norm, sums);
  }
}

/** Finalize two-sided weighted garment `sums` into `(pos, norm)` at `held_idx` via SoA SIMD. */
void rs_drape_finish(int nheld, const int64_t *restrict held_idx, const double *restrict sums,
                     double *restrict pos, double *restrict norm)
{
  double  s0[RS_DRAPE_TILE], s1[RS_DRAPE_TILE], s2[RS_DRAPE_TILE];
  double  s3[RS_DRAPE_TILE], s4[RS_DRAPE_TILE], s5[RS_DRAPE_TILE];
  double  s6[RS_DRAPE_TILE], s7[RS_DRAPE_TILE], s8[RS_DRAPE_TILE], sw[RS_DRAPE_TILE];
  double  p0[RS_DRAPE_TILE], p1[RS_DRAPE_TILE], p2[RS_DRAPE_TILE];
  double  ox[RS_DRAPE_TILE], oy[RS_DRAPE_TILE], oz[RS_DRAPE_TILE];
  double  fx[RS_DRAPE_TILE], fy[RS_DRAPE_TILE], fz[RS_DRAPE_TILE];
  uint8_t ok[RS_DRAPE_TILE];

  for (int base = 0; base < nheld; base += RS_DRAPE_TILE)
  {
    const int n = (nheld - base < RS_DRAPE_TILE) ? (nheld - base) : RS_DRAPE_TILE;
    for (int j = 0; j < n; j++)
    {
      const size_t so = (size_t)(base + j) * 10u;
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
    for (int j = 0; j < n; j++)
    {
      const double w_sum = sw[j];
      const int    valid = fabs(w_sum) > 1e-30;
      const double inv_w = valid ? (1.0 / w_sum) : 0.0;
      const double px = s0[j] * inv_w, py = s1[j] * inv_w, pz = s2[j] * inv_w;
      const double jx = s6[j] * inv_w, jy = s7[j] * inv_w, jz = s8[j] * inv_w;
      const double rx = p0[j] - jx, ry = p1[j] - jy, rz = p2[j] - jz;
      const double reach = sqrt((rx * rx + ry * ry) + rz * rz);
      const double ax = px - jx, ay = py - jy, az = pz - jz;
      const double anrm = sqrt((ax * ax + ay * ay) + az * az);
      const double scale = reach / ((anrm > 1e-12) ? anrm : 1e-12);
      ox[j] = jx + ax * scale;
      oy[j] = jy + ay * scale;
      oz[j] = jz + az * scale;
      fx[j] = s3[j] * inv_w;
      fy[j] = s4[j] * inv_w;
      fz[j] = s5[j] * inv_w;
      ok[j] = (uint8_t)valid;
    }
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
}
