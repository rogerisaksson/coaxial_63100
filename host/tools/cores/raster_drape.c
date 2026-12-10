/** raster_drape.c - C11 cloth and garment vertex drape skinning kernels (`raster.py`). */
#include <math.h>
#include <stddef.h>
#include <stdint.h>

static inline void rs_drape_store(int64_t dst_i, int64_t slot_i, double w, double qx, double qy,
                                  double qz, double fx, double fy, double fz,
                                  const double *restrict hinge3, double *restrict pos,
                                  double *restrict norm, double *restrict sums)
{
  if (sums == NULL)
  {
    const size_t dst = (size_t)dst_i * 3u;
    pos[dst] = qx;
    pos[dst + 1u] = qy;
    pos[dst + 2u] = qz;
    norm[dst] = fx;
    norm[dst + 1u] = fy;
    norm[dst + 2u] = fz;
  }
  else
  {
    const size_t so = (size_t)slot_i * 10u;
    sums[so] += qx * w;
    sums[so + 1u] += qy * w;
    sums[so + 2u] += qz * w;
    sums[so + 3u] += fx * w;
    sums[so + 4u] += fy * w;
    sums[so + 5u] += fz * w;
    sums[so + 6u] += hinge3[0] * w;
    sums[so + 7u] += hinge3[1] * w;
    sums[so + 8u] += hinge3[2] * w;
    sums[so + 9u] += w;
  }
}

/** Skin one garment row's `full` and `mid` vertices directly into `(pos, norm)` or `sums`. */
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

  for (int k = 0; k < nfull; k++)
  {
    const size_t o = (size_t)k * 3u;
    const double px = there[o], py = there[o + 1u], pz = there[o + 2u];
    const double nx = facing[o], ny = facing[o + 1u], nz = facing[o + 2u];
    rs_drape_store(full_idx[k], (sums != NULL) ? slot_full[k] : 0, (sums != NULL) ? w_full[k] : 0.0,
                   ((px * t0 + py * t1) + pz * t2) + sx, ((px * t3 + py * t4) + pz * t5) + sy,
                   ((px * t6 + py * t7) + pz * t8) + sz, (nx * t0 + ny * t1) + nz * t2,
                   (nx * t3 + ny * t4) + nz * t5, (nx * t6 + ny * t7) + nz * t8, hinge3, pos, norm,
                   sums);
  }

  const double b0 = base9[0], b1 = base9[1], b2 = base9[2];
  const double b3 = base9[3], b4 = base9[4], b5 = base9[5];
  const double b6 = base9[6], b7 = base9[7], b8 = base9[8];
  const double hx = hinge3[0], hy = hinge3[1], hz = hinge3[2];
  const double ax = (about3 != NULL) ? about3[0] : 0.0;
  const double ay = (about3 != NULL) ? about3[1] : 0.0;
  const double az = (about3 != NULL) ? about3[2] : 0.0;

  for (int k = 0; k < nmid; k++)
  {
    const size_t o = (size_t)k * 3u;
    double       p[3] = {at_pts[o] - ax, at_pts[o + 1u] - ay, at_pts[o + 2u] - az};
    double       n[3] = {out_nrm[o], out_nrm[o + 1u], out_nrm[o + 2u]};
    const double sh = share[k];
    for (int r = 0; r < nrot; r++)
    {
      const int ia = (int)rot_axes[2 * r], ib = (int)rot_axes[2 * r + 1];
      if ((unsigned)ia >= 3u || (unsigned)ib >= 3u)
      {
        continue;
      }
      const double ang = rot_rads[r] * sh;
      const double c = cos(ang), s = sin(ang);
      const double pi = p[ia], pj = p[ib], ni = n[ia], nj = n[ib];
      p[ia] = c * pi - s * pj;
      p[ib] = s * pi + c * pj;
      n[ia] = c * ni - s * nj;
      n[ib] = s * ni + c * nj;
    }
    p[0] += ax;
    p[1] += ay;
    p[2] += az;
    rs_drape_store(mid_idx[k], (sums != NULL) ? slot_mid[k] : 0, (sums != NULL) ? w_mid[k] : 0.0,
                   ((p[0] * b0 + p[1] * b1) + p[2] * b2) + hx,
                   ((p[0] * b3 + p[1] * b4) + p[2] * b5) + hy,
                   ((p[0] * b6 + p[1] * b7) + p[2] * b8) + hz, (n[0] * b0 + n[1] * b1) + n[2] * b2,
                   (n[0] * b3 + n[1] * b4) + n[2] * b5, (n[0] * b6 + n[1] * b7) + n[2] * b8, hinge3,
                   pos, norm, sums);
  }
}

/** Finalize two-sided weighted garment `sums` into `(pos, norm)` at `held_idx` preserving reach. */
void rs_drape_finish(int nheld, const int64_t *restrict held_idx, const double *restrict sums,
                     double *restrict pos, double *restrict norm)
{
  for (int k = 0; k < nheld; k++)
  {
    const size_t so = (size_t)k * 10u;
    const size_t dst = (size_t)held_idx[k] * 3u;
    const double w_sum = sums[so + 9u];
    if (!(fabs(w_sum) > 1e-30))
    {
      continue;
    }
    const double inv_w = 1.0 / w_sum;
    const double px = sums[so] * inv_w, py = sums[so + 1u] * inv_w, pz = sums[so + 2u] * inv_w;
    const double fx = sums[so + 3u] * inv_w, fy = sums[so + 4u] * inv_w, fz = sums[so + 5u] * inv_w;
    const double jx = sums[so + 6u] * inv_w, jy = sums[so + 7u] * inv_w, jz = sums[so + 8u] * inv_w;
    const double rx = pos[dst] - jx, ry = pos[dst + 1u] - jy, rz = pos[dst + 2u] - jz;
    const double reach = sqrt((rx * rx + ry * ry) + rz * rz);
    const double ax = px - jx, ay = py - jy, az = pz - jz;
    const double anrm = sqrt((ax * ax + ay * ay) + az * az);
    const double scale = reach / ((anrm > 1e-12) ? anrm : 1e-12);
    pos[dst] = jx + ax * scale;
    pos[dst + 1u] = jy + ay * scale;
    pos[dst + 2u] = jz + az * scale;
    norm[dst] = fx;
    norm[dst + 1u] = fy;
    norm[dst + 2u] = fz;
  }
}
