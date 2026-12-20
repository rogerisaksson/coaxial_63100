/** identify.c - SIMD C11 capsule self-contact, hem kinematics, and low-pass kernels for sysid. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "wbc_libm.h"
#include "wbc_np.h"

#define ID_MAX_BODIES 64
#define ID_MAX_JOINTS 64
#define ID_MAX_CAPS   96 /* of each, at most */
#define ID_MAX_CHAIN  32
#define ID_LANES      8

/* The library's entries, as tools.cores.identify calls them. */
void id_lowpass(double *restrict x, int n, int cols, double a);
int  id_self_hit(int n, int stride, int quat_at, int q_at, const double *restrict ys, int nb,
                 const int32_t *restrict parent, const double *restrict b_pos, const double *restrict b_rot,
                 const int32_t *restrict j_span, int nj_tot, const int32_t *restrict j_idx,
                 const double *restrict j_ax, const double *restrict j_pos, const uint8_t *restrict j_has_pos,
                 int ncaps, const int32_t *restrict ck, const double *restrict ca, const double *restrict cb,
                 int npairs, const int32_t *restrict pair_a, const int32_t *restrict pair_b,
                 const double *restrict reach_sq, const double *restrict rad_sq, int ndrv,
                 const uint8_t *restrict pdrv, const uint64_t *restrict pdrv_mask, uint8_t *restrict out);
int  id_hem_anchor(int n, int stride, int quat_at, int gyro_at, int accel_at, int q_at, int qd_at, double dt,
                   const double *restrict ys, int nlinks, const double *restrict link_pos,
                   const double *restrict link_rot, const int32_t *restrict j_span, int nj_tot,
                   const int32_t *restrict j_idx, const double *restrict j_ax, const double *restrict end_pos,
                   double *restrict ap_out, double *restrict om_out, double *restrict alb_out);

/** Bidirectional first-order low-pass filter on contiguous `(n, cols)` row-major float64 array. */
void id_lowpass(double *restrict x, int n, int cols, double a)
{
  if ((x != NULL) && (n >= 2) && (cols >= 1))
  {
    const size_t w = (size_t)cols;
    for (int k = 1; k < n; k++)
    {
      double *restrict       cur = &x[(size_t)k * w];
      const double *restrict prv = &x[((size_t)k - 1U) * w];
      for (int c = 0; c < cols; c++)
      {
        cur[c] += a * (prv[c] - cur[c]);
      }
    }
    for (int k = n - 2; k >= 0; k--)
    {
      double *restrict       cur = &x[(size_t)k * w];
      const double *restrict nxt = &cur[w];
      for (int c = 0; c < cols; c++)
      {
        cur[c] += a * (nxt[c] - cur[c]);
      }
    }
  }
}

static inline void id_quat_rot(double qw, double qx, double qy, double qz, double r[9])
{
  const double xx = qx * qx;
  const double yy = qy * qy;
  const double zz = qz * qz;
  const double xy = qx * qy;
  const double xz = qx * qz;
  const double yz = qy * qz;
  const double wx = qw * qx;
  const double wy = qw * qy;
  const double wz = qw * qz;

  r[0] = 1.0 - (2.0 * (yy + zz));
  r[1] = 2.0 * (xy - wz);
  r[2] = 2.0 * (xz + wy);
  r[3] = 2.0 * (xy + wz);
  r[4] = 1.0 - (2.0 * (xx + zz));
  r[5] = 2.0 * (yz - wx);
  r[6] = 2.0 * (xz - wy);
  r[7] = 2.0 * (yz + wx);
  r[8] = 1.0 - (2.0 * (xx + yy));
}

/* `out` = the lanes' rotations `R` each by the vector `v`. */
static inline void id_rot_vec(const double R[9][ID_LANES], const double v[3], double out[3][ID_LANES])
{
  for (int i = 0; i < 3; i++)
  {
    for (int l = 0; l < ID_LANES; l++)
    {
      out[i][l] = ((R[3 * i][l] * v[0]) + (R[(3 * i) + 1][l] * v[1])) + (R[(3 * i) + 2][l] * v[2]);
    }
  }
}

/* `out` = the lanes' rotations `R` each by the one rotation `br`. */
static inline void id_rot_mul(const double R[9][ID_LANES], const double br[9], double out[9][ID_LANES])
{
  for (int i = 0; i < 3; i++)
  {
    for (int j = 0; j < 3; j++)
    {
      const double b0 = br[j];
      const double b1 = br[3 + j];
      const double b2 = br[6 + j];
      for (int l = 0; l < ID_LANES; l++)
      {
        out[(3 * i) + j][l] = ((R[3 * i][l] * b0) + (R[(3 * i) + 1][l] * b1)) + (R[(3 * i) + 2][l] * b2);
      }
    }
  }
}

/* `out` = the lanes' rotations `R` each by its lane's turn `dr`. */
static inline void id_rot_turn(const double R[9][ID_LANES], const double dr[9][ID_LANES], double out[9][ID_LANES])
{
  for (int i = 0; i < 3; i++)
  {
    for (int j = 0; j < 3; j++)
    {
      for (int l = 0; l < ID_LANES; l++)
      {
        out[(3 * i) + j][l] = ((R[3 * i][l] * dr[j][l]) + (R[(3 * i) + 1][l] * dr[3 + j][l]))
                              + (R[(3 * i) + 2][l] * dr[6 + j][l]);
      }
    }
  }
}

static inline void id_rot_copy(const double from[9][ID_LANES], double to[9][ID_LANES])
{
  for (int d = 0; d < 9; d++)
  {
    for (int l = 0; l < ID_LANES; l++)
    {
      to[d][l] = from[d][l];
    }
  }
}

/* Each lane's turn `dr` about `ax` by its row's joint angle, column `q_ji`; a lane past `m` reads row 0. */
static void id_joint_turn(int m, int stride, int q_ji, const double *ys, const double ax[3], double dr[9][ID_LANES])
{
  for (int l = 0; l < ID_LANES; l++)
  {
    const int    row = (l < m) ? l : 0;
    const double hq = 0.5 * ys[((size_t)row * (size_t)stride) + (size_t)q_ji];
    const double cq = (fabs(hq) < LM_FAR) ? lm_cos_near(hq) : wbc_cos(hq);
    const double sq = (fabs(hq) < LM_FAR) ? lm_sin_near(hq) : wbc_sin(hq);
    double       d_one[9];

    id_quat_rot(cq, sq * ax[0], sq * ax[1], sq * ax[2], d_one);
    for (int d = 0; d < 9; d++)
    {
      dr[d][l] = d_one[d];
    }
  }
}

/* The root body's pose in each lane: at the origin, turned by its row's quaternion. */
static void id_pose_root(int m, int stride, int quat_at, const double *ys, double xpos[3][ID_LANES],
                         double xmat[9][ID_LANES])
{
  for (int l = 0; l < ID_LANES; l++)
  {
    const int     row = (l < m) ? l : 0;
    const double *q = &ys[((size_t)row * (size_t)stride) + (size_t)quat_at];
    double        r0[9];

    id_quat_rot(q[0], q[1], q[2], q[3], r0);
    xpos[0][l] = 0.0;
    xpos[1][l] = 0.0;
    xpos[2][l] = 0.0;
    for (int d = 0; d < 9; d++)
    {
      xmat[d][l] = r0[d];
    }
  }
}

/* A body's pose turned by a joint about `ax`, column `q_ji` its angle: about its place `jp` where `has_jp`. */
static void id_pose_joint(int m, int stride, int q_ji, const double *ys, const double ax[3], const double jp[3],
                          uint8_t has_jp, double xpos[3][ID_LANES], double xmat[9][ID_LANES])
{
  double dr[9][ID_LANES];
  double rn[9][ID_LANES];

  id_joint_turn(m, stride, q_ji, ys, ax, dr);
  id_rot_turn(xmat, dr, rn);
  if (has_jp != 0u)
  {
    for (int i = 0; i < 3; i++)
    {
      for (int l = 0; l < ID_LANES; l++)
      {
        const double r_jp = ((xmat[3 * i][l] * jp[0]) + (xmat[(3 * i) + 1][l] * jp[1]))
                            + (xmat[(3 * i) + 2][l] * jp[2]);
        const double rn_jp = ((rn[3 * i][l] * jp[0]) + (rn[(3 * i) + 1][l] * jp[1]))
                             + (rn[(3 * i) + 2][l] * jp[2]);
        xpos[i][l] = (xpos[i][l] + r_jp) - rn_jp;
      }
    }
  }
  id_rot_copy(rn, xmat);
}

static void id_pose_block(int m, int stride, int quat_at, int q_at, const double *restrict ys,
                          int nb, const int32_t *restrict parent, const double *restrict b_pos,
                          const double *restrict b_rot, const int32_t *restrict j_span,
                          int nj_tot, const int32_t *restrict j_idx, const double *restrict j_ax,
                          const double *restrict j_pos, const uint8_t *restrict j_has_pos,
                          double xpos[ID_MAX_BODIES][3][ID_LANES],
                          double xmat[ID_MAX_BODIES][9][ID_LANES])
{
  id_pose_root(m, stride, quat_at, ys, xpos[0], xmat[0]);
  for (int k = 1; k < nb; k++)
  {
    const int     pk = (int)parent[k];
    if ((pk < 0) || (pk >= k))
    {
      continue;
    }
    const double *bp = &b_pos[3 * k];
    const int     j0 = (int)j_span[2 * k];
    const int     j1 = (int)j_span[(2 * k) + 1];

    for (int i = 0; i < 3; i++)
    {
      for (int l = 0; l < ID_LANES; l++)
      {
        xpos[k][i][l] = xpos[pk][i][l]
                        + (((xmat[pk][3 * i][l] * bp[0]) + (xmat[pk][(3 * i) + 1][l] * bp[1]))
                           + (xmat[pk][(3 * i) + 2][l] * bp[2]));
      }
    }
    id_rot_mul(xmat[pk], &b_rot[9 * k], xmat[k]);
    for (int jn = j0; jn < j1; jn++)
    {
      if ((jn < 0) || (jn >= nj_tot) || (jn >= ID_MAX_JOINTS))
      {
        break;
      }
      const int ji = (int)j_idx[jn];
      if ((ji < 0) || ((q_at + ji) < 0) || ((q_at + ji) >= stride))
      {
        continue;
      }
      id_pose_joint(m, stride, q_at + ji, ys, &j_ax[3 * jn], &j_pos[3 * jn], j_has_pos[jn], xpos[k], xmat[k]);
    }
  }
}

static void id_caps_block(int ncaps, int nb, const int32_t *restrict ck, const double *restrict ca,
                          const double *restrict cb, const double xpos[ID_MAX_BODIES][3][ID_LANES],
                          const double xmat[ID_MAX_BODIES][9][ID_LANES],
                          double pa[ID_MAX_CAPS][3][ID_LANES], double pb[ID_MAX_CAPS][3][ID_LANES],
                          double mid[ID_MAX_CAPS][3][ID_LANES])
{
  for (int c = 0; c < ncaps; c++)
  {
    const int     b = (int)ck[c];
    if ((b < 0) || (b >= nb) || (b >= ID_MAX_BODIES))
    {
      continue;
    }
    const double * end_a = &ca[3 * c];
    const double * end_b = &cb[3 * c];

    for (int i = 0; i < 3; i++)
    {
      for (int l = 0; l < ID_LANES; l++)
      {
        const double va = xpos[b][i][l]
                          + (((xmat[b][3 * i][l] * end_a[0]) + (xmat[b][(3 * i) + 1][l] * end_a[1]))
                             + (xmat[b][(3 * i) + 2][l] * end_a[2]));
        const double vb = xpos[b][i][l]
                          + (((xmat[b][3 * i][l] * end_b[0]) + (xmat[b][(3 * i) + 1][l] * end_b[1]))
                             + (xmat[b][(3 * i) + 2][l] * end_b[2]));
        pa[c][i][l] = va;
        pb[c][i][l] = vb;
        mid[c][i][l] = 0.5 * (va + vb);
      }
    }
  }
}

static int id_segment_over(double p1x, double p1y, double p1z, double q1x, double q1y, double q1z,
                           double p2x, double p2y, double p2z, double q2x, double q2y, double q2z,
                           double rad_sq)
{
  const double d1x = q1x - p1x;
  const double d1y = q1y - p1y;
  const double d1z = q1z - p1z;
  const double d2x = q2x - p2x;
  const double d2y = q2y - p2y;
  const double d2z = q2z - p2z;
  const double rx = p1x - p2x;
  const double ry = p1y - p2y;
  const double rz = p1z - p2z;
  const double a = ((d1x * d1x) + (d1y * d1y)) + (d1z * d1z);
  const double e = ((d2x * d2x) + (d2y * d2y)) + (d2z * d2z);
  const double f = ((d2x * rx) + (d2y * ry)) + (d2z * rz);
  const double c = ((d1x * rx) + (d1y * ry)) + (d1z * rz);
  const double b = ((d1x * d2x) + (d1y * d2y)) + (d1z * d2z);
  const double den = (a * e) - (b * b);
  double       s = (den > 1e-12) ? npclip(((b * f) - (c * e)) / npmaximum(den, 1e-12), 0.0, 1.0) : 0.0;
  double       t = (e > 1e-12) ? (((b * s) + f) / npmaximum(e, 1e-12)) : 0.0;
  const bool   lo = (t < 0.0);
  const bool   hi = (t > 1.0);

  t = npclip(t, 0.0, 1.0);
  if (lo)
  {
    s = (a > 1e-12) ? npclip((-c) / npmaximum(a, 1e-12), 0.0, 1.0) : 0.0;
  }
  if (hi)
  {
    s = (a > 1e-12) ? npclip((b - c) / npmaximum(a, 1e-12), 0.0, 1.0) : 0.0;
  }
  const double dx = (p1x + (s * d1x)) - (p2x + (t * d2x));
  const double dy = (p1y + (s * d1y)) - (p2y + (t * d2y));
  const double dz = (p1z + (s * d1z)) - (p2z + (t * d2z));
  return (((dx * dx) + (dy * dy)) + (dz * dz)) < rad_sq;
}

/** Evaluate capsule-pair self-overlaps across `n` edge rows and project onto `ndrv` driven joints. */
/* Each lane's squared distance `dm2` between two capsules' mids: whether any of the block's `m` rows is within
 * `rsq`. */
static bool id_pair_near(int m, const double ma[3][ID_LANES], const double mb[3][ID_LANES], double rsq,
                         double dm2[ID_LANES])
{
  unsigned int any_near = 0U;

  for (int l = 0; l < ID_LANES; l++)
  {
    const double mx = ma[0][l] - mb[0][l];
    const double my = ma[1][l] - mb[1][l];
    const double mz = ma[2][l] - mb[2][l];
    dm2[l] = ((mx * mx) + (my * my)) + (mz * mz);
  }
  for (int l = 0; l < m; l++)
  {
    any_near |= (dm2[l] < rsq) ? 1U : 0U;
  }
  return any_near != 0U;
}

/* Pair `p`'s drives marked in each row where its capsules overlap: in the row's mask up to 64 drives, else in
 * its bytes. */
static void id_pair_mark(int m, const double dm2[ID_LANES], double rsq, double csq, const double pa_a[3][ID_LANES],
                         const double pb_a[3][ID_LANES], const double pa_b[3][ID_LANES],
                         const double pb_b[3][ID_LANES], int ndrv, int p, const uint8_t *pdrv,
                         const uint64_t *pdrv_mask, uint64_t masks[ID_LANES], uint8_t *out_blk)
{
  for (int l = 0; l < m; l++)
  {
    if ((dm2[l] < rsq)
        && id_segment_over(pa_a[0][l], pa_a[1][l], pa_a[2][l], pb_a[0][l], pb_a[1][l], pb_a[2][l],
                           pa_b[0][l], pa_b[1][l], pa_b[2][l], pb_b[0][l], pb_b[1][l], pb_b[2][l], csq))
    {
      if (ndrv <= 64)
      {
        masks[l] |= pdrv_mask[p];
      }
      else
      {
        uint8_t       *dst = &out_blk[(size_t)l * (size_t)ndrv];
        const uint8_t *src = &pdrv[(size_t)p * (size_t)ndrv];
        for (int d = 0; d < ndrv; d++)
        {
          dst[d] |= src[d];
        }
      }
    }
  }
}

/* The rows' masks of up to 64 drives laid out as bytes, a row with none left as it is. */
static void id_masks_out(int m, int ndrv, const uint64_t masks[ID_LANES], uint8_t *out_blk)
{
  for (int l = 0; l < m; l++)
  {
    const uint64_t mk = masks[l];
    if (mk != 0u)
    {
      uint8_t *dst = &out_blk[(size_t)l * (size_t)ndrv];
      for (int d = 0; d < ndrv; d++)
      {
        dst[d] = (uint8_t)((mk >> (uint32_t)d) & 1u);
      }
    }
  }
}

int id_self_hit(int n, int stride, int quat_at, int q_at, const double *restrict ys,
                int nb, const int32_t *restrict parent, const double *restrict b_pos,
                const double *restrict b_rot, const int32_t *restrict j_span,
                int nj_tot, const int32_t *restrict j_idx, const double *restrict j_ax,
                const double *restrict j_pos, const uint8_t *restrict j_has_pos,
                int ncaps, const int32_t *restrict ck, const double *restrict ca,
                const double *restrict cb, int npairs, const int32_t *restrict pair_a,
                const int32_t *restrict pair_b, const double *restrict reach_sq,
                const double *restrict rad_sq, int ndrv, const uint8_t *restrict pdrv,
                const uint64_t *restrict pdrv_mask, uint8_t *restrict out)
{
  const bool bad = (nb <= 0) || (nb > ID_MAX_BODIES) || (nj_tot < 0) || (nj_tot > ID_MAX_JOINTS)
                   || (ncaps < 0) || (ncaps > ID_MAX_CAPS) || (ndrv < 0) || (stride < 1)
                   || (quat_at < 0) || ((quat_at + 4) > stride) || (q_at < 0);
  const bool any = (!bad) && (n > 0) && (ndrv != 0);
  int        done = -1;

  if (!bad)
  {
    done = 0;
    if (any)
    {
      (void)memset(out, 0, (size_t)n * (size_t)ndrv);
    }
  }
  if (any && (npairs > 0))
  {
    _Alignas(64) double xpos[ID_MAX_BODIES][3][ID_LANES] = {{{0.0}}};
    _Alignas(64) double xmat[ID_MAX_BODIES][9][ID_LANES] = {{{0.0}}};
    _Alignas(64) double pa[ID_MAX_CAPS][3][ID_LANES] = {{{0.0}}};
    _Alignas(64) double pb[ID_MAX_CAPS][3][ID_LANES] = {{{0.0}}};
    _Alignas(64) double mid[ID_MAX_CAPS][3][ID_LANES] = {{{0.0}}};

    for (int base_t = 0; base_t < n; base_t += ID_LANES)
    {
      const int     m = ((n - base_t) < ID_LANES) ? (n - base_t) : ID_LANES;
      const double *ys_blk = &ys[(size_t)base_t * (size_t)stride];
      uint8_t      *out_blk = &out[(size_t)base_t * (size_t)ndrv];
      uint64_t      masks[ID_LANES] = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};

      id_pose_block(m, stride, quat_at, q_at, ys_blk, nb, parent, b_pos, b_rot, j_span,
                    nj_tot, j_idx, j_ax, j_pos, j_has_pos, xpos, xmat);
      id_caps_block(ncaps, nb, ck, ca, cb, xpos, xmat, pa, pb, mid);

      for (int p = 0; p < npairs; p++)
      {
        const int ia = (int)pair_a[p];
        const int ib = (int)pair_b[p];
        double    dm2[ID_LANES];
        if ((ia < 0) || (ia >= ncaps) || (ib < 0) || (ib >= ncaps))
        {
          continue;
        }
        if (id_pair_near(m, mid[ia], mid[ib], reach_sq[p], dm2))
        {
          id_pair_mark(m, dm2, reach_sq[p], rad_sq[p], pa[ia], pb[ia], pa[ib], pb[ib], ndrv, p, pdrv, pdrv_mask,
                       masks, out_blk);
        }
      }
      if (ndrv <= 64)
      {
        id_masks_out(m, ndrv, masks, out_blk);
      }
    }
  }
  return done;
}

static inline void id_cross_lanes(const double u[3][ID_LANES], const double v[3][ID_LANES],
                                  double c[3][ID_LANES])
{
  for (int l = 0; l < ID_LANES; l++)
  {
    c[0][l] = (u[1][l] * v[2][l]) - (u[2][l] * v[1][l]);
    c[1][l] = (u[2][l] * v[0][l]) - (u[0][l] * v[2][l]);
    c[2][l] = (u[0][l] * v[1][l]) - (u[1][l] * v[0][l]);
  }
}

static void id_hem_init_block(int m, int stride, int quat_at, int gyro_at, int accel_at, double dt,
                              const double *restrict ys, double R[9][ID_LANES],
                              double wv[3][ID_LANES], double al[3][ID_LANES], double a[3][ID_LANES])
{
  for (int l = 0; l < ID_LANES; l++)
  {
    const int     row = (l < m) ? l : 0;
    const int     next = row + 1;
    const double *r0_row = &ys[(size_t)row * (size_t)stride];
    const double *r1_row = &ys[(size_t)next * (size_t)stride];
    const double *q0 = &r0_row[quat_at];
    const double *q1 = &r1_row[quat_at];
    const double *g0 = &r0_row[gyro_at];
    const double *g1 = &r1_row[gyro_at];
    const double *acc1 = &r1_row[accel_at];
    double        rot0[9];
    double        rot1[9];
    double        dg[3];

    id_quat_rot(q0[0], q0[1], q0[2], q0[3], rot0);
    id_quat_rot(q1[0], q1[1], q1[2], q1[3], rot1);
    dg[0] = (g1[0] - g0[0]) / dt;
    dg[1] = (g1[1] - g0[1]) / dt;
    dg[2] = (g1[2] - g0[2]) / dt;
    for (int d = 0; d < 9; d++)
    {
      R[d][l] = rot0[d];
    }
    for (int i = 0; i < 3; i++)
    {
      wv[i][l] = ((rot0[3 * i] * g0[0]) + (rot0[(3 * i) + 1] * g0[1])) + (rot0[(3 * i) + 2] * g0[2]);
      al[i][l] = ((rot0[3 * i] * dg[0]) + (rot0[(3 * i) + 1] * dg[1])) + (rot0[(3 * i) + 2] * dg[2]);
      a[i][l] = ((rot1[3 * i] * acc1[0]) + (rot1[(3 * i) + 1] * acc1[1])) + (rot1[(3 * i) + 2] * acc1[2]);
    }
  }
}

/* `out` = a link's acceleration `a` carried out along `v` in the lanes' frames `R`: with the angular
 * acceleration's and the centripetal terms of the offset. */
static inline void id_hem_reach(const double R[9][ID_LANES], const double wv[3][ID_LANES], const double al[3][ID_LANES],
                         const double a[3][ID_LANES], const double v[3], double out[3][ID_LANES])
{
  double dp[3][ID_LANES];
  double wdp[3][ID_LANES];
  double wwdp[3][ID_LANES];
  double aldp[3][ID_LANES];

  id_rot_vec(R, v, dp);
  id_cross_lanes(al, dp, aldp);
  id_cross_lanes(wv, dp, wdp);
  id_cross_lanes(wv, wdp, wwdp);
  for (int i = 0; i < 3; i++)
  {
    for (int l = 0; l < ID_LANES; l++)
    {
      out[i][l] = (a[i][l] + aldp[i][l]) + wwdp[i][l];
    }
  }
}

static void id_hem_link_step(int m, int stride, int q_at, int qd_at, double dt,
                             const double *restrict ys, const double bp[3], const double br[9],
                             int j0, int j1, int nj_tot, const int32_t *restrict j_idx,
                             const double *restrict j_ax, double R[9][ID_LANES],
                             double wv[3][ID_LANES], double al[3][ID_LANES], double a[3][ID_LANES])
{
  double rn[9][ID_LANES];

  id_hem_reach(R, wv, al, a, bp, a);
  id_rot_mul(R, br, rn);
  id_rot_copy(rn, R);
  for (int jn = j0; jn < j1; jn++)
  {
    if ((jn < 0) || (jn >= nj_tot) || (jn >= ID_MAX_JOINTS))
    {
      break;
    }
    const int     ji = (int)j_idx[jn];
    if ((ji < 0) || ((q_at + ji) >= stride) || ((qd_at + ji) >= stride))
    {
      continue;
    }
    const double *ax = &j_ax[3 * jn];
    double        sw[3][ID_LANES];
    double        wsw[3][ID_LANES];
    double        dr[9][ID_LANES];
    double        qd_v[ID_LANES];
    double        qdd_v[ID_LANES];

    id_rot_vec(R, ax, sw);
    id_cross_lanes(wv, sw, wsw);
    for (int l = 0; l < ID_LANES; l++)
    {
      const int     row = (l < m) ? l : 0;
      const int     next = row + 1;
      const double *r0_row = &ys[(size_t)row * (size_t)stride];
      const double *r1_row = &ys[(size_t)next * (size_t)stride];
      const double  hq = 0.5 * r0_row[q_at + ji];
      const double  qd0 = r0_row[qd_at + ji];
      const double  cq = (fabs(hq) < LM_FAR) ? lm_cos_near(hq) : wbc_cos(hq);
      const double  sq = (fabs(hq) < LM_FAR) ? lm_sin_near(hq) : wbc_sin(hq);
      double        d_one[9];

      qd_v[l] = qd0;
      qdd_v[l] = (r1_row[qd_at + ji] - qd0) / dt;
      id_quat_rot(cq, sq * ax[0], sq * ax[1], sq * ax[2], d_one);
      for (int d = 0; d < 9; d++)
      {
        dr[d][l] = d_one[d];
      }
    }
    for (int i = 0; i < 3; i++)
    {
      for (int l = 0; l < ID_LANES; l++)
      {
        al[i][l] = (al[i][l] + (sw[i][l] * qdd_v[l])) + (wsw[i][l] * qd_v[l]);
        wv[i][l] = wv[i][l] + (sw[i][l] * qd_v[l]);
      }
    }
    id_rot_turn(R, dr, rn);
    id_rot_copy(rn, R);
  }
}

/** Propagate pelvic IMU and encoder chain kinematics to hem anchor `(ap, om, alb)` across `n` steps. */
int id_hem_anchor(int n, int stride, int quat_at, int gyro_at, int accel_at, int q_at, int qd_at,
                  double dt, const double *restrict ys, int nlinks, const double *restrict link_pos,
                  const double *restrict link_rot, const int32_t *restrict j_span, int nj_tot,
                  const int32_t *restrict j_idx, const double *restrict j_ax,
                  const double *restrict end_pos, double *restrict ap_out,
                  double *restrict om_out, double *restrict alb_out)
{
  const bool bad = (nlinks < 0) || (nlinks > ID_MAX_CHAIN) || (nj_tot < 0) || (nj_tot > ID_MAX_JOINTS)
                   || !(dt > 0.0) || (isfinite(dt) == 0) || (stride < 1) || (quat_at < 0)
                   || ((quat_at + 4) > stride) || (gyro_at < 0) || ((gyro_at + 3) > stride) || (accel_at < 0)
                   || ((accel_at + 3) > stride) || (q_at < 0) || (qd_at < 0);
  const int  done = bad ? -1 : 0;

  if ((!bad) && (n > 0))
  {
    _Alignas(64) double R[9][ID_LANES];
    _Alignas(64) double wv[3][ID_LANES];
    _Alignas(64) double al[3][ID_LANES];
    _Alignas(64) double a[3][ID_LANES];
    _Alignas(64) double atot[3][ID_LANES];

    for (int base_t = 0; base_t < n; base_t += ID_LANES)
    {
      const int     m = ((n - base_t) < ID_LANES) ? (n - base_t) : ID_LANES;
      const double *ys_blk = &ys[(size_t)base_t * (size_t)stride];

      id_hem_init_block(m, stride, quat_at, gyro_at, accel_at, dt, ys_blk, R, wv, al, a);
      for (int lk = 0; lk < nlinks; lk++)
      {
        id_hem_link_step(m, stride, q_at, qd_at, dt, ys_blk, &link_pos[3 * lk], &link_rot[9 * lk],
                         (int)j_span[2 * lk], (int)j_span[(2 * lk) + 1], nj_tot, j_idx, j_ax, R, wv, al, a);
      }
      id_hem_reach(R, wv, al, a, end_pos, atot);
      for (int l = 0; l < m; l++)
      {
        const int at = base_t + l;
        double   *ap_r = &ap_out[(size_t)at * 3u];
        double   *om_r = &om_out[(size_t)at * 3u];
        double   *ab_r = &alb_out[(size_t)at * 3u];
        for (int i = 0; i < 3; i++)
        {
          ap_r[i] = ((R[i][l] * atot[0][l]) + (R[3 + i][l] * atot[1][l])) + (R[6 + i][l] * atot[2][l]);
          om_r[i] = ((R[i][l] * wv[0][l]) + (R[3 + i][l] * wv[1][l])) + (R[6 + i][l] * wv[2][l]);
          ab_r[i] = ((R[i][l] * al[0][l]) + (R[3 + i][l] * al[1][l])) + (R[6 + i][l] * al[2][l]);
        }
      }
    }
  }
  return done;
}
