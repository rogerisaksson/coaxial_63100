/** wbc_stride.c - under `wbc_imp.h`: `machine.law.modal`'s reading, `shortened`, `under`, `shares` and
    `pitched` for `wbc_touch.c` and `wbc_wait.c` - numpy's arithmetic operation for operation (`wbc_np.h`).
    Portable C11, the host's alone. */
#include "wbc_imp.h"
#include "wbc_np.h"
#include "wbc_libm_arc.h"

#include <math.h>

/** Each sole's share of the soles that stand. */
void wbc_imp_shares(const wbc_imp_t *k, const double stance[2], double bears[2])
{
  const double sum = (0.0 + stance[0]) + stance[1];

  for (int b = 0; b < 2; b++)
  {
    bears[b] = (stance[b] + k->tiny) / (sum + 2.0 * k->tiny);
  }
}

/** machine.law.rocker.pitched: each sole's floor pitch. */
void wbc_imp_pitched(const wbc_imp_t *k, const double ground[2], double pitched[2])
{
  for (int b = 0; b < 2; b++)
  {
    pitched[b] = ground[b] * npclip((fabs(ground[b]) - 0.5 * k->edge_rad) / (0.5 * k->edge_rad), 0.0, 1.0);
  }
}

/** machine.law.modal.shortened: the robot's axial compression and its rate. */
void wbc_imp_shortened(const wbc_imp_t *k, const double len[2], const double rate[2], const double *fr,
                       const double stance[2], double axial[2])
{
  double w[2];

  wbc_imp_shares(k, stance, w);
  axial[0] = (fr[k->f_reach0] - wbc_dot(&k->blas, w, 1, len, 1, 2)) / (k->axial_m * fr[k->f_hips_by]);
  axial[1] = -wbc_dot(&k->blas, w, 1, rate, 1, 2) / (k->axial_m * fr[k->f_hips_by]);
}

/** machine.law.modal.under: the floor under each sole's middle, its rise along the robot's way. */
double wbc_imp_under(const wbc_imp_t *k, const double *y, const double *fr, const double stance[2], double floors[2])
{
  const double rr[2] = {fr[k->f_rot], fr[k->f_rot + 2]};
  double       bears[2], pitched[2], rise;

  wbc_imp_shares(k, stance, bears);
  wbc_imp_pitched(k, fr + k->f_ground, pitched);
  pitched[0] = -wbc_tan(pitched[0]);
  pitched[1] = -wbc_tan(pitched[1]);
  rise = wbc_dot(&k->blas, bears, 1, pitched, 1, 2);
  {
    double d[2][2], under[2];

    for (int b = 0; b < 2; b++)
    {
      d[b][0] = y[k->y_sole + 3 * b] - fr[k->f_floor_at];
      d[b][1] = y[k->y_sole + 3 * b + 2] - fr[k->f_floor_at + 1];
    }
    wbc_mv(&k->blas, &d[0][0], 2, 2, rr, under);
    for (int b = 0; b < 2; b++)
    {
      floors[b] = fr[k->f_floor] + rise * under[b];
    }
  }
  return rise;
}

/** machine.law.modal.reading: the robot's modes and their rates as it is, its legs
    (each hip from its ankle (2, 3), its length, that's rate), the robot's turns and their rates (3,
    2). */
void wbc_imp_reading(const wbc_imp_t *k, const double *y, const double *fr, const double stance[2], double *z,
                     double *zd, double leg[2][3], double len[2], double lrate[2], double turn[3][2],
                     double spun[3][2])
{
  const double *rot = fr + k->f_rot, *unit = fr + k->f_unit, *spin = y + k->y_spin;
  double        dd[2][3], ddv[2][3], dp[2][3], dsp[2][3], d[2][3], dv[2][3], place[2][3], speed[2][3];
  double        axial[2], tl, al, rl, arm[2], ar, el;
  double        left[2][3], up[2][3], on[2][3], up_a[2], left_l[2], on_l[2], on_a[2];

  for (int b = 0; b < 2; b++)
  {
    const double *q = y + k->y_quat + 4 * b;
    const double  w = q[0], x = q[1], j = q[2], kk = q[3];

    left[b][0] = 1.0 - 2.0 * (j * j + kk * kk);
    left[b][1] = 2.0 * (x * j + w * kk);
    left[b][2] = 2.0 * (x * kk - w * j);
    up[b][0] = 2.0 * (x * j - w * kk);
    up[b][1] = 1.0 - 2.0 * (x * x + kk * kk);
    up[b][2] = 2.0 * (j * kk + w * x);
    on[b][0] = 2.0 * (x * kk + w * j);
    on[b][1] = 2.0 * (j * kk - w * x);
    on[b][2] = 1.0 - 2.0 * (x * x + j * j);
    for (int i = 0; i < 3; i++)
    {
      dp[b][i] = y[k->y_sole + 3 * b + i] - y[k->y_com + i];
      dsp[b][i] = y[k->y_vsole + 3 * b + i] - y[k->y_vcom + i];
      dd[b][i] = y[k->y_hip + 3 * b + i] - y[k->y_sole + 3 * b + i];
      ddv[b][i] = y[k->y_vcom + i] - y[k->y_vsole + 3 * b + i];
    }
  }
  wbc_mv(&k->blas, &up[0][0], 2, 3, rot, up_a);
  wbc_mv(&k->blas, &left[0][0], 2, 3, rot + 3, left_l);
  wbc_mv(&k->blas, &on[0][0], 2, 3, rot + 3, on_l);
  wbc_mv(&k->blas, &on[0][0], 2, 3, rot, on_a);
  wbc_mv(&k->blas, spin, 2, 3, rot + 3, spun[0]);
  wbc_mv(&k->blas, spin, 2, 3, rot, spun[1]);
  wbc_mv(&k->blas, spin, 2, 3, rot + 6, spun[2]);
  for (int b = 0; b < 2; b++)
  {
    turn[0][b] = wbc_arctan2(up_a[b], up[b][1]);
    turn[1][b] = wbc_arctan2(left[b][1], left_l[b]);
    turn[2][b] = wbc_arctan2(on_l[b], on_a[b]);
  }
  wbc_mm3(&k->blas, &dp[0][0], 2, rot, 1, &place[0][0]);
  wbc_mm3(&k->blas, &dsp[0][0], 2, rot, 1, &speed[0][0]);
  wbc_mm3(&k->blas, &dd[0][0], 2, rot, 1, &d[0][0]);
  wbc_mm3(&k->blas, &ddv[0][0], 2, rot, 1, &dv[0][0]);
  for (int b = 0; b < 2; b++)
  {
    const double   t = y[k->y_tilt + b];
    const wbc_sc_t at = wbc_sc(t);
    const double   spoke[3] = {at.s, 0.0 * t, at.c}, inward[3] = {at.c, 0.0 * t, -at.s};
    double         sq[3], pr[3];

    for (int i = 0; i < 3; i++)
    {
      leg[b][i] = (d[b][i] - k->ankle_h * spoke[i]) + k->middle * inward[i];
      sq[i] = leg[b][i] * leg[b][i];
      pr[i] = dv[b][i] * leg[b][i];
    }
    len[b] = sqrt(0.0 + npsum(sq, 3));
    lrate[b] = (0.0 + npsum(pr, 3)) / len[b];
  }
  wbc_imp_shortened(k, len, lrate, fr, stance, axial);
  for (int m = 0; m < k->n; m++)
  {
    z[m] = (0.5 * npein6(k->hands + 6 * m, &place[0][0], k->blas.einsum[0])) / unit[m] + fr[k->f_z0 + m];
    zd[m] = (0.5 * npein6(k->hands + 6 * m, &speed[0][0], k->blas.einsum[0])) / unit[m];
  }
  {
    const double za = axial[0] - z[k->axial], zda = axial[1] - zd[k->axial];

    for (int m = 0; m < k->n; m++)
    {
      z[m] += npeye(m, k->axial) * za;
      zd[m] += npeye(m, k->axial) * zda;
    }
  }
  arm[0] = y[k->y_arm] - fr[k->f_arm0];
  arm[1] = y[k->y_arm + 1] - fr[k->f_arm0 + 1];
  tl = wbc_dot(&k->blas, k->limbs, 1, y + k->y_tilt, 1, 2);
  al = wbc_dot(&k->blas, k->limbs, 1, arm, 1, 2);
  rl = wbc_dot(&k->blas, k->limbs, 1, y + k->y_tilt_rate, 1, 2);
  ar = arm[0] + arm[1];
  el = (y[k->y_elbow] - fr[k->f_elbow0]) + (y[k->y_elbow + 1] - fr[k->f_elbow0 + 1]);
  for (int m = 0; m < k->n; m++)
  {
    const double angle = (((npeye(m, k->pitch) * (turn[0][1] - fr[k->f_pitch0 + 1]) + npeye(m, k->list) * turn[1][0])
                           + npeye(m, k->turn) * turn[2][0]) + (npeye(m, k->rock) * 0.5) * tl)
                         + (npeye(m, k->arms) * 0.5) * al + (npeye(m, k->reach) * 0.5) * ar + (npeye(m, k->elbows) * 0.5) * el;
    const double rate = ((npeye(m, k->pitch) * spun[0][1] + npeye(m, k->list) * spun[1][0]) + npeye(m, k->turn) * spun[2][0])
                        + (npeye(m, k->rock) * 0.5) * rl;

    z[m] = z[m] + angle / unit[m];
    zd[m] = zd[m] + rate / unit[m];
  }
}
