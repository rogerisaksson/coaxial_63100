/** wbc_stride.c - under `wbc_imp.h`: `machine.law.modal`'s reading, `shortened`, `under`, `shares` and
    `pitched` for `wbc_touch.c` and `wbc_wait.c` - numpy's arithmetic operation for operation (`wbc_np.h`), the
    hands' heights summed in the robot's own order (`machine.blas.einsum`, wbc_blas_own's). Portable C11, the host's
    alone. */
#include "wbc_fixed.h"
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
    bears[b] = (stance[b] + k->tiny) / (sum + (2.0 * k->tiny));
  }
}

/** machine.law.rocker.pitched: each sole's floor pitch. */
void wbc_imp_pitched(const wbc_imp_t *k, const double ground[2], double pitched[2])
{
  for (int b = 0; b < 2; b++)
  {
    pitched[b] = ground[b] * npclip((fabs(ground[b]) - (0.5 * k->edge_rad)) / (0.5 * k->edge_rad), 0.0, 1.0);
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
  double       bears[2];
  double       pitched[2];

  wbc_imp_shares(k, stance, bears);
  wbc_imp_pitched(k, &fr[k->f_ground], pitched);
  pitched[0] = -wbc_tan(pitched[0]);
  pitched[1] = -wbc_tan(pitched[1]);
  const double rise = wbc_dot(&k->blas, bears, 1, pitched, 1, 2);
  {
    double d[2][2];
    double under[2];

    for (int b = 0; b < 2; b++)
    {
      d[b][0] = y[k->y_sole + (3 * b)] - fr[k->f_floor_at];
      d[b][1] = y[k->y_sole + (3 * b) + 2] - fr[k->f_floor_at + 1];
    }
    wbc_mv(&k->blas, &d[0][0], 2, 2, rr, under);
    for (int b = 0; b < 2; b++)
    {
      floors[b] = fr[k->f_floor] + (rise * under[b]);
    }
  }
  return rise;
}

/** A sole's left, up and its way on, its quaternion `q` (w, x, y, z) turned out of its frame. */
static void axes_of(const double *q, double left[3], double up[3], double on[3])
{
  const double w = q[0];
  const double x = q[1];
  const double j = q[2];
  const double kk = q[3];

  left[0] = 1.0 - (2.0 * ((j * j) + (kk * kk)));
  left[1] = 2.0 * ((x * j) + (w * kk));
  left[2] = 2.0 * ((x * kk) - (w * j));
  up[0] = 2.0 * ((x * j) - (w * kk));
  up[1] = 1.0 - (2.0 * ((x * x) + (kk * kk)));
  up[2] = 2.0 * ((j * kk) + (w * x));
  on[0] = 2.0 * ((x * kk) + (w * j));
  on[1] = 2.0 * ((j * kk) - (w * x));
  on[2] = 1.0 - (2.0 * ((x * x) + (j * j)));
}

/** The robot's turns of each sole (pitch, list, its way's), its axes along the robot's rows `rot`, and its
    spins `spin` along them. */
static void turns_of(const wbc_imp_t *k, const double *rot, const double *spin, const double left[2][3],
                     const double up[2][3], const double on[2][3], double turn[3][2], double spun[3][2])
{
  double up_a[2];
  double left_l[2];
  double on_l[2];
  double on_a[2];

  wbc_mv(&k->blas, &up[0][0], 2, 3, rot, up_a);
  wbc_mv(&k->blas, &left[0][0], 2, 3, &rot[3], left_l);
  wbc_mv(&k->blas, &on[0][0], 2, 3, &rot[3], on_l);
  wbc_mv(&k->blas, &on[0][0], 2, 3, rot, on_a);
  wbc_mv(&k->blas, spin, 2, 3, &rot[3], spun[0]);
  wbc_mv(&k->blas, spin, 2, 3, rot, spun[1]);
  wbc_mv(&k->blas, spin, 2, 3, &rot[6], spun[2]);
  for (int b = 0; b < 2; b++)
  {
    turn[0][b] = wbc_arctan2(up_a[b], up[b][1]);
    turn[1][b] = wbc_arctan2(left[b][1], left_l[b]);
    turn[2][b] = wbc_arctan2(on_l[b], on_a[b]);
  }
}

typedef struct
{
  double dd[2][3];
  double ddv[2][3];
  double dp[2][3];
  double dsp[2][3];
  double d[2][3];
  double dv[2][3];
  double place[2][3];
  double speed[2][3];
  double axial[2];
  double arm[2];
  double left[2][3];
  double up[2][3];
  double on[2][3];
  double tl;
  double al;
  double rl;
  double ar;
  double el;
} reading_buf_t;

static void reading_turns(const wbc_imp_t *k, const double *y, const double *fr, const double stance[2],
                          reading_buf_t *b, double turn[3][2], double spun[3][2])
{
  const double *rot = &fr[k->f_rot];

  turns_of(k, rot, &y[k->y_spin], b->left, b->up, b->on, turn, spun);
  wbc_mm3(&k->blas, &b->dp[0][0], 2, rot, 1, &b->place[0][0]);
  wbc_mm3(&k->blas, &b->dsp[0][0], 2, rot, 1, &b->speed[0][0]);
  wbc_mm3(&k->blas, &b->dd[0][0], 2, rot, 1, &b->d[0][0]);
  wbc_mm3(&k->blas, &b->ddv[0][0], 2, rot, 1, &b->dv[0][0]);
  (void)stance;
  b->arm[0] = y[k->y_arm] - fr[k->f_arm0];
  b->arm[1] = y[k->y_arm + 1] - fr[k->f_arm0 + 1];
  b->tl = wbc_dot(&k->blas, k->limbs, 1, &y[k->y_tilt], 1, 2);
  b->al = wbc_dot(&k->blas, k->limbs, 1, b->arm, 1, 2);
  b->rl = wbc_dot(&k->blas, k->limbs, 1, &y[k->y_tilt_rate], 1, 2);
  b->ar = b->arm[0] + b->arm[1];
  b->el = (y[k->y_elbow] - fr[k->f_elbow0]) + (y[k->y_elbow + 1] - fr[k->f_elbow0 + 1]);
}

/** machine.law.modal.reading: the robot's modes and their rates as it is, its legs
    (each hip from its ankle (2, 3), its length, that's rate), the robot's turns and their rates (3,
    2). */
void wbc_imp_reading(const wbc_imp_t *k, const double *y, const double *fr, const double stance[2], double *z,
                     double *zd, double leg[2][3], double len[2], double lrate[2], double turn[3][2],
                     double spun[3][2])
{
  const double *unit = &fr[k->f_unit];
  reading_buf_t b;

  for (int side = 0; side < 2; side++)
  {
    axes_of(&(&y[k->y_quat])[4 * side], b.left[side], b.up[side], b.on[side]);
    for (int i = 0; i < 3; i++)
    {
      b.dp[side][i] = y[k->y_sole + (3 * side) + i] - y[k->y_com + i];
      b.dsp[side][i] = y[k->y_vsole + (3 * side) + i] - y[k->y_vcom + i];
      b.dd[side][i] = y[k->y_hip + (3 * side) + i] - y[k->y_sole + (3 * side) + i];
      b.ddv[side][i] = y[k->y_vcom + i] - y[k->y_vsole + (3 * side) + i];
    }
  }
  reading_turns(k, y, fr, stance, &b, turn, spun);
  for (int side = 0; side < 2; side++)
  {
    const wbc_sc_t at = wbc_sc(y[k->y_tilt + side]);
    const double   spoke[3] = {at.s, 0.0 * y[k->y_tilt + side], at.c};
    const double   inward[3] = {at.c, 0.0 * y[k->y_tilt + side], -at.s};
    double         sq[3];
    double         pr[3];

    for (int i = 0; i < 3; i++)
    {
      leg[side][i] = (b.d[side][i] - (k->ankle_h * spoke[i])) + (k->middle * inward[i]);
      sq[i] = leg[side][i] * leg[side][i];
      pr[i] = b.dv[side][i] * leg[side][i];
    }
    len[side] = sqrt(0.0 + npsum(sq, 3));
    lrate[side] = (0.0 + npsum(pr, 3)) / len[side];
  }
  wbc_imp_shortened(k, len, lrate, fr, stance, b.axial);
  for (int m = 0; m < k->n; m++)
  {
    z[m] = ((0.5 * npein6(&k->hands[6 * m], &b.place[0][0], wbc_blas_own.einsum[0])) / unit[m]) + fr[k->f_z0 + m];
    zd[m] = (0.5 * npein6(&k->hands[6 * m], &b.speed[0][0], wbc_blas_own.einsum[0])) / unit[m];
  }
  for (int m = 0; m < k->n; m++)
  {
    z[m] += npeye(m, k->axial) * (b.axial[0] - z[k->axial]);
    zd[m] += npeye(m, k->axial) * (b.axial[1] - zd[k->axial]);
  }
  for (int m = 0; m < k->n; m++)
  {
    const double angle = (((npeye(m, k->pitch) * (turn[0][1] - fr[k->f_pitch0 + 1]) + npeye(m, k->list) * turn[1][0])
                           + npeye(m, k->turn) * turn[2][0]) + (npeye(m, k->rock) * 0.5) * b.tl)
                         + (npeye(m, k->arms) * 0.5) * b.al + (npeye(m, k->reach) * 0.5) * b.ar
                         + (npeye(m, k->elbows) * 0.5) * b.el;
    const double rate = (((npeye(m, k->pitch) * spun[0][1]) + npeye(m, k->list) * spun[1][0]) + npeye(m, k->turn) * spun[2][0])
                        + (npeye(m, k->rock) * 0.5) * b.rl;

    z[m] = z[m] + (angle / unit[m]);
    zd[m] = zd[m] + (rate / unit[m]);
  }
}
