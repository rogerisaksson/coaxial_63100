/** wbc_swing.c - a sole that does not stand (wbc_imp.h): machine.law.swing's free and rested, numpy's
    arithmetic operation for operation (wbc_np.h). Portable C11, the host's alone. */
#include "wbc_imp.h"
#include "wbc_stride.h"
#include "wbc_np.h"
#include "board_units.h"

#include <math.h>

/** machine.law.swing.free: a sole that does not stand on the limbs' own impedance - its
    acceleration in `frame`, the frame its place is read in. */
void wbc_imp_swings(const wbc_imp_t *k, const double *y, const double *fr, const double v[3], double om,
                    const double shod[2][3], const double floors[2], double rise, const wbc_imp_said_t *s,
                    const double clear[3][2], const double stance[2], double cruise, double grounded,
                    double propped, double got[2][3], double frame[3][3])
{
  const double *rot = fr + k->f_rot, *soles = y + k->y_sole;
  const double  stood = npmax(stance[0], stance[1]);
  double        arm[2][3], moved[2][3], speed[2][3], at[2][3], off3[3][2][3], w[WBC_IMP_N], e[6], bears[2];
  double        bo[3][3];
  double        sr[2][3], along[2], aloft[2], ds[2], d1, d2, d3, d4, lead[3];

  /* the robot's way's frame, standing or aloft: plumb under it, not turning with its trunk */
  for (int i = 0; i < 3; i++)
  {
    for (int j = 0; j < 3; j++)
    {
      frame[i][j] = rot[3 * i + j];
    }
  }
  for (int b = 0; b < 2; b++)
  {
    for (int j = 0; j < 3; j++)
    {
      arm[b][j] = soles[3 * b + j] - y[k->y_com + j];
      moved[b][j] = y[k->y_vsole + 3 * b + j] - y[k->y_vcom + j];
    }
  }
  wbc_mm3(&k->blas, &moved[0][0], 2, &frame[0][0], 1, &speed[0][0]);
  wbc_mm3(&k->blas, &arm[0][0], 2, &frame[0][0], 1, &at[0][0]);
  for (int m = 0; m < k->n; m++)
  {
    w[m] = (s->ref[m] - npeye(m, k->axial) * npmin(s->ref[k->axial], 0.0)) - fr[k->f_z0 + m];
  }
  npein(k->n, s->hands, w, e, k->blas.einsum[1]);
  for (int i = 0; i < 6; i++)
  {
    off3[0][i / 3][i % 3] = e[i] - at[i / 3][i % 3];
  }
  npein(k->n, s->hands, s->rate, e, k->blas.einsum[1]);
  for (int i = 0; i < 6; i++)
  {
    off3[1][i / 3][i % 3] = e[i] - speed[i / 3][i % 3];
  }
  npein(k->n, s->hands, s->acc, e, k->blas.einsum[1]);
  for (int i = 0; i < 6; i++)
  {
    off3[2][i / 3][i % 3] = e[i];
  }
  for (int r = 0; r < 3; r++)
  {
    for (int b = 0; b < 2; b++)
    {
      off3[r][b][2] += clear[r][b];
    }
  }
  wbc_imp_shares(k, stance, bears);
  for (int r = 0; r < 3; r++)
  {
    const wbc_view_t bv = {bears, 2, 1}, ov = {&off3[r][0][0], 3, 1};

    wbc_matmul(&k->blas, bv, ov, bo[r], 3, 1, 1, 2, 3);
  }
  for (int r = 0; r < 3; r++)
  {
    for (int b = 0; b < 2; b++)
    {
      for (int j = 0; j < 3; j++)
      {
        off3[r][b][j] = off3[r][b][j] - (stood * k->between[j]) * bo[r][j];
      }
    }
  }
  wbc_mm3(&k->blas, soles, 2, rot, 1, &sr[0][0]);
  for (int b = 0; b < 2; b++)
  {
    aloft[b] = stood * (1.0 - stance[b]);
    along[b] = sr[b][0];
    ds[b] = soles[3 * b + 1] - y[k->y_lowest + b];
  }
  d1 = wbc_dot(&k->blas, bears, 1, ds, 1, 2);
  d2 = wbc_dot(&k->blas, bears, 1, along, 1, 2);
  d3 = wbc_dot(&k->blas, bears, 1, &shod[0][2], 3, 2);
  d4 = wbc_dot(&k->blas, bears, 1, &shod[0][0], 3, 2);
  for (int b = 0; b < 2; b++)
  {
    off3[0][b][2] -= aloft[b] * (d1 - rise * (along[b] - d2));
  }
  for (int b = 0; b < 2; b++)
  {
    off3[1][b][2] -= aloft[b] * (d3 - rise * (shod[b][0] - d4));
  }
  for (int b = 0; b < 2; b++)
  {
    const double fl[3] = {clear[0][b] - (y[k->y_lowest + b] - floors[b]), clear[1][b] - shod[b][2], clear[2][b]};
    const double held = npmax(grounded - stood, propped * (1.0 - stance[b]));

    for (int r = 0; r < 3; r++)
    {
      off3[r][b][2] += held * (fl[r] - off3[r][b][2]);
    }
  }
  for (int j = 0; j < 3; j++)
  {
    lead[j] = ((grounded * npeye(j, 0)) * (v[0] - cruise)) / om;
  }
  for (int b = 0; b < 2; b++)
  {
    for (int j = 0; j < 3; j++)
    {
      got[b][j] = (off3[2][b][j] + s->kp[k->free_by[j]] * (off3[0][b][j] + lead[j])) + s->kd[k->free_by[j]] * off3[1][b][j];
    }
  }
}

/** machine.law.swing.rested: a sole that neither stands nor strides while anything bears the robot -
    a seat, its other sole -, its ZMP let go to its text (`held` 0), rests
    where it is, still on the floor under it; `a`'s soles' accelerations and rests laid. */
void wbc_imp_rested(const wbc_imp_t *k, const wbc_imp_said_t *s, const double *out, double grounded, const double aloft[2],
                    const double limbs[2], const double floors[2], const double *y, const double shod[2][3],
                    const double *rot, double *a)
{
  const double off_soles = 1.0 * (double)(npsum(out + k->o_manifolded + 1, 4) > 0.0);
  const double held = out[k->o_held] + off_soles * (npmin(out[k->o_held], out[k->o_held_to]) - out[k->o_held]);
  double       kept[2][3], kw[2][3];

  for (int b = 0; b < 2; b++)
  {
    for (int j = 0; j < 3; j++)
    {
      kept[b][j] = (s->kp[k->free_by[j]] * npeye(j, 2)) * (floors[b] - y[k->y_lowest + b])
                   - s->kd[k->free_by[j]] * shod[b][j];
    }
  }
  wbc_mm3(&k->blas, &kept[0][0], 2, rot, 0, &kw[0][0]);
  for (int b = 0; b < 2; b++)
  {
    const double rest = (((1.0 - npclip(held, 0.0, 1.0)) * grounded) * aloft[b]) * (1.0 - limbs[b] * grounded);

    for (int j = 0; j < 3; j++)
    {
      double *sa = a + k->a_sole_acc + 3 * b + j;

      *sa = *sa + rest * (kw[b][j] - *sa);
    }
    a[k->a_rests + b] = rest;
  }
}

void wbc_imp_split(const wbc_imp_t *k, const double *out, const double *y, const double *fr, double *a,
                   const double stood[2], const double was[2], double still, double gone, double lat0,
                   const double beyond[2], const double phi[2], double phi_w)
{
  const double *sway = out + k->o_sway, *asked = out + k->o_asked;
  const double  turns = out[k->o_turns];
  const double  gap = a[k->a_split] - a[k->a_split + 1], pi2 = TAU_D, ad = fabs(asked[k->drive]), st = k->stirs;
  const double  half = 0.5 * (gap - pi2 * rint(gap / pi2)), relax = npmin(1.0, (turns * fr[k->f_dt]) / pi2);
  const double  idle = (double)(npmax(was[0], was[1]) < 0.5);
  const double  fresh = ((still * (1.0 - npclip(sqrt(wbc_dot(&k->blas, out + k->o_rate, 1, out + k->o_rate, 1, k->n))
                                                / k->tiny, 0.0, 1.0)))
                         * (double)(a[k->a_need] > 0.5)) * idle;
  const double  side = (double)((npmin(stood[0], stood[1]) > 0.5) && (idle > 0.5)
                                && (fabs(sway[k->drive]) < k->first_drive_x * st)
                                && (ad > k->tiny) && (ad < k->first_asked_x * st)
                                && (fabs(lat0) > k->first_lat_x * st));
  const double  k0 = k->limbs[0] * beyond[1] - k->tiny * y[k->y_load];
  const double  k1 = k->limbs[1] * beyond[1] - k->tiny * y[k->y_load + 1];
  double        sf = 0.0, ss = 0.0;

  for (int b = 0; b < 2; b++)
  {
    const double t0 = ((-k->first_turn_x) * phi_w) - phi[b], pk = (b != 0) ? (double)(k1 > k0) : (double)(k0 >= k1);

    sf += pk * npmod(-phi_w - phi[b], pi2);
    ss += (double)(k->limbs[b] * lat0 > 0.0) * (t0 - pi2 * rint(t0 / pi2));
  }
  for (int b = 0; b < 2; b++)
  {
    a[k->a_split + b] = (a[k->a_split + b] + (fresh * (0.0 + sf) + ((1.0 - fresh) * side) * (0.0 + ss)))
                        - (((1.0 - gone) * (half * k->limbs[b])) * relax);
  }
}
