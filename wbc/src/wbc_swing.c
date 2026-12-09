/** wbc_swing.c - a sole that does not stand (wbc_imp.h): machine.law.swing's free and rested, numpy's
    arithmetic operation for operation (wbc_np.h). Portable C11, the host's alone. */
#include "wbc_imp.h"
#include "wbc_stride.h"
#include "wbc_np.h"
#include "wbc_libm_arc.h"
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

void wbc_imp_pace(const wbc_imp_t *k, const double *out, const double *fr, const double *a, const double *rot,
                  const double v[3], const double xi[2], const double s_rate[WBC_IMP_N], double way, double turns,
                  double phi_w, double stepping, double lat0, double rest[2], double *cruise, double *pace,
                  double *lat_dc, double *across, double *lift)
{
  const double *sway = out + k->o_sway, *asked = out + k->o_asked;
  const double  resting = fr[k->f_rest_on];
  const double  step_rate = npmax(turns, k->tiny) / PI_D;
  double        cr, step_a, closing, ldc, closing_l, ac, dv2;

  rest[0] = rot[0] * fr[k->f_rest_at] + rot[2] * fr[k->f_rest_at + 1];
  rest[1] = rot[3] * fr[k->f_rest_at] + rot[5] * fr[k->f_rest_at + 1];
  cr = wbc_imp_cruises(k, way, sway[k->drive], turns, a[k->a_going], phi_w);
  step_a = npclip(rest[0] - xi[0], -0.5 * k->reach_m, 0.5 * k->reach_m);
  closing = npclip(step_a * step_rate, a[k->a_going] - k->ahead_m_s, a[k->a_going] + k->ahead_m_s);
  cr = cr + resting * (closing - cr);
  ldc = stepping * lat0;
  closing_l = npclip(rest[1] - xi[1], (-k->rest_lat_reach_share) * k->reach_m,
                     k->rest_lat_reach_share * k->reach_m) * step_rate;
  ac = k->across_gain * ldc + resting * (closing_l - k->across_gain * ldc);
  dv2 = wbc_sq((v[0] - cr) - k->half_m * s_rate[k->sagittal])
        + wbc_sq((v[1] - ac) - fr[k->f_w0] * s_rate[k->lateral]);
  *cruise = cr;
  *pace = cr * (double)(fabs(asked[k->drive]) > k->tiny);
  *lat_dc = ldc;
  *across = ac;
  *lift = npclip(((0.5 * dv2) * ((dv2 * dv2) / ((dv2 * dv2) + k->dv2_reg))) / (k->g * k->axial_m),
                 0.0, k->lift_cap);
}
