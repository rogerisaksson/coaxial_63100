/** wbc_stride.c - under the ask (wbc_imp.h): machine.law.modal's reading of the robot, machine.law.stride's
    beat, landings, rocks and heels - numpy's arithmetic operation for operation (wbc_np.h). The
    robot's soles' boxes and stance are wbc_poise.c's. Portable C11, the host's alone. */
#include "wbc_imp.h"
#include "wbc_stride.h"
#include "wbc_np.h"
#include "wbc_libm_arc.h"
#include "board_units.h"

#include <math.h>
#include <stddef.h>

/** Each sole's share of the soles that stand. */
void wbc_imp_shares(const wbc_imp_t *k, const double stance[2], double bears[2])
{
  const double sum = (0.0 + stance[0]) + stance[1];

  for (int b = 0; b < 2; b++)
  {
    bears[b] = (stance[b] + k->tiny) / (sum + 2.0 * k->tiny);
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
    const double t = y[k->y_tilt + b];
    const wbc_sc_t at = wbc_sc(t);
    const double spoke[3] = {at.s, 0.0 * t, at.c}, inward[3] = {at.c, 0.0 * t, -at.s};
    double       sq[3], pr[3];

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

double wbc_imp_swing_w(const wbc_imp_t *k, double drive, double turns, double going)
{
  const double asked = (((2.0 / PI_D) * k->stride_m) * fabs(drive)) * turns;
  const double pace = npclip(asked, fabs(going) - k->ahead_m_s, fabs(going) + k->ahead_m_s);

  return PI_D * (k->swing + (k->swing_fast - k->swing) * npclip((pace - k->pace_m_s) / (k->pace_fast_m_s - k->pace_m_s), 0.0, 1.0));
}

void wbc_imp_beat(const wbc_imp_t *k, double drive, double psi, double sway, double lateral, double turns,
                  const double was[2], double need, const double lead[2], const double split[2], const double begun[2],
                  const double stood[2], double phi_w, double thrown, double lat, double *stepping, double *way,
                  double *swung, double sweep[2], double phi[2], double on[2], double off[2], double u[2],
                  double flying[2])
{
  double waits[2], held[2];

  *stepping = npmax(npclip(fabs(drive) / k->stirs, 0.0, 1.0), need);
  *way = 1.0 - 2.0 * (double)(wbc_sin(lateral - psi) * copysign(1.0, sway) < -k->back);
  for (int b = 0; b < 2; b++)
  {
    const double side = ((-k->limbs[b]) * copysign(1.0, drive)) * *way;

    const wbc_sc_t beat = wbc_sc(psi), part = wbc_sc(split[b]);
    const double s = beat.s * part.c + beat.c * part.s;
    const double c = beat.c * part.c - beat.s * part.s;

    sweep[b] = side * s;
    phi[b] = wbc_arctan2(side * s, side * c);
    u[b] = npclip((0.5 * (phi[b] / phi_w + 1.0) - begun[b]) / (1.0 - begun[b]) + lead[b], 0.0, 1.0);
  }
  for (int b = 0; b < 2; b++)
  {
    /* or from where the other came down, standing in the last FALL_U of its swing (stride.beat) */
    const double other = ((stood[1 - b] * was[1 - b]) * (double)(u[1 - b] > 1.0 - k->fall_u)) * (double)(u[1 - b] < 1.0);
    const double side_hold = (((((k->sea_roll * (double)(fabs(drive) < k->side_hold_drive_x * k->stirs))
                                 * (double)(fabs(lat) > k->side_hold_lat_x * k->stirs))
                                * stood[b]) * stood[1 - b]) * was[b])
                             * (double)(phi[b] > (phi_w - PI_D) - 0.5 * phi_w) * (double)(phi[b] <= phi_w - PI_D);
    const double came = npmax(other, side_hold) * (double)(u[b] <= 0.0);
    /* its rhythm's alone on a standing other sole or aloft itself; a swing begun waits for the floor */
    const double window = (double)((phi[b] > phi_w - PI_D) && (phi[b] < phi_w)
                                   && !((stood[b] > 0.5) && (was[b] <= 0.5) && (need <= k->tiny) && (sweep[b] > k->early)));

    waits[b] = (was[b] * (1.0 - stood[b])) * stood[1 - b];
    on[b] = npmax(npmax(window * npmax(stood[1 - b], 1.0 - stood[b]), came), waits[b]);
    /* thrown - a leap and its landing -, a swing begun before its window counts on from there (stride.begins) */
    held[b] = (waits[b] * (1.0 - window)) * (1.0 - (double)((thrown > 0.0) && (0.5 * (phi[b] / phi_w + 1.0) >= begun[b])));
  }
  {
    const double quiet = (double)((fabs(drive) <= k->tiny) && (fabs(sway) <= k->tiny));

    for (int b = 0; b < 2; b++)
    {
      const double step_off = *stepping * (1.0 - quiet * (double)(need <= 0.5));
      const double was_off = was[b] * (1.0 - quiet * (double)(was[b] <= 0.5));

      u[b] = npmax(u[b], held[b]);
      off[b] = (npmax(step_off, was_off) * on[b]) * (1.0 - (double)((lead[b] > 0.0) && (u[b] >= 1.0)));
      flying[b] = off[b] * (double)(u[b] > 0.0);
    }
  }
  *swung = (0.5 * turns) / phi_w;
}

void wbc_imp_hurried(const wbc_imp_t *k, const double aside[2], double om, const double u[2], const double rate[2],
                     const double kp[2], double hurry[2])
{
  for (int b = 0; b < 2; b++)
  {
    const double due = wbc_log(npmax(k->reach_m / npmax(aside[b], k->tiny), 1.0)) / om;

    hurry[b] = npmax(1.0, (1.0 - u[b]) / (npmax(rate[b], k->tiny) * npmax(due, sqrt(6.0 / kp[b]))));
  }
}

double wbc_imp_cruises(const wbc_imp_t *k, double way, double drive, double turns, double going, double phi_w)
{
  const double cruise = ((((way * 2.0) / PI_D) * k->stride_m) * fabs(drive)) * wbc_sin(phi_w) * turns;

  return npclip(cruise, going - k->ahead_m_s, going + k->ahead_m_s);
}

void wbc_imp_meets(const wbc_imp_t *k, const double xi[2], const double c[3], const double flat[2][2],
                   double cruise, double om, double turns, double wide, double across, double reach,
                   double apart, const double planted[2], const double rest[2], double on, double meet[2][2])
{
  const double step_s = PI_D / npmax(turns, k->tiny), grown = wbc_exp(om * step_s);
  const double led = k->leads * npmax((xi[0] - c[0]) - cruise / om, -k->led_min_m), s_ac = npsign(across);
  const double led_lat = s_ac * npclip(s_ac * (xi[1] - c[1]) - (k->lat_lead_k * fabs(across)) / om, -k->lat_led_lo_m, k->lat_led_hi_m);
  const double thresh = k->side_thresh_m_s - (k->side_sea_m_s * k->sea_roll) * (1.0 - npclip(fabs(cruise) / k->side_cruise_m_s, 0.0, 1.0));
  const double w_side = (1.0 - on) * npclip((fabs(across) - thresh) / k->side_ramp_m_s, 0.0, 1.0);
  const double span = apart + w_side * npmaximum(wide - apart, 0.0);
  const double wide_lo = (0.5 * wide) / (grown + 1.0), wide_hi = wide / (grown - 1.0), half_reach = 0.5 * reach;

  for (int b = 0; b < 2; b++)
  {
    const double w0 = xi[0] - ((k->land_share * ((cruise * step_s) / (grown - 1.0)) - led) + 0.0 * k->limbs[b]);
    const double w1 = xi[1] - ((-led_lat) - (k->limbs[b] * wide) / (grown + 1.0));
    /* a point told the robot to come to rest over: its capture point onto it as the other lands, half its
     * stance its own side of it (machine.law.stride.meets) */
    const double t0 = (xi[0] + npclip(xi[0] - rest[0], -half_reach, half_reach) / (grown - 1.0)) + 0.0 * k->limbs[b];
    const double t1 = c[1] + npclip((xi[1] + k->limbs[b] * npclip((k->limbs[b] * (xi[1] - rest[1])) / (grown - 1.0) + wide_lo,
                                                                  wide_lo, wide_hi)) - c[1], -reach, reach);
    const double m0 = w0 + on * (t0 - w0), m1 = w1 + on * (t1 - w1);

    /* its own side of the other sole as that sole was planted, on the robot's way as it lay then
     * (machine.law.stride.meets) */
    meet[b][0] = c[0] + npclip(m0 - c[0], -reach, reach);
    {
      const double side = flat[1 - b][1] + (flat[1 - b][0] - meet[b][0]) * wbc_tan(planted[1 - b]);

      meet[b][1] = side + k->limbs[b] * npmax(k->limbs[b] * (m1 - side), span / wbc_cos(planted[1 - b]));
    }
  }
}

void wbc_imp_guarded(const wbc_imp_t *k, const double meet[2][2], const double over[2], const double flat[2][2],
                     double apart, const double planted[2], double held[2][2])
{
  for (int b = 0; b < 2; b++)
  {
    const double t0 = flat[b][0] + (meet[b][0] - flat[b][0]) * over[b], t1 = flat[b][1] + (meet[b][1] - flat[b][1]) * over[b];
    const double overlap = npclip(1.0 - fabs(flat[b][0] - flat[1 - b][0]) / (2.0 * k->half_m), 0.0, 1.0);
    const double floor_ = apart + (k->apart_m - apart) * overlap;
    /* the other sole's side as it was planted (machine.law.stride.guarded) */
    const double side = flat[1 - b][1] + (flat[1 - b][0] - t0) * wbc_tan(planted[1 - b]);

    held[b][0] = t0;
    held[b][1] = t1 + k->limbs[b] * npmax(floor_ / wbc_cos(planted[1 - b]) - k->limbs[b] * (t1 - side), 0.0);
  }
}

void wbc_imp_ducked(const double duck_p[3], double held[2], const double stance[2], const double stood[2], double dt,
                    double duck[2])
{
  const double latch0 = held[0], env0 = held[1];
  const double landed = npmax(npmax(stance[0] - stood[0], 0.0), npmax(stance[1] - stood[1], 0.0));
  const double latch = npmax(latch0 * (double)(env0 < 1.0), landed);
  const double env = npmin((env0 + (latch * dt) / npmax(duck_p[1], dt))
                               - ((1.0 - latch) * env0) * npmin(dt / npmax(duck_p[2], dt), 1.0),
                           1.0);

  held[0] = latch;
  held[1] = env;
  duck[0] = -duck_p[0] * env;
  duck[1] = -duck_p[0] * ((env - env0) / dt);
}

void wbc_imp_rocks(const wbc_imp_t *k, double rock, double rate, double acc, double tip[2], double tipping[2],
                   double tipped[2])
{
  for (int b = 0; b < 2; b++)
  {
    const double heel = k->rock_rad * (1.0 + k->heel_up * npsign(k->limbs[b] * rock));

    tip[b] = (heel * k->limbs[b]) * rock;
    tipping[b] = (heel * k->limbs[b]) * rate;
    tipped[b] = (heel * k->limbs[b]) * acc;
  }
}

void wbc_imp_folds(const wbc_imp_t *k, const double off[2], const double loads[2], double bent, double fold[2],
                   double shorter[2])
{
  const double sum = (0.0 + loads[0]) + loads[1];

  for (int b = 0; b < 2; b++)
  {
    fold[b] = (k->fold_rad * off[b]) * (1.0 - loads[b] / npmax(sum, k->tiny));
    shorter[b] = k->leg_m * (wbc_cos(0.5 * bent) - wbc_cos(0.5 * (bent + fold[b])));
  }
}

void wbc_imp_pitched(const wbc_imp_t *k, const double ground[2], double pitched[2])
{
  for (int b = 0; b < 2; b++)
  {
    pitched[b] = ground[b] * npclip((fabs(ground[b]) - 0.5 * k->edge_rad) / (0.5 * k->edge_rad), 0.0, 1.0);
  }
}

void wbc_imp_heels(const wbc_imp_t *k, const double place[2][3], const double tilt[2], const double tilting[2],
                   const double hips[2], const double floors[2], double leg, const double shorter[2],
                   const double off[2], const double tip[2], const double stance[2], double stepping,
                   const double was[2], double dt, const double ground[2], double rocked[2], double flatten[2],
                   double edge[2], double rounds[2][3], double reach_h[2])
{
  double pitched[2];

  wbc_imp_pitched(k, ground, pitched);
  for (int b = 0; b < 2; b++)
  {
    const wbc_sc_t at = wbc_sc(tilt[b]);
    const double spoke[3] = {at.s, 0.0 * tilt[b], at.c};
    const double inward[3] = {at.c, 0.0 * tilt[b], -at.s};
    const double ball0 = place[b][0] + k->half_m * inward[0], ball1 = place[b][2] + k->half_m * inward[2];
    const double hip = hips[b] - ball0, high = (((floors[b] + k->ankle_h) + leg) - k->dip_m) - ball1;
    const double lever = wbc_hypot(hip * k->ball - high * k->ankle_h, hip * k->ankle_h + high * k->ball);
    const double reach = leg - shorter[b];
    const double cosine = ((((reach * reach - hip * hip) - high * high) - k->ball * k->ball) - k->ankle_h * k->ankle_h)
                          / (2.0 * lever);
    const double need = npclip(wbc_arctan2(-(hip * k->ankle_h + high * k->ball), hip * k->ball - high * k->ankle_h)
                               + wbc_arccos(npclip(cosine, -1.0, 1.0)), 0.0, k->heel_rad)
                        * npclip(hip / k->ball, 0.0, 1.0);
    const double lean = tilt[b] - pitched[b];
    double       sign;

    rocked[b] = npmaximum(off[b] * npmaximum(tip[b], 0.0), need);
    flatten[b] = (stepping * stance[b]) * (k->flat_k * (rocked[b] - lean)
                                           + k->contact_k * npclip((rocked[b] - was[b]) / dt, -k->heel_rad_s,
                                                                   k->heel_rad_s));
    sign = npsign(lean + k->big * rocked[b]);
    edge[b] = ((stepping * stance[b]) * sign) * npclip(npmax(fabs(lean), rocked[b]) / k->edge_rad, 0.0, 1.0);
    for (int j = 0; j < 3; j++)
    {
      rounds[b][j] = (sign * k->half_m) * (flatten[b] * spoke[j] + (tilting[b] * tilting[b]) * inward[j]);
    }
    /* the hip's height over the floor the leg reaches with its heel up as its length needs (stride.heels) */
    {
      const wbc_sc_t up = wbc_sc(need);
      const double ankle_x = (hip + k->ball * up.c) - k->ankle_h * up.s;

      reach_h[b] = (((ball1 - floors[b]) + k->ball * up.s) + k->ankle_h * up.c)
                   + sqrt(npmax(reach * reach - ankle_x * ankle_x, 0.0));
    }
  }
}

void wbc_imp_vaults(const wbc_imp_t *k, const double leg[2][3], const double len[2], const double lrate[2], double full, double dt,
                    double hold,
                    const double v[3], const double shod[2][3], const double along[2], double propped, double pressed,
                    double hips_by, double low, const double high[2], const double reach_h[2], const double duck[2],
                    const double heeled[2], const double striding[2], double asked, double kp, double kd, double risen[2])
{
  /* and only while the robot's drive is asked: none asked, the leg rolls over on the arc */
  const double     push = 1.0 - (double)(fabs(asked) <= k->tiny);
  const wbc_view_t lv = {&leg[0][0], 3, 1}, av = {along, 1, 1};
  double           las[2];

  wbc_matmul(&k->blas, lv, av, las, 1, 1, 2, 2, 1);
  for (int b = 0; b < 2; b++)
  {
    const double la = las[b];
    double       sq[3], free, stretch, arc, held;

    for (int j = 0; j < 3; j++)
    {
      sq[j] = (v[j] - shod[b][j]) * (v[j] - shod[b][j]);
    }
    /* its length stretched no faster, near its full length, than gravity stops it there in a pass - where the rows
       hold the robot's polygon (a throw lets it go) */
    free = ((-k->axial_m) * hips_by) * pressed;
    stretch = free + npclip(hold, 0.0, 1.0) * (npmin(free, (sqrt((2.0 * k->g) * npmax(full - len[b], 0.0)) - lrate[b]) / dt) - free);
    arc = (((lrate[b] * lrate[b] - (0.0 + npsum(sq, 3))) - npmax(la, (1.0 - propped) * la)) + len[b] * stretch)
          / npmax(leg[b][2], low);
    held = kp * ((reach_h[b] + duck[0] * hips_by) - high[b]) + kd * (duck[1] * hips_by - hips_by * v[2]);
    risen[b] = arc + ((striding[b] * push) * npclip(heeled[b] / k->edge_rad, 0.0, 1.0)) * (held - arc);
  }
}

void wbc_imp_clears(const wbc_imp_t *k, const double u[2], const double flying[2], const double swung[2],
                    const double hurry[2], const double high[2], const double tip[2], const double tipping[2],
                    const double tilt[2], const double late[2], const double land[2], double clear[3][2])
{
  for (int b = 0; b < 2; b++)
  {
    const double on = npclip(u[b] / k->rise_u, 0.0, 1.0), by = npclip((1.0 - u[b]) / k->fall_u, 0.0, 1.0);
    const double e00 = ((on * on) * on) * (10.0 + on * (6.0 * on - 15.0));
    const double e01 = ((by * by) * by) * (10.0 + by * (6.0 * by - 15.0));
    const double e10 = ((((30.0 * on) * on) * (1.0 - on)) * (1.0 - on)) / k->rise_u;
    const double e11 = ((((-30.0 * by) * by) * (1.0 - by)) * (1.0 - by)) / k->fall_u;
    const double e20 = (((60.0 * on) * (1.0 - on)) * (1.0 - 2.0 * on)) / k->rise_u2;
    const double e21 = (((60.0 * by) * (1.0 - by)) * (1.0 - 2.0 * by)) / k->fall_u2;
    const double rate = swung[b] * hurry[b];
    const double down = npmax(tip[b], tilt[b]), toes = k->half_m + k->toe_m * e00, dip = wbc_sin(down);
    const wbc_sc_t tipped = wbc_sc(tip[b]);

    clear[0][b] = (((((high[b] * flying[b]) * e00) * e01) - k->reach_m_s * late[b]) + (land[b] * flying[b]) * (1.0 - e01))
                  + flying[b] * (k->half_m * npmax(-tipped.s, 0.0) + toes * npmax(dip, 0.0));
    clear[1][b] = (((((high[b] * flying[b]) * (e10 * e01 + e00 * e11)) * rate) - k->reach_m_s * (double)(late[b] > 0.0))
                   - ((land[b] * flying[b]) * e11) * rate)
                  + ((flying[b] * ((-k->half_m) * (double)(tip[b] < 0.0) + toes * (double)(tip[b] > 0.0))) * tipped.c)
                    * tipping[b]
                  + (((flying[b] * k->toe_m) * e10) * rate) * npmax(dip, 0.0);
    clear[2][b] = ((((high[b] * flying[b]) * (e20 * e01 + e00 * e21)) * (swung[b] * swung[b]))
                   - ((land[b] * flying[b]) * e21) * (swung[b] * swung[b]))
                  + (((flying[b] * k->toe_m) * e20) * (swung[b] * swung[b])) * npmax(dip, 0.0);
  }
}

void wbc_imp_lates(const wbc_imp_t *k, const double phi[2], double turns, double stepping, double phi_w, double late[2])
{
  for (int b = 0; b < 2; b++)
  {
    late[b] = stepping * npclip((phi[b] - phi_w) / npmax(turns, k->tiny), 0.0, k->reach_s);
  }
}

void wbc_imp_goes(const wbc_imp_t *k, const double meet[2][2], const double flat[2][2], const double shod[2][3],
                  const double v[3], const double u[2], const double off[2], const double turns[2],
                  const double kp[2], const double kd[2], double phi_w, double acc[2][2])
{
  for (int b = 0; b < 2; b++)
  {
    const double to_go = npmax((((k->arrive_u - u[b]) * 2.0) * phi_w) / npmax(turns[b], k->tiny), k->soon_s);
    /* and on over a swing's rise, a sole in the air that is no swing whole (stride.eased) */
    const double on = npclip(u[b] / k->rise_u, 0.0, 1.0);
    const double rise = (1.0 - off[b]) + off[b] * (((on * on) * on) * (10.0 + on * (6.0 * on - 15.0)));

    for (int j = 0; j < 2; j++)
    {
      acc[b][j] = rise * (npmin(6.0 / (to_go * to_go), kp[j]) * (meet[b][j] - flat[b][j])
                          - npmin(4.0 / to_go, kd[j]) * (shod[b][j] - v[j]));
    }
  }
}

void wbc_imp_flown(const double strode[2], const double off[2], const double stood[2], const double u[2], double thrown,
                   double up, double flown[2])
{
  const double lone[2] = {(thrown * strode[0]) * (1.0 - strode[1]), (thrown * strode[1]) * (1.0 - strode[0])};
  const double first[2] = {(((thrown * up) * off[0]) * (1.0 - stood[0])) * stood[1],
                           (((thrown * up) * off[1]) * (1.0 - stood[1])) * stood[0]};

  for (int b = 0; b < 2; b++)
  {
    flown[b] = lone[b] + (1.0 - npmax(lone[0], lone[1]))
                             * (first[b] + (1.0 - npmax(first[0], first[1])) * (double)(u[b] > u[1 - b]));
  }
}
