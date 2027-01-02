/** wbc_twist.c - the robot's twist on the loop (wbc_imp.h): machine.law.se2.twisted on its law's arrays - the
    floor under it, its heading, its rhythm flipped, its gait modulated, its look - numpy's and
    Python's arithmetic operation for operation (wbc_np.h). Portable C11, the host's alone. */
#include "wbc_imp.h"
#include "wbc_np.h"
#include "wbc_libm_arc.h"
#include "board_units.h"

#include <math.h>

/** Python's math.hypot of two; its float %, the divisor's sign; machine.law.se2.wrap_angle. */
static double hypot2(double a, double b)
{
  const double v[2] = {a, b};

  return pyhypot(v, 2);
}

static double pymod(double x, double w)
{
  double mod = fmod(x, w);

  if (mod == 0.0)
  {
    mod = copysign(0.0, w);
  }
  else if ((w < 0.0) != (mod < 0.0))
  {
    mod += w;
  }
  else
  {
    /* The modulus's sign already. */
  }
  return mod;
}

static double wrap(double angle)
{
  const wbc_sc_t at = wbc_sc(angle);

  return wbc_arctan2(at.s, at.c);
}


/** machine.law.se2.floored: the floor under the robot's bearing soles' lowest corners, where it is
    along the robot's way, its pitch under each sole. */
static void floored(const wbc_imp_t *k, const wbc_twist_t *t, double dt)
{
  const double *y = t->y;
  const double *cells = &y[t->y_cells];
  double       *fr = t->fr;
  double        over[2];
  double        bear[2];
  double        at[2];
  double        c_min[2];
  double        c_over[2];
  double        flat[2];

  for (int s = 0; s < 2; s++)
  {
    over[s] = npmaximum(y[k->y_load + s] - t->touch_n, 0.0);
    bear[s] = y[k->y_load + s] * (over[s] / (over[s] + 1.0));
  }
  const double total = npsum(bear, 2);
  const double kf = (total / (total + 1e-9)) * npmin(1.0, t->floor_hz * dt);
  const double under = wbc_dot(&k->blas, bear, 1, &y[k->y_lowest], 1, 2) / npmax(total, 1e-9);

  fr[k->f_floor] += kf * (under - fr[k->f_floor]);
  /* the soles' x and z picked out of y, F-ordered as numpy lays them (its (2, 2) @ (2,) form), through numpy's own
     dispatch (wbc_matmul): its kernels' rounding is theirs on any of them - a dgemv_t tail written as Haswell's fused
     it parted the twin where a kernel without FMA ran */
  {
    const double     m[4] = {y[k->y_sole], y[k->y_sole + 3], y[k->y_sole + 2], y[k->y_sole + 5]};
    const wbc_view_t bv = {bear, 2, 1};
    const wbc_view_t mv = {m, 1, 2};

    wbc_matmul(&k->blas, bv, mv, at, 2, 1, 1, 2, 2);
  }
  for (int j = 0; j < 2; j++)
  {
    at[j] = at[j] / npmax(total, 1e-9);
    fr[k->f_floor_at + j] += kf * (at[j] - fr[k->f_floor_at + j]);
  }
  for (int s = 0; s < 2; s++)
  {
    const double *c = &cells[2 * s];

    c_min[s] = npminimum(c[0], c[1]);
    c_over[s] = npmaximum(c_min[s] - t->touch_n, 0.0);
    flat[s] = ((c_over[s] * c_over[s] / ((c_over[s] * c_over[s]) + 1.0)) * c_min[s]) / npmaximum(npmaximum(c[0], c[1]), 1e-9);
    fr[k->f_ground + s] += (npmin(1.0, t->floor_hz * dt) * flat[s]) * (y[k->y_tilt + s] - fr[k->f_ground + s]);
  }
}

/** Update turn sway and target trajectory when turning is active. */
static void modulate_turn(const wbc_imp_t *k, const wbc_twist_t *t, double g_sw, double w_vy, double ts,
                          double w_turn)
{
  double          *out = t->out;
  const double     w = out[k->o_turns];
  const double     amp_t = g_sw * ((w_vy * fabs(ts)) + ((1.0 - w_vy) * t->turn_sway));
  const double     bt = t->st[t->st_theta] + t->st[t->st_now_phase + k->turn];
  const wbc_sc_t   at_t = wbc_sc(bt);

  out[k->o_sway + k->turn] += w_turn * (amp_t - out[k->o_sway + k->turn]);
  out[k->o_ref + k->turn] += w_turn * ((ts + (amp_t * at_t.s)) - out[k->o_ref + k->turn]);
  out[k->o_rate + k->turn] += w_turn * (((amp_t * w) * at_t.c) - out[k->o_rate + k->turn]);
  out[k->o_acc + k->turn] += w_turn * (((((-amp_t) * w) * w) * at_t.s) - out[k->o_acc + k->turn]);
}

/** Update gait cadence and stride boosts from slip, speed, and backing demands. */
static void modulate_pace(const wbc_imp_t *k, const wbc_twist_t *t, double vx, double vy, double wz,
                          const double *held, const double *prior, double w_on, double w_wz5, double w_fast_fwd)
{
  double       *st = t->st;
  double       *out = t->out;
  const double  w_slip = (npmin(1.0, npmax(0.0, (t->slip_grip - npmin(held[0], held[1])) / t->slip_grip_edge))
                          * npmin(1.0, npmax(0.0, (npmin(prior[0], prior[1]) - t->slip_grip) / t->slip_grip_edge)))
                         * npmin(1.0, npmax(0.0, (fabs(vx) - t->slip_m_s) / t->edge_m_s));
  const double  w_vx_hi = npmin(1.0, npmax(0.0, (fabs(vx) - t->walk_m_s) / t->edge_m_s));
  const double  w_vy_hi = npmin(1.0, npmax(0.0, (fabs(vy) - t->strafe_m_s) / t->edge_m_s));
  const double  w_back_hi = npmin(1.0, npmax(0.0, ((-vx) - t->back_m_s) / t->edge_m_s))
                            * npmin(1.0, npmax(0.0, (t->edge_m_s - fabs(vy)) / t->edge_m_s));
  const double  w_wz_hi = npmin(1.0, npmax(0.0, (fabs(wz) - t->yaw_rate) / t->edge_rad_s));
  const double  w_hz = w_on * npmax(npmax(npmax(npmax(w_slip, w_vx_hi), w_vy_hi), w_back_hi), w_wz5);
  const double  w_spin = ((w_on * w_wz5) * npmin(1.0, npmax(0.0, (t->spin_still_m_s - fabs(vx)) / t->edge_m_s)))
                         * (1.0 - npmin(1.0, npmax(0.0, (fabs(vy) - t->side_m_s) / t->edge_m_s)));
  const double  hz_m = w_on * npmax(npmax(t->slip_hz * w_slip, t->brisk_hz * npmax(npmax(w_spin, w_wz_hi), w_vx_hi)),
                                    t->quick_hz * w_hz);
  const double  w_boost_fwd = w_hz * w_fast_fwd;
  const double  w_boost_back = (w_hz * w_back_hi) * (1.0 - w_boost_fwd);

  st[t->st_to_hz] = npmax(st[t->st_to_hz], hz_m);
  st[t->st_now_hz] = npmax(st[t->st_now_hz], hz_m);
  out[k->o_turns] += w_hz * ((TAU_D * st[t->st_now_hz]) - out[k->o_turns]);
  out[k->o_sway + k->drive] += w_boost_fwd * (npmin(t->run_drive, out[k->o_sway + k->drive] * t->run_boost)
                                              - out[k->o_sway + k->drive]);
  out[k->o_sway + k->arms] += w_boost_fwd * (npmin(t->run_arms, out[k->o_sway + k->arms] * t->run_boost)
                                             - out[k->o_sway + k->arms]);
  out[k->o_sway + k->drive] += w_boost_back * (npmin(t->back_drive, out[k->o_sway + k->drive] * t->back_boost)
                                               - out[k->o_sway + k->drive]);
  out[k->o_ref + k->lateral] += (w_hz * w_vy_hi) * (copysign(t->side_shift, vy) - out[k->o_ref + k->lateral]);
}

/** machine.law.rhythm.modulated: the robot's gait's rhythm, drive, turn and arms under a twist
 * told. */
static void modulate(const wbc_imp_t *k, const wbc_twist_t *t, double vx, double vy, double wz, double vxp,
                     const double *held, const double *prior)
{
  double       *st = t->st;
  double       *out = t->out;
  double       *state = t->state;
  const double  tw_on = t->words[t->w_active];
  const double  gain = st[t->st_now_gain];
  const double  g_sw = npmin(1.0, npmax(0.0, gain));
  const double  amp_d = fabs(st[t->st_to_amp + k->drive]);
  const double  w_gait = npmin(1.0, npmax(0.0, (npmax(npmax(amp_d, fabs(vy)), fabs(wz)) - t->moving) / t->moving_edge));
  const double  w_on = (tw_on * npmin(1.0, npmax(0.0, (gain - t->gain_on) / t->gain_edge))) * w_gait;
  const double  w_rest = (tw_on * (1.0 - npmin(1.0, npmax(0.0, (gain - t->gain_on) / t->gain_edge))))
                         * (((t->rest_lo < amp_d) ? 1.0 : 0.0) * ((amp_d < t->rest_hi) ? 1.0 : 0.0));
  const double  w_fast_fwd = (npmin(1.0, npmax(0.0, (vx - t->walk_m_s) / t->edge_m_s))
                              * npmin(1.0, npmax(0.0, (t->still_rad_s - fabs(wz)) / t->edge_rad_s)))
                             * npmin(1.0, npmax(0.0, (t->edge_m_s - fabs(vy)) / t->edge_m_s));

  st[t->st_to_amp + k->drive] += (w_rest * w_fast_fwd) * npmax(0.0, t->rest_drive - st[t->st_to_amp + k->drive]);
  const double w_vy = npmin(1.0, npmax(0.0, (fabs(vy) - t->side_m_s) / t->edge_m_s));
  const double w_wz = npmin(1.0, npmax(0.0, (fabs(wz) - t->turn_rad_s) / t->turn_edge_rad_s));
  const double w_wz5 = npmin(1.0, npmax(0.0, (fabs(wz) - t->spin_rad_s) / t->edge_rad_s));
  const double w_spin = ((w_on * w_wz5) * npmin(1.0, npmax(0.0, (t->spin_still_m_s - fabs(vx)) / t->edge_m_s))) * (1.0 - w_vy);
  const double wz_way = (1.0 - (2.0 * ((vx < -t->backing_m_s) ? 1.0 : 0.0))) * wz;
  const double ts_raw = ((w_on * w_wz) * (t->turn_dc - (t->turn_dc_side * w_vy))) * npmax(-1.0, npmin(1.0, wz_way / t->yaw_rate));
  const double ts = state[t->s_turn_dc] + (t->turn_blend * (ts_raw - state[t->s_turn_dc]));

  state[t->s_turn_dc] = ts;
  const double w_turn = w_on * npmax(w_wz, npmin(1.0, npmax(0.0, (fabs(ts) - t->turning) / t->turning_edge)));
  const double bt_d = st[t->st_theta] + st[t->st_now_phase + k->drive];
  const double w = out[k->o_turns];
  const double w_vxp = npmin(1.0, npmax(0.0, (fabs(vxp) - t->spin_fast_m_s) / t->spin_fast_edge_m_s));
  const double drv = g_sw * (((1.0 - w_vxp) * t->spin_drive) + (w_vxp * npmax(t->spin_drive, t->spin_drive_s_m * (fabs(vxp) - t->spin_drive_from_m_s))));
  /* told on slower than the robot's walk, past the spot's stillness: its stride its speed's share of its
   * walk's */
  const double w_short = (w_on * (1.0 - npmin(1.0, npmax(0.0, (t->spin_still_m_s - vx) / t->edge_m_s)))) * npmax(0.0, 1.0 - (vx / t->walk_m_s));
  const double sw = out[k->o_sway + k->drive];
  const wbc_sc_t at = wbc_sc(bt_d);

  out[k->o_ref + k->drive] -= (w_short * sw) * at.s;
  out[k->o_rate + k->drive] -= ((w_short * sw) * w) * at.c;
  out[k->o_acc + k->drive] += (((w_short * sw) * w) * w) * at.s;
  out[k->o_sway + k->drive] -= w_short * sw;
  out[k->o_sway + k->drive] += w_spin * (drv - out[k->o_sway + k->drive]);
  out[k->o_ref + k->drive] += w_spin * ((drv * at.s) - out[k->o_ref + k->drive]);
  out[k->o_rate + k->drive] += w_spin * (((drv * w) * at.c) - out[k->o_rate + k->drive]);
  out[k->o_acc + k->drive] += w_spin * (((((-drv) * w) * w) * at.s) - out[k->o_acc + k->drive]);
  out[k->o_sway + k->lift] += w_spin * npmax(0.0, (g_sw * t->spin_lift) - out[k->o_sway + k->lift]);
  modulate_turn(k, t, g_sw, w_vy, ts, w_turn);
  modulate_pace(k, t, vx, vy, wz, held, prior, w_on, w_wz5, w_fast_fwd);
}

/** The robot's rhythm flipped half a turn where its sway leads the other way: its way, 1 or -1. */
static double flipped(const wbc_imp_t *k, const wbc_twist_t *t)
{
  const int     n = k->n;
  double       *st = t->st;
  double       *out = t->out;
  double       *state = t->state;
  const double  l_psi = out[k->o_psi + k->lateral];
  const double  d_psi = out[k->o_psi + k->drive];
  const double  l_sgn = copysign(1.0, out[k->o_sway + k->lateral]);
  const double  cw = copysign(1.0, (wbc_sin(l_psi - d_psi) * l_sgn) + 0.5);
  const double  last_way = isnan(state[t->s_last_way]) ? cw : state[t->s_last_way];
  const double  gained = (st[t->st_now_gain] > t->flip_gain) ? 1.0 : 0.0;
  const double  driven = (fabs(out[k->o_sway + k->drive]) > t->flip_drive) ? 1.0 : 0.0;
  const double  w_flip = (((cw * last_way) < 0.0) ? 1.0 : 0.0) * npmax(gained, driven);
  double        old_psi[WBC_IMP_N];

  for (int m = 0; m < n; m++)
  {
    old_psi[m] = out[k->o_psi + m];
  }
  st[t->st_theta] = pymod(st[t->st_theta] + (w_flip * PI_D), TAU_D);
  const double turns = out[k->o_turns];

  for (int m = 0; m < n; m++)
  {
    const wbc_sc_t old = wbc_sc(old_psi[m]);

    out[k->o_psi + m] = st[t->st_theta] + st[t->st_now_phase + m];
    out[k->o_ref + m] += ((-2.0 * w_flip) * out[k->o_sway + m]) * old.s;
    out[k->o_rate + m] += (((-2.0 * w_flip) * turns) * out[k->o_sway + m]) * old.c;
    out[k->o_acc + m] *= 1.0 - (2.0 * w_flip);
  }
  state[t->s_last_way] = cw;
  return cw;
}

/** The robot's look into a turn or lateral step, its waist and its head with it: `told` the twist told and whether a heading is, `cw`
    its way, `heading` laid. */
static void looked(const wbc_imp_t *k, const wbc_twist_t *t, double dt, double heading, const double told[4],
                   double unborne, double cw)
{
  double       *out = t->out;
  double       *state = t->state;
  double       *w = t->words;
  const double  vx = told[0];
  const double  vy = told[1];
  const double  wz = told[2];
  const double  has_thd = told[3];
  const double  lat_on = (1.0 - has_thd) * ((fabs(vy) > t->side_m_s) ? 1.0 : 0.0);
  const double  drv_abs = fabs(out[k->o_sway + k->drive]);
  const double  drive_sway = npmax(drv_abs, lat_on * fabs(out[k->o_sway + k->lateral]));
  const double  active = npmin(1.0, npmax(0.0, (drive_sway - t->stirs) / t->look_drive)) * unborne;
  const double  back_way = ((cw < 0.0) ? 1.0 : 0.0) * ((drv_abs > (t->stirs + t->look_drive)) ? 1.0 : 0.0);
  const double  w_back = ((active > t->look_on) ? 1.0 : 0.0) * npmax(back_way, (vx < -t->backing_m_s) ? 1.0 : 0.0);
  const double  tl_back = copysign(1.0, wz + t->look_back_rad_s);
  const double  tl_fwd = ((fabs(wz) > t->look_turn_rad_s) ? 1.0 : 0.0) * ((t->look_rad * wz) / t->yaw_rate);
  const double  tl_side = lat_on * ((t->look_rad * vy) / t->strafe_m_s);
  const double  tl_way = npmax(-t->look_rad, npmin(t->look_rad, tl_fwd + tl_side));
  const double  tl = active * ((w_back * tl_back) + (1.0 - w_back) * tl_way);
  const double  look = state[t->s_look_yaw] + npmin(1.0, (t->look_1_s - (t->look_back_1_s * w_back)) * dt) * (tl - state[t->s_look_yaw]);

  /* on the spot its head looks there at once, before its first step, its waist not (machine.law.se2) */
  const double  spot_to = (((fabs(vx) <= t->backing_m_s) ? 1.0 : 0.0) * tl_way) * unborne;
  const double  spot = state[t->s_spot_yaw] + npmin(1.0, t->look_1_s * dt) * (spot_to - state[t->s_spot_yaw]);

  state[t->s_look_yaw] = look;
  state[t->s_spot_yaw] = spot;
  t->posture[t->waist] = (t->waist_share * look) * unborne;
  t->posture[t->head] = ((t->head_share * look) + spot) * unborne;
  w[t->w_heading] = heading;
  w[t->w_back] = w_back * ((fabs(look) > 1e-3) ? 1.0 : 0.0);
  w[t->w_backing] = t->posture[t->waist];
  const double tw_on = npmax(w[t->w_active], (w[t->w_stop] > w[t->w_t]) ? 1.0 : 0.0);

  w[t->w_clear] = ((t->clear_m * tw_on) * unborne) * ((out[k->o_held] > 0.5) ? 1.0 : 0.0);
}

/** Steer heading from pelvis yaw and velocity alignment, then write heading frame into `fr`. */
static void steer_heading(const wbc_imp_t *k, const wbc_twist_t *t, double dt, double vx, double vy, double wz,
                          double vxp, double has_thd, double unborne, double heading)
{
  const double *y_in = t->y_in;
  const double *y = t->y;
  const double *a = t->a;
  double       *fr = t->fr;
  const double *w = t->words;
  const double  pelvis_yaw = 2.0 * wbc_arctan2(y_in[t->quat_at + 2], y_in[t->quat_at]);
  const double  w_yaw = (npmin(1.0, fabs(wz) / 1e-4) * (1.0 - has_thd)) * unborne;
  const double  l0 = y[k->y_load];
  const double  l1 = y[k->y_load + 1];
  const double  wz_way = (1.0 - (2.0 * ((vx < -t->backing_m_s) ? 1.0 : 0.0))) * wz;
  const double  tz_sgn = copysign(1.0, wz_way);
  const double  out_st = t->stance_turn - (t->stance_turn_load * wbc_tanh(((t->stance_turn_k * (l0 - l1)) * tz_sgn) / npmax(l0 + l1, t->touch_n)));
  const double  d_yaw = wrap(pelvis_yaw - heading);
  const double  w_step_yaw = ((d_yaw * tz_sgn) >= -t->lag_rad) ? 1.0 : 0.0;
  const double  w_lead_yaw = ((d_yaw * wz_way) > 0.0) ? 1.0 : 0.0;
  /* walking, the way follows the pelvis no faster than the turn told; on the spot it is the body's own turn */
  const double  walks = (fabs(vx) > t->backing_m_s) ? 1.0 : 0.0;
  const double  lead_raw = t->lead_1_s * d_yaw;
  const double  lead = (walks * npmax(-fabs(wz_way), npmin(fabs(wz_way), lead_raw))) + ((1.0 - walks) * lead_raw);
  double        h = wrap(heading + (w_yaw * (((w_step_yaw * out_st) * wz_way) + (w_lead_yaw * lead))) * dt);
  const double  v_horz = hypot2(y[k->y_vcom], y[k->y_vcom + 2]);
  const double  w_align = (((w_yaw * ((vx >= t->align_m_s) ? 1.0 : 0.0)) * ((fabs(vy) < t->align_side_m_s) ? 1.0 : 0.0))
                           * ((v_horz > t->align_speed_m_s) ? 1.0 : 0.0))
                          * ((vxp > t->align_own_m_s) ? 1.0 : 0.0);
  const double  err_v = wrap(wbc_arctan2(y[k->y_vcom], y[k->y_vcom + 2]) - h);
  const double  err_v_ex = copysign(npmax(0.0, fabs(err_v) - t->align_rad), err_v);
  double        sh_n;
  double        ch_n;

  h = wrap(h + (w_align * npmax(-fabs(wz), npmin(fabs(wz), t->align_1_s * err_v_ex))) * dt);
  const double err_yaw = wrap(pelvis_yaw - h);
  const double err_yaw_ex = copysign(npmax(0.0, fabs(err_yaw) - t->slack_rad), err_yaw);

  h = wrap(h + (w_yaw * ((walks * npmax(-fabs(wz_way) * dt, npmin(fabs(wz_way) * dt, err_yaw_ex))) + ((1.0 - walks) * err_yaw_ex))));
  wbc_sincos(h, &sh_n, &ch_n);
  fr[t->f_heading] = h;
  fr[k->f_rot] = sh_n;
  fr[k->f_rot + 1] = 0.0;
  fr[k->f_rot + 2] = ch_n;
  fr[k->f_rot + 3] = ch_n;
  fr[k->f_rot + 4] = 0.0;
  fr[k->f_rot + 5] = -sh_n;
  fr[k->f_rot + 6] = 0.0;
  fr[k->f_rot + 7] = 1.0;
  fr[k->f_rot + 8] = 0.0;
  /* each standing sole's turn of the robot's way since it was planted, naught for one in the air
   * (machine.law.se2.twisted) */
  for (int b = 0; b < 2; b++)
  {
    fr[k->f_planted + b] = a[k->a_stance + b] * (fr[k->f_planted + b] + wrap(h - w[t->w_heading]));
  }
}

void wbc_twist_step(const wbc_imp_t *k, const wbc_twist_t *t, double dt, const double *vel, const double *held,
                    const double *prior)
{
  const double *y_in = t->y_in;
  double       *w = t->words;
  const double  has_thd = w[t->w_has];
  const double *tw = &w[t->w_twist];
  const double *act = &w[t->w_actual];
  const double  vx = tw[0];
  const double  vy = tw[1];
  const double  wz = tw[2];
  const double  heading = wrap(w[t->w_heading] + (has_thd * npmax(-t->slew_rad_s * dt, npmin(t->slew_rad_s * dt, wrap(w[t->w_target] - w[t->w_heading])))));
  double        sh;
  double        ch;

  wbc_sincos(heading, &sh, &ch);
  floored(k, t, dt);
  const double vxp = (vel[0] * sh) + (vel[2] * ch);
  const double vyp = (vel[0] * ch) - (vel[2] * sh);
  const double wzp = y_in[t->gyro_at + 1];
  const double w_ty = npmin(1.0, npmax(0.0, (fabs(vy) - t->side_told_m_s) / t->side_told_m_s));
  const double w_tz = npmin(1.0, npmax(0.0, (fabs(wz) - t->turn_told_rad_s) / t->turn_told_rad_s));
  const double kv = npmin(1.0, dt / t->along_s);
  const double ky = npmin(1.0, dt / (t->across_s - (t->told_s * w_ty)));
  const double kz = npmin(1.0, dt / (t->across_s - (t->told_s * w_tz)));

  w[t->w_actual] = act[0] + (kv * (vxp - act[0]));
  w[t->w_actual + 1] = act[1] + (ky * ((w_ty * vyp) - act[1]));
  w[t->w_actual + 2] = act[2] + (kz * ((w_tz * wzp) - act[2]));
  const double unborne = 1.0 - t->a[k->a_borne];
  const double cw = flipped(k, t);
  const double told[4] = {vx, vy, wz, has_thd};

  steer_heading(k, t, dt, vx, vy, wz, vxp, has_thd, unborne, heading);
  modulate(k, t, vx, vy, wz, vxp, held, prior);
  looked(k, t, dt, t->fr[t->f_heading], told, unborne, cw);
}
