/** wbc_surety.c - the robot's directional surety field (wbc_imp.h): machine.law.surety.field on its law's
    arrays, numpy's and Python's arithmetic operation for operation (wbc_np.h). Portable C11, the
    host's alone. */
#include "wbc_imp.h"
#include "wbc_np.h"
#include "wbc_libm_arc.h"
#include "board_units.h"

#include <math.h>

/** The robot's pelvis's lean off the way it stands, tipped by the angle whose cosine and sine are `c`, `s`, as its IMU has it, deg
 * (machine.senses.edge.tilt). */
static double tilt_deg(const double *q, double c, double s)
{
  const double up = (c * (1.0 - (2.0 * (wbc_sq(q[1]) + wbc_sq(q[3]))))) - (s * (2.0 * ((q[2] * q[3]) - (q[0] * q[1]))));

  return wbc_arccos(npmax(-1.0, npmin(1.0, up))) * RAD_TO_DEG_D;
}

typedef struct
{
  double c[3];
  double v[3];
  double sr[2][3];
  double xi[2];
  double flat[2][2];
  double edge[2];
  double tilt[2];
  double lo[2][2];
  double hi[2][2];
  double up_w[3];
  double loads[2];
  double w[2];
  double lo_1[2];
  double hi_1[2];
  double s_dir[2];
  double e_vec[2];
  double d_xy[2];
  double s_vec[2];
  double w_jump;
  double theta_e;
  double w_ext;
  double probe;
  double w_both;
  double w_prop;
  double w_sup;
  double r_gait;
  double w_tilt;
  double f_att;
  double h;
} surety_ws_t;

static void surety_weights(const wbc_imp_t *k, const wbc_surety_t *s, double ct, double t, surety_ws_t *ws)
{
  const double *q = &s->y_in[s->quat_at];
  const double *gyro = &s->y_in[s->gyro_at];
  const double *acc = &s->y_in[s->accel_at];
  const double  qw = q[0];
  const double  qx = q[1];
  const double  qj = q[2];
  const double  qk = q[3];
  const double  borne = s->a[k->a_borne];
  const double  r_y[3] = {2.0 * ((qx * qj) + (qw * qk)), 1.0 - (2.0 * ((qx * qx) + (qk * qk))), 2.0 * ((qj * qk) - (qw * qx))};
  const double  ap_y = wbc_dot(&k->blas, r_y, 1, acc, 1, 3);
  const double  w_gyro = sqrt(wbc_dot(&k->blas, gyro, 1, gyro, 1, 3));
  const double  wt = npmax(s->fr[k->f_weight], 1.0);
  const double  k_ax = npmax(s->st[s->k_to], s->st[s->k_from]);
  const double  f_soles = npsum(ws->loads, 2) / wt;
  const double  tip = s->fr[k->f_pitch0];
  const double  c_tip = wbc_cos(tip);
  const double  s_tip = wbc_sin(tip);
  const double  theta = (isnan(ct) ? tilt_deg(q, c_tip, s_tip) : ct) * DEG_TO_RAD_D;
  const double  v_norm = sqrt(wbc_dot(&k->blas, ws->v, 1, ws->v, 1, 3));

  ws->up_w[0] = (c_tip * (2.0 * ((qx * qj) - (qw * qk)))) - (s_tip * (2.0 * ((qx * qk) + (qw * qj))));
  ws->up_w[1] = (c_tip * (1.0 - (2.0 * ((qx * qx) + (qk * qk))))) - (s_tip * (2.0 * ((qj * qk) - (qw * qx))));
  ws->up_w[2] = (c_tip * (2.0 * ((qj * qk) + (qw * qx)))) - (s_tip * (1.0 - (2.0 * ((qx * qx) + (qj * qj)))));
  ws->w_jump = npmin(1.0, npmax(0.0, (k_ax - s->jump_k_lo_n_m) / s->jump_k_span_n_m));
  ws->theta_e = npmax(0.0, theta - npmax(fabs(s->a[k->a_want] - tip), borne * HALF_PI_D));
  ws->w_ext = npmin(1.0, npmax(0.0, ((ap_y / k->g) - f_soles) / s->ext_share))
              * wbc_exp(((-wbc_sq(w_gyro / s->ext_gyro_rad_s)) - wbc_sq(v_norm / s->ext_vel_m_s))
                        - wbc_quart(ws->theta_e / s->ext_tilt_rad));
  ws->probe = ((s->probe_amp * npmax(0.0, (4.0 * f_soles) * (1.0 - f_soles)))
               * wbc_exp(-wbc_sq(w_gyro / s->probe_gyro_rad_s))) * wbc_sin((TAU_D * s->probe_hz) * t);
}

static void surety_dir(const wbc_imp_t *k, const wbc_surety_t *s, surety_ws_t *ws)
{
  const double    *rot = &s->fr[k->f_rot];
  const double     borne = s->a[k->a_borne];
  const double     wide[2] = {s->wide_along_m, s->wide_across_m};
  const double     w_sum = (ws->w[0] + ws->w[1]) + 1e-9;
  const double     w_air = npmax(npmax(npmax(0.0, 1.0 - s->out[s->held_to_out]), 1.0 - s->out[s->held_out]), ws->w_jump);
  const double     w_stride = npmin(1.0, s->st[s->gain_now]) * npmin(1.0, npmax(0.0, s->out[s->held_out] - 1.0));
  const wbc_view_t wv = {ws->w, 2, 1};
  const wbc_view_t lov = {&ws->lo[0][0], 2, 1};
  const wbc_view_t hiv = {&ws->hi[0][0], 2, 1};
  double           e3[3];

  ws->w_both = npmin(ws->w[0], ws->w[1]);
  ws->w_prop = npmax(npmax(ws->w_ext, borne), w_air);
  ws->w_sup = npmin(1.0, (s->sup_base + npmax(s->sup_sum * (ws->w[0] + ws->w[1]) + (s->sup_max * npmax(ws->w[0], ws->w[1])),
                                              s->sup_stride * w_stride)) + (s->sup_prop * ws->w_prop));
  ws->r_gait = s->gait_reach_m * npmin(1.0, s->st[s->gain_now]);
  ws->w_tilt = wbc_hypot(s->y_in[s->gyro_at], s->y_in[s->gyro_at + 2]) * (1.0 - borne);
  wbc_matmul(&k->blas, wv, lov, ws->lo_1, 2, 1, 1, 2, 2);
  wbc_matmul(&k->blas, wv, hiv, ws->hi_1, 2, 1, 1, 2, 2);
  for (int j = 0; j < 2; j++)
  {
    const double vp = ws->v[j] * (1.0 - ws->w_prop);
    const double b_lo = (((1.0 - ws->w_both) * (ws->lo_1[j] / w_sum)) + (ws->w_both * npminimum(ws->lo[0][j], ws->lo[1][j])))
                        - (ws->w_ext * s->ext_box_m);
    const double b_hi = (((1.0 - ws->w_both) * (ws->hi_1[j] / w_sum)) + (ws->w_both * npmaximum(ws->hi[0][j], ws->hi[1][j])))
                        + (ws->w_ext * s->ext_box_m);
    const double span = npmaximum(0.5 * (b_hi - b_lo), s->span_min_m);
    const double cap = ws->w_sup * (s->cap_base + (s->cap_span * (span / (span + wide[j]))));
    const double r_lo = npminimum(b_lo, npminimum(ws->lo[0][j], ws->lo[1][j]) - ws->r_gait);
    const double r_hi = npmaximum(b_hi, npmaximum(ws->hi[0][j], ws->hi[1][j]) + ws->r_gait);
    const double o = ((ws->xi[j] - npclip(ws->xi[j], r_lo, r_hi)) * (1.0 - ws->w_prop)) / s->xi_scale_m;
    const double u_xy = wbc_dot(&k->blas, ws->up_w, 1, &rot[3 * j], 1, 3);

    ws->s_dir[j] = cap * (s->dir_base + (s->dir_exp * wbc_exp(((-(o * o)) - (s->vel_decay_s2_m2 * (vp * vp)))
                                                               - wbc_sq(s->tilt_rate_s * ws->w_tilt))));
    ws->e_vec[j] = ((ws->xi[j] - (0.5 * (b_lo + b_hi))) * (1.0 - ws->w_ext) + (s->dir_up_m * u_xy)) + (s->dir_vel_s * ws->v[j]);
  }
  e3[0] = ws->e_vec[0];
  e3[1] = ws->e_vec[1];
  e3[2] = s->dir_reg_m;
  ws->h = pyhypot(e3, 3);
  ws->f_att = wbc_sq(npmax(0.0, 1.0 - wbc_quart(ws->theta_e / s->att_tilt_rad)));
}

double wbc_imp_surety(const wbc_imp_t *k, const wbc_surety_t *s, double prev, double dt, double ct, double t,
                      double vec[5])
{
  const double *rot = &s->fr[k->f_rot];
  const double  wt = npmax(s->fr[k->f_weight], 1.0);
  const double  k_ax = npmax(s->st[s->k_to], s->st[s->k_from]);
  const double  w_jump = npmin(1.0, npmax(0.0, (k_ax - s->jump_k_lo_n_m) / s->jump_k_span_n_m));
  surety_ws_t   ws;
  double        om;
  double        diff;
  double        step;

  wbc_mv(&k->blas, rot, 3, 3, &s->y[k->y_com], ws.c);
  wbc_mv(&k->blas, rot, 3, 3, &s->y[k->y_vcom], ws.v);
  om = sqrt(k->g / npmax(ws.c[2] - s->fr[k->f_floor], k->low_m));
  wbc_mm3(&k->blas, &s->y[k->y_sole], 2, rot, 1, &ws.sr[0][0]);
  for (int b = 0; b < 2; b++)
  {
    ws.xi[b] = ws.c[b] + (ws.v[b] / om);
    ws.flat[b][0] = ws.sr[b][0];
    ws.flat[b][1] = ws.sr[b][1];
    ws.edge[b] = s->a[k->a_edge + b];
    ws.tilt[b] = s->y[k->y_tilt + b];
  }
  wbc_imp_boxes(k, ws.flat, ws.edge, ws.tilt, ws.lo, ws.hi);
  for (int b = 0; b < 2; b++)
  {
    ws.loads[b] = npmaximum(s->y[k->y_load + b], s->y_in[s->load_at + b]);
    ws.w[b] = npmaximum(npclip(ws.loads[b] / (s->sole_load_share * wt), 0.0, 1.0), w_jump);
  }
  surety_weights(k, s, ct, t, &ws);
  surety_dir(k, s, &ws);
  for (int j = 0; j < 2; j++)
  {
    ws.d_xy[j] = ws.e_vec[j] / ws.h;
    ws.s_vec[j] = npclip(ws.s_dir[j] * ws.f_att, 0.0, 1.0);
  }
  diff = (npsum(ws.s_vec, 2) / 2.0) - prev;
  step = npmin(1.0, dt / s->drop_tau_s) * npmin(diff, 0.0)
         + (npmin(1.0, dt / s->rise_tau_s) * npmax(wbc_cube(prev), s->borne_rise * s->a[k->a_borne])) * npmax(diff, 0.0);
  vec[0] = ws.s_vec[0];
  vec[1] = ws.s_vec[1];
  vec[2] = ws.d_xy[0];
  vec[3] = ws.d_xy[1];
  vec[4] = ws.probe;
  return npmin(1.0, npmax(0.0, prev + step));
}
