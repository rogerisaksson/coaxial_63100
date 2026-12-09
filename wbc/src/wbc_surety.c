/** wbc_surety.c - the robot's directional surety field (wbc_imp.h): machine.law.surety.field on its law's
    arrays, numpy's and Python's arithmetic operation for operation (wbc_np.h). Portable C11, the
    host's alone. */
#include "wbc_imp.h"
#include "wbc_np.h"
#include "wbc_libm_arc.h"
#include "board_units.h"

#include <math.h>

/** The robot's pelvis's tilt from upright as its IMU has it, deg
 * (machine.senses.edge.tilt). */
static double tilt_deg(const double *q)
{
  const double s = wbc_sq(q[1]) + wbc_sq(q[3]);

  return wbc_arccos(npmax(-1.0, npmin(1.0, 1.0 - 2.0 * s))) * RAD_TO_DEG_D;
}

double wbc_imp_surety(const wbc_imp_t *k, const wbc_surety_t *s, double prev, double dt, double ct, double t,
                      double vec[5])
{
  const double *y_in = s->y_in, *y = s->y, *fr = s->fr, *a = s->a, *st = s->st, *rot = fr + k->f_rot;
  const double *q = y_in + s->quat_at, *gyro = y_in + s->gyro_at, *acc = y_in + s->accel_at;
  const double  qw = q[0], qx = q[1], qj = q[2], qk = q[3], borne = a[k->a_borne];
  const double  wide[2] = {s->wide_along_m, s->wide_across_m};
  double        c[3], v[3], sr[2][3], xi[2], flat[2][2], edge[2], tilt[2], lo[2][2], hi[2][2], up_w[3], r_y[3];
  double        loads[2], w[2], lo_1[2], hi_1[2], lmin[2], hmax[2], b_lo[2], b_hi[2], mid[2], span[2], cap[2];
  double        r_lo[2], r_hi[2], out_xi[2], s_dir[2], u_xy[2], e_vec[2], e3[3], d_xy[2], s_vec[2];
  double        om, ap_y, w_gyro, wt, k_ax, w_jump, f_soles, theta, theta_e, v_norm, w_ext, probe, w_sum;
  double        w_both, w_air, w_prop, w_stride, w_sup, r_gait, w_tilt, h, f_att, raw, diff, step;

  wbc_mv(&k->blas, rot, 3, 3, y + k->y_com, c);
  wbc_mv(&k->blas, rot, 3, 3, y + k->y_vcom, v);
  om = sqrt(k->g / npmax(c[2] - fr[k->f_floor], k->low_m));
  wbc_mm3(&k->blas, y + k->y_sole, 2, rot, 1, &sr[0][0]);
  for (int b = 0; b < 2; b++)
  {
    xi[b] = c[b] + v[b] / om;
    flat[b][0] = sr[b][0];
    flat[b][1] = sr[b][1];
    edge[b] = a[k->a_edge + b];
    tilt[b] = y[k->y_tilt + b];
  }
  wbc_imp_boxes(k, flat, edge, tilt, lo, hi);
  /* up and the IMU's own y, turned out of its frame */
  up_w[0] = 2.0 * (qx * qj - qw * qk);
  up_w[1] = 1.0 - 2.0 * (qx * qx + qk * qk);
  up_w[2] = 2.0 * (qj * qk + qw * qx);
  r_y[0] = 2.0 * (qx * qj + qw * qk);
  r_y[1] = 1.0 - 2.0 * (qx * qx + qk * qk);
  r_y[2] = 2.0 * (qj * qk - qw * qx);
  ap_y = wbc_dot(&k->blas, r_y, 1, acc, 1, 3);
  w_gyro = sqrt(wbc_dot(&k->blas, gyro, 1, gyro, 1, 3));
  wt = npmax(fr[k->f_weight], 1.0);
  k_ax = npmax(st[s->k_to], st[s->k_from]);
  w_jump = npmin(1.0, npmax(0.0, (k_ax - s->jump_k_lo_n_m) / s->jump_k_span_n_m));
  for (int b = 0; b < 2; b++)
  {
    loads[b] = npmaximum(y[k->y_load + b], y_in[s->load_at + b]);
    w[b] = npmaximum(npclip(loads[b] / (s->sole_load_share * wt), 0.0, 1.0), w_jump);
  }
  f_soles = npsum(loads, 2) / wt;
  theta = (isnan(ct) ? tilt_deg(q) : ct) * DEG_TO_RAD_D;
  theta_e = npmax(0.0, theta - npmax(fabs(a[k->a_want]), borne * HALF_PI_D));
  v_norm = sqrt(wbc_dot(&k->blas, v, 1, v, 1, 3));
  w_ext = npmin(1.0, npmax(0.0, (ap_y / k->g - f_soles) / s->ext_share))
          * wbc_exp(((-wbc_sq(w_gyro / s->ext_gyro_rad_s)) - wbc_sq(v_norm / s->ext_vel_m_s))
                    - wbc_quart(theta_e / s->ext_tilt_rad));
  probe = ((s->probe_amp * npmax(0.0, (4.0 * f_soles) * (1.0 - f_soles)))
           * wbc_exp(-wbc_sq(w_gyro / s->probe_gyro_rad_s)))
          * wbc_sin((TAU_D * s->probe_hz) * t);
  w_sum = (w[0] + w[1]) + 1e-9;
  w_both = npmin(w[0], w[1]);
  w_air = npmax(npmax(npmax(0.0, 1.0 - s->out[s->held_to_out]), 1.0 - s->out[s->held_out]), w_jump);
  w_prop = npmax(npmax(w_ext, borne), w_air);
  w_stride = npmin(1.0, st[s->gain_now]) * npmin(1.0, npmax(0.0, s->out[s->held_out] - 1.0));
  w_sup = npmin(1.0, (s->sup_base + npmax(s->sup_sum * (w[0] + w[1]) + s->sup_max * npmax(w[0], w[1]),
                                          s->sup_stride * w_stride)) + s->sup_prop * w_prop);
  r_gait = s->gait_reach_m * npmin(1.0, st[s->gain_now]);
  w_tilt = wbc_hypot(gyro[0], gyro[2]) * (1.0 - borne);
  {
    const wbc_view_t wv = {w, 2, 1}, lov = {&lo[0][0], 2, 1}, hiv = {&hi[0][0], 2, 1};

    wbc_matmul(&k->blas, wv, lov, lo_1, 2, 1, 1, 2, 2);
    wbc_matmul(&k->blas, wv, hiv, hi_1, 2, 1, 1, 2, 2);
  }
  for (int j = 0; j < 2; j++)
  {
    const double vp = v[j] * (1.0 - w_prop);
    double       o;

    lo_1[j] = lo_1[j] / w_sum;
    hi_1[j] = hi_1[j] / w_sum;
    lmin[j] = npminimum(lo[0][j], lo[1][j]);
    hmax[j] = npmaximum(hi[0][j], hi[1][j]);
    b_lo[j] = ((1.0 - w_both) * lo_1[j] + w_both * lmin[j]) - w_ext * s->ext_box_m;
    b_hi[j] = ((1.0 - w_both) * hi_1[j] + w_both * hmax[j]) + w_ext * s->ext_box_m;
    mid[j] = 0.5 * (b_lo[j] + b_hi[j]);
    span[j] = npmaximum(0.5 * (b_hi[j] - b_lo[j]), s->span_min_m);
    cap[j] = w_sup * (s->cap_base + s->cap_span * (span[j] / (span[j] + wide[j])));
    r_lo[j] = npminimum(b_lo[j], lmin[j] - r_gait);
    r_hi[j] = npmaximum(b_hi[j], hmax[j] + r_gait);
    out_xi[j] = (xi[j] - npclip(xi[j], r_lo[j], r_hi[j])) * (1.0 - w_prop);
    o = out_xi[j] / s->xi_scale_m;
    s_dir[j] = cap[j] * (s->dir_base + s->dir_exp * wbc_exp(((-(o * o)) - s->vel_decay_s2_m2 * (vp * vp))
                                                            - wbc_sq(s->tilt_rate_s * w_tilt)));
    u_xy[j] = wbc_dot(&k->blas, up_w, 1, rot + 3 * j, 1, 3);
    e_vec[j] = ((xi[j] - mid[j]) * (1.0 - w_ext) + s->dir_up_m * u_xy[j]) + s->dir_vel_s * v[j];
  }
  e3[0] = e_vec[0];
  e3[1] = e_vec[1];
  e3[2] = s->dir_reg_m;
  h = pyhypot(e3, 3);
  f_att = wbc_sq(npmax(0.0, 1.0 - wbc_quart(theta_e / s->att_tilt_rad)));
  for (int j = 0; j < 2; j++)
  {
    d_xy[j] = e_vec[j] / h;
    s_vec[j] = npclip(s_dir[j] * f_att, 0.0, 1.0);
  }
  raw = npsum(s_vec, 2) / 2.0;
  diff = raw - prev;
  step = npmin(1.0, dt / s->drop_tau_s) * npmin(diff, 0.0)
         + (npmin(1.0, dt / s->rise_tau_s) * npmax(wbc_cube(prev), s->borne_rise * borne)) * npmax(diff, 0.0);
  vec[0] = s_vec[0];
  vec[1] = s_vec[1];
  vec[2] = d_xy[0];
  vec[3] = d_xy[1];
  vec[4] = probe;
  return npmin(1.0, npmax(0.0, prev + step));
}
