/** harness.c - A flat C API over drive/, so tools/cores/drive.py can run the
    control law on the host through ctypes, against a motor model written in
    Python. */
#include "harness.h"

#include <stdlib.h>
#include <string.h>

/* PARAM_ORDER: r, ld, lq, lambda, pole_pairs, kp, ki, l1, l2, inj_volts,
   inj_periods, inj_phase, eps_gain, i_max, i_trip, v_frac, sign, w_lo, w_hi,
   dt_step, dt_volts[0..7] */
#define PARAMS (20 + (int)DRIVE_DT_POINTS)

/* SP_ORDER: id_ref, iq_ref, theta, omega_target, accel, vd, vq, pol_volts,
   pol_periods, pol_gap */
#define SETPOINTS 10

/* STATE_ORDER: theta_hat, omega_hat, theta_cmd, omega_cmd, id, iq, vd, vq,
   eps, eps_amps, ih, mode, fault, pol_pos, pol_neg, periods, demod_d,
   demod_q, vdc, e_bemf, xd, xq */
#define STATES 23

API drive_t *drv_new(float ts)
{
  drive_t *d = (drive_t *)calloc(1U, sizeof(*d));

  if (d != NULL)
  {
    drive_init(d, ts);
  }
  return d;
}

API void drv_free(drive_t *d)
{
  free(d);
}

API int drv_param_count(void)
{
  return PARAMS;
}

API void drv_params_set(drive_t *d, const float *v, int n)
{
  drive_params_t *p = &d->p;

  if (n == PARAMS)
  {
    p->r = v[0];  p->ld = v[1];  p->lq = v[2];  p->lambda = v[3];
    p->pole_pairs = v[4];
    p->kp = v[5];  p->ki = v[6];  p->l1 = v[7];  p->l2 = v[8];
    p->inj_volts = v[9];
    p->inj_periods = (uint16_t)v[10];
    p->inj_phase = v[11];  p->eps_gain = v[12];
    p->i_max = v[13];  p->i_trip = v[14];  p->v_frac = v[15];  p->sign = v[16];
    p->w_lo = v[17];  p->w_hi = v[18];  p->dt_step = v[19];
    for (uint32_t k = 0U; k < DRIVE_DT_POINTS; k++)
    {
      p->dt_volts[k] = v[20U + k];
    }
  }
}

API void drv_params_get(const drive_t *d, float *v, int n)
{
  const drive_params_t *p = &d->p;

  if (n == PARAMS)
  {
    v[0] = p->r;  v[1] = p->ld;  v[2] = p->lq;  v[3] = p->lambda;
    v[4] = p->pole_pairs;
    v[5] = p->kp;  v[6] = p->ki;  v[7] = p->l1;  v[8] = p->l2;
    v[9] = p->inj_volts;  v[10] = (float)p->inj_periods;
    v[11] = p->inj_phase;  v[12] = p->eps_gain;
    v[13] = p->i_max;  v[14] = p->i_trip;  v[15] = p->v_frac;  v[16] = p->sign;
    v[17] = p->w_lo;  v[18] = p->w_hi;  v[19] = p->dt_step;
    for (uint32_t k = 0U; k < DRIVE_DT_POINTS; k++)
    {
      v[20U + k] = p->dt_volts[k];
    }
  }
}

API void drv_setpoints_set(drive_t *d, const float *v, int n)
{
  drive_setpoints_t *s = &d->sp;

  if (n == SETPOINTS)
  {
    s->id_ref = v[0];  s->iq_ref = v[1];
    drive_set_theta_setpoint(d, v[2]);
    s->omega_target = v[3];  s->accel = v[4];
    s->vd = v[5];  s->vq = v[6];  s->pol_volts = v[7];
    s->pol_periods = (uint16_t)v[8];  s->pol_gap = (uint16_t)v[9];
  }
}

API void drv_setpoints_get(const drive_t *d, float *v, int n)
{
  const drive_setpoints_t *s = &d->sp;

  if (n == SETPOINTS)
  {
    v[0] = s->id_ref;  v[1] = s->iq_ref;  v[2] = s->theta;
    v[3] = s->omega_target;  v[4] = s->accel;
    v[5] = s->vd;  v[6] = s->vq;  v[7] = s->pol_volts;
    v[8] = (float)s->pol_periods;  v[9] = (float)s->pol_gap;
  }
}

API const char *drv_mode_refused(const drive_t *d, int mode, int enabled, int powered)
{
  const char *why = drive_mode_refused(d, (drive_mode_t)mode, enabled != 0, powered != 0);

  return (why == NULL) ? "" : why;
}

API const char *drv_set_mode(drive_t *d, int mode, int enabled, int powered)
{
  const char *why = drive_set_mode(d, (drive_mode_t)mode, enabled != 0,
                                   powered != 0);

  return (why == NULL) ? "" : why;
}

API void drv_set_theta(drive_t *d, float theta)
{
  drive_set_theta(d, theta);
}

API int drv_step(drive_t *d, const float *i3, float vdc, int enabled,
                 float *duty3)
{
  drive_sample_t in;
  drive_out_t out;

  in.i[0] = i3[0];
  in.i[1] = i3[1];
  in.i[2] = i3[2];
  in.vdc = vdc;

  const bool trip = drive_step(d, &in, enabled != 0, &out);

  duty3[0] = out.duty[0];
  duty3[1] = out.duty[1];
  duty3[2] = out.duty[2];
  return trip ? 1 : 0;
}

API int drv_state_count(void)
{
  return STATES;
}

API void drv_state(const drive_t *d, float *v, int n)
{
  if (n == STATES)
  {
    v[0] = d->theta_hat;  v[1] = d->omega_hat;
    v[2] = d->theta_cmd;  v[3] = d->omega_cmd;
    v[4] = d->id;  v[5] = d->iq;  v[6] = d->vd;  v[7] = d->vq;
    v[8] = d->eps;  v[9] = d->eps_amps;  v[10] = d->ih;
    v[11] = (float)d->mode;  v[12] = (float)d->fault;
    v[13] = d->pol_pos;  v[14] = d->pol_neg;
    v[15] = (float)d->periods;
    v[16] = d->demod_d;  v[17] = d->demod_q;  v[18] = d->vdc;
    v[19] = d->e_bemf;  v[20] = d->xd;  v[21] = d->xq;
    v[22] = (float)(int32_t)d->turns;
  }
}

/* WINDOW_ORDER: n, then per field (n, sum, sumsq) for id, iq, vd, vq, eps,
   ih, vdc, then lag[0..7], then i_peak. */
#define WINDOW_DOUBLES (1 + (3 * (int)DRIVE_ACC_FIELDS) + ((int)DRIVE_LAGS + 1) + 1)

API int drv_window_count(void)
{
  return WINDOW_DOUBLES;
}

API void drv_window(drive_t *d, double *v, int n)
{
  drive_window_t w;
  int at = 0;

  if (n == WINDOW_DOUBLES)
  {
    drive_window_take(d, &w);
    v[at] = (double)w.n;
    at++;
    for (uint32_t f = 0U; f < (uint32_t)DRIVE_ACC_FIELDS; f++)
    {
      v[at] = (double)w.acc[f].n;
      at++;
      v[at] = w.acc[f].sum;
      at++;
      v[at] = w.acc[f].sumsq;
      at++;
    }
    for (uint32_t j = 0U; j <= DRIVE_LAGS; j++)
    {
      v[at] = w.lag[j];
      at++;
    }
    v[at] = (double)w.i_peak;
  }
}

API void drv_moments_arm(drive_t *d, unsigned periods)
{
  drive_moments_arm(d, periods);
}

API void drv_moments_feed(drive_t *d, const int *codes4)
{
  int32_t c[DRIVE_MOMENT_CHANNELS];

  for (uint32_t k = 0U; k < DRIVE_MOMENT_CHANNELS; k++)
  {
    c[k] = (int32_t)codes4[k];
  }
  drive_moments_feed(d, c);
}

/* MOMENTS_ORDER: n, want, then per channel sum, sumsq, lo, hi. */
#define MOMENT_DOUBLES (2 + (4 * (int)DRIVE_MOMENT_CHANNELS))

API int drv_moments_count(void)
{
  return MOMENT_DOUBLES;
}

API void drv_moments(const drive_t *d, double *v, int n)
{
  int at = 0;

  if (n == MOMENT_DOUBLES)
  {
    v[at] = (double)d->mom.n;
    at++;
    v[at] = (double)d->mom.want;
    at++;
    for (uint32_t k = 0U; k < DRIVE_MOMENT_CHANNELS; k++)
    {
      v[at] = (double)d->mom.sum[k];
      at++;
      v[at] = (double)d->mom.sumsq[k];
      at++;
      v[at] = (double)d->mom.lo[k];
      at++;
      v[at] = (double)d->mom.hi[k];
      at++;
    }
  }
}

/* ---- the model as the source ------------------------------------------ */

/* MODEL_ORDER: r, ld, lq, lambda, pole_pairs, sat, i_sat, j, b, load, v_dt,
   i_knee, vdc, noise, theta0, sub */
#define MODEL_PARAMS 16

API int drv_model_param_count(void)
{
  return MODEL_PARAMS;
}

API void drv_model_params_set(drive_t *d, const float *v, int n)
{
  drive_model_params_t *p = &d->model.p;

  if (n == MODEL_PARAMS)
  {
    p->r = v[0];  p->ld = v[1];  p->lq = v[2];  p->lambda = v[3];
    p->pole_pairs = v[4];  p->sat = v[5];  p->i_sat = v[6];
    p->j = v[7];  p->b = v[8];  p->load = v[9];  p->v_dt = v[10];
    p->i_knee = v[11];  p->vdc = v[12];  p->noise = v[13];  p->theta0 = v[14];
    p->sub = (uint8_t)v[15];
  }
}

API void drv_source(drive_t *d, int model)
{
  d->source = (model != 0) ? DRIVE_SOURCE_MODEL : DRIVE_SOURCE_ADC;
  if (model != 0)
  {
    drive_model_init(&d->model);
  }
}

/* MODEL_STATE_ORDER: theta, omega, id, iq */
API void drv_model_state(const drive_t *d, float *v)
{
  v[0] = d->model.theta;
  v[1] = d->model.omega;
  v[2] = d->model.id;
  v[3] = d->model.iq;
}

/** The observer chain on its own, fed the stationary-frame voltage and
    current directly. */
API void drv_obs_step(drive_t *d, float va, float vb, float ia, float ib)
{
  drive_observer_step(&d->obs, &d->p, va, vb, ia, ib, d->ts);
}

API void drv_obs_sync(drive_t *d, float theta, float omega)
{
  drive_observer_sync(&d->obs, &d->p, theta, omega);
}

#define OBS 12

/** The observer chain's state, drive_observer.c, in the order Drive.obs in
    tools/cores/drive.py names it: the blend, then each observer on its own,
    what the chain says about the motor, whether it holds a back-EMF and the
    band it hands over across. */
API void drv_obs(const drive_t *d, float *v, int n)
{
  const float got[OBS] = {
    d->obs.theta, d->obs.omega, d->obs.blend,
    d->obs.dual_theta, d->obs.pll_omega,
    d->obs.flux_only, d->obs.flux_omega,
    d->obs.lambda_hat,
    d->obs.valid ? 1.0f : 0.0f, d->obs.blend_lo, d->obs.blend_hi, d->obs.wc,
  };

  for (int k = 0; (k < n) && (k < OBS); k++)
  {
    v[k] = got[k];
  }
}

API int drv_step_virtual(drive_t *d, float *duty3)
{
  drive_out_t out;
  const bool trip = drive_step_virtual(d, &out);

  duty3[0] = out.duty[0];
  duty3[1] = out.duty[1];
  duty3[2] = out.duty[2];
  return trip ? 1 : 0;
}

/* ---- the arithmetic on its own ---------------------------------------- */

API float drv_svm(float va, float vb, float vdc, float *duty3)
{
  return drive_svm(va, vb, vdc, duty3);
}

API void drv_clarke(const float *iabc, float *ab)
{
  drive_clarke(iabc, &ab[0], &ab[1]);
}

API void drv_park(float alpha, float beta, float theta, float *dq)
{
  float s;
  float c;

  drive_sincos(theta, &s, &c);
  drive_park_cs(alpha, beta, c, s, &dq[0], &dq[1]);
}

API void drv_inv_park(float dd, float q, float theta, float *ab)
{
  float s;
  float c;

  drive_sincos(theta, &s, &c);
  drive_inv_park_cs(dd, q, c, s, &ab[0], &ab[1]);
}

API float drv_wrap(float theta)
{
  return drive_wrap(theta);
}

API float drv_tanh(float x)
{
  return drive_tanh(x);
}

API float drv_dt_volts(const drive_t *d, float amps)
{
  return drive_dt_volts(&d->p, amps);
}

API float drv_room(const drive_t *d)
{
  return drive_room(d);
}

API float drv_hex_clamp(float *ab, float vdc, float v_frac)
{
  return drive_hex_clamp(&ab[0], &ab[1], vdc, v_frac);
}

/* ---- real-time junction observer, WEP envelope, and dynamic PWM ------ */

/* THERMAL_PARAM_ORDER: r_ds0, alpha_r, t_ref, e_sw, r_th[0..2], c_th[0..2],
   tj_nom, tj_max, horizon_s, f_sw_nom, f_sw_min, omega_sw_knee */
#define THERMAL_PARAMS 16

/* THERMAL_STATE_ORDER: t_node[0..2], t_pcb, gamma_wep, tj_hat, tj_limit,
   p_loss, r_dson, f_sw, ts_active, v_mod_scale, i_max_dyn */
#define THERMAL_STATES 13

API int drv_thermal_param_count(void)
{
  return THERMAL_PARAMS;
}

API void drv_thermal_params_get(const drive_t *d, float *v, int n)
{
  const drive_thermal_params_t *tp = &d->tp;

  if (n == THERMAL_PARAMS)
  {
    v[0] = tp->r_ds0;
    v[1] = tp->alpha_r;
    v[2] = tp->t_ref;
    v[3] = tp->e_sw;
    v[4] = tp->r_th[0];
    v[5] = tp->r_th[1];
    v[6] = tp->r_th[2];
    v[7] = tp->c_th[0];
    v[8] = tp->c_th[1];
    v[9] = tp->c_th[2];
    v[10] = tp->tj_nom;
    v[11] = tp->tj_max;
    v[12] = tp->horizon_s;
    v[13] = tp->f_sw_nom;
    v[14] = tp->f_sw_min;
    v[15] = tp->omega_sw_knee;
  }
}

API void drv_thermal_params_set(drive_t *d, const float *v, int n)
{
  drive_thermal_params_t *tp = &d->tp;

  if (n == THERMAL_PARAMS)
  {
    tp->r_ds0 = v[0];
    tp->alpha_r = v[1];
    tp->t_ref = v[2];
    tp->e_sw = v[3];
    tp->r_th[0] = v[4];
    tp->r_th[1] = v[5];
    tp->r_th[2] = v[6];
    tp->c_th[0] = v[7];
    tp->c_th[1] = v[8];
    tp->c_th[2] = v[9];
    tp->tj_nom = v[10];
    tp->tj_max = v[11];
    tp->horizon_s = v[12];
    tp->f_sw_nom = v[13];
    tp->f_sw_min = v[14];
    tp->omega_sw_knee = v[15];
    drive_thermal_lay(d);
    d->th.tj_limit = tp->tj_nom + (d->th.gamma_wep * (tp->tj_max - tp->tj_nom));
    d->th.r_dson = tp->r_ds0
                   * (1.0f + (tp->alpha_r * (d->th.t_node[0] - tp->t_ref)));
    d->th.f_sw = tp->f_sw_nom;
    d->th.ts_active = (tp->f_sw_nom > 0.0f) ? (1.0f / tp->f_sw_nom) : d->ts;
  }
}

API void drv_thermal_init(drive_t *d, float t_pcb)
{
  drive_thermal_init(d, t_pcb);
}

API void drv_set_pcb_temp(drive_t *d, float t_ntc)
{
  drive_set_pcb_temp(d, t_ntc);
}

API void drv_set_leg_path(drive_t *d, float k_per_w)
{
  drive_set_leg_path(d, k_per_w);
}

API void drv_set_wep(drive_t *d, float gamma_wep)
{
  drive_set_wep(d, gamma_wep);
}

API int drv_thermal_state_count(void)
{
  return THERMAL_STATES;
}

API void drv_thermal_state(const drive_t *d, float *v, int n)
{
  const drive_thermal_state_t *th = &d->th;

  if (n == THERMAL_STATES)
  {
    v[0] = th->t_node[0];
    v[1] = th->t_node[1];
    v[2] = th->t_node[2];
    v[3] = th->t_pcb;
    v[4] = th->gamma_wep;
    v[5] = th->tj_hat;
    v[6] = th->tj_limit;
    v[7] = th->p_loss;
    v[8] = th->r_dson;
    v[9] = th->f_sw;
    v[10] = th->ts_active;
    v[11] = th->v_mod_scale;
    v[12] = th->i_max_dyn;
  }
}

