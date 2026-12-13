/** drive_set.c - the controller's settings: its defaults, its frame's theta, its setpoint. */
#include "drive.h"

#include <string.h>

void drive_defaults(drive_params_t *p)
{
  /* Placeholders. */
  (void)memset(p, 0, sizeof(*p));
  p->r = DRIVE_DEF_R_OHM;
  p->ld = DRIVE_DEF_LD_H;
  p->lq = DRIVE_DEF_LQ_H;
  p->lambda = DRIVE_DEF_LAMBDA_VS;
  p->pole_pairs = DRIVE_DEF_POLE_PAIRS;
  p->kp = DRIVE_DEF_KP_V_PER_A;
  p->ki = DRIVE_DEF_KI_V_PER_AS;
  p->l1 = DRIVE_DEF_L1;
  p->l2 = DRIVE_DEF_L2_1_PER_S;
  p->inj_volts = DRIVE_DEF_INJ_VOLTS;
  p->inj_periods = DRIVE_DEF_INJ_PERIODS;
  p->inj_phase = DRIVE_DEF_INJ_PHASE_RAD;
  p->eps_gain = DRIVE_DEF_EPS_GAIN;
  p->i_max = DRIVE_DEF_I_MAX_A;
  p->i_trip = DRIVE_DEF_I_TRIP_A;
  p->v_frac = DRIVE_DEF_V_FRAC;
  p->sign = DRIVE_DEF_SIGN;
  p->w_lo = DRIVE_DEF_W_LO_RAD_S;
  p->w_hi = DRIVE_DEF_W_HI_RAD_S;
  p->dt_step = DRIVE_DEF_DT_STEP_A;
}

void drive_set_theta(drive_t *d, float theta)
{
  d->theta_hat = drive_wrap(theta);
  d->theta_cmd = d->theta_hat;
}

void drive_set_theta_setpoint(drive_t *d, float theta)
{
  if ((d->mode == DRIVE_HOLD) || (d->mode == DRIVE_VOLT))
  {
    d->theta_cmd = drive_wrap(d->theta_cmd + (theta - d->sp.theta));
  }
  d->sp.theta = theta;
}
