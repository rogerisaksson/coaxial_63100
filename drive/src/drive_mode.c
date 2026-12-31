/** drive_mode.c - the controller's modes: its start, what refuses one, what one starts from. */
#include "drive_internal.h"

#include <math.h>
#include <string.h>

void drive_loop_reset(drive_t *d)
{
  d->xd = 0.0f;
  d->xq = 0.0f;
  d->vd = 0.0f;
  d->vq = 0.0f;
  d->va_out = 0.0f;
  d->vb_out = 0.0f;
  d->inj_count = 0U;
  d->cyc_count = 0U;
  d->acc_q = 0.0f;
  d->acc_d = 0.0f;
  d->inj_warm = 0U;
  d->inj_valid = false;
  d->have_prev = false;
  d->ih = 0.0f;
  d->omega_pulled = 0.0f;
  d->fb_fill = 0U;
  (void)memset(d->sign_hist, 0, sizeof(d->sign_hist));
  (void)memset(d->cos_hist, 0, sizeof(d->cos_hist));
  (void)memset(d->sin_hist, 0, sizeof(d->sin_hist));
}

void drive_init(drive_t *d, float ts)
{
  (void)memset(d, 0, sizeof(*d));
  d->ts = ts;
  drive_defaults(&d->p);
  drive_thermal_defaults(&d->tp, ts);
  drive_thermal_init(d, DRIVE_DEF_AMBIENT_C);
  drive_model_defaults(&d->model.p);
  drive_model_init(&d->model);
  d->source = DRIVE_SOURCE_ADC;
  drive_observer_init(&d->obs, &d->p, ts);
  d->inj_sign = 1.0f;
  drive_loop_reset(d);
}

const char *drive_mode_refused(const drive_t *d, drive_mode_t mode, bool stage_enabled,
                               bool powered)
{
  /* The model needs neither a reference nor a stage: it is the currents, and
     the duties go to real gates only if MOE happens to be set. */
  const bool model = (d->source == DRIVE_SOURCE_MODEL);
  const char *why = NULL;

  if (mode >= DRIVE_MODES)
  {
    why = "no such mode - 0 off, 1 volt, 2 hold, 3 sensorless, 4 polarity";
  }
  else if (mode == DRIVE_OFF)
  {
    /* Off is refused to no one. */
  }
  else if (!powered && !model)
  {
    why = "AFE_ON is off, and it powers the converter's reference - the "
          "currents this mode would act on are mid-scale, not measurements; "
          "enable the AFE first";
  }
  else if (!stage_enabled && !model)
  {
    why = "the stage is off - gates.on() is what sets MOE, and a "
          "mode that switches is refused until it has";
  }
  else if ((mode == DRIVE_POLARITY) && (d->sp.pol_periods == 0U))
  {
    why = "polarity needs pol_periods above zero - one pulse of no length "
          "measures nothing";
  }
  else
  {
    /* Nothing stands against the mode. */
  }
  return why;
}

/** What `mode` starts from, laid: a command frame's angle and speed, or the polarity test's first step. */
static void mode_started(drive_t *d, drive_mode_t mode)
{
  if ((mode == DRIVE_HOLD) || (mode == DRIVE_VOLT))
  {
    /* Out of the rotor observer's frame above the back-EMF's speed: the command
       frame starts on the rotor, and its ramp carries it; else at the setpoint's
       angle, standing. */
    const bool turning = (d->mode == DRIVE_SENSORLESS) && (bemf_weight(d, rotor_speed(d)) > 0.0f);

    d->theta_cmd = turning ? d->theta_hat : drive_wrap(d->sp.theta);
    d->omega_cmd = turning ? d->omega_hat : 0.0f;
  }
  if (mode == DRIVE_POLARITY)
  {
    d->pol_step = 0U;
    d->pol_len = d->sp.pol_periods;
    d->pol_gap = d->sp.pol_gap;
    d->pol_pos = 0.0f;
    d->pol_neg = 0.0f;
  }
}

const char *drive_set_mode(drive_t *d, drive_mode_t mode, bool stage_enabled,
                           bool powered)
{
  const char *why = drive_mode_refused(d, mode, stage_enabled, powered);

  if (why != NULL)
  {
    /* Refused, nothing changes. */
  }
  else if (mode == DRIVE_OFF)
  {
    d->mode = DRIVE_OFF;
    drive_loop_reset(d);
  }
  else
  {
    drive_loop_reset(d);
    d->fault = DRIVE_FAULT_NONE;
    mode_started(d, mode);
    d->mode = mode;
    /* The chain cannot acquire a speed from nothing, so it takes the estimate
       the drive already holds whenever a mode starts. */
    drive_observer_sync(&d->obs, &d->p, d->theta_hat, d->omega_hat);
  }
  return why;
}
