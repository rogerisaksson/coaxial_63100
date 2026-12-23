/** cmd_drive.c - The control law's operations behind command 0x6E, device 10. */
#include "cmd.h"
#include "board.h"
#include "board_drive.h"
#include "wire.h"
#include "board_units.h"

#include <math.h>

static int32_t sat_round_i32(double x)
{
  int32_t r;

  if (!isfinite(x))
  {
    r = 0;
  }
  else if (x >= (double)INT32_MAX)
  {
    r = INT32_MAX;
  }
  else if (x <= (-(double)INT32_MAX - 1.0))    /* INT32_MIN */
  {
    r = INT32_MIN;
  }
  else
  {
    r = (int32_t)lrint(x);
  }
  return r;
}

static uint32_t sat_round_u32(double x)
{
  uint32_t r;

  if (!isfinite(x) || (x <= 0.0))
  {
    r = 0U;
  }
  else if (x >= (double)UINT32_MAX)
  {
    r = UINT32_MAX;
  }
  else
  {
    r = (uint32_t)llround(x);
  }
  return r;
}

static int32_t micro_of(float x)
{
  return sat_round_i32((double)x * (double)MICRO_PER_UNIT);
}

static int32_t milli_of(float x)
{
  return sat_round_i32((double)x * (double)MILLI_PER_UNIT);
}

/** op 0 - what the drive is doing, from one interrupt's worth of state. */
static cmd_status_t h_drive_state(wr_t *out)
{
  const drive_t *d = Board_Drive();
  volatile const drive_t *v = d;
  uint32_t last;
  uint32_t max;
  uint32_t p;
  float theta_hat;
  float omega_hat;
  int32_t turns;

  do
  {
    p = v->periods;
    theta_hat = v->theta_hat;
    omega_hat = v->omega_hat;
    turns = (int32_t)v->turns;
  } while (v->periods != p);

  Board_DriveCycles(&last, &max);

  wr_u8(out, (uint8_t)d->mode);
  wr_u8(out, (uint8_t)d->fault);
  wr_u8(out, (uint8_t)((Board_PwmIsEnabled() ? 0x01U : 0U)
                     | (Board_AfeOn() ? 0x02U : 0U)
                     | (d->inj_valid ? 0x04U : 0U)
                     | (Board_DriveOwnsCompares() ? 0x08U : 0U)
                     | (Board_SyncArmed() ? 0x10U : 0U)));
  wr_i32(out, micro_of(theta_hat));
  wr_i32(out, milli_of(omega_hat));
  wr_i32(out, micro_of(d->theta_cmd));
  wr_i32(out, milli_of(d->omega_cmd));
  wr_i32(out, milli_of(d->id));
  wr_i32(out, milli_of(d->iq));
  wr_i32(out, milli_of(d->vd));
  wr_i32(out, milli_of(d->vq));
  wr_i32(out, milli_of(d->vdc));
  wr_i32(out, micro_of(d->eps));
  wr_i32(out, micro_of(d->eps_amps));
  wr_i32(out, micro_of(d->ih));
  wr_i32(out, micro_of(d->e_bemf));
  wr_u32(out, d->periods);
  wr_u32(out, last);
  wr_u32(out, max);
  wr_i32(out, milli_of(d->pol_pos));
  wr_i32(out, milli_of(d->pol_neg));
  wr_u16(out, Board_SyncTrigger());
  wr_u32(out, sat_round_u32((double)Board_DriveTs() * 1e9));
  wr_u16(out, Board_DriveExitTicks());
  /* The virtual step block by block, raw cycles: the model's sample, the
     law, the model's advance. */
  wr_u32(out, d->cyc_sample);
  wr_u32(out, d->cyc_step);
  wr_u32(out, d->cyc_advance);
  /* MINOR 24: the estimate's whole turns, counted at every step. */
  wr_i32(out, turns);
  return wr_ok(out) ? CMD_OK : CMD_ERR_DEVICE;
}

/** op 1 - enter a mode. The refusals are the drive's own words. */
static cmd_status_t h_drive_mode(rd_t *in, wr_t *out)
{
  const uint8_t mode = rd_u8(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    cmd_took_motion(out, Board_DriveSetMode(mode));
    st = CMD_OK;
  }
  return st;
}

/** op 2 - one setpoint, by id, in its integer unit. */
static cmd_status_t h_drive_setpoint(rd_t *in, wr_t *out)
{
  const uint8_t id = rd_u8(in);
  const int32_t value = rd_i32(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    cmd_took_motion(out, Board_DriveSetpoint(id, value));
    st = CMD_OK;
  }
  return st;
}

/** op 3 - every setpoint as the drive holds it. */
static cmd_status_t h_drive_setpoints(wr_t *out)
{
  int32_t v[10];

  Board_DriveSetpointsGet(v);
  wr_u8(out, 10U);
  for (uint8_t i = 0U; i < 10U; i++)
  {
    wr_i32(out, v[i]);
  }
  return CMD_OK;
}

/** op 4 - put both frames at an angle: the polarity flip, or a start. */
static cmd_status_t h_drive_theta(rd_t *in, wr_t *out)
{
  const int32_t urad = rd_i32(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    Board_DriveSetTheta(urad);
    cmd_took_motion(out, NULL);
    st = CMD_OK;
  }
  return st;
}

static void wr_field(wr_t *out, const drive_acc_t *a, float scale)
{
  int32_t mean_scaled = 0;
  uint32_t sd_scaled = 0U;

  /* Mean and standard deviation in the field's integer unit. */
  wr_u32(out, a->n);
  if (a->n != 0U)
  {
    const double mean = a->sum / (double)a->n;
    double var = (a->sumsq / (double)a->n) - (mean * mean);

    var = (var < 0.0) ? 0.0 : var;
    mean_scaled = sat_round_i32(mean * (double)scale);
    sd_scaled = sat_round_u32(sqrt(var) * (double)scale);
  }
  wr_i32(out, mean_scaled);
  wr_u32(out, sd_scaled);
}

/** op 5 - the window since the last take: means, deviations, and the
    innovation's autocorrelation for the whiteness test. */
static cmd_status_t h_drive_window(wr_t *out)
{
  drive_window_t w;

  Board_DriveWindowTake(&w);

  wr_u32(out, w.n);
  wr_field(out, &w.acc[DRIVE_ACC_ID], MICRO_PER_UNIT);     /* uA */
  wr_field(out, &w.acc[DRIVE_ACC_IQ], MICRO_PER_UNIT);
  wr_field(out, &w.acc[DRIVE_ACC_VD], MICRO_PER_UNIT);     /* uV */
  wr_field(out, &w.acc[DRIVE_ACC_VQ], MICRO_PER_UNIT);
  wr_field(out, &w.acc[DRIVE_ACC_EPS], MICRO_PER_UNIT);    /* urad */
  wr_field(out, &w.acc[DRIVE_ACC_IH], MICRO_PER_UNIT);     /* uA */
  wr_field(out, &w.acc[DRIVE_ACC_VDC], 1e3f);    /* mV */

  wr_u8(out, (uint8_t)DRIVE_LAGS);
  for (uint8_t j = 1U; j <= DRIVE_LAGS; j++)
  {
    const double rho = (w.lag[0] > 0.0) ? (w.lag[j] / w.lag[0]) : 0.0;

    wr_i32(out, sat_round_i32(rho * 1e6));
  }
  wr_i32(out, milli_of(w.i_peak));
  return wr_ok(out) ? CMD_OK : CMD_ERR_DEVICE;
}

/** op 6 - count raw codes at the sample point for this many periods. */
static cmd_status_t h_drive_moments_arm(rd_t *in, wr_t *out)
{
  const uint32_t periods = rd_u32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (!Board_SyncArmed())
  {
    wr_took(out, "the sync is not armed, so no triple arrives to count - "
                  "arm it (gate drivers op 3) and ask again");
  }
  else
  {
    Board_DriveMomentsArm(periods);
    wr_took(out, NULL);
  }
  return st;
}

/** op 7 - the moments so far: mean, deviation, lowest, highest per channel,
    in codes. */
static cmd_status_t h_drive_moments(wr_t *out)
{
  drive_moments_t m;

  Board_DriveMoments(&m);

  wr_u8(out, ((m.want != 0U) && (m.n >= m.want)) ? 1U : 0U);
  wr_u32(out, m.n);
  wr_u32(out, m.want);
  wr_u16(out, Board_SyncTrigger());
  for (uint8_t k = 0U; k < DRIVE_MOMENT_CHANNELS; k++)
  {
    if (m.n == 0U)
    {
      wr_i32(out, 0);
      wr_u32(out, 0U);
      wr_i32(out, 0);
      wr_i32(out, 0);
      continue;
    }
    const double mean = (double)m.sum[k] / (double)m.n;
    double var = ((double)m.sumsq[k] / (double)m.n) - (mean * mean);

    var = (var < 0.0) ? 0.0 : var;
    wr_i32(out, sat_round_i32(mean * 1000.0));           /* milli-codes */
    wr_u32(out, sat_round_u32(sqrt(var) * 1000.0));
    wr_i32(out, m.lo[k]);
    wr_i32(out, m.hi[k]);
  }
  return wr_ok(out) ? CMD_OK : CMD_ERR_DEVICE;
}

/** op 8 - take the parameters out of the record again. */
static cmd_status_t h_drive_reload(wr_t *out)
{
  Board_DriveParamsFromCal();
  wr_took(out, NULL);
  return CMD_OK;
}

/** op 10 - where the samples come from. */
static cmd_status_t h_drive_source(rd_t *in, wr_t *out)
{
  const uint8_t source = rd_u8(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    wr_took(out, Board_DriveSetSource(source));
    st = CMD_OK;
  }
  return st;
}

/** op 11 - one model parameter, by id, in its integer unit. */
static cmd_status_t h_drive_model_param(rd_t *in, wr_t *out)
{
  const uint8_t id = rd_u8(in);
  const int32_t value = rd_i32(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    wr_took(out, Board_DriveModelParam(id, value));
    st = CMD_OK;
  }
  return st;
}

/** op 12 - the model's truth: the rotor the rotor observer is judged by. */
static cmd_status_t h_drive_model(wr_t *out)
{
  const drive_t *d = Board_Drive();
  volatile const drive_t *v = d;
  uint32_t p;
  float m_theta;
  float m_omega;
  float theta_hat;
  float omega_hat;

  do
  {
    p = v->periods;
    m_theta = v->model.theta;
    m_omega = v->model.omega;
    theta_hat = v->theta_hat;
    omega_hat = v->omega_hat;
  } while (v->periods != p);

  wr_u8(out, (uint8_t)d->source);
  wr_i32(out, micro_of(m_theta));
  wr_i32(out, milli_of(m_omega));
  wr_i32(out, milli_of(d->model.id));
  wr_i32(out, milli_of(d->model.iq));
  wr_i32(out, milli_of(d->model.p.vdc));
  /* The estimate in the same reply as the truth. */
  wr_i32(out, micro_of(theta_hat));
  wr_i32(out, milli_of(omega_hat));
  return wr_ok(out) ? CMD_OK : CMD_ERR_DEVICE;
}

/** op 13 - the rotor back to theta0, at rest. */
static cmd_status_t h_drive_model_reset(wr_t *out)
{
  Board_DriveModelReset();
  wr_took(out, NULL);
  return CMD_OK;
}

/** op 9 - forget the worst step cost, so a run is measured on its own. */
static cmd_status_t h_drive_cycles_reset(wr_t *out)
{
  Board_DriveCyclesReset();
  wr_u8(out, 1U);
  return CMD_OK;
}

/** op 14 - the back-EMF observer chain, drive_observer.c. */
static cmd_status_t h_drive_observers(wr_t *out)
{
  const drive_t *d = Board_Drive();
  const drive_obs_t *o = &d->obs;

  wr_u8(out, o->valid ? 1U : 0U);
  wr_i32(out, micro_of(o->theta));
  wr_i32(out, milli_of(o->omega));
  wr_i32(out, micro_of(o->blend));
  wr_i32(out, micro_of(o->dual_theta));
  wr_i32(out, milli_of(o->pll_omega));
  wr_i32(out, micro_of(o->flux_only));
  wr_i32(out, milli_of(o->flux_omega));
  wr_i32(out, micro_of(o->lambda_hat));
  /* What it is against: the loop's own estimate, so the difference is one
     subtraction on the host and needs no second request. */
  wr_i32(out, micro_of(d->theta_hat));
  wr_i32(out, milli_of(d->omega_hat));
  /* And the band it hands over across, so a host reading this needs no copy
     of the constants. */
  wr_i32(out, milli_of(o->blend_lo));
  wr_i32(out, milli_of(o->blend_hi));
  wr_i32(out, milli_of(o->wc));
  return wr_ok(out) ? CMD_OK : CMD_ERR_DEVICE;
}

cmd_status_t cmd_drive_op(uint8_t op, rd_t *in, wr_t *out)
{
  cmd_status_t answer;

  switch (op)
  {
    case DRIVE_OP_STATE:        answer = h_drive_state(out);              break;
    case DRIVE_OP_MODE:         answer = h_drive_mode(in, out);           break;
    case DRIVE_OP_SETPOINT:     answer = h_drive_setpoint(in, out);       break;
    case DRIVE_OP_SETPOINTS:    answer = h_drive_setpoints(out);          break;
    case DRIVE_OP_THETA:        answer = h_drive_theta(in, out);          break;
    case DRIVE_OP_WINDOW:       answer = h_drive_window(out);             break;
    case DRIVE_OP_MOMENTS_ARM:  answer = h_drive_moments_arm(in, out);    break;
    case DRIVE_OP_MOMENTS:      answer = h_drive_moments(out);            break;
    case DRIVE_OP_RELOAD:       answer = h_drive_reload(out);             break;
    case DRIVE_OP_CYCLES_RESET: answer = h_drive_cycles_reset(out);       break;
    case DRIVE_OP_SOURCE:       answer = h_drive_source(in, out);         break;
    case DRIVE_OP_MODEL_PARAM:  answer = h_drive_model_param(in, out);    break;
    case DRIVE_OP_MODEL:        answer = h_drive_model(out);              break;
    case DRIVE_OP_MODEL_RESET:  answer = h_drive_model_reset(out);        break;
    case DRIVE_OP_OBSERVERS:    answer = h_drive_observers(out);          break;
    default:                    answer = CMD_ERR_VALUE;                   break;
  }
  return answer;
}
