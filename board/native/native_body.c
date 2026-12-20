/** native_body.c - Coupled rigid-body PMSM plant and Modbus RTU tick for `native://` body SIL. */

#include "board.h"
#include "board_drive.h"
#include "board_power.h"
#include "board_units.h"
#include "fake.h"
#include "modbus_crc.h"
#include "native.h"

#include <limits.h>
#include <math.h>
#include <string.h>

/* The share of the DC link the law may ask, ppm: the record's own default (board_cal.c's drv_v_frac_ppm). */
#define NB_V_FRAC_PPM 950000U
/* How long the STO interlock has to settle on its 5 kHz pilot before the phases are zeroed, us. */
#define NB_STO_SETTLE_US 25000U
/* The speed ramp's acceleration asked, rad/s^2 in thousandths: 2e6 rad/s^2, no bound on a joint. */
#define NB_ACCEL_MOST_MILLI 2000000000
/* DRIVE_OP_SETPOINT's frame: unit, 0x6E, device, op, setpoint, four bytes of value, two of CRC. */
#define NB_SETPOINT_FRAME 11U

static uint32_t nb_round_u32(double x)
{
  uint32_t out;

  if (!isfinite(x) || (x <= 0.0))
  {
    out = 0U;
  }
  else if (x >= (double)UINT32_MAX)
  {
    out = UINT32_MAX;
  }
  else
  {
    out = (uint32_t)llround(x);
  }
  return out;
}

static int32_t nb_round_i32(double x)
{
  int32_t out;

  if (!isfinite(x))
  {
    out = 0;
  }
  else if (x >= (double)INT32_MAX)
  {
    out = INT32_MAX;
  }
  else if (x <= (double)INT32_MIN)
  {
    out = INT32_MIN;
  }
  else
  {
    out = (int32_t)llround(x);
  }
  return out;
}

static struct
{
  bool          attached;
  drive_model_t motor;
  double        tau_sum;
  double        tau_s;
} b;

void native_body_clear(void)
{
  (void)memset(&b, 0, sizeof b);
}

bool native_body_is_attached(void)
{
  return b.attached;
}

/* Coupled rigid-body electrical PMSM step: MuJoCo drives mechanical theta and omega while
   this board's 50 kHz FOC inverter regulates phase currents and electromagnetic torque. */
void native_body_step(float d0, float d1, float d2, bool driven, float ts, float *got)
{
  const float duty[DRIVE_PHASES] = { d0, d1, d2 };
  drive_sample_t sample;

  drive_model_sample(&b.motor, &sample);
  got[0] = sample.i[0];
  got[1] = sample.i[1];
  got[2] = sample.i[2];
  got[3] = sample.vdc;
  if (driven)
  {
    const float mean = (duty[0] + duty[1] + duty[2]) / 3.0f;
    const float v0 = b.motor.p.vdc * (duty[0] - mean);
    const float v1 = b.motor.p.vdc * (duty[1] - mean);
    const float v2 = b.motor.p.vdc * (duty[2] - mean);
    const float va = ((2.0f * v0) - v1 - v2) / 3.0f;
    const float vb = (v1 - v2) * INV_SQRT3_F;
    const float c = b.motor.c;
    const float sn = b.motor.s;
    const float vd = (va * c) + (vb * sn);
    const float vq = (vb * c) - (va * sn);
    const uint8_t sub = (b.motor.p.sub == 0U) ? 1U : b.motor.p.sub;
    const float dt = ts / (float)sub;

    for (uint8_t k = 0U; k < sub; k++)
    {
      const float did = (vd - (b.motor.p.r * b.motor.id)
                         + (b.motor.omega * b.motor.p.lq * b.motor.iq)) / b.motor.p.ld;
      const float diq = (vq - (b.motor.p.r * b.motor.iq)
                         - (b.motor.omega * b.motor.p.ld * b.motor.id)
                         - (b.motor.omega * b.motor.p.lambda)) / b.motor.p.lq;

      b.motor.id += did * dt;
      b.motor.iq += diq * dt;
      b.motor.theta = drive_wrap(b.motor.theta + (b.motor.omega * dt));
    }
    const float torque = 1.5f * b.motor.p.pole_pairs
                         * ((b.motor.p.lambda * b.motor.iq)
                            + ((b.motor.p.ld - b.motor.p.lq) * b.motor.id * b.motor.iq));

    b.tau_sum += (double)torque * (double)ts;
    b.tau_s += (double)ts;
  }
  else
  {
    b.motor.id = 0.0f;
    b.motor.iq = 0.0f;
    b.motor.theta = drive_wrap(b.motor.theta + (b.motor.omega * ts));
    b.tau_s += (double)ts;
  }
}

/** Wire this board to a coupled rigid-body joint (MuJoCo): configure the electrical PMSM,
    span and zero the phase shunts, settle the STO interlock on the pilot, arm MOE and enter
    50 kHz FOC DRIVE_HOLD without bypassing the hardware break. */
int native_body_attach(double r, double ld, double lq, double lambda, double pole_pairs,
                       double vdc, double kp, double ki, double i_max, double i_trip)
{
  (void)memset(&b, 0, sizeof b);
  drive_model_defaults(&b.motor.p);
  b.motor.p.r = (float)r;
  b.motor.p.ld = (float)ld;
  b.motor.p.lq = (float)lq;
  b.motor.p.lambda = (float)lambda;
  b.motor.p.pole_pairs = (float)pole_pairs;
  b.motor.p.vdc = (float)vdc;
  b.motor.p.noise = 0.0f;
  b.motor.p.sub = 1U;
  drive_model_init(&b.motor);
  native_body_set_motor(pole_pairs, vdc);
  b.attached = true;

  (void)Board_CalSetParam(BOARD_CAL_MOTOR_R_UOHM, nb_round_u32(r * 1e6));
  (void)Board_CalSetParam(BOARD_CAL_MOTOR_LD_NH, nb_round_u32(ld * 1e9));
  (void)Board_CalSetParam(BOARD_CAL_MOTOR_LQ_NH, nb_round_u32(lq * 1e9));
  (void)Board_CalSetParam(BOARD_CAL_MOTOR_LAMBDA_UVS, nb_round_u32(lambda * 1e6));
  (void)Board_CalSetParam(BOARD_CAL_MOTOR_POLE_PAIRS, nb_round_u32(pole_pairs));
  (void)Board_CalSetParam(BOARD_CAL_DRV_KP_MV_PER_A, nb_round_u32(kp * 1e3));
  (void)Board_CalSetParam(BOARD_CAL_DRV_KI_V_PER_AS, nb_round_u32(ki));
  (void)Board_CalSetParam(BOARD_CAL_DRV_INJ_MV, 0U);
  (void)Board_CalSetParam(BOARD_CAL_DRV_I_MAX_MA, nb_round_u32(i_max * 1e3));
  (void)Board_CalSetParam(BOARD_CAL_DRV_I_TRIP_MA, nb_round_u32(i_trip * 1e3));
  (void)Board_CalSetParam(BOARD_CAL_DRV_V_FRAC_PPM, NB_V_FRAC_PPM);
  (void)Board_CalSetParam(BOARD_CAL_DRV_DT_STEP_MA, 0U);

  const board_cal_t *cal = Board_Cal();
  const double told = (double)cal->shunt_uohm * (double)cal->amp_gain_ppm * 1e-12;
  int status = -1;
  const double v_per_a = native_afe_v_per_a();
  const int32_t ppm = (v_per_a > 0.0) ? nb_round_i32(((told / v_per_a) - 1.0) * 1e6) : 0;

  (void)Board_PowerAcquire(BOARD_RAIL_AFE, BOARD_USER_HOST);
  fake_advance(NB_STO_SETTLE_US);
  for (uint8_t leg = 0U; leg < BOARD_PWM_PHASES; leg++)
  {
    int32_t raw = 0;

    (void)Board_CalSetChannel(leg, 0, ppm);
    if (Board_CalZero(leg, &raw))
    {
      (void)Board_CalSetChannel(leg, raw, ppm);
    }
  }
  Board_DriveParamsFromCal();
  (void)Board_PwmClearFault();
  if (Board_PwmEnable())
  {
    (void)Board_DriveSetpoint(0U, 0);
    (void)Board_DriveSetpoint(1U, 0);
    (void)Board_DriveSetpoint(4U, NB_ACCEL_MOST_MILLI);
    status = (Board_DriveSetMode((uint8_t)DRIVE_HOLD) != NULL) ? -2 : 0;
  }
  return status;
}

/** Update the coupled motor's mechanical angle (rad), angular velocity (rad/s) and DC link (V),
    align the FOC commutation frame to the shaft encoder and clear the step's torque sum. */
void native_body_pose(double theta_mech, double omega_mech, double vdc)
{
  const double pp = (double)b.motor.p.pole_pairs;

  const double theta_e = theta_mech * pp;
  const double omega_e = omega_mech * pp;

  native_body_set_kinematics(theta_mech, omega_mech, vdc);
  b.motor.theta = drive_wrap((float)theta_e);
  b.motor.omega = (float)omega_e;
  b.motor.p.vdc = (float)vdc;
  b.tau_sum = 0.0;
  b.tau_s = 0.0;
  Board_DriveSetTheta(nb_round_i32((double)b.motor.theta * 1e6));
  (void)Board_DriveSetpoint(3U, nb_round_i32((double)b.motor.omega * 1e3));
}

/** Mean electromagnetic torque produced at the motor shaft during the last step, N m. */
double native_body_torque(void)
{
  return (b.tau_s > 0.0) ? (b.tau_sum / b.tau_s) : 0.0;
}

/** Board drive and STO telemetry: [mode, fault, pwm_enabled, overruns, ntc_c, id, iq]. */
void native_body_status(double *out)
{
  const drive_t *d = Board_Drive();
  board_sync_state_t sync;

  Board_SyncState(&sync);
  out[0] = (double)d->mode;
  out[1] = (double)d->fault;
  out[2] = Board_PwmIsEnabled() ? 1.0 : 0.0;
  out[3] = (double)sync.overruns;
  out[4] = native_ntc_celsius();
  out[5] = (double)d->id;
  out[6] = (double)d->iq;
}

/** Reset the coupled motor's phase currents and FOC integrators after a world reset. */
void native_body_reset(double theta_mech, double omega_mech, double vdc)
{
  b.motor.id = 0.0f;
  b.motor.iq = 0.0f;
  b.motor.id_prev = 0.0f;
  b.motor.iq_prev = 0.0f;
  (void)Board_DriveSetpoint(0U, 0);
  (void)Board_DriveSetpoint(1U, 0);
  native_body_pose(theta_mech, omega_mech, vdc);
}

/** One 1 ms coupled-body pass in one C call: frame `iq_ma` in a real CRC-16 Modbus RTU 0x6E
    `DRIVE_OP_SETPOINT` request on USART2, verify the board's reply CRC and status, align shaft
    kinematics, advance to `target_us` and return mean electromagnetic shaft torque (N m). */
double native_body_tick(uint8_t unit, int32_t iq_ma, double theta_mech, double omega_mech,
                        double vdc, uint64_t target_us, int32_t *err_out)
{
  uint8_t req[NB_SETPOINT_FRAME];
  uint8_t rsp[64];

  req[0] = unit;
  req[1] = 0x6EU;
  req[2] = 10U;
  req[3] = 2U;
  req[4] = 1U;
  req[5] = (uint8_t)((uint32_t)iq_ma >> 24);
  req[6] = (uint8_t)((uint32_t)iq_ma >> 16);
  req[7] = (uint8_t)((uint32_t)iq_ma >> 8);
  req[8] = (uint8_t)((uint32_t)iq_ma);
  const uint16_t crc = modbus_crc16(req, 9U);

  req[9] = (uint8_t)(crc & 0xFFU);
  req[10] = (uint8_t)(crc >> 8);
  fake_hear_frame(1U, req, (uint16_t)NB_SETPOINT_FRAME);
  const uint16_t got = fake_said(1U, rsp, (uint16_t)sizeof(rsp));
  int32_t err = 0;

  if (got < 4U)
  {
    err = 1;
  }
  else
  {
    const uint16_t r_crc = modbus_crc16(rsp, (size_t)got - 2U);
    const uint16_t rx_crc = (uint16_t)rsp[got - 2U] | (uint16_t)((uint16_t)rsp[got - 1U] << 8);

    if ((r_crc != rx_crc) || ((rsp[1] & 0x80U) != 0U))
    {
      err = 1;
    }
  }
  if (err_out != NULL)
  {
    *err_out = err;
  }
  native_body_pose(theta_mech, omega_mech, vdc);
  native_run_to(target_us);
  return native_body_torque();
}

/** Step an entire extremity bus's boards in one C call (GIL released for the whole limb). */
void native_body_limb_tick(double (*const *ticks)(uint8_t unit, int32_t iq_ma, double theta_mech,
                                                  double omega_mech, double vdc, uint64_t target_us,
                                                  int32_t *err_out),
                           int count, const uint8_t *units, const int32_t *iq_ma,
                           const double *theta, const double *omega, double vdc,
                           uint64_t target_us, double *torques, int32_t *errs)
{
  for (int k = 0; k < count; k++)
  {
    torques[k] = ticks[k](units[k], iq_ma[k], theta[k], omega[k], vdc, target_us, &errs[k]);
  }
}
