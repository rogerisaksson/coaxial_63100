/** board_drive.c - The control law on this hardware, once a PWM period. */
#include "board.h"
#include "board_irq.h"
#include "board_ctrl.h"
#include "board_drive.h"
#include "board_joint.h"
#include "board_hw.h"
#include "board_units.h"

#include <math.h>

/** The drive glue's state: the law, the record's derate and clamp, the
    step's cost, and the converters' scaling. Whether the compares are the
    drive's is the stage's to say (Board_PwmDriveOwns). */
static struct
{
  drive_t drive;
  bool ready;
  /** What the thermal envelope is scaling the current clamp by, 1 to 0. */
  float derate;
  /** The clamp the record asked for, before any derating. */
  float i_max_cal;
  uint32_t cycles_last;           /**< what one step cost, raw CYCCNT */
  uint32_t cycles_max;
  /** Where TIM1 stood when the step ended, in ticks past the trigger: the
      conversion, the HAL's interrupt entry and the step, all of it. */
  uint16_t exit_ticks_max;

  /** The conversions, affine and cached: refreshed with the parameters. */
  int32_t i_off[BOARD_PWM_PHASES];
  float i_k[BOARD_PWM_PHASES];
  int32_t v_off;
  float v_k;
  float arr;
  uint16_t arr_active;
  uint16_t trig_lead;
  /** Accumulated model phase squares (A^2) for thermal when source is model. */
  float model_sq_sum[BOARD_PWM_PHASES];
  uint32_t model_sq_n;
} s = {
  .derate = 1.0f, .i_max_cal = 0.0f, .trig_lead = DRIVE_DEF_TRIG_LEAD_TICKS
};

void Board_DriveDerate(float factor)
{
  /* Clamped here rather than trusted: this is a multiplier on a current
     limit, and a value outside 0..1 would be a limit RAISED by the thermal
     envelope, which is the one thing it must never do. */
  float held = factor;

  if (!(held >= 0.0f))
  {
    held = 0.0f;
  }
  if (held > 1.0f)
  {
    held = 1.0f;
  }
  const uint32_t masked = Board_IrqHold();
  s.derate = held;
  if (s.ready)
  {
    s.drive.p.i_max = s.i_max_cal * s.derate;
  }
  Board_IrqRelease(masked);
}

float Board_DriveDerating(void)
{
  return s.derate;
}

float Board_DriveClamp(void)
{
  return s.i_max_cal;
}

#define CODES_PER_TURN      65536.0f   /* the wire's angle: a turn in 65536 */
#define LOG_EPS_SCALE       10000.0f   /* the log's eps: tenths of a milliradian */
#define DRIVE_ARR_MAX_F     65535.0f
#define DRIVE_ARR_MIN       64U        /* a period laid: under it none has been */
#define DRIVE_SAT_I16_MIN_F (-32768.0f)
#define DRIVE_SAT_I16_MAX_F 32767.0f
#define DRIVE_SAT_I32_MIN_F (-2147483648.0f)
#define DRIVE_SAT_I32_MAX_F 2147483520.0f

static int32_t sat_i32(float x)
{
  int32_t out;

  if (!isfinite(x))
  {
    out = 0;
  }
  else if (x <= DRIVE_SAT_I32_MIN_F)
  {
    out = INT32_MIN;
  }
  else if (x >= DRIVE_SAT_I32_MAX_F)
  {
    out = INT32_MAX;
  }
  else
  {
    out = (int32_t)x;
  }
  return out;
}

static int16_t sat_i16_rounded(float x)
{
  int16_t out;

  if (!isfinite(x))
  {
    out = 0;
  }
  else if (x <= DRIVE_SAT_I16_MIN_F)
  {
    out = INT16_MIN;
  }
  else if (x >= DRIVE_SAT_I16_MAX_F)
  {
    out = INT16_MAX;
  }
  else
  {
    out = (int16_t)nearbyintf(x);
  }
  return out;
}

static float milli(uint32_t v)
{
  return (float)v / MILLI_PER_UNIT;
}

static float micro(uint32_t v)
{
  return (float)v / MICRO_PER_UNIT;
}

static float milli_signed(uint32_t v)
{
  return (float)(int32_t)v / MILLI_PER_UNIT;
}

void Board_DriveParamsFromCal(void)
{
  const board_cal_t *cal = Board_Cal();
  drive_params_t *p = &s.drive.p;
  const uint32_t masked = Board_IrqHold();

  p->r = micro(cal->motor_r_uohm);
  p->ld = (float)cal->motor_ld_nh / NANO_PER_UNIT;
  p->lq = (float)cal->motor_lq_nh / NANO_PER_UNIT;
  p->lambda = micro(cal->motor_lambda_uvs);
  p->pole_pairs = (float)cal->motor_pole_pairs;
  p->kp = milli(cal->drv_kp_mv_per_a);
  p->ki = (float)cal->drv_ki_v_per_as;
  p->l1 = milli(cal->drv_l1_milli);
  p->l2 = milli(cal->drv_l2_milli);
  p->inj_volts = milli(cal->drv_inj_mv);
  p->inj_periods = (uint16_t)cal->drv_inj_periods;
  p->inj_phase = milli_signed(cal->drv_inj_phase_mrad);
  p->eps_gain = (float)(int32_t)cal->drv_eps_gain_ua_per_rad / MICRO_PER_UNIT;
  s.i_max_cal = milli(cal->drv_i_max_ma);
  p->i_max = s.i_max_cal * s.derate;
  p->i_trip = milli(cal->drv_i_trip_ma);
  p->v_frac = micro(cal->drv_v_frac_ppm);
  p->sign = ((int32_t)cal->drv_sign < 0) ? -1.0f : 1.0f;
  p->w_lo = milli(cal->drv_w_lo_mrad_s);
  p->w_hi = milli(cal->drv_w_hi_mrad_s);
  p->dt_step = milli(cal->drv_dt_step_ma);
  for (uint8_t k = 0U; k < DRIVE_DT_POINTS; k++)
  {
    p->dt_volts[k] = milli(cal->drv_dt_mv[k]);
  }

  for (uint8_t k = 0U; k < BOARD_PWM_PHASES; k++)
  {
    Board_PhaseScale(k, &s.i_off[k], &s.i_k[k]);
  }
  Board_DcBusScale(&s.v_off, &s.v_k);

  /* The sample point the commissioning chose, if it chose one. */
  if (cal->drv_trigger_ticks != 0U)
  {
    const uint16_t trig = (uint16_t)cal->drv_trigger_ticks;
    const uint16_t arr_nom = (uint16_t)s.arr;

    s.trig_lead = (arr_nom > trig) ? (uint16_t)(arr_nom - trig) : DRIVE_DEF_TRIG_LEAD_TICKS;
    (void)Board_SyncSetTrigger(trig);
  }
  else
  {
    s.trig_lead = DRIVE_DEF_TRIG_LEAD_TICKS;
  }
  Board_IrqRelease(masked);
}

void Board_DriveInit(void)
{
  /* Centre-aligned, so a period is twice ARR ticks of the timer clock, which
     is half SYSCLK. */
  const uint32_t period = Board_PwmPeriod();
  const uint32_t arr = (period > 0U) ? (period - 1U) : 0U;
  const uint32_t ticks = 2U * arr;
  const uint32_t hz = Board_SysClkHz() / 2U;
  const float ts = ((ticks != 0U) && (hz != 0U))
                   ? ((float)ticks / (float)hz) : DRIVE_DEF_TS_S;

  s.arr = (float)arr;
  s.arr_active = (uint16_t)arr;
  s.trig_lead = DRIVE_DEF_TRIG_LEAD_TICKS;
  drive_init(&s.drive, ts);
  s.drive.cycles = Board_Cycles;
  Board_DriveParamsFromCal();
  s.cycles_max = 0U;
  s.model_sq_sum[2] = 0.0f;
  s.model_sq_sum[1] = 0.0f;
  s.model_sq_sum[0] = 0.0f;
  s.model_sq_n = 0U;
  s.ready = true;
}

const drive_t *Board_Drive(void)
{
  return &s.drive;
}

float Board_DriveTs(void)
{
  return s.drive.ts;
}

drive_t *Board_DriveAsked(void)
{
  return &s.drive;
}

/* The period the board was laid with again, where the law had stretched it. */
static void period_back(void)
{
  const uint16_t arr_nom = (uint16_t)s.arr;

  const bool     back = (s.arr >= (float)DRIVE_ARR_MIN) && (s.arr_active != arr_nom) && Board_PwmSetPeriod(arr_nom);

  if (back)
  {
    s.arr_active = arr_nom;
  }
  if (back && (arr_nom > s.trig_lead))
  {
    (void)Board_SyncSetTrigger((uint16_t)(arr_nom - s.trig_lead));
  }
}

/* The stage let go, whoever took it from the law - the law itself, a stage dropped, the host: the period back, and
   the compares where they are still the drive's. */
static void let_go(void)
{
  period_back();
  if (Board_PwmDriveOwns())
  {
    Board_PwmDriveOwn(false);
  }
}

/* The mode laid under the record's parameters: the record may have been edited since the last mode change, and a drive
   running yesterday's gains after today's calibration is the stale copy the record's one home for scaling exists to
   prevent. NULL, or the reason. */
static const char *mode_laid(drive_mode_t asked)
{
  Board_DriveParamsFromCal();

  const uint32_t masked = Board_IrqHold();
  const char    *why = drive_set_mode(&s.drive, asked, Board_PwmIsEnabled(), Board_AfeOn());

  if (s.drive.mode == DRIVE_OFF)
  {
    let_go();                /* now, not at a sample that may not come */
  }
  Board_IrqRelease(masked);
  return why;
}

const char *Board_DriveSetMode(uint8_t mode)
{
  const drive_mode_t asked = (drive_mode_t)mode;
  const char *why = s.ready ? drive_mode_refused(&s.drive, asked, Board_PwmIsEnabled(), Board_AfeOn())
                            : "the drive has not been initialised - the board has not "
                              "finished starting";

  if ((why == NULL) && (asked != DRIVE_OFF))
  {
    why = Board_SyncArm();     /* no triple, no loop: the sync's own words; armed already is no refusal */
  }
  return (why == NULL) ? mode_laid(asked) : why;
}

const char *Board_DriveSetpoint(uint8_t id, int32_t value)
{
  drive_setpoints_t *sp = &s.drive.sp;
  const float f = (float)value;
  const char *why = NULL;
  const uint32_t masked = Board_IrqHold();

  switch (id)
  {
    case DRIVE_SP_ID_REF: sp->id_ref = f / MILLI_PER_UNIT; break;
    case DRIVE_SP_IQ_REF: sp->iq_ref = f / MILLI_PER_UNIT; break;
    case DRIVE_SP_THETA:
      drive_set_theta_setpoint(&s.drive, f / MILLI_PER_UNIT);
      break;
    case DRIVE_SP_OMEGA: sp->omega_target = f / MILLI_PER_UNIT; break;
    case DRIVE_SP_ACCEL: sp->accel = f / MILLI_PER_UNIT; break;
    case DRIVE_SP_VD: sp->vd = f / MILLI_PER_UNIT; break;
    case DRIVE_SP_VQ: sp->vq = f / MILLI_PER_UNIT; break;
    case DRIVE_SP_POL_VOLTS: sp->pol_volts = f / MILLI_PER_UNIT; break;
    case DRIVE_SP_POL_PERIODS:
      if ((value <= 0) || (value > (int32_t)UINT16_MAX))
      {
        why = "pol_periods is 1..65535 PWM periods";
      }
      else
      {
        sp->pol_periods = (uint16_t)value;
      }
      break;
    case DRIVE_SP_POL_GAP:
      if ((value < 0) || (value > (int32_t)UINT16_MAX))
      {
        why = "pol_gap is 0..65535 PWM periods";
      }
      else
      {
        sp->pol_gap = (uint16_t)value;
      }
      break;
    default:
      why = "no such setpoint - 0 id_ref mA, 1 iq_ref mA, 2 theta mrad, "
            "3 omega_target mrad/s, 4 accel mrad/s2, 5 vd mV, 6 vq mV, "
            "7 pol_volts mV, 8 pol_periods, 9 pol_gap";
      break;
  }
  Board_IrqRelease(masked);
  return why;
}

void Board_DriveSetpointsGet(int32_t *out)
{
  const uint32_t masked = Board_IrqHold();
  const drive_setpoints_t sp = s.drive.sp;

  Board_IrqRelease(masked);
  out[0] = sat_i32(sp.id_ref * MILLI_PER_UNIT);
  out[1] = sat_i32(sp.iq_ref * MILLI_PER_UNIT);
  out[2] = sat_i32(sp.theta * MILLI_PER_UNIT);
  out[3] = sat_i32(sp.omega_target * MILLI_PER_UNIT);
  out[4] = sat_i32(sp.accel * MILLI_PER_UNIT);
  out[5] = sat_i32(sp.vd * MILLI_PER_UNIT);
  out[6] = sat_i32(sp.vq * MILLI_PER_UNIT);
  out[7] = sat_i32(sp.pol_volts * MILLI_PER_UNIT);
  out[8] = (int32_t)sp.pol_periods;
  out[9] = (int32_t)sp.pol_gap;
}

const char *Board_DriveSetSource(uint8_t source)
{
  const char *why = NULL;

  if (source > 1U)
  {
    why = "source is 0 for the converters or 1 for the model";
  }
  else if (s.drive.mode != DRIVE_OFF)
  {
    why = "the drive is running - mode 0 first, then change where its "
          "samples come from";
  }
  else
  {
    const uint32_t masked = Board_IrqHold();
    s.drive.source = (source != 0U) ? DRIVE_SOURCE_MODEL : DRIVE_SOURCE_ADC;
    drive_model_init(&s.drive.model);
    s.model_sq_sum[2] = 0.0f;
    s.model_sq_sum[1] = 0.0f;
    s.model_sq_sum[0] = 0.0f;
    s.model_sq_n = 0U;
    Board_IrqRelease(masked);
  }
  return why;
}

static const char *model_param_checked(drive_model_params_t *p, uint8_t id, int32_t value, float f)
{
  const char *why = NULL;

  switch (id)
  {
    case DRIVE_MP_LD:
      if (value <= 0) { why = "ld is nanohenry, above zero"; }
      else { p->ld = f / NANO_PER_UNIT; }
      break;
    case DRIVE_MP_LQ:
      if (value <= 0) { why = "lq is nanohenry, above zero"; }
      else { p->lq = f / NANO_PER_UNIT; }
      break;
    case DRIVE_MP_POLE_PAIRS:
      if (value <= 0) { why = "pole pairs is a count above zero"; }
      else { p->pole_pairs = f; }
      break;
    case DRIVE_MP_SAT:
      if ((value < 0) || (value >= (int32_t)MICRO_PER_UNIT)) { why = "sat is ppm below one million"; }
      else { p->sat = f / MICRO_PER_UNIT; }
      break;
    case DRIVE_MP_I_SAT:
      if (value <= 0) { why = "i_sat is milliamperes, above zero"; }
      else { p->i_sat = f / MILLI_PER_UNIT; }
      break;
    case DRIVE_MP_J:
      if (value <= 0) { why = "J is nano kg m2, above zero"; }
      else { p->j = f / NANO_PER_UNIT; }
      break;
    case DRIVE_MP_I_KNEE:
      if (value <= 0) { why = "i_knee is milliamperes, above zero"; }
      else { p->i_knee = f / MILLI_PER_UNIT; }
      break;
    case DRIVE_MP_VDC:
      if (value <= 0) { why = "vdc is millivolts, above zero"; }
      else { p->vdc = f / MILLI_PER_UNIT; }
      break;
    case DRIVE_MP_SUBSTEPS:
      if ((value < 1) || (value > 16)) { why = "substeps is 1..16"; }
      else { p->sub = (uint8_t)value; }
      break;
    default:
      why = "no such model parameter - 0 r uohm, 1 ld nH, 2 lq nH, 3 lambda "
            "uVs, 4 pole pairs, 5 sat ppm, 6 i_sat mA, 7 J nkgm2, 8 B nNms, "
            "9 load uNm, 10 v_dt mV, 11 i_knee mA, 12 vdc mV, 13 noise uA, "
            "14 theta0 urad, 15 substeps";
      break;
  }
  return why;
}

const char *Board_DriveModelParam(uint8_t id, int32_t value)
{
  drive_model_params_t *p = &s.drive.model.p;
  const float f = (float)value;
  const char *why = NULL;
  const uint32_t masked = Board_IrqHold();

  switch (id)
  {
    case DRIVE_MP_R: p->r = f / MICRO_PER_UNIT; break;
    case DRIVE_MP_LAMBDA: p->lambda = f / MICRO_PER_UNIT; break;
    case DRIVE_MP_B: p->b = f / NANO_PER_UNIT; break;
    case DRIVE_MP_LOAD: p->load = f / MICRO_PER_UNIT; break;
    case DRIVE_MP_V_DT: p->v_dt = f / MILLI_PER_UNIT; break;
    case DRIVE_MP_NOISE: p->noise = f / MICRO_PER_UNIT; break;
    case DRIVE_MP_THETA0: p->theta0 = f / MICRO_PER_UNIT; break;
    default: why = model_param_checked(p, id, value, f); break;
  }
  Board_IrqRelease(masked);
  return why;
}

void Board_DriveModelReset(void)
{
  const uint32_t masked = Board_IrqHold();
  drive_model_init(&s.drive.model);
  s.model_sq_sum[2] = 0.0f;
  s.model_sq_sum[1] = 0.0f;
  s.model_sq_sum[0] = 0.0f;
  s.model_sq_n = 0U;
  Board_IrqRelease(masked);
}

bool Board_DriveModelMeanSquare(float *out)
{
  bool taken = false;

  if (out != NULL)
  {
    const uint32_t masked = Board_IrqHold();
    const uint32_t n = s.model_sq_n;
    const float sum[BOARD_PWM_PHASES] = {
      s.model_sq_sum[0], s.model_sq_sum[1], s.model_sq_sum[2]
    };
    s.model_sq_sum[2] = 0.0f;
    s.model_sq_sum[1] = 0.0f;
    s.model_sq_sum[0] = 0.0f;
    s.model_sq_n = 0U;
    Board_IrqRelease(masked);
    taken = n != 0U;

    const float inv = taken ? (1.0f / (float)n) : 0.0f;

    for (uint8_t k = 0U; k < BOARD_PWM_PHASES; k++)
    {
      out[k] = taken ? (sum[k] * inv) : 0.0f;
    }
  }
  return taken;
}

void Board_DriveSetTheta(int32_t microradians)
{
  const uint32_t masked = Board_IrqHold();
  drive_set_theta(&s.drive, (float)microradians / MICRO_PER_UNIT);
  Board_IrqRelease(masked);
}

void Board_DriveWindowTake(drive_window_t *out)
{
  const uint32_t masked = Board_IrqHold();
  drive_window_take(&s.drive, out);
  Board_IrqRelease(masked);
}

void Board_DriveMomentsArm(uint32_t periods)
{
  const uint32_t masked = Board_IrqHold();
  drive_moments_arm(&s.drive, periods);
  Board_IrqRelease(masked);
}

void Board_DriveMoments(drive_moments_t *out)
{
  const uint32_t masked = Board_IrqHold();
  *out = s.drive.mom;
  Board_IrqRelease(masked);
}

void Board_DriveCycles(uint32_t *last, uint32_t *max)
{
  const uint32_t masked = Board_IrqHold();

  *last = s.cycles_last;
  *max = s.cycles_max;
  Board_IrqRelease(masked);
}

void Board_DriveCyclesReset(void)
{
  const uint32_t masked = Board_IrqHold();

  s.cycles_max = 0U;
  s.exit_ticks_max = 0U;
  Board_IrqRelease(masked);
}

uint16_t Board_DriveExitTicks(void)
{
  return s.exit_ticks_max;
}

/* vrintr.f32 on Cortex-M7: one instruction, no branch; lrintf is a library
   call from ITCM. */
static inline int32_t rounded(float x)
{
  return (int32_t)nearbyintf(x);
}

void Board_DriveSetWep(float gamma_wep)
{
  const uint32_t masked = Board_IrqHold();

  drive_set_wep(&s.drive, gamma_wep);
  Board_IrqRelease(masked);
}

float Board_DriveWep(void)
{
  return s.drive.th.gamma_wep;
}

void Board_DriveSetPcbTemp(float t_ntc)
{
  const uint32_t masked = Board_IrqHold();

  drive_set_pcb_temp(&s.drive, t_ntc);
  Board_IrqRelease(masked);
}

void Board_DriveSetLegPath(float k_per_w)
{
  const uint32_t masked = Board_IrqHold();

  drive_set_leg_path(&s.drive, k_per_w);
  Board_IrqRelease(masked);
}

float Board_DriveCeiling(void)
{
  return s.drive.th.i_max_dyn;
}

/** The period the law asks for, landed where another runs: the ticks this period's duties are of. */
static inline float period_laid(void)
{
  const float f_nom = fmaxf(s.drive.tp.f_sw_nom, DRIVE_TH_FSW_NOM_FLOOR_HZ);
  const float f_act = fminf(fmaxf(s.drive.th.f_sw, DRIVE_TH_FSW_MIN_FLOOR_HZ), f_nom);
  const float arr_raw = s.arr * (f_nom / f_act);
  const float arr_clamped = !isfinite(arr_raw)
                            ? s.arr : fminf(fmaxf(arr_raw, 0.0f), DRIVE_ARR_MAX_F);
  const uint16_t arr_dyn = (uint16_t)rounded(arr_clamped);

  if ((arr_dyn >= DRIVE_ARR_MIN) && (arr_dyn != s.arr_active) && Board_PwmSetPeriod(arr_dyn))
  {
    const uint16_t lead = s.trig_lead;
    const uint16_t trig = (arr_dyn > lead) ? (uint16_t)(arr_dyn - lead) : 1U;

    s.arr_active = arr_dyn;
    (void)Board_SyncSetTrigger(trig);
  }
  return (float)((arr_dyn >= DRIVE_ARR_MIN) ? arr_dyn : (uint16_t)s.arr);
}

/** The law's next triple into the compares of an armed stage. */
static inline void duties_laid(const drive_out_t *out)
{
  const float arr = period_laid();
  uint16_t ticks[BOARD_PWM_PHASES];

  for (uint8_t k = 0U; k < BOARD_PWM_PHASES; k++)
  {
    const float duty = !(out->duty[k] >= 0.0f)
                       ? 0.0f : ((out->duty[k] > 1.0f) ? 1.0f : out->duty[k]);

    ticks[k] = (uint16_t)rounded(duty * arr);
  }
  if (!Board_PwmDriveOwns())
  {
    Board_PwmDriveOwn(true);
  }
  Board_PwmSetNext(ticks);
}

/** What the law's duties do to the compares this period: nothing while the
    stage is down, the next triple while the law drives an armed stage, and
    the bridge let go, open, once it stops - polarity finishing, a stage
    drop, the host asking for OFF. */
static void commit_duties(const drive_out_t *out, bool enabled)
{
  if (enabled && out->driven)
  {
    duties_laid(out);
  }
  else
  {
    let_go();
  }
}

static inline void sample_inputs(const int16_t *phase, uint32_t dcbus_raw, drive_sample_t *in)
{
  int32_t codes[DRIVE_MOMENT_CHANNELS];
  float   joint_iq = 0.0f;

  /* The board's loop first: its command is this period's setpoint; the joint's, driven, its q current. */
  Board_CtrlTick(&s.drive);
  if (Board_JointTick(s.drive.ts, &joint_iq))
  {
    s.drive.sp.iq_ref = joint_iq;
  }

  for (uint8_t k = 0U; k < BOARD_PWM_PHASES; k++)
  {
    codes[k] = (int32_t)phase[k];
    const int32_t from_zero = codes[k] - s.i_off[k];

    in->i[k] = (float)from_zero * s.i_k[k];
  }
  codes[3] = (int32_t)dcbus_raw;
  const int32_t bus_from_zero = codes[3] - s.v_off;

  in->vdc = (float)bus_from_zero * s.v_k;
  drive_moments_feed(&s.drive, codes);
}

static inline void log_sample(void)
{
  /* The ring, when armed for this source: dq current, the rotor observer's
     angle as a turn in 65536, the innovation in 0.1 mrad. */
  if ((Board_LogSources() & (1U << BOARD_LOG_SOURCE_DRIVE)) != 0U)
  {
    const float   theta_w = isfinite(s.drive.theta_hat) ? drive_wrap(s.drive.theta_hat) : 0.0f;
    const int16_t logged[4] = {
      sat_i16_rounded(s.drive.id * CENTI_PER_UNIT),
      sat_i16_rounded(s.drive.iq * CENTI_PER_UNIT),
      (int16_t)(uint16_t)rounded(theta_w * (CODES_PER_TURN / TWO_PI_F)),
      sat_i16_rounded(s.drive.eps * LOG_EPS_SCALE),
    };

    Board_LogPush(BOARD_LOG_SOURCE_DRIVE, logged, 4U);
  }
}

/** A period's triple through the law, the duties committed, the ring fed, the time taken. */
static void step_sample(const int16_t *phase, uint32_t dcbus_raw)
{
  const uint32_t t0 = Board_Cycles();
  drive_sample_t in;
  drive_out_t    out;

  sample_inputs(phase, dcbus_raw, &in);
  const bool enabled = Board_PwmIsEnabled();
  /* The model as the source: the law runs on its currents whether or not a
     stage is armed, and the duties below reach the gates only if one is -
     which is how the rotor observer is watched on this bench, where the
     converters and the drivers are never powered together. */
  const bool trip = (s.drive.source == DRIVE_SOURCE_MODEL)
                    ? drive_step_virtual(&s.drive, &out)
                    : drive_step(&s.drive, &in, enabled, &out);
  if (s.drive.source == DRIVE_SOURCE_MODEL)
  {
    for (uint8_t k = 0U; k < BOARD_PWM_PHASES; k++)
    {
      const float amp = s.drive.model.i_abc[k];
      s.model_sq_sum[k] += amp * amp;
    }
    s.model_sq_n++;
  }

  const uint32_t trigger = Board_SyncTrigger();

  if (trip)
  {
    /* The trip: release drive ownership cleanly and drop MOE before returning. */
    commit_duties(&out, false);
    Board_PwmDisable();
  }
  else
  {
    commit_duties(&out, enabled);
  }

  log_sample();
  s.cycles_last = Board_Cycles() - t0;
  s.cycles_max = (s.cycles_last > s.cycles_max) ? s.cycles_last : s.cycles_max;

  /* The trigger fires on the down-slope at CCR5; the counter has fallen
     since, or turned at zero and climbed. */
  const uint32_t cnt = TIM1->CNT;
  const uint32_t since = ((TIM1->CR1 & TIM_CR1_DIR) != 0U)
                         ? ((cnt <= trigger) ? (trigger - cnt) : 0U) : (trigger + cnt);

  if (since > s.exit_ticks_max)
  {
    s.exit_ticks_max = (uint16_t)since;
  }
}

void Board_DriveOnSample(const int16_t *phase, uint32_t dcbus_raw)
{
  /* In ADC3's interrupt, straight after the triple was latched. */
  if (s.ready)
  {
    step_sample(phase, dcbus_raw);
  }
}
