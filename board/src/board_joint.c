/** board_joint.c - The board as its joint's servo (board_joint.h), a sample at a time. */

/* This unit's slice of the onboard computer's banks; the joint the A1335's shaft angle unwrapped through the
   gearbox; the torque the joint law's (board_joint_law.h), clamped, as the drive's q current - in the drive's
   interrupt. */
#include "board_joint.h"
#include "board_joint_law.h"
#include "board.h"
#include "board_drive.h"
#include "board_irq.h"
#include "board_limits.h"

#include <math.h>
#include <stddef.h>

#define JOINT_COUNTS     4096.0      /* the A1335's twelve bits a turn */
#define JOINT_HALF_TURN  2048        /* a step past half a turn is a wrap */
#define JOINT_ANGLE_BITS 0x0FFFU
#define JOINT_REG_ANGLE  0x20U       /* the A1335's angle register */
#define JOINT_TAU        6.283185307179586
#define JOINT_MICRO      1.0e-6
#define JOINT_MILLI      1.0e-3
#define JOINT_CONFIGS    (BOARD_JOINT_CONFIG_WORDS / 2U)
#define JOINT_KD         0U          /* the config's words: damping, ratio, torque a q amp, zero */
#define JOINT_RATIO      1U
#define JOINT_KT         2U
#define JOINT_ZERO       3U
#define JOINT_IMU        4U          /* the BNO085's report interval, us: 0 none */
#define JOINT_SH2_ACCEL  0x01U       /* SH-2 report ids: accelerometer, gyroscope, rotation vector */
#define JOINT_SH2_GYRO   0x02U
#define JOINT_SH2_RV     0x05U
#define JOINT_BANK_SETPOINT 0U       /* the banks' order, BANK_BASE's */
#define JOINT_BANK_KP       1U
#define JOINT_BANK_FEED     2U
#define JOINT_BANK_LIMIT    3U
#define JOINT_BANK_CURRENT  4U
#define JOINT_EX_VALUE      3U       /* Modbus: illegal data value */
#define JOINT_EX_DEVICE     4U       /* Modbus: server device failure */
#define JOINT_UNITS_SPAN    10000.0  /* the state's shares, 1/10000 */

static const uint16_t BANK_BASE[BOARD_JOINT_BANKS] = {
  BOARD_JOINT_SETPOINT, BOARD_JOINT_KP, BOARD_JOINT_FEED, BOARD_JOINT_LIMIT, BOARD_JOINT_CURRENT
};

/* A joint's setpoint: none has come, one the law has not run on yet, or one it has. */
typedef enum
{
  SETPOINT_NONE = 0,
  SETPOINT_NEW,
  SETPOINT_TAKEN
} setpoint_t;

typedef struct
{
  int32_t  bank[BOARD_JOINT_BANKS];   /* this unit's i32 a bank, as written */
  uint16_t hi[BOARD_JOINT_BANKS];     /* a bank's high word, its low word to come */
  int32_t  config[JOINT_CONFIGS];
  uint16_t config_hi[JOINT_CONFIGS];
  double   now;                       /* s: the joint's samples so far */
  double   target;                    /* rad */
  double   rate;                      /* rad/s */
  double   set_at;                    /* s */
  setpoint_t setpoint;
  int32_t  turns;                     /* the shaft's whole turns */
  uint16_t last;                      /* the A1335's last reading */
  uint32_t updates;                   /* the A1335's readings taken */
  double   seen_at;                   /* s: `now` at the newest of them */
  double   seen;                      /* rad */
  double   seen_d;                    /* rad/s */
  double   seen_was;                  /* rad at the last setpoint */
  uint8_t  gate;
  uint8_t  mode;                      /* the drive's, taken as the gate closed; off, none was */
  volatile bool asks;                 /* the drive's q current is the joint's, as of the last sample */
  float    iq;                        /* A: the law's last ask, held to the next setpoint */
} joint_t;

static joint_t s;

static int8_t bank_of(uint16_t addr)
{
  int8_t found = -1;

  for (uint8_t b = 0U; b < BOARD_JOINT_BANKS; b++)
  {
    if ((addr >= BANK_BASE[b]) && (addr < (uint16_t)(BANK_BASE[b] + BOARD_JOINT_BANK_WORDS)))
    {
      found = (int8_t)b;
    }
  }
  return found;
}

static bool in_span(uint16_t addr, uint16_t base, uint16_t words)
{
  return (addr >= base) && (addr < (uint16_t)(base + words));
}

bool Board_JointWritable(uint16_t addr)
{
  return (bank_of(addr) >= 0) || in_span(addr, BOARD_JOINT_CONFIG, BOARD_JOINT_CONFIG_WORDS)
         || in_span(addr, BOARD_JOINT_TURN, BOARD_JOINT_TURN_WORDS) || (addr == BOARD_JOINT_GATE);
}

bool Board_JointReadable(uint16_t addr)
{
  return in_span(addr, BOARD_JOINT_STATE, BOARD_JOINT_STATE_WORDS)
         || in_span(addr, BOARD_JOINT_CONFIG, BOARD_JOINT_CONFIG_WORDS) || (addr == BOARD_JOINT_GATE);
}

static int32_t joined(uint16_t hi, uint16_t lo)
{
  const uint32_t word = ((uint32_t)hi << 16) | (uint32_t)lo;

  return (int32_t)word;
}

/* A setpoint landed: its rate the step from the last over the time between them, and the joint's own rate
   seen over the same span - the onboard computer's cadence, not the A1335's readings', each a count apart. */
static void set_target(int32_t urad)
{
  const double to = (double)urad * JOINT_MICRO;
  const double span = s.now - s.set_at;

  const bool   follows = (s.setpoint != SETPOINT_NONE) && (span > 0.0);

  s.rate = follows ? ((to - s.target) / span) : 0.0;
  s.seen_d = follows ? ((s.seen - s.seen_was) / span) : 0.0;
  s.seen_was = s.seen;
  s.target = to;
  s.set_at = s.now;
  s.setpoint = SETPOINT_NEW;
}

/* A word of bank `b` for this board, high first: the low one lands the pair. */
static void bank_word(uint8_t b, uint16_t off, uint16_t value)
{
  const bool lands = (off & 1U) != 0U;
  const uint32_t masked = Board_IrqHold();

  if (lands)
  {
    s.bank[b] = joined(s.hi[b], value);
  }
  else
  {
    s.hi[b] = value;
  }
  if (lands && (b == JOINT_BANK_SETPOINT))
  {
    set_target(s.bank[JOINT_BANK_SETPOINT]);
  }
  Board_IrqRelease(masked);
}

/* The joint asks no more: the current it asked goes with it. Stood, a joint whose gate was closed, or told anew what it
   drives, was driven on at its last. */
static void ask_no_more(void)
{
  const uint32_t masked = Board_IrqHold();

  if (s.asks)
  {
    Board_DriveAsked()->sp.iq_ref = 0.0f;
    s.asks = false;
  }
  Board_IrqRelease(masked);
}

/* The gate opened: the mode it took given back once, where nothing else has set the drive since. True where the drive
   will have it. */
static bool opened(void)
{
  bool given = true;

  if ((s.mode != (uint8_t)DRIVE_OFF) && (Board_Drive()->mode == DRIVE_OFF))
  {
    given = (Board_DriveSetMode(s.mode) == NULL);
  }
  if (given)
  {
    s.mode = (uint8_t)DRIVE_OFF;
  }
  return given;
}

/* The gate closed to `value`: the drive off, its mode kept to give back; then the bridge open, or its low sides on. */
static void closed(uint8_t value)
{
  static const uint16_t LOW_SIDES[BOARD_PWM_PHASES] = { 0U, 0U, 0U };
  const uint8_t mode = (uint8_t)Board_Drive()->mode;

  ask_no_more();
  if (mode != (uint8_t)DRIVE_OFF)
  {
    s.mode = mode;
  }
  if (Board_DriveSetMode((uint8_t)DRIVE_OFF) != NULL)
  {
    /* No drive laid yet: no bridge to open or short. */
  }
  else if (value == BOARD_JOINT_GATE_SHORT)
  {
    (void)Board_PwmSetAll(LOW_SIDES);        /* a stage that is off has none to short */
  }
  else
  {
    Board_PwmOpen();
  }
}

/* The gate to `value`: 0, or the exception where the drive will not have its mode again. */
static uint8_t gate_to(uint8_t value)
{
  uint8_t ex = 0U;

  if (value == s.gate)
  {
    /* Asked twice, asked once. */
  }
  else if (value == BOARD_JOINT_GATE_ON)
  {
    ex = opened() ? 0U : JOINT_EX_DEVICE;
  }
  else
  {
    closed(value);
  }
  if (ex == 0U)
  {
    const uint32_t masked = Board_IrqHold();

    s.gate = value;
    Board_IrqRelease(masked);
  }
  return ex;
}

/* Word `at` of what the board drives, told: the joint seen afresh - its turns, its rate, its last setpoint none. */
static void config_laid(uint16_t at, int32_t value)
{
  if ((at == JOINT_IMU) && (value > 0))
  {
    /* The robot's attitude: the 9-axis rotation vector, its heading the magnetometer's, not the game one's. */
    (void)Board_ImuSetFeature(JOINT_SH2_RV, (uint32_t)value);
    (void)Board_ImuSetFeature(JOINT_SH2_GYRO, (uint32_t)value);
    (void)Board_ImuSetFeature(JOINT_SH2_ACCEL, (uint32_t)value);
  }
  const uint32_t masked = Board_IrqHold();

  s.config[at] = value;
  if (s.asks)
  {
    Board_DriveAsked()->sp.iq_ref = 0.0f;
    s.asks = false;
  }
  s.turns = 0;
  s.updates = 0U;
  s.setpoint = SETPOINT_NONE;
  Board_IrqRelease(masked);
}

/* A word of the config, high first: the low one lands the pair. */
static void config_word(uint16_t off, uint16_t value)
{
  const uint16_t at = (uint16_t)(off / 2U);

  if ((off & 1U) == 0U)
  {
    s.config_hi[at] = value;
  }
  else
  {
    config_laid(at, joined(s.config_hi[at], value));
  }
}

/* A bank's word at `off` of its base, taken where the slice is this board's and not another unit's. */
static void slice_word(uint8_t unit, uint8_t b, uint16_t off, uint16_t value)
{
  if ((uint16_t)((off / 2U) + 1U) == (uint16_t)unit)
  {
    bank_word(b, off, value);
    Board_PwmRenew();
  }
}

uint8_t Board_JointWrite(uint8_t unit, uint16_t addr, uint16_t value)
{
  const int8_t b = bank_of(addr);
  uint8_t      ex = 0U;

  if (in_span(addr, BOARD_JOINT_TURN, BOARD_JOINT_TURN_WORDS))
  {
    const uint16_t off = (uint16_t)(addr - BOARD_JOINT_TURN);

    bank_word((uint8_t)(off / 2U), off, value);    /* its turn: its own block */
    Board_PwmRenew();                              /* a motion write: the stage's lease renewed */
  }
  else if (b >= 0)
  {
    slice_word(unit, (uint8_t)b, (uint16_t)(addr - BANK_BASE[(uint8_t)b]), value);
  }
  else if (in_span(addr, BOARD_JOINT_CONFIG, BOARD_JOINT_CONFIG_WORDS))
  {
    config_word((uint16_t)(addr - BOARD_JOINT_CONFIG), value);
  }
  else if (value > BOARD_JOINT_GATE_SHORT)
  {
    ex = JOINT_EX_VALUE;
  }
  else
  {
    ex = gate_to((uint8_t)value);
  }
  return ex;
}

static uint16_t word_hi(int32_t v)
{
  return (uint16_t)((uint32_t)v >> 16);
}

static uint16_t word_lo(int32_t v)
{
  return (uint16_t)((uint32_t)v & 0xFFFFU);
}

static int32_t rounded(double x, double scale)
{
  const double v = x * scale;
  const double held = (v > 2147483647.0) ? 2147483647.0 : ((v < -2147483648.0) ? -2147483648.0 : v);

  return (int32_t)lround(held);
}

/* The IMU's word `k` of the state's: the rotation vector's four, the gyro's three, the accelerometer's three,
   the status. */
static uint16_t imu_word(uint16_t k)
{
  board_imu_state_t m;

  Board_ImuState(&m);
  const int16_t words[10] = {m.i, m.j, m.k, m.real, m.gyro[0], m.gyro[1], m.gyro[2], m.accel[0], m.accel[1],
                             m.accel[2]};
  const uint16_t status = (uint16_t)((m.have ? 1U : 0U) | (m.have_gyro ? 2U : 0U) | (m.have_accel ? 4U : 0U)
                                     | (uint16_t)(((uint16_t)m.status & 0x03U) << 8U));

  return (k < 10U) ? (uint16_t)words[k] : status;
}

uint16_t Board_JointRead(uint16_t addr)
{
  board_budget_t budget;
  int32_t        ntc_raw = 0;
  int32_t        cc = 0;
  const bool     have_budget = Board_ThermalBudget(&budget);
  const uint32_t masked = Board_IrqHold();
  const double   seen = s.seen;
  const double   seen_d = s.seen_d;
  const uint8_t  gate = s.gate;
  const bool     have_sp = (s.setpoint != SETPOINT_NONE);
  Board_IrqRelease(masked);
  const int32_t  words[2] = {rounded(seen, 1.0e6), rounded(seen_d, 1.0e3)};   /* urad, mrad/s */
  uint16_t       out = 0U;

  if (in_span(addr, BOARD_JOINT_STATE, 4U))
  {
    const uint16_t off = (uint16_t)(addr - BOARD_JOINT_STATE);

    out = ((off & 1U) == 0U) ? word_hi(words[off / 2U]) : word_lo(words[off / 2U]);
  }
  else if (addr == (uint16_t)(BOARD_JOINT_STATE + 4U))
  {
    (void)Board_Ntc(&ntc_raw, &cc);
    out = (uint16_t)(int16_t)((cc > INT16_MAX) ? INT16_MAX : ((cc < INT16_MIN) ? INT16_MIN : cc));
  }
  else if (addr == (uint16_t)(BOARD_JOINT_STATE + 5U))
  {
    out = have_budget ? (uint16_t)((uint32_t)budget.worst * 100U) : 0U;
  }
  else if (addr == (uint16_t)(BOARD_JOINT_STATE + 6U))
  {
    out = have_budget ? (uint16_t)lround((double)budget.derate * JOINT_UNITS_SPAN) : 0U;
  }
  else if (addr == (uint16_t)(BOARD_JOINT_STATE + 7U))
  {
    const uint32_t bits = (uint32_t)gate | (have_sp ? 4U : 0U);

    out = (uint16_t)bits;
  }
  else if (in_span(addr, (uint16_t)(BOARD_JOINT_STATE + 8U), (uint16_t)(BOARD_JOINT_STATE_WORDS - 8U)))
  {
    out = imu_word((uint16_t)(addr - BOARD_JOINT_STATE - 8U));
  }
  else if (in_span(addr, BOARD_JOINT_CONFIG, BOARD_JOINT_CONFIG_WORDS))
  {
    const uint16_t off = (uint16_t)(addr - BOARD_JOINT_CONFIG);

    out = ((off & 1U) == 0U) ? word_hi(s.config[off / 2U]) : word_lo(s.config[off / 2U]);
  }
  else
  {
    out = (uint16_t)gate;
  }
  return out;
}

/* The joint as the A1335 has it: the shaft's turns unwrapped through the gearbox. */
static void see(double ratio)
{
  board_angle_state_t a;

  Board_AngleState(&a);
  if (a.have && (a.reg == JOINT_REG_ANGLE) && (a.updates != s.updates))
  {
    const uint16_t v = (uint16_t)(a.value & JOINT_ANGLE_BITS);
    const int32_t  step = (int32_t)v - (int32_t)s.last;

    s.turns += (s.updates != 0U) ? ((step > JOINT_HALF_TURN) ? -1 : ((step < -JOINT_HALF_TURN) ? 1 : 0)) : 0;
    s.last = v;
    const double shaft = (((double)s.turns * JOINT_COUNTS) + (double)v) * (JOINT_TAU / JOINT_COUNTS);
    s.seen = (shaft / ratio) + ((double)s.config[JOINT_ZERO] * JOINT_MICRO);
    s.updates = a.updates;
    s.seen_at = s.now;
  }
}

/* Whether the joint's angle is the shaft's: a reading since the board was told what it drives, newer than
   ANGLE_STALE_S - one that old says its reads stopped. */
static bool seen_fresh(void)
{
  return (s.updates != 0U) && ((s.now - s.seen_at) < (double)ANGLE_STALE_S);
}

/* The law once a setpoint, on the joint as it stands then: its ask held to the next, as the onboard computer's cadence
   has it. */
static void law_asked(double kt)
{
  const double raw_limit = (double)s.bank[JOINT_BANK_LIMIT] * JOINT_MILLI;
  const double limit = (raw_limit > 0.0) ? raw_limit : 0.0;
  const double t = board_joint_law((double)s.bank[JOINT_BANK_KP] * JOINT_MILLI,
                                   (double)s.config[JOINT_KD] * JOINT_MICRO, s.target, s.seen,
                                   s.rate, s.seen_d, (double)s.bank[JOINT_BANK_FEED] * JOINT_MILLI);
  const double held = (t > limit) ? limit : ((t < -limit) ? -limit : t);
  const double iq = held / kt;

  s.iq = (float)iq;
  s.setpoint = SETPOINT_TAKEN;
}

/* A geared joint's current: the law's ask held to the next setpoint while the joint is seen; blind, no torque: an ask
   held on a shaft no longer seen would run it away. */
static void law_told(double kt, float *iq_amps)
{
  if (s.setpoint == SETPOINT_NEW)
  {
    law_asked(kt);
  }
  *iq_amps = seen_fresh() ? s.iq : 0.0f;
}

/* A geared joint's tick: false where no setpoint has landed, or the drive's torque an amp is none. */
static bool geared_tick(double ratio, float *iq_amps)
{
  const double kt = (double)s.config[JOINT_KT] * JOINT_MICRO;

  see(ratio);

  const bool driven = (s.setpoint != SETPOINT_NONE) && (kt > 0.0);

  if (driven)
  {
    law_told(kt, iq_amps);
  }
  return driven;
}

bool Board_JointTick(float ts, float *iq_amps)
{
  const double ratio = (double)s.config[JOINT_RATIO] * JOINT_MICRO;
  bool         driven = false;

  s.now += (double)ts;
  if ((s.gate != BOARD_JOINT_GATE_ON) || (iq_amps == NULL))
  {
    /* The gate shut: no current asked. */
  }
  else if (ratio <= 0.0)
  {
    *iq_amps = (float)((double)s.bank[JOINT_BANK_CURRENT] * JOINT_MILLI);   /* a pair's board: told */
    driven = true;
  }
  else
  {
    driven = geared_tick(ratio, iq_amps);
  }
  s.asks = driven;
  return driven;
}
