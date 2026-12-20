/** fake_board.c - The board API on the host, every call answered neutrally. */

/* No part fitted, nothing read, every out-parameter zeroed, every setting taken (a NULL
   refusal): so the offline suites drive comms/ through its own wire
   (tools/cores/fakeboard.py). Generated once from the prototypes; what a check needs is
   answered by hand here - the AFE rail, the PWM, the channel table, the raw codes and
   the clocks. The record is board/src/board_cal.c over fake_flash.c, the thermal observer
   board/src/board_thermal.c, the acquisition board/src/board_daq.c. */
#include "board/adc.h"
#include "board/angle.h"
#include "board/cal.h"
#include "board/clock.h"
#include "board/ctrl.h"
#include "board/daq.h"
#include "board/drive.h"
#include "board/handover.h"
#include "board/imu.h"
#include "board/io.h"
#include "board/log.h"
#include "board/power.h"
#include "board/pwm.h"
#include "board/selftest.h"
#include "board/sync.h"
#include "board/thermal.h"
#include "board_drive.h"
#include "board_hw.h"
#include "board_power.h"
#include "testrig.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* Weak: board/native replaces the drive's path - the PWM, the injected triple, the phase
   scales - with its own over a plant, and the drive with board/src/board_drive.c. */
#define FAKE_WEAK __attribute__((weak))

/* The console's words on the host's stdout, where the stand-in's printf wrote them. */
FAKE_WEAK void Board_ConsoleWrite(const uint8_t *data, uint16_t len)
{
  /* misra-deviation(21.6): the fake board's console is the host's stdout */
  (void)fwrite(data, 1U, len, stdout);
}

/* Answered by hand, and remembered: the AFE rail - who holds it - and the PWM's enable,
   so a host that switches either reads back what it asked for. 50 kHz centre-aligned at
   475 MHz is ARR 4750. */
#define FAKE_PWM_PERIOD 4750U

static struct
{
  uint8_t  users;
  bool     pwm_enabled;
  uint32_t noise;
  bool     derated;
  float    derate;
} s;

/* What a temperature reads: the room, 25.00 C, the label an unpowered AFE gives the NTC. */
#define FAKE_ROOM_CENTI 2500

/* A raw code as the rail leaves it: the AFE off, the reference unpowered and every code
   exact mid-scale; on, 1..8 codes of noise above it. */
#define FAKE_MID_CODE 32768

/* A burst's pass at full speed, as the real scan of the table takes it. */
#define FAKE_PASS_US 20U

static int32_t fake_code(void)
{
  int32_t code = FAKE_MID_CODE;

  if (s.users != 0U)
  {
    /* known(Numerical Recipes' quick linear congruential generator, ranqd1) */
    s.noise = (s.noise * 1664525U) + 1013904223U;
    code = FAKE_MID_CODE + 1 + (int32_t)(s.noise >> 29);
  }
  return code;
}

/* The board's facts, as board/src/board_adc.c's table and the clock tree have them: the
   channels in the table's order, SYSCLK 475 MHz with HCLK half of it. */
#define FAKE_SYSCLK_HZ 475000000U

uint32_t SystemCoreClock = FAKE_SYSCLK_HZ;

static const board_chan_t s_chan[] =
{
  { 3U, 1U,  "PC3_C/PC2_C", true,  "Phase U", BOARD_UNIT_MILLIAMP  },
  { 1U, 3U,  "PA6/PA7",     true,  "Phase V", BOARD_UNIT_MILLIAMP  },
  { 2U, 4U,  "PC4/PC5",     true,  "Phase W", BOARD_UNIT_MILLIAMP  },
  { 2U, 5U,  "PB1",         false, "Clevel",  BOARD_UNIT_NONE      },
  { 1U, 9U,  "PB0",         false, "NTC",     BOARD_UNIT_CENTIDEGC },
  { 3U, 10U, "PC0",         false, "DC bus",  BOARD_UNIT_MILLIVOLT },
  { 3U, 11U, "PC1",         false, "Cinj",    BOARD_UNIT_NONE      },
  { 1U, 18U, "PA4",         false, "+5V",     BOARD_UNIT_MILLIVOLT },
  { 1U, 19U, "PA5",         false, "Vgate",   BOARD_UNIT_MILLIVOLT },
  { 3U, 18U, "internal",    false, "MCU die", BOARD_UNIT_CENTIDEGC },
};

FAKE_WEAK bool Board_AdcBurst(uint16_t mask, uint16_t samples, uint32_t interval_us, board_burst_t *out, uint8_t *count, uint32_t *elapsed_us, uint16_t *locked)
{
  uint8_t n = 0U;

  if (locked != NULL)
  {
    *locked = 0U;
  }

  if ((out != NULL) && (count != NULL) && (elapsed_us != NULL) && (samples != 0U))
  {
    for (uint8_t index = 0U; index < Board_AdcCount(); index++)
    {
      if ((mask & ((uint32_t)1U << index)) != 0U)
      {
        const int32_t code = fake_code();

        out[n].index         = index;
        out[n].mean_milliraw = code * 1000;
        out[n].min_raw       = code;
        out[n].max_raw       = code;
        out[n].sd_milliraw   = 0U;
        n++;
      }
    }
    *count = n;
    *elapsed_us = (uint32_t)samples * ((interval_us != 0U) ? interval_us : FAKE_PASS_US);
  }
  return n != 0U;
}

FAKE_WEAK bool Board_AdcChan(uint8_t index, board_chan_t *info)
{
  bool known = false;

  if ((index < Board_AdcCount()) && (info != NULL))
  {
    *info = s_chan[index];
    known = true;
  }
  return known;
}

FAKE_WEAK uint32_t Board_AdcClockHz(void)
{
  return (uint32_t)0;
}

FAKE_WEAK uint8_t Board_AdcCount(void)
{
  return (uint8_t)(sizeof(s_chan) / sizeof(s_chan[0]));
}

FAKE_WEAK bool Board_AdcNoise(uint8_t adc_index, uint16_t samples, int32_t *mean_uv, int32_t *min_raw, int32_t *max_raw, uint32_t *span_raw, uint32_t *stddev_uv)
{
  (void)adc_index;
  (void)samples;
  if (mean_uv != NULL)
  {
    (void)memset(mean_uv, 0, sizeof *mean_uv);
  }
  if (min_raw != NULL)
  {
    (void)memset(min_raw, 0, sizeof *min_raw);
  }
  if (max_raw != NULL)
  {
    (void)memset(max_raw, 0, sizeof *max_raw);
  }
  if (span_raw != NULL)
  {
    (void)memset(span_raw, 0, sizeof *span_raw);
  }
  if (stddev_uv != NULL)
  {
    (void)memset(stddev_uv, 0, sizeof *stddev_uv);
  }
  return true;
}

FAKE_WEAK bool Board_AdcRead(uint8_t index, int32_t *raw, int32_t *microvolts, int32_t *scaled)
{
  bool read = false;

  if ((index < Board_AdcCount()) && (raw != NULL) && (microvolts != NULL) && (scaled != NULL))
  {
    *raw = fake_code();
    *scaled = 0;
    *microvolts = 0;
    read = true;
  }
  return read;
}

FAKE_WEAK uint8_t Board_AdcSampleTime(void)
{
  return (uint8_t)0;
}

FAKE_WEAK bool Board_AfeOn(void)
{
  return s.users != 0U;
}

FAKE_WEAK void Board_AngleClock(uint32_t *kernel_hz, uint32_t *bitrate_hz)
{
  if (kernel_hz != NULL)
  {
    (void)memset(kernel_hz, 0, sizeof *kernel_hz);
  }
  if (bitrate_hz != NULL)
  {
    (void)memset(bitrate_hz, 0, sizeof *bitrate_hz);
  }
}

FAKE_WEAK void Board_AngleHold(void)
{
}

FAKE_WEAK bool Board_AngleInit(void)
{
  return false;
}

FAKE_WEAK bool Board_AnglePollReg(uint8_t reg)
{
  (void)reg;
  return false;
}

FAKE_WEAK uint8_t Board_AnglePollRegGet(void)
{
  return (uint8_t)0;
}

FAKE_WEAK bool Board_AngleRead(uint8_t reg, uint16_t *value, uint8_t *crc)
{
  (void)reg;
  if (value != NULL)
  {
    (void)memset(value, 0, sizeof *value);
  }
  if (crc != NULL)
  {
    (void)memset(crc, 0, sizeof *crc);
  }
  return true;
}

FAKE_WEAK bool Board_AngleReady(void)
{
  return false;
}

FAKE_WEAK void Board_AngleResume(void)
{
}

FAKE_WEAK void Board_AngleState(board_angle_state_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
}

FAKE_WEAK bool Board_AngleWrite(uint8_t reg, uint8_t value)
{
  (void)reg;
  (void)value;
  return false;
}

FAKE_WEAK bool Board_AngleBusy(void)
{
  return false;
}

FAKE_WEAK void Board_BootStay(void)
{
}

FAKE_WEAK void Board_CtrlClear(void)
{
}

FAKE_WEAK const char * Board_CtrlRows(const uint16_t *ms, const float *setpoint, uint8_t n)
{
  (void)ms;
  (void)setpoint;
  (void)n;
  return NULL;
}

FAKE_WEAK const char * Board_CtrlRun(bool on)
{
  (void)on;
  return NULL;
}

FAKE_WEAK const char * Board_CtrlSlot(uint8_t slot, uint8_t kind, const float *params, uint8_t n)
{
  (void)slot;
  (void)kind;
  (void)params;
  (void)n;
  return NULL;
}

FAKE_WEAK void Board_CtrlState(board_ctrl_state_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
}

FAKE_WEAK const char * Board_CtrlWire(uint8_t measured, uint8_t command, uint16_t hz)
{
  (void)measured;
  (void)command;
  (void)hz;
  return NULL;
}

FAKE_WEAK bool Board_DcBus(int32_t *raw, int32_t *millivolts)
{
  if (raw != NULL)
  {
    (void)memset(raw, 0, sizeof *raw);
  }
  if (millivolts != NULL)
  {
    (void)memset(millivolts, 0, sizeof *millivolts);
  }
  return true;
}

FAKE_WEAK bool Board_DigitalChan(uint8_t index, board_dchan_t *info)
{
  (void)index;
  if (info != NULL)
  {
    (void)memset(info, 0, sizeof *info);
  }
  return true;
}

FAKE_WEAK uint8_t Board_DigitalCount(void)
{
  return (uint8_t)0;
}

FAKE_WEAK bool Board_DigitalSampledChan(uint8_t slot, board_dchan_t *info)
{
  (void)slot;
  if (info != NULL)
  {
    (void)memset(info, 0, sizeof *info);
  }
  return true;
}

FAKE_WEAK uint8_t Board_DigitalSampledCount(void)
{
  return (uint8_t)0;
}

FAKE_WEAK const drive_t * Board_Drive(void)
{
  static drive_t none;
  return &none;
}

FAKE_WEAK void Board_DriveCycles(uint32_t *last, uint32_t *max)
{
  if (last != NULL)
  {
    (void)memset(last, 0, sizeof *last);
  }
  if (max != NULL)
  {
    (void)memset(max, 0, sizeof *max);
  }
}

FAKE_WEAK void Board_DriveCyclesReset(void)
{
}

FAKE_WEAK uint16_t Board_DriveExitTicks(void)
{
  return (uint16_t)0;
}

FAKE_WEAK const char * Board_DriveModelParam(uint8_t id, int32_t value)
{
  (void)id;
  (void)value;
  return NULL;
}

FAKE_WEAK void Board_DriveModelReset(void)
{
}

FAKE_WEAK bool Board_DriveModelMeanSquare(float *out)
{
  if (out != NULL)
  {
    out[2] = 0.0f;
    out[1] = 0.0f;
    out[0] = 0.0f;
  }
  return false;
}

FAKE_WEAK void Board_DriveMoments(drive_moments_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
}

FAKE_WEAK void Board_DriveMomentsArm(uint32_t periods)
{
  (void)periods;
}

FAKE_WEAK bool Board_DriveOwnsCompares(void)
{
  return false;
}

FAKE_WEAK void Board_DriveParamsFromCal(void)
{
}

FAKE_WEAK const char * Board_DriveSetMode(uint8_t mode)
{
  (void)mode;
  return NULL;
}

FAKE_WEAK const char * Board_DriveSetSource(uint8_t source)
{
  (void)source;
  return NULL;
}

FAKE_WEAK void Board_DriveSetTheta(int32_t microradians)
{
  (void)microradians;
}

FAKE_WEAK const char * Board_DriveSetpoint(uint8_t id, int32_t value)
{
  (void)id;
  (void)value;
  return NULL;
}

FAKE_WEAK void Board_DriveSetpointsGet(int32_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, 10U * sizeof(*out));
  }
}

FAKE_WEAK float Board_DriveTs(void)
{
  return 0.0f;
}

FAKE_WEAK void Board_DriveWindowTake(drive_window_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
}

FAKE_WEAK uint32_t Board_HclkHz(void)
{
  return FAKE_SYSCLK_HZ / 2U;
}

FAKE_WEAK void Board_BootInit(void)
{
}

FAKE_WEAK board_identity_t Board_Identity(void)
{
  static const board_identity_t none;
  return none;
}

FAKE_WEAK void Board_ImuClock(uint32_t *kernel_hz, uint32_t *bitrate_hz)
{
  if (kernel_hz != NULL)
  {
    (void)memset(kernel_hz, 0, sizeof *kernel_hz);
  }
  if (bitrate_hz != NULL)
  {
    (void)memset(bitrate_hz, 0, sizeof *bitrate_hz);
  }
}

FAKE_WEAK uint8_t Board_ImuDrain(uint8_t limit)
{
  (void)limit;
  return (uint8_t)0;
}

FAKE_WEAK void Board_ImuFeatureAsked(uint8_t *report_id, uint32_t *interval_us, bool *pending)
{
  if (report_id != NULL)
  {
    (void)memset(report_id, 0, sizeof *report_id);
  }
  if (interval_us != NULL)
  {
    (void)memset(interval_us, 0, sizeof *interval_us);
  }
  if (pending != NULL)
  {
    (void)memset(pending, 0, sizeof *pending);
  }
}

FAKE_WEAK void Board_ImuHold(void)
{
}

FAKE_WEAK bool Board_ImuInit(void)
{
  return false;
}

FAKE_WEAK uint8_t Board_ImuPinCheck(uint8_t pin)
{
  (void)pin;
  return (uint8_t)0;
}

FAKE_WEAK bool Board_ImuProbe(uint8_t *out, uint8_t len, bool select)
{
  (void)select;
  if ((out != NULL) && (len > 0U))
  {
    (void)memset(out, 0, (size_t)len);
  }
  return true;
}

FAKE_WEAK bool Board_ImuRead(uint8_t *channel, uint8_t *cargo, uint16_t cap, uint16_t *len)
{
  (void)cap;
  if (channel != NULL)
  {
    (void)memset(channel, 0, sizeof *channel);
  }
  if (cargo != NULL)
  {
    (void)memset(cargo, 0, sizeof *cargo);
  }
  if (len != NULL)
  {
    (void)memset(len, 0, sizeof *len);
  }
  return true;
}

FAKE_WEAK bool Board_ImuReady(void)
{
  return false;
}

FAKE_WEAK void Board_ImuReset(void)
{
}

FAKE_WEAK void Board_ImuResume(void)
{
}

FAKE_WEAK bool Board_ImuSetFeature(uint8_t report_id, uint32_t interval_us)
{
  (void)report_id;
  (void)interval_us;
  return false;
}

FAKE_WEAK void Board_ImuState(board_imu_state_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
}

FAKE_WEAK bool Board_ImuWaitReady(uint32_t ms)
{
  (void)ms;
  return false;
}

FAKE_WEAK uint16_t Board_ImuWakeTest(uint16_t ms)
{
  (void)ms;
  return (uint16_t)0;
}

FAKE_WEAK bool Board_ImuWrite(uint8_t channel, const uint8_t *payload, uint16_t len)
{
  (void)channel;
  (void)payload;
  (void)len;
  return false;
}

FAKE_WEAK uint16_t Board_LogCount(void)
{
  return (uint16_t)0;
}

FAKE_WEAK uint32_t Board_LogDropped(void)
{
  return (uint32_t)0;
}

FAKE_WEAK void Board_LogEnable(uint8_t sources, uint32_t min_gap_cycles)
{
  (void)sources;
  (void)min_gap_cycles;
}

FAKE_WEAK uint8_t Board_LogSources(void)
{
  return (uint8_t)0;
}

FAKE_WEAK uint16_t Board_LogTake(board_sample_t *out, uint16_t max)
{
  (void)max;
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
  return (uint16_t)0;
}

FAKE_WEAK uint32_t Board_LogThinned(void)
{
  return (uint32_t)0;
}

FAKE_WEAK bool Board_Ntc(int32_t *raw, int32_t *centidegc)
{
  bool read = false;

  if ((raw != NULL) && (centidegc != NULL))
  {
    *raw = fake_code();
    *centidegc = FAKE_ROOM_CENTI;
    read = true;
  }
  return read;
}

FAKE_WEAK bool Board_Part(uint8_t index, board_part_t *info)
{
  (void)index;
  if (info != NULL)
  {
    (void)memset(info, 0, sizeof *info);
  }
  return true;
}

FAKE_WEAK uint8_t Board_PartCount(void)
{
  return (uint8_t)0;
}

FAKE_WEAK bool Board_Pe15(void)
{
  return false;
}

FAKE_WEAK bool Board_PhaseRaw(int32_t *u, int32_t *v, int32_t *w)
{
  if (u != NULL)
  {
    (void)memset(u, 0, sizeof *u);
  }
  if (v != NULL)
  {
    (void)memset(v, 0, sizeof *v);
  }
  if (w != NULL)
  {
    (void)memset(w, 0, sizeof *w);
  }
  return true;
}

FAKE_WEAK bool Board_PowerAcquire(board_rail_t rail, board_user_t user)
{
  bool held = false;

  if ((rail < BOARD_RAIL_COUNT) && (user < BOARD_USER_COUNT))
  {
    s.users |= (uint8_t)(1U << (uint8_t)user);
    held = true;
  }
  return held;
}

FAKE_WEAK bool Board_PowerRelease(board_rail_t rail, board_user_t user)
{
  bool known = false;

  if ((rail < BOARD_RAIL_COUNT) && (user < BOARD_USER_COUNT))
  {
    s.users &= (uint8_t)~(1U << (uint8_t)user);
    known = true;
  }
  return known;
}

FAKE_WEAK void Board_PowerReleaseAll(void)
{
  s.users = 0U;
}

FAKE_WEAK bool Board_PowerState(board_rail_t rail, board_rail_state_t *out)
{
  bool known = false;

  if ((rail < BOARD_RAIL_COUNT) && (out != NULL))
  {
    (void)memset(out, 0, sizeof *out);
    out->on    = s.users != 0U;
    out->users = s.users;
    for (uint8_t bits = s.users; bits != 0U; bits &= (uint8_t)(bits - 1U))
    {
      out->count++;
    }
    known = true;
  }
  return known;
}

FAKE_WEAK bool Board_PwmClearFault(void)
{
  return false;
}

FAKE_WEAK uint8_t Board_PwmDeadTimeFloor(void)
{
  return (uint8_t)0;
}

FAKE_WEAK uint32_t Board_PwmDeadTimeNs(void)
{
  return (uint32_t)0;
}

FAKE_WEAK int8_t Board_PwmDeadTimeSkew(void)
{
  return (int8_t)0;
}

FAKE_WEAK void Board_PwmDisable(void)
{
  s.pwm_enabled = false;
}

FAKE_WEAK void Board_PwmDutyRequested(uint32_t *ticks_q16)
{
  if (ticks_q16 != NULL)
  {
    (void)memset(ticks_q16, 0, 3U * sizeof(*ticks_q16));
  }
}

FAKE_WEAK bool Board_PwmEnable(void)
{
  s.pwm_enabled = true;
  return true;
}

FAKE_WEAK uint8_t Board_PwmGateShorts(void)
{
  return (uint8_t)0;
}

FAKE_WEAK bool Board_PwmIsEnabled(void)
{
  return s.pwm_enabled;
}

FAKE_WEAK uint32_t Board_PwmPeriodsLeft(void)
{
  return (uint32_t)0;
}

FAKE_WEAK const char * Board_PwmSetAllCounted(const uint16_t *ticks, uint32_t periods)
{
  (void)ticks;
  (void)periods;
  return NULL;
}

FAKE_WEAK const char * Board_PwmSetAllFine(const uint32_t *ticks_q16)
{
  (void)ticks_q16;
  return NULL;
}

FAKE_WEAK const char * Board_PwmSetAlternate(const uint16_t *a, const uint16_t *b,
                                              uint32_t periods)
{
  (void)a;
  (void)b;
  (void)periods;
  return NULL;
}

FAKE_WEAK bool Board_PwmSetBreakBypass(bool on)
{
  (void)on;
  return false;
}

FAKE_WEAK const char * Board_PwmSetDeadTime(uint32_t ns)
{
  (void)ns;
  return NULL;
}

FAKE_WEAK const char * Board_PwmSetDeadTimeSkew(int8_t counts)
{
  (void)counts;
  return NULL;
}

FAKE_WEAK void Board_PwmState(board_pwm_state_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
    out->ready   = true;
    out->enabled = s.pwm_enabled;
    out->period  = FAKE_PWM_PERIOD;
  }
}

FAKE_WEAK void Board_RequestConsoleMode(void)
{
}

FAKE_WEAK uint8_t Board_SelfTest(board_check_t *out, uint8_t capacity)
{
  (void)capacity;
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
  return (uint8_t)0;
}

FAKE_WEAK void Board_StoKeepalive(void)
{
}

FAKE_WEAK void Board_StoKeepaliveReset(void)
{
}

FAKE_WEAK void Board_StoIdle(void)
{
}

FAKE_WEAK bool Board_SyncIrq(void)
{
  return false;
}

FAKE_WEAK void Board_StoState(board_sto_state_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
    out->afe_on = s.users != 0U;
  }
}

FAKE_WEAK const char * Board_SyncArm(void)
{
  return NULL;
}

FAKE_WEAK bool Board_SyncArmed(void)
{
  return false;
}

FAKE_WEAK void Board_SyncDisarm(void)
{
}

FAKE_WEAK bool Board_SyncSetTrigger(uint16_t ticks)
{
  (void)ticks;
  return false;
}

FAKE_WEAK void Board_SyncState(board_sync_state_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
}

FAKE_WEAK uint16_t Board_SyncTrigger(void)
{
  return (uint16_t)0;
}

FAKE_WEAK uint32_t Board_SysClkHz(void)
{
  return FAKE_SYSCLK_HZ;
}

FAKE_WEAK uint8_t Board_SysClkSource(void)
{
  return (uint8_t)0;
}

FAKE_WEAK void Board_Uid(uint8_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, 12U);         /* three words off UID_BASE */
  }
}

FAKE_WEAK bool testrig_gate(uint32_t key, bool open)
{
  (void)key;
  (void)open;
  return false;
}

FAKE_WEAK bool testrig_open(void)
{
  return false;
}

FAKE_WEAK bool testrig_pin_allowed(char port, uint8_t pin)
{
  (void)port;
  (void)pin;
  return false;
}

FAKE_WEAK bool testrig_pin_mode(char port, uint8_t pin, uint8_t mode, uint8_t pull)
{
  (void)port;
  (void)pin;
  (void)mode;
  (void)pull;
  return false;
}

FAKE_WEAK bool testrig_pin_read(char port, uint8_t pin, bool *level)
{
  (void)port;
  (void)pin;
  if (level != NULL)
  {
    (void)memset(level, 0, sizeof *level);
  }
  return true;
}

FAKE_WEAK bool testrig_pin_write(char port, uint8_t pin, bool level)
{
  (void)port;
  (void)pin;
  (void)level;
  return false;
}

FAKE_WEAK bool testrig_port_read(char port, uint16_t *value)
{
  (void)port;
  if (value != NULL)
  {
    (void)memset(value, 0, sizeof *value);
  }
  return true;
}

FAKE_WEAK bool testrig_port_write(char port, uint16_t mask, uint16_t value)
{
  (void)port;
  (void)mask;
  (void)value;
  return false;
}

/* What board_thermal.c reads besides: the MCU die at room, no angle sensor fitted, no
   current, the PWM idle at its period, no synchronous sample, the drive's derating as set. */
FAKE_WEAK bool Board_McuDie(int32_t *raw, int32_t *centidegc)
{
  bool read = false;

  if ((raw != NULL) && (centidegc != NULL))
  {
    *raw = fake_code();
    *centidegc = FAKE_ROOM_CENTI;
    read = true;
  }
  return read;
}

FAKE_WEAK bool Board_AngleDie(int32_t *centidegc)
{
  (void)centidegc;
  return false;
}

FAKE_WEAK float Board_PhaseAmps(uint8_t leg, int32_t centred)
{
  (void)leg;
  (void)centred;
  return 0.0f;
}

FAKE_WEAK uint32_t Board_PwmPeriod(void)
{
  return FAKE_PWM_PERIOD;
}

FAKE_WEAK uint16_t Board_PwmGetDuty(uint8_t phase)
{
  (void)phase;
  return 0U;
}

FAKE_WEAK void Board_SyncLatest(board_sync_sample_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
}

FAKE_WEAK bool Board_SyncMeanSquare(float *out)
{
  (void)out;
  return false;
}

FAKE_WEAK void Board_DriveDerate(float factor)
{
  s.derate = factor;
  s.derated = true;
}

FAKE_WEAK float Board_DriveDerating(void)
{
  return s.derated ? s.derate : 1.0f;
}

/* No drive, no clamp: the hold is reported, the factor the throttle's alone. */
FAKE_WEAK float Board_DriveClamp(void)
{
  return 0.0f;
}

FAKE_WEAK void Board_DriveSetWep(float gamma_wep)
{
  (void)gamma_wep;
}

FAKE_WEAK float Board_DriveWep(void)
{
  return 0.0f;
}

FAKE_WEAK void Board_DriveSetPcbTemp(float t_pcb_c)
{
  (void)t_pcb_c;
}

FAKE_WEAK bool Board_PwmSetPeriod(uint16_t arr)
{
  (void)arr;
  return true;
}

/* What board_daq.c reads besides: no timer, so no injected sequence; the H7's eight
   sampling times; no drivable pin. */
FAKE_WEAK bool Board_AdcInjected(uint8_t index)
{
  (void)index;
  return false;
}

FAKE_WEAK int32_t Board_AdcInjectedSlot(uint8_t index, const board_sync_sample_t *sample)
{
  (void)index;
  (void)sample;
  return 0;
}

FAKE_WEAK bool Board_AdcSetSampleTime(uint8_t index)
{
  return index < 8U;
}

FAKE_WEAK uint32_t Board_DigitalMask(void)
{
  return 0U;
}

/* Zero and span are board_adc.c's: they read the ADC. Zero takes the code as the offset;
   nothing the fake reads is a current or a voltage, so no span factor exists. */
FAKE_WEAK bool Board_CalZero(uint8_t index, int32_t *measured)
{
  int32_t offset = 0;
  int32_t gain = 0;
  bool    zeroed = false;

  if ((measured != NULL) && Board_CalChannel(index, &offset, &gain))
  {
    *measured = fake_code();
    zeroed = Board_CalSetChannel(index, *measured, gain);
  }
  return zeroed;
}

FAKE_WEAK bool Board_CalSpan(uint8_t index, int32_t reference, int32_t *measured)
{
  (void)index;
  (void)reference;
  if (measured != NULL)
  {
    *measured = 0;
  }
  return false;
}
