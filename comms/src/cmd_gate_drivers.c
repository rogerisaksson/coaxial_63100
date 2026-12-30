/** cmd_gate_drivers.c - Device 4: the gate drivers. */
#include "cmd.h"
#include "board.h"
#include "board_units.h"
#include "wire.h"

static void gate_drivers_tails(wr_t *out, const board_pwm_state_t *pwm,
                               const board_sync_state_t *sync, const board_sto_state_t *sto)
{
  /* Appended, not squeezed into the first byte: that one is full, and moving
     any offset would break every decoder for one bit. */
  wr_u8(out, pwm->bypassed ? 0x01U : 0x00U);
  /* What was asked for, beside what the register holds this period. */
  uint32_t wanted[BOARD_PWM_PHASES];
  Board_PwmDutyRequested(wanted);
  for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
  {
    wr_u32(out, wanted[i]);
  }

  /* The six gate signals as one instant, and the counter beside them. */
  wr_u8(out, pwm->pins);
  wr_u16(out, pwm->at);

  /* The dead time in nanoseconds beside the raw DTG above, its skew, and the
     smallest DTG this timer clock allows. */
  wr_u32(out, Board_PwmDeadTimeNs());
  wr_i8(out, Board_PwmDeadTimeSkew());
  wr_u8(out, Board_PwmDeadTimeFloor());

  /* Which legs have their two gate pins on one node - bit 0 U, 1 V, 2 W. */
  wr_u8(out, Board_PwmGateShorts());

  /* The DC link as the injected sequence read it beside the triple - rank 2
     on ADC3, raw single-ended - appended at MINOR 2. */
  wr_u32(out, sync->latest.dcbus);
  wr_u32(out, sync->latest.ntc);

  /* Periods left of a counted hold - appended at MINOR 8. */
  wr_u32(out, Board_PwmPeriodsLeft());

  /* PE15, the STO chain's FAULTOUT, and +15V7, the drivers' supply - appended at MINOR 23;
     INT32_MIN unread, the current loop holding the converters. */
  wr_u8(out, sto->nfault ? 0x01U : 0x00U);
  wr_i32(out, sto->supply_ok ? sto->supply_millivolts : INT32_MIN);

  /* The lease ran out (op 11), sticky until stated or armed again - appended at MINOR 38. */
  wr_u8(out, pwm->lapsed ? 0x01U : 0x00U);
}

/** op 0 - the gate drivers, the triple and the STO chain, one sample. */
static cmd_status_t h_gate_drivers_state(wr_t *out)
{
  board_pwm_state_t pwm;
  board_sync_state_t sync;
  board_sto_state_t sto;

  Board_PwmState(&pwm);
  Board_SyncState(&sync);
  Board_StoState(&sto);

  wr_u8(out, (uint8_t)((pwm.ready    ? 0x01U : 0U)
                     | (pwm.enabled  ? 0x02U : 0U)
                     | (pwm.fault    ? 0x04U : 0U)
                     | (sync.ready   ? 0x08U : 0U)
                     | (sync.armed   ? 0x10U : 0U)
                     | (sto.afe_on   ? 0x20U : 0U)
                     | (sto.pilot_ok ? 0x40U : 0U)
                     | (sto.level_ok ? 0x80U : 0U)));
  wr_u16(out, (uint16_t)pwm.period);
  wr_u8(out, pwm.deadtime);
  for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
  {
    wr_u16(out, pwm.duty[i]);
  }
  wr_u16(out, sync.trigger);
  for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
  {
    wr_i16(out, sync.latest.phase[i]);
  }
  wr_u16(out, sync.latest.at);
  wr_u32(out, sync.updates);
  wr_u32(out, sync.overruns);
  wr_u32(out, sto.keepalive);
  wr_u32(out, sto.worst_gap);
  wr_i32(out, sto.pilot_raw);
  wr_i32(out, sto.pilot_microvolts);
  wr_i32(out, sto.level_raw);
  wr_i32(out, sto.level_microvolts);
  gate_drivers_tails(out, &pwm, &sync, &sto);

  return wr_ok(out) ? CMD_OK : CMD_ERR_DEVICE;
}

/** The master output laid `on` or off: NULL, or the reason. */
static const char *pwm_laid(bool on)
{
  const char *refusal = NULL;

  if (on)
  {
    refusal = Board_PwmEnable()
                ? NULL
                : "the gate drivers would not enable - a latched break outranks "
                  "the request, and clearing it does not help while nFAULT "
                  "is low; bypass the break for bench work";
  }
  else
  {
    Board_PwmDisable();
  }
  return refusal;
}

/** op 1 - master output enable. Enabling always arms at zero duty. */
static cmd_status_t h_gate_drivers_pwm(rd_t *in, wr_t *out)
{
  const uint8_t on = rd_u8(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    wr_took(out, pwm_laid(on != 0U));
    st = CMD_OK;
  }
  return st;
}

/** op 2 - all three compares, or none. */
static cmd_status_t h_gate_drivers_duty(rd_t *in, wr_t *out)
{
  uint16_t ticks[BOARD_PWM_PHASES];
  uint32_t periods = 0U;
  cmd_status_t st = CMD_ERR_LENGTH;

  for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
  {
    ticks[i] = rd_u16(in);
  }
  if (rd_left(in) != 0U)
  {
    periods = rd_u32(in);
  }
  if (rd_ok(in))
  {
    cmd_took_motion(out, Board_PwmSetAllCounted(ticks, periods));
    st = CMD_OK;
  }
  return st;
}

/** op 10 - two triples, A one period and B the next, swapped by TIM1's
    update interrupt for as long as they stand, or `periods` of them. */
static cmd_status_t h_gate_drivers_alternate(rd_t *in, wr_t *out)
{
  uint16_t a[BOARD_PWM_PHASES];
  uint16_t b[BOARD_PWM_PHASES];
  uint32_t periods = 0U;
  cmd_status_t st = CMD_ERR_LENGTH;

  for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
  {
    a[i] = rd_u16(in);
  }
  for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
  {
    b[i] = rd_u16(in);
  }
  if (rd_left(in) != 0U)
  {
    periods = rd_u32(in);
  }
  if (rd_ok(in))
  {
    cmd_took_motion(out, Board_PwmSetAlternate(a, b, periods));
    st = CMD_OK;
  }
  return st;
}

/** op 8 - all three compares in ticks Q16.16, dithered. */
static cmd_status_t h_gate_drivers_duty_fine(rd_t *in, wr_t *out)
{
  uint32_t ticks[BOARD_PWM_PHASES];
  cmd_status_t st = CMD_ERR_LENGTH;

  for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
  {
    ticks[i] = rd_u32(in);
  }
  if (rd_ok(in))
  {
    cmd_took_motion(out, Board_PwmSetAllFine(ticks));
    st = CMD_OK;
  }
  return st;
}

/** op 11 - the lease, ms: an armed stage stays armed only on a motion write within it, or while committed
    rows or a counted hold play; past it the session drops and op 0's `lapsed` holds. */
static cmd_status_t h_gate_drivers_lease(rd_t *in, wr_t *out)
{
  const uint32_t ms = rd_u32(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    wr_took(out, Board_PwmSetLease(ms));
    st = CMD_OK;
  }
  return st;
}

#if defined(CMD_TEST_OPS)
/** op 12, a test build's alone - main() held `ms`, its polls and the keepalive's renewal with it, the
    interrupts and the DMA running on: past the burst the STO chain drops the stage by itself. */
static cmd_status_t h_gate_drivers_stall(rd_t *in, wr_t *out)
{
  const uint8_t ms = rd_u8(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    /* A cycle at least each turn: the cycles held bound the turns. */
    const uint32_t cycles = (uint32_t)ms * (Board_SysClkHz() / MS_PER_S);
    const uint32_t from = Board_Cycles();
    uint32_t turns = 0U;
    bool held = (cycles != 0U);

    while (held)
    {
      turns++;
      held = (turns < cycles) && ((uint32_t)(Board_Cycles() - from) < cycles);
    }
    wr_took(out, NULL);
    st = CMD_OK;
  }
  return st;
}
#endif

/** op 3 - start or stop latching the injected triple. */
static cmd_status_t h_gate_drivers_sync(rd_t *in, wr_t *out)
{
  const uint8_t on = rd_u8(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    wr_took(out, (on != 0U) ? Board_SyncArm() : Board_SyncDisarm());
    st = CMD_OK;
  }
  return st;
}

/** op 4 - move the sample point. */
static cmd_status_t h_gate_drivers_trigger(rd_t *in, wr_t *out)
{
  const uint16_t ticks = rd_u16(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    (void)Board_SyncSetTrigger(ticks);
    wr_u16(out, Board_SyncTrigger());
    st = CMD_OK;
  }
  return st;
}

/** op 7 - forget the worst keepalive gap, so a run is measured on its own. */
static cmd_status_t h_gate_drivers_gap_reset(wr_t *out)
{
  Board_StoKeepaliveReset();
  wr_u8(out, 1U);
  return CMD_OK;
}

/** op 6 - disconnect the break input, for bench work. */
static cmd_status_t h_gate_drivers_bypass(rd_t *in, wr_t *out)
{
  const uint8_t on = rd_u8(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    wr_u8(out, Board_PwmSetBreakBypass(on != 0U) ? 1U : 0U);
    st = CMD_OK;
  }
  return st;
}

/** op 5 - clear the break latch. Does not re-arm; the caller asks again. */
static cmd_status_t h_gate_drivers_clear(wr_t *out)
{
  wr_u8(out, Board_PwmClearFault() ? 1U : 0U);
  return CMD_OK;
}

/** The dead time and its skew laid, both or neither: NULL, or the reason and the ones before them back. */
static const char *deadtime_laid(uint32_t ns, int8_t skew)
{
  const uint32_t prev_ns = Board_PwmDeadTimeNs();
  const int8_t prev_skew = Board_PwmDeadTimeSkew();

  /* Skew to zero first: the new dead time is checked against the skew that
     will be in force, not the one being replaced. */
  (void)Board_PwmSetDeadTimeSkew(0);

  const char *refusal = Board_PwmSetDeadTime(ns);

  refusal = (refusal == NULL) ? Board_PwmSetDeadTimeSkew(skew) : refusal;
  if (refusal != NULL)
  {
    (void)Board_PwmSetDeadTimeSkew(0);
    (void)Board_PwmSetDeadTime(prev_ns);
    (void)Board_PwmSetDeadTimeSkew(prev_skew);
  }
  return refusal;
}

/** op 9 - the dead time, in nanoseconds, and its skew in DTG counts. */
static cmd_status_t h_gate_drivers_deadtime(rd_t *in, wr_t *out)
{
  const uint32_t ns = rd_u32(in);
  const int8_t skew = rd_i8(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    wr_took(out, deadtime_laid(ns, skew));
    wr_u32(out, Board_PwmDeadTimeNs());
    wr_i8(out, Board_PwmDeadTimeSkew());
    wr_u8(out, Board_PwmDeadTimeFloor());
    st = CMD_OK;
  }
  return st;
}

cmd_status_t cmd_gate_drivers_op(uint8_t op, rd_t *in, wr_t *out)
{
  cmd_status_t answer;

  switch (op)
  {
    case GATEDRIVERS_OP_STATE:     answer = h_gate_drivers_state(out);         break;
    case GATEDRIVERS_OP_PWM:       answer = h_gate_drivers_pwm(in, out);       break;
    case GATEDRIVERS_OP_DUTY:      answer = h_gate_drivers_duty(in, out);      break;
    case GATEDRIVERS_OP_SYNC:      answer = h_gate_drivers_sync(in, out);      break;
    case GATEDRIVERS_OP_TRIGGER:   answer = h_gate_drivers_trigger(in, out);   break;
    case GATEDRIVERS_OP_CLEAR:     answer = h_gate_drivers_clear(out);         break;
    case GATEDRIVERS_OP_BYPASS:    answer = h_gate_drivers_bypass(in, out);    break;
    case GATEDRIVERS_OP_GAP_RESET: answer = h_gate_drivers_gap_reset(out);     break;
    case GATEDRIVERS_OP_DUTY_FINE: answer = h_gate_drivers_duty_fine(in, out); break;
    case GATEDRIVERS_OP_DEADTIME:  answer = h_gate_drivers_deadtime(in, out);  break;
    case GATEDRIVERS_OP_ALTERNATE: answer = h_gate_drivers_alternate(in, out); break;
    case GATEDRIVERS_OP_LEASE:     answer = h_gate_drivers_lease(in, out);     break;
#if defined(CMD_TEST_OPS)
    case GATEDRIVERS_OP_STALL:     answer = h_gate_drivers_stall(in, out);     break;
#endif
    default:                       answer = CMD_ERR_VALUE;                     break;
  }
  return answer;
}
