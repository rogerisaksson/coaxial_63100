/** board_pwm.c - TIM1 gate drivers: duty in, gates out, interlocks. */
#include "board_pwm_internal.h"
#include "board_hw.h"

#include <stddef.h>

board_pwm_internal_t board_pwm_s;

/* RCR 0 again: every overflow and underflow, from the next update. */
void board_pwm_leave_direct(void)
{
  TIM1->RCR = 0U;
  board_pwm_s.direct = false;
  board_pwm_s.to_direct = false;
}

void board_pwm_enter(board_pwm_stage_t stage)
{
  if ((board_pwm_s.stage == STAGE_DRIVEN) && (stage != STAGE_DRIVEN))
  {
    board_pwm_leave_direct();
  }
  board_pwm_s.countdown = 0U;
  board_pwm_s.next_pending = false;
  board_pwm_s.landed = false;
  board_pwm_s.stage = stage;
}

/* Every compare at zero, and every duty with it. */
static void zero_compares(void)
{
  TIM1->CCR1 = 0U;
  TIM1->CCR2 = 0U;
  TIM1->CCR3 = 0U;
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.duty[phase] = 0U;
  }
}

/* Whether the update has work: a skew to lay, a count to run out, a fraction or a second triple to write, the drive's
   triples to land. Worked out here alone: told by each writer in turn, a dead time set as a counted hold ran turned the
   interrupt off under it, and the hold stood for good. */
static bool update_wanted(void)
{
  const board_pwm_stage_t by = board_pwm_s.stage;

  return (by != STAGE_OFF)
         && ((board_pwm_s.skew != 0U) || (board_pwm_s.countdown != 0U) || (by == STAGE_DITHERED)
             || (by == STAGE_ALTERNATED) || ((by == STAGE_DRIVEN) && !board_pwm_s.direct));
}

/* TIM1_UP_IRQn stays enabled in the NVIC from Board_PwmInit. */
void board_pwm_update_irq(void)
{
  if (!update_wanted())
  {
    TIM1->DIER &= ~TIM_DIER_UIE;
  }
  else if ((TIM1->DIER & TIM_DIER_UIE) == 0U)
  {
    /* On from off: the updates that came meanwhile are none of this one's. */
    TIM1->SR = ~TIM_SR_UIF;
    TIM1->DIER |= TIM_DIER_UIE;
  }
  else
  {
    /* On already. */
  }
}

/* The outputs on the compares again, the bridge switching. */
static void follow_compares(void)
{
  const uint32_t masked = Board_IrqHold();
  if (board_pwm_s.open)
  {
    TIM1->CCER |= CCER_OUTPUTS;
    board_pwm_s.open = false;
  }
  Board_IrqRelease(masked);
}

bool Board_PwmReady(void)
{
  bool ready = true;

  /* Clocked, and counting over a period somebody chose. */
  if (board_pwm_s.arr != 0U)
  {
    /* The period known already. */
  }
  else if (((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) == 0U) || (TIM1->ARR == 0U))
  {
    ready = false;
  }
  else
  {
    board_pwm_s.arr = TIM1->ARR;
  }
  return ready;
}

uint32_t Board_PwmPeriod(void)
{
  return Board_PwmReady() ? (board_pwm_s.arr + 1U) : 0U;
}

bool Board_PwmSetPeriod(uint16_t arr)
{
  bool set = false;

  if (Board_PwmReady() && (arr >= 64U))
  {
    board_pwm_s.arr = (uint32_t)arr;
    TIM1->ARR = (uint32_t)arr;
    set = true;
  }
  return set;
}

bool Board_PwmFault(void)
{
  /* The break flag latches. */
  return Board_PwmReady() && ((TIM1->SR & TIM_SR_BIF) != 0U);
}

void Board_PwmSessionDrop(void)
{
  (void)Board_PwmSetBreakBypass(false);
  Board_PwmDisable();
}

void Board_PwmDisable(void)
{
  /* The one operation that must work whatever else is true. */
  const uint32_t masked = Board_IrqHold();

  if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U)
  {
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    board_pwm_enter(STAGE_OFF);
    board_pwm_update_irq();
    zero_compares();
  }
  Board_IrqRelease(masked);
}

/* The break bypassed or back on TIM1. Clearing the latch is not enough: with BKE set and PE15 low the break is a level,
   so the hardware holds MOE clear and software cannot set it. */
static void break_laid(bool bypassed)
{
  if (bypassed)
  {
    TIM1->BDTR &= ~TIM_BDTR_BKE;
    TIM1->SR = ~TIM_SR_BIF;
  }
  else
  {
    TIM1->BDTR |= TIM_BDTR_BKE;
  }
}

bool Board_PwmSetBreakBypass(bool on)
{
  bool set = false;

  /* The break is put back at any time, and taken from no stage armed on it: it is what drops one on a fault. Asked
     again of a stage armed without it, nothing is taken. */
  if (Board_PwmReady() && (!on || !Board_PwmIsEnabled() || Board_PwmBreakBypassed()))
  {
    const uint32_t masked = Board_IrqHold();

    break_laid(on);
    Board_IrqRelease(masked);
    set = true;
  }
  return set;
}

bool Board_PwmBreakBypassed(void)
{
  return Board_PwmReady() && ((TIM1->BDTR & TIM_BDTR_BKE) == 0U);
}

bool Board_PwmClearFault(void)
{
  bool cleared = false;

  if (Board_PwmReady())
  {
    /* Clearing the latch does not re-enable anything: the caller has to arm
       again, deliberately, after it has decided the fault is gone. */
    TIM1->SR = ~TIM_SR_BIF;
    cleared = true;
  }
  return cleared;
}

static bool arm_stage(void)
{
  /* Armed at zero, always. A break clears MOE alone: what the stage it dropped was writing - a dither, an alternate,
     a counted hold - goes before it is armed again, or the next update puts the old duty on the gates unasked. */
  Board_PwmDisable();
  const uint32_t masked = Board_IrqHold();

  board_pwm_enter(STAGE_HELD);
  follow_compares();
  TIM1->BDTR |= TIM_BDTR_MOE;
  const bool armed = (TIM1->BDTR & TIM_BDTR_MOE) != 0U;

  if (!armed)
  {
    board_pwm_enter(STAGE_OFF);
  }
  Board_IrqRelease(masked);
  /* Armed, a lease begins: the last one's lapse forgotten. */
  board_pwm_s.lapsed = armed ? false : board_pwm_s.lapsed;
  return armed;
}

bool Board_PwmEnable(void)
{
  bool armed = Board_PwmIsEnabled();

  /* A latched break outranks any request. One armed already keeps what it drives: asked twice it is asked once. */
  if (!armed && Board_PwmReady() && (((TIM1->SR & TIM_SR_BIF) == 0U) || Board_PwmBreakBypassed()))
  {
    armed = arm_stage();
  }
  if (armed)
  {
    board_pwm_s.renewed = true;
  }
  return armed;
}

const char *Board_PwmSetLease(uint32_t ms)
{
  const char *why = NULL;

  if ((ms == 0U) || (ms > BOARD_POWER_HOST_QUIET_MS))
  {
    why = "a lease is 1 ms up to the host deadman's, BOARD_POWER_HOST_QUIET_MS - none, or a longer one, "
          "would leave a stage armed past the host that moved the motor";
  }
  else
  {
    board_pwm_s.lease_ms = ms;
    board_pwm_s.lapsed = false;
    board_pwm_s.renewed = true;
  }
  return why;
}

void Board_PwmRenew(void)
{
  board_pwm_s.renewed = true;
}

/* Whether the stage is moving with no write due: a counted hold, or committed rows playing on the board's loop -
   a row the loop's ticks are taking, not one on a loop that does not tick. */
static bool lease_playing(void)
{
  board_ctrl_state_t loop;

  Board_CtrlState(&loop);
  return (board_pwm_s.countdown != 0U) || loop.playing;
}

/* What a lease does at a poll: there is none, one begins - anew, too -, one runs on, or it lapses. */
typedef enum
{
  LEASE_NONE = 0,
  LEASE_BEGINS,
  LEASE_RUNS,
  LEASE_LAPSES
} lease_move_t;

/* The move of the lease at `now`, its host's word that it is renewed taken. A lease is an armed stage's: let go or dropped
   by its break, none runs on to lapse - and to put back the break its host has bypassed since. Past its time it begins
   anew while the stage moves with no write due, and lapses with no motion within it. */
static lease_move_t lease_moved(bool armed, bool renewed, uint32_t now)
{
  const uint32_t lease = (board_pwm_s.lease_ms != 0U) ? board_pwm_s.lease_ms : BOARD_PWM_LEASE_MS;
  lease_move_t   move = LEASE_NONE;

  if (armed && renewed)
  {
    move = LEASE_BEGINS;
  }
  else if (armed && board_pwm_s.leased && ((uint32_t)(now - board_pwm_s.leased_at) < lease))
  {
    move = LEASE_RUNS;
  }
  else if (armed && board_pwm_s.leased)
  {
    move = lease_playing() ? LEASE_BEGINS : LEASE_LAPSES;
  }
  else
  {
    /* No stage armed, or no lease begun on it. */
  }
  return move;
}

void Board_PwmLeasePoll(uint32_t now)
{
  const bool         armed = Board_PwmIsEnabled();
  const bool         renewed = board_pwm_s.renewed;
  const lease_move_t move = lease_moved(armed, renewed, now);

  if (!armed && (board_pwm_s.stage != STAGE_OFF))
  {
    /* A break cleared MOE alone: what the stage it dropped was writing goes with it here. */
    Board_PwmDisable();
  }
  if (renewed)
  {
    board_pwm_s.renewed = false;          /* taken; one told meanwhile stands for the next poll */
  }
  board_pwm_s.leased = (move == LEASE_BEGINS) || (move == LEASE_RUNS);
  board_pwm_s.leased_at = (move == LEASE_BEGINS) ? now : board_pwm_s.leased_at;
  if (move == LEASE_LAPSES)
  {
    /* No motion within the lease: the session's footprint goes as a silent host's does. */
    board_pwm_s.lapsed = true;
    Board_PwmSessionDrop();
  }
}

bool Board_PwmIsEnabled(void)
{
  return (board_pwm_s.stage != STAGE_OFF) && Board_PwmReady() && ((TIM1->BDTR & TIM_BDTR_MOE) != 0U);
}

#define TICKS_Q16      16U        /* a fine duty's bits under the point */
#define TICKS_Q16_PART 0xFFFFU

void Board_PwmDitherStep(void)
{
  /* First-order sigma-delta on the compare register, once per PWM period. */
  if (board_pwm_s.stage == STAGE_DITHERED)
  {
    const uint32_t most = TIM1->ARR;

    for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
    {
      const uint32_t owed = board_pwm_s.residue[phase] + (board_pwm_s.want_q16[phase] & TICKS_Q16_PART);
      const uint32_t ticks = (board_pwm_s.want_q16[phase] >> TICKS_Q16) + (owed >> TICKS_Q16);

      board_pwm_s.residue[phase] = owed & TICKS_Q16_PART;
      board_pwm_s.duty[phase] = (uint16_t)((ticks > most) ? most : ticks);
    }

    TIM1->CCR1 = board_pwm_s.duty[0];
    TIM1->CCR2 = board_pwm_s.duty[1];
    TIM1->CCR3 = board_pwm_s.duty[2];
  }
}

/* Why no duty may be written now, or NULL: the stage off (a latched break
   included), or the drive holding the compares. */
static const char *compares_refused(void)
{
  const char *why = NULL;

  if (!Board_PwmIsEnabled())
  {
    why = "the gate drivers are not enabled - enable it first, and clear or "
          "bypass the break if one is latched";
  }
  else if (board_pwm_s.stage == STAGE_DRIVEN)
  {
    why = "the drive holds the compares - set drive mode 0 (off) first, "
          "and it lets go";
  }
  else
  {
    /* The compares are the host's to write. */
  }
  return why;
}

const char *Board_PwmSetAllFine(const uint32_t *ticks_q16)
{
  /* Ticks in Q16.16 rather than a percentage: the board does no division and
     the caller keeps whatever precision it had. */
  const char *why = (ticks_q16 == NULL) ? "no duties given - pass three" : compares_refused();

  const uint32_t limit = (why == NULL) ? ((uint32_t)TIM1->ARR << TICKS_Q16) : 0U;

  /* All three or none: a half update runs one cycle with two phases from
     this call and one from the last. */
  for (uint8_t phase = 0U; (why == NULL) && (phase < BOARD_PWM_PHASES); phase++)
  {
    why = (ticks_q16[phase] > limit) ? "a duty is past ARR - the largest is period minus one, which "
                                       "the state reports"
                                     : NULL;
  }
  if (why == NULL)
  {
    const uint32_t masked = Board_IrqHold();
    for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
    {
      board_pwm_s.want_q16[phase] = ticks_q16[phase];
      board_pwm_s.residue[phase] = 0U;
    }
    board_pwm_enter(STAGE_DITHERED);

    /* Turned on with the first fractional duty and off again with the next
       whole one. */
    board_pwm_update_irq();
    follow_compares();
    Board_IrqRelease(masked);
  }
  return why;
}

void Board_PwmDutyRequested(uint32_t *ticks_q16)
{
  if (ticks_q16 != NULL)
  {
    for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
    {
      ticks_q16[phase] = board_pwm_s.want_q16[phase];
    }
  }
}

/* The triple written whole, after the checks: held `periods`, 0 for ever. */
static void write_counted(const uint16_t *ticks, uint32_t periods)
{
  /* Whole ticks, so the dither has nothing to carry and stops moving the
     register out from under this. */
  const uint32_t masked = Board_IrqHold();
  board_pwm_enter(STAGE_HELD);
  board_pwm_s.countdown = periods;
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.want_q16[phase] = (uint32_t)ticks[phase] << 16;
    board_pwm_s.residue[phase] = 0U;
    board_pwm_s.duty[phase] = ticks[phase];
  }

  /* One update event applies all three, so the gate drivers never run a
     cycle with two phases from this call and one from the last. */
  TIM1->CCR1 = ticks[0];
  TIM1->CCR2 = ticks[1];
  TIM1->CCR3 = ticks[2];
  board_pwm_update_irq();
  follow_compares();
  Board_IrqRelease(masked);
}

static const char *pwm_set_all_counted(const uint16_t *ticks, uint32_t periods)
{
  const char *why = (ticks == NULL) ? "no duties given - pass three" : compares_refused();

  for (uint8_t phase = 0U; (phase < BOARD_PWM_PHASES) && (why == NULL); phase++)
  {
    if (ticks[phase] > TIM1->ARR)
    {
      /* All three or none: a half update runs one cycle with two phases from
         this call and one from the last. */
      why = "a duty is past ARR - the largest is period minus one, which "
            "the state reports";
    }
  }
  if (why == NULL)
  {
    write_counted(ticks, periods);
  }
  return why;
}

const char *Board_PwmSetAll(const uint16_t *ticks)
{
  return pwm_set_all_counted(ticks, 0U);
}

const char *Board_PwmSetAllCounted(const uint16_t *ticks, uint32_t periods)
{
  /* The same triple, held for exactly `periods` PWM periods and then zeroed
     by the update interrupt. */
  return pwm_set_all_counted(ticks, periods);
}

uint32_t Board_PwmPeriodsLeft(void)
{
  return board_pwm_s.countdown;
}

/* The two triples taken whole, A in the compares: held `periods`, 0 for ever. */
static void write_alternate(const uint16_t *a, const uint16_t *b, uint32_t periods)
{
  /* The interrupt owns the compares from here: the dither is off, A is in
     the registers now and B is what the next overflow writes - counted down
     with the train, so the count starts with its first period. */
  const uint32_t masked = Board_IrqHold();
  board_pwm_enter(STAGE_ALTERNATED);
  board_pwm_s.countdown = periods;
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.alt[0][phase] = a[phase];
    board_pwm_s.alt[1][phase] = b[phase];
    board_pwm_s.want_q16[phase] = (uint32_t)a[phase] << 16;
    board_pwm_s.residue[phase] = 0U;
    board_pwm_s.duty[phase] = a[phase];
  }
  TIM1->CCR1 = a[0];
  TIM1->CCR2 = a[1];
  TIM1->CCR3 = a[2];
  board_pwm_s.alt_next = 1U;
  board_pwm_update_irq();
  follow_compares();
  Board_IrqRelease(masked);
}

const char *Board_PwmSetAlternate(const uint16_t *a, const uint16_t *b, uint32_t periods)
{
  const char *why = ((a == NULL) || (b == NULL)) ? "no duties given - pass two triples"
                                                 : compares_refused();

  for (uint8_t phase = 0U; (phase < BOARD_PWM_PHASES) && (why == NULL); phase++)
  {
    if ((a[phase] > TIM1->ARR) || (b[phase] > TIM1->ARR))
    {
      why = "a duty is past ARR - the largest is period minus one, which "
            "the state reports";
    }
  }
  if (why == NULL)
  {
    write_alternate(a, b, periods);
  }
  return why;
}

/* Let go with the bridge open, the compares at zero behind it: a zero triple alone is the three low sides on, a short
   across a turning rotor - 31 A rms stopped the flywheel from 865 rpm in a second, and from 1 979 rpm tripped the drive
   (native). */
static void stand_open(void)
{
  TIM1->CCER &= ~CCER_OUTPUTS;
  board_pwm_s.open = true;
  zero_compares();
  board_pwm_enter(STAGE_HELD);
  board_pwm_update_irq();
}

void Board_PwmOpen(void)
{
  const uint32_t masked = Board_IrqHold();

  if ((board_pwm_s.stage != STAGE_OFF) && (board_pwm_s.stage != STAGE_DRIVEN))
  {
    stand_open();
  }
  Board_IrqRelease(masked);
}

void Board_PwmDriveOwn(bool on)
{
  const uint32_t masked = Board_IrqHold();

  if (on)
  {
    board_pwm_enter(STAGE_DRIVEN);
    /* Landed by the update until one at an underflow switches to direct -
       this runs in ADC3's interrupt, on the down-count, where RCR written
       would load at the underflow. */
    board_pwm_s.to_direct = (board_pwm_s.skew == 0U);
    board_pwm_update_irq();
  }
  else
  {
    stand_open();
  }
  Board_IrqRelease(masked);
}

bool Board_PwmDriveOwns(void)
{
  return board_pwm_s.stage == STAGE_DRIVEN;
}

void Board_PwmSetNext(const uint16_t *ticks)
{
  /* From ADC3's interrupt, above TIM1_UP's, so these stores are never split
     by the reader - it copies under PRIMASK. */
  const uint32_t arr = board_pwm_s.arr;

  /* The bridge the drive let go of switches again on its first triple
     since: landed at an underflow, in force from the overflow this
     interrupt follows. */
  if (board_pwm_s.landed)
  {
    follow_compares();
  }
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.next[phase] = (ticks[phase] > arr) ? (uint16_t)arr : ticks[phase];
  }
  if (board_pwm_s.direct)
  {
    /* Past the overflow's update - the trigger is 15 ticks after it - so
       they transfer whole at the next overflow, the pulse centred on the
       underflow after it, as the landing below did. */
    TIM1->CCR1 = board_pwm_s.next[0];
    TIM1->CCR2 = board_pwm_s.next[1];
    TIM1->CCR3 = board_pwm_s.next[2];
    board_pwm_s.duty[0] = board_pwm_s.next[0];
    board_pwm_s.duty[1] = board_pwm_s.next[1];
    board_pwm_s.duty[2] = board_pwm_s.next[2];
  }
  else
  {
    board_pwm_s.next_pending = true;
  }
}

uint16_t Board_PwmGetDuty(uint8_t phase)
{
  uint16_t duty = 0U;

  if (phase >= BOARD_PWM_PHASES)
  {
    /* No such phase. */
  }
  else if (board_pwm_s.stage == STAGE_ALTERNATED)
  {
    /* The mean over the pair of periods, which is the leg's load: the
       compare itself swaps at 50 kHz, and the thermal observer sampling it
       at its own rate sat phase-locked on one triple - the U driver was
       charged with the whole run while V ran the same pulses. */
    duty = (uint16_t)(((uint32_t)board_pwm_s.alt[0][phase] + board_pwm_s.alt[1][phase]) / 2U);
  }
  else
  {
    duty = board_pwm_s.duty[phase];
  }
  return duty;
}

/* The counted hold, one period a tick: whether this update is the one that
   runs it out. */
static bool hold_counted_down(void)
{
  bool out = false;

  if ((board_pwm_s.countdown != 0U) && (board_pwm_s.half == 0U))
  {
    board_pwm_s.countdown--;
    out = (board_pwm_s.countdown == 0U);
  }
  return out;
}

/* The hold ran out: every compare to zero, every duty forgotten, the
   alternate and the dither off - stood down before the mode branches so that
   on the expiring event neither writes a compare after the zero lands. */
static void hold_expired(void)
{
  board_pwm_enter(STAGE_HELD);
  zero_compares();
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.want_q16[phase] = 0U;
    board_pwm_s.residue[phase] = 0U;
  }
  board_pwm_update_irq();
}

/* The drive's next triple, just past the underflow - DIR reads up - so a
   triple written here lands, preloaded, at the next overflow and shapes one
   symmetric pulse centred on the underflow after it. */
static void land_next_triple(void)
{
  if (board_pwm_s.next_pending && ((TIM1->CR1 & TIM_CR1_DIR) == 0U))
  {
    const uint32_t masked = Board_IrqHold();
    TIM1->CCR1 = board_pwm_s.next[0];
    TIM1->CCR2 = board_pwm_s.next[1];
    TIM1->CCR3 = board_pwm_s.next[2];
    board_pwm_s.duty[0] = board_pwm_s.next[0];
    board_pwm_s.duty[1] = board_pwm_s.next[1];
    board_pwm_s.duty[2] = board_pwm_s.next[2];
    board_pwm_s.next_pending = false;
    board_pwm_s.landed = true;
    Board_IrqRelease(masked);
  }
}

/* Just past an underflow - DIR reads up - RCR 1 loads at the overflow, and
   the update comes at every overflow alone from there: the drive's triples
   go straight into the compares, and this interrupt stops. */
static void enter_direct(void)
{
  if (board_pwm_s.to_direct && ((TIM1->CR1 & TIM_CR1_DIR) == 0U))
  {
    TIM1->RCR = 1U;
    board_pwm_s.direct = true;
    board_pwm_s.to_direct = false;
    board_pwm_update_irq();
  }
}

/* An update of an armed stage: the counted hold, the triple this half of the period takes, the
   next transition's dead time. */
static void update_armed(void)
{
  /* Two updates a period with RCR 0 - one at overflow, one at underflow - so
     the dither, which is per period, runs on every second one. */
  board_pwm_s.half ^= 1U;

  /* The counted hold. */
  if (hold_counted_down())
  {
    hold_expired();
  }

  if ((board_pwm_s.stage == STAGE_ALTERNATED) && ((TIM1->CR1 & TIM_CR1_DIR) != 0U))
  {
    /* Just past the overflow - DIR already reads down - so these preloaded
       compares land at the underflow and the whole next period, both slopes,
       is one triple. */
    const uint16_t *next = board_pwm_s.alt[board_pwm_s.alt_next];

    TIM1->CCR1 = next[0];
    TIM1->CCR2 = next[1];
    TIM1->CCR3 = next[2];
    board_pwm_s.duty[0] = next[0];
    board_pwm_s.duty[1] = next[1];
    board_pwm_s.duty[2] = next[2];
    board_pwm_s.alt_next ^= 1U;
  }
  else if (board_pwm_s.stage == STAGE_DRIVEN)
  {
    land_next_triple();
    enter_direct();
  }
  else if (board_pwm_s.half == 0U)
  {
    Board_PwmDitherStep();
  }
  else
  {
    /* The overflow's half of a free-running period: nothing to step. */
  }

  /* The next transition's dead time. */
  if (board_pwm_s.skew != 0U)
  {
    const bool more = (board_pwm_s.half != 0U) == board_pwm_s.skew_up;
    const uint32_t dtg = more ? (uint32_t)(board_pwm_s.deadtime + board_pwm_s.skew)
                              : (uint32_t)(board_pwm_s.deadtime - board_pwm_s.skew);

    TIM1->BDTR = (TIM1->BDTR & ~TIM_BDTR_DTG) | (dtg & TIM_BDTR_DTG);
  }
}

/** TIM1's update, at every overflow and underflow (RCR 0); off while the
    drive writes its triples straight in. */
void TIM1_UP_IRQHandler(void)
{
  const uint32_t masked = Board_IrqHold();

  const bool     came = (TIM1->SR & TIM_SR_UIF) != 0U;

  if (came)
  {
    TIM1->SR = ~TIM_SR_UIF;
  }
  if (came && (board_pwm_s.stage != STAGE_OFF))
  {
    update_armed();
  }
  Board_IrqRelease(masked);
}
