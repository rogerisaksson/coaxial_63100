/** board_pwm.c - TIM1 gate drivers: duty in, gates out, interlocks. */
#include "board_pwm_internal.h"

#include <stddef.h>

board_pwm_internal_t board_pwm_s;

/* RCR 0 again: every overflow and underflow, from the next update. */
void board_pwm_leave_direct(void)
{
  TIM1->RCR = 0U;
  board_pwm_s.direct = false;
  board_pwm_s.to_direct = false;
}

/* TIM1_UP_IRQn stays enabled in the NVIC from Board_PwmInit. */
void board_pwm_update_irq(bool wanted)
{
  const uint32_t masked = Board_IrqHold();
  if (wanted)
  {
    TIM1->DIER |= TIM_DIER_UIE;
  }
  else
  {
    TIM1->DIER &= ~TIM_DIER_UIE;
  }
  Board_IrqRelease(masked);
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
  /* Clocked, and counting over a period somebody chose. */
  if (board_pwm_s.arr == 0U)
  {
    if (((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) == 0U) || (TIM1->ARR == 0U))
    {
      return false;
    }
    board_pwm_s.arr = TIM1->ARR;
  }
  return true;
}

uint32_t Board_PwmPeriod(void)
{
  return Board_PwmReady() ? (board_pwm_s.arr + 1U) : 0U;
}

bool Board_PwmSetPeriod(uint16_t arr)
{
  if (!Board_PwmReady() || (arr < 64U)) { return false; }
  TIM1->ARR = board_pwm_s.arr = (uint32_t)arr;
  return true;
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
  board_pwm_s.armed = false;
  board_pwm_s.dither = false;
  board_pwm_s.alternate = false;
  board_pwm_s.countdown = 0U;
  board_pwm_s.drive_owns = false;
  board_pwm_s.next_pending = false;

  if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U)
  {
    board_pwm_leave_direct();
    TIM1->DIER &= ~TIM_DIER_UIE;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
    TIM1->CCR3 = 0U;
  }

  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.duty[phase] = 0U;
  }
  Board_IrqRelease(masked);
}

bool Board_PwmSetBreakBypass(bool on)
{
  /* Clearing the latch is not enough: with BKE set and PE15 low the break is
     a level, so the hardware holds MOE clear and software cannot set it. */
  if (!Board_PwmReady())
  {
    return false;
  }

  const uint32_t masked = Board_IrqHold();
  if (on)
  {
    TIM1->BDTR &= ~TIM_BDTR_BKE;
    TIM1->SR = ~TIM_SR_BIF;
  }
  else
  {
    TIM1->BDTR |= TIM_BDTR_BKE;
  }
  Board_IrqRelease(masked);
  return true;
}

bool Board_PwmBreakBypassed(void)
{
  return Board_PwmReady() && ((TIM1->BDTR & TIM_BDTR_BKE) == 0U);
}

bool Board_PwmClearFault(void)
{
  if (!Board_PwmReady())
  {
    return false;
  }

  /* Clearing the latch does not re-enable anything: the caller has to arm
     again, deliberately, after it has decided the fault is gone. */
  TIM1->SR = ~TIM_SR_BIF;
  return true;
}

bool Board_PwmEnable(void)
{
  if (!Board_PwmReady())
  {
    return false;
  }
  if (((TIM1->SR & TIM_SR_BIF) != 0U) && !Board_PwmBreakBypassed())
  {
    return false;               /* a latched break outranks any request */
  }

  /* Arm at zero, always. */
  const uint32_t masked = Board_IrqHold();
  TIM1->CCR1 = 0U;
  TIM1->CCR2 = 0U;
  TIM1->CCR3 = 0U;

  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.duty[phase] = 0U;
  }

  follow_compares();
  TIM1->BDTR |= TIM_BDTR_MOE;
  board_pwm_s.armed = true;
  Board_IrqRelease(masked);
  return true;
}

bool Board_PwmIsEnabled(void)
{
  return board_pwm_s.armed && Board_PwmReady() && ((TIM1->BDTR & TIM_BDTR_MOE) != 0U);
}

void Board_PwmDitherStep(void)
{
  /* First-order sigma-delta on the compare register, once per PWM period. */
  if (!board_pwm_s.dither)
  {
    return;
  }

  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    uint32_t whole = board_pwm_s.want_q16[phase] >> 16;

    board_pwm_s.residue[phase] += (board_pwm_s.want_q16[phase] & 0xFFFFU);
    if (board_pwm_s.residue[phase] >= 0x10000U)
    {
      board_pwm_s.residue[phase] -= 0x10000U;
      whole++;
    }
    if (whole > TIM1->ARR)
    {
      whole = TIM1->ARR;
    }
    board_pwm_s.duty[phase] = (uint16_t)whole;
  }

  TIM1->CCR1 = board_pwm_s.duty[0];
  TIM1->CCR2 = board_pwm_s.duty[1];
  TIM1->CCR3 = board_pwm_s.duty[2];
}

/* Why no duty may be written now, or NULL: the stage off (a latched break
   included), or the drive holding the compares. */
static const char *compares_refused(void)
{
  if (!Board_PwmIsEnabled())
  {
    return "the gate drivers are not enabled - enable it first, and clear or "
           "bypass the break if one is latched";
  }
  if (board_pwm_s.drive_owns)
  {
    return "the drive holds the compares - set drive mode 0 (off) first, "
           "and it lets go";
  }
  return NULL;
}

const char *Board_PwmSetAllFine(const uint32_t *ticks_q16)
{
  /* Ticks in Q16.16 rather than a percentage: the board does no division and
     the caller keeps whatever precision it had. */
  if (ticks_q16 == NULL)
  {
    return "no duties given - pass three";
  }
  const char *refused = compares_refused();

  if (refused != NULL)
  {
    return refused;
  }

  const uint32_t limit = (uint32_t)TIM1->ARR << 16;

  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    if (ticks_q16[phase] > limit)
    {
      /* All three or none: a half update runs one cycle with two phases from
         this call and one from the last. */
      return "a duty is past ARR - the largest is period minus one, which "
             "the state reports";
    }
  }

  const uint32_t masked = Board_IrqHold();
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.want_q16[phase] = ticks_q16[phase];
    board_pwm_s.residue[phase] = 0U;
  }
  board_pwm_s.dither = true;
  board_pwm_s.alternate = false;
  board_pwm_s.countdown = 0U;

  /* Turned on with the first fractional duty and off again with the next
     whole one. */
  if ((TIM1->DIER & TIM_DIER_UIE) == 0U)
  {
    TIM1->SR = ~TIM_SR_UIF;
  }
  board_pwm_update_irq(true);
  follow_compares();
  Board_IrqRelease(masked);
  return NULL;
}

void Board_PwmDutyRequested(uint32_t *ticks_q16)
{
  if (ticks_q16 == NULL)
  {
    return;
  }
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    ticks_q16[phase] = board_pwm_s.want_q16[phase];
  }
}

static const char *pwm_set_all_counted(const uint16_t *ticks, uint32_t periods)
{
  if (ticks == NULL)
  {
    return "no duties given - pass three";
  }
  const char *refused = compares_refused();

  if (refused != NULL)
  {
    return refused;
  }

  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    if (ticks[phase] > TIM1->ARR)
    {
      /* All three or none: a half update runs one cycle with two phases from
         this call and one from the last. */
      return "a duty is past ARR - the largest is period minus one, which "
             "the state reports";
    }
  }

  /* Whole ticks, so the dither has nothing to carry and stops moving the
     register out from under this. */
  const uint32_t masked = Board_IrqHold();
  board_pwm_s.dither = false;
  board_pwm_s.alternate = false;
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
  if ((periods != 0U) && ((TIM1->DIER & TIM_DIER_UIE) == 0U))
  {
    TIM1->SR = ~TIM_SR_UIF;
  }
  board_pwm_update_irq((periods != 0U) || (board_pwm_s.skew != 0U));
  follow_compares();
  Board_IrqRelease(masked);
  return NULL;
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

const char *Board_PwmSetAlternate(const uint16_t *a, const uint16_t *b, uint32_t periods)
{
  if ((a == NULL) || (b == NULL))
  {
    return "no duties given - pass two triples";
  }
  const char *refused = compares_refused();

  if (refused != NULL)
  {
    return refused;
  }
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    if ((a[phase] > TIM1->ARR) || (b[phase] > TIM1->ARR))
    {
      return "a duty is past ARR - the largest is period minus one, which "
             "the state reports";
    }
  }

  /* The interrupt owns the compares from here: the dither is off, A is in
     the registers now and B is what the next overflow writes - counted down
     with the train, so the count starts with its first period. */
  const uint32_t masked = Board_IrqHold();
  board_pwm_s.dither = false;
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
  board_pwm_s.alternate = true;
  if ((TIM1->DIER & TIM_DIER_UIE) == 0U)
  {
    TIM1->SR = ~TIM_SR_UIF;
  }
  board_pwm_update_irq(true);
  follow_compares();
  Board_IrqRelease(masked);
  return NULL;
}

void Board_PwmDriveOwn(bool on)
{
  const uint32_t masked = Board_IrqHold();

  if (on)
  {
    board_pwm_s.dither = false;
    board_pwm_s.alternate = false;
    board_pwm_s.countdown = 0U;
    board_pwm_s.next_pending = false;
    board_pwm_s.landed = false;
    board_pwm_s.drive_owns = true;
    /* Landed by the update until one at an underflow switches to direct -
       this runs in ADC3's interrupt, on the down-count, where RCR written
       would load at the underflow. */
    board_pwm_s.to_direct = (board_pwm_s.skew == 0U);
    if ((TIM1->DIER & TIM_DIER_UIE) == 0U)
    {
      TIM1->SR = ~TIM_SR_UIF;
    }
    board_pwm_update_irq(true);
    Board_IrqRelease(masked);
    return;
  }
  /* Let go with the bridge open, the compares at zero behind it: a zero
     triple alone is the three low sides on, a short across a turning rotor -
     31 A rms stopped the flywheel from 865 rpm in a second, and from 1 979
     rpm tripped the drive (native). */
  TIM1->CCER &= ~CCER_OUTPUTS;
  board_pwm_s.open = true;
  TIM1->CCR1 = 0U;
  TIM1->CCR2 = 0U;
  TIM1->CCR3 = 0U;
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.duty[phase] = 0U;
  }
  board_pwm_leave_direct();
  board_pwm_s.drive_owns = false;
  board_pwm_s.next_pending = false;
  board_pwm_s.landed = false;
  board_pwm_update_irq((board_pwm_s.skew != 0U) || board_pwm_s.dither);
  Board_IrqRelease(masked);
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
    return;
  }
  board_pwm_s.next_pending = true;
}

uint16_t Board_PwmGetDuty(uint8_t phase)
{
  if (phase >= BOARD_PWM_PHASES)
  {
    return 0U;
  }
  if (board_pwm_s.alternate)
  {
    /* The mean over the pair of periods, which is the leg's load: the
       compare itself swaps at 50 kHz, and the thermal observer sampling it
       at its own rate sat phase-locked on one triple - the U driver was
       charged with the whole run while V ran the same pulses. */
    return (uint16_t)(((uint32_t)board_pwm_s.alt[0][phase] + board_pwm_s.alt[1][phase]) / 2U);
  }
  return board_pwm_s.duty[phase];
}

/* The counted hold, one period a tick: whether this update is the one that
   runs it out. */
static bool hold_counted_down(void)
{
  if ((board_pwm_s.countdown == 0U) || (board_pwm_s.half != 0U))
  {
    return false;
  }
  board_pwm_s.countdown--;
  return board_pwm_s.countdown == 0U;
}

/* The hold ran out: every compare to zero, every duty forgotten, the
   alternate and the dither off - stood down before the mode branches so that
   on the expiring event neither writes a compare after the zero lands. */
static void hold_expired(void)
{
  board_pwm_s.alternate = false;
  board_pwm_s.dither = false;
  TIM1->CCR1 = 0U;
  TIM1->CCR2 = 0U;
  TIM1->CCR3 = 0U;
  for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
  {
    board_pwm_s.duty[phase] = 0U;
    board_pwm_s.want_q16[phase] = 0U;
    board_pwm_s.residue[phase] = 0U;
  }
  if (board_pwm_s.skew == 0U)
  {
    board_pwm_update_irq(false);
  }
}

/* The drive's next triple, just past the underflow - DIR reads up - so a
   triple written here lands, preloaded, at the next overflow and shapes one
   symmetric pulse centred on the underflow after it. */
static void land_next_triple(void)
{
  if (!board_pwm_s.next_pending || ((TIM1->CR1 & TIM_CR1_DIR) != 0U))
  {
    return;
  }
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

/* Just past an underflow - DIR reads up - RCR 1 loads at the overflow, and
   the update comes at every overflow alone from there: the drive's triples
   go straight into the compares, and this interrupt stops. */
static void enter_direct(void)
{
  if (!board_pwm_s.to_direct || ((TIM1->CR1 & TIM_CR1_DIR) != 0U))
  {
    return;
  }
  TIM1->RCR = 1U;
  board_pwm_s.direct = true;
  board_pwm_s.to_direct = false;
  board_pwm_update_irq(false);
}

/** TIM1's update, at every overflow and underflow (RCR 0); off while the
    drive writes its triples straight in. */
void TIM1_UP_IRQHandler(void)
{
  const uint32_t masked = Board_IrqHold();

  if ((TIM1->SR & TIM_SR_UIF) == 0U)
  {
    Board_IrqRelease(masked);
    return;
  }

  TIM1->SR = ~TIM_SR_UIF;
  if (!board_pwm_s.armed)
  {
    Board_IrqRelease(masked);
    return;
  }

  /* Two updates a period with RCR 0 - one at overflow, one at underflow - so
     the dither, which is per period, runs on every second one. */
  board_pwm_s.half ^= 1U;

  /* The counted hold. */
  if (hold_counted_down())
  {
    hold_expired();
  }

  if (board_pwm_s.alternate && ((TIM1->CR1 & TIM_CR1_DIR) != 0U))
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
  else if (board_pwm_s.drive_owns)
  {
    land_next_triple();
    enter_direct();
  }
  else if (board_pwm_s.half == 0U)
  {
    Board_PwmDitherStep();
  }

  /* The next transition's dead time. */
  if (board_pwm_s.skew != 0U)
  {
    const bool more = (board_pwm_s.half != 0U) == board_pwm_s.skew_up;
    const uint32_t dtg = more ? (uint32_t)(board_pwm_s.deadtime + board_pwm_s.skew)
                              : (uint32_t)(board_pwm_s.deadtime - board_pwm_s.skew);

    TIM1->BDTR = (TIM1->BDTR & ~TIM_BDTR_DTG) | dtg;
  }
  Board_IrqRelease(masked);
}
