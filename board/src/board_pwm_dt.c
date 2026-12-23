/** board_pwm_dt.c - TIM1 dead-time configuration, skew, state readback and gate-short probe. */
#include "board_pwm_internal.h"

#include <stddef.h>

#define PS_PER_S  1000000000000ULL
#define PS_PER_NS 1000U
/* The gate-short probe's settle after driving a pin: the neighbour follows a
   real short within 76 ns, measured; this is a few microseconds. */
#define PROBE_SETTLE_SPINS 4000U

/** Drive one leg's low-side input low, then high, and read the neighbour:
    only a path well below its pull-down lifts it. */
static bool leg_follows(uint32_t drv, uint32_t obs)
{
  bool follows = false;

  /* The STO chain's pump fed at each settle: six of them held a state read 348 us. */
  Board_StoKeepalive();
  GPIOE->BSRR = (uint32_t)1U << (drv + GPIO_BSRR_BR0_Pos);
  for (volatile uint32_t d = 0U; d < PROBE_SETTLE_SPINS; d++) { }
  if (((GPIOE->IDR >> obs) & 1UL) == 0U)    /* else high with the driver low: no path */
  {
    Board_StoKeepalive();
    GPIOE->BSRR = (uint32_t)1U << drv;
    for (volatile uint32_t d = 0U; d < PROBE_SETTLE_SPINS; d++) { }
    follows = ((GPIOE->IDR >> obs) & 1UL) != 0U;
  }
  return follows;
}

uint8_t Board_PwmGateShorts(void)
{
  /* Each leg's two gate pins, low side first. */
  static const uint8_t leg[BOARD_PWM_PHASES][2] =
    { { 8U, 9U }, { 10U, 11U }, { 12U, 13U } };

  uint8_t shorts = 0U;

  if (Board_PwmReady() && !Board_PwmIsEnabled())
  {
    for (uint8_t k = 0U; k < BOARD_PWM_PHASES; k++)
    {
      const uint32_t drv   = leg[k][0];
      const uint32_t obs   = leg[k][1];
      const uint32_t moder = GPIOE->MODER;
      const uint32_t pupdr = GPIOE->PUPDR;
      const uint32_t both  = ((uint32_t)3U << (2U * drv)) | ((uint32_t)3U << (2U * obs));

      GPIOE->PUPDR = (pupdr & ~both) | ((uint32_t)2U << (2U * obs));
      GPIOE->MODER = (moder & ~both) | ((uint32_t)1U << (2U * drv));

      if (leg_follows(drv, obs))
      {
        shorts |= (uint8_t)(1U << k);
      }

      GPIOE->BSRR   = (uint32_t)1U << (drv + GPIO_BSRR_BR0_Pos);
      GPIOE->MODER  = moder;
      GPIOE->PUPDR  = pupdr;
    }
  }

  return shorts;
}

void Board_PwmState(board_pwm_state_t *out)
{
  if (out != NULL)
  {
    out->ready = Board_PwmReady();
    out->enabled = Board_PwmIsEnabled();
    out->fault = Board_PwmFault();
    out->period = Board_PwmPeriod();
    out->deadtime = out->ready ? (uint8_t)(TIM1->BDTR & TIM_BDTR_DTG) : 0U;

    /* The six outputs as they stand this instant, and where the counter was
       when they were read. */
    const uint32_t idr = GPIOE->IDR;

    out->pins = (uint8_t)(((idr >> 8) & 0x3FU));   /* PE8..PE13, in order */
    out->at = (uint16_t)TIM1->CNT;
    out->bypassed = Board_PwmBreakBypassed();
    out->lapsed = board_pwm_s.lapsed;

    for (uint8_t phase = 0U; phase < BOARD_PWM_PHASES; phase++)
    {
      out->duty[phase] = board_pwm_s.duty[phase];
    }
  }
}

static uint32_t dts_ps(void)
{
  /* Picoseconds per DTG count, so the ns arithmetic stays integer. */
  const uint32_t hz = Board_SysClkHz() / 2UL;   /* TIM1 kernel, 237.5 MHz */

  return (hz != 0UL) ? (uint32_t)(PS_PER_S / hz) : 0UL;
}

uint8_t Board_PwmDeadTimeFloor(void)
{
  const uint32_t ps = dts_ps();
  uint8_t        least = 1U;

  if (ps != 0UL)
  {
    /* Round up: a floor that rounded down would be under the floor. */
    const uint32_t counts = ((BOARD_PWM_DEADTIME_MIN_NS * PS_PER_NS) + ps - 1U) / ps;

    least = (counts < 1UL) ? 1U : (uint8_t)counts;
  }
  return least;
}

uint32_t Board_PwmDeadTimeNs(void)
{
  /* What was asked for, not what BDTR holds this half-period. */
  return (uint32_t)(((uint64_t)board_pwm_s.deadtime * dts_ps()) / PS_PER_NS);
}

bool Board_PwmInit(void)
{
  bool ready = false;

  /* The lazy shape the rest of board/ uses - `if (!Ready() && !Init())`. */
  Board_PwmDisable();

  if (Board_PwmReady())
  {
    /* Enabled in the NVIC with UIE clear on DIER: one that does nothing does
       not run at 50 kHz, and turning UIE on and off in ISR stays in ITCM. */
    HAL_NVIC_SetPriority(TIM1_UP_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);

    /* The six gate signals, at a speed CubeMX does not set. */
    {
      GPIO_InitTypeDef gate = {0};

      gate.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10
               | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13;
      gate.Mode = GPIO_MODE_AF_PP;
      gate.Pull = GPIO_NOPULL;
      gate.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
      gate.Alternate = GPIO_AF1_TIM1;
      HAL_GPIO_Init(GPIOE, &gate);

      /* BKIN is active low and CubeMX generates it AF_OD with no pull, so an
         unconnected fault line floats and the break fires on noise. */
      gate.Pin = GPIO_PIN_15;
      gate.Mode = GPIO_MODE_AF_OD;
      gate.Pull = GPIO_PULLUP;
      gate.Speed = GPIO_SPEED_FREQ_LOW;
      HAL_GPIO_Init(GPIOE, &gate);
    }

    TIM1->CCER |= CCER_OUTPUTS;

    /* RCR 0, so the update lands at every overflow and every underflow - twice
       a PWM period. */
    TIM1->RCR = 0U;

    /* Not the dead time. */
    board_pwm_s.deadtime = (uint8_t)(TIM1->BDTR & TIM_BDTR_DTG);
    board_pwm_s.half = 0U;

    TIM1->CR1 |= TIM_CR1_CEN;

    /* Measured on target: BIF is latched by the time this runs. */
    TIM1->SR = ~TIM_SR_BIF;
    ready = true;
  }
  return ready;
}

/* `ns` laid into DTG, rounded up to the floor, the skew beside it: the refusal, NULL where none. */
static const char *set_dead_counts(uint32_t ns, uint32_t ps)
{
  const char *why = NULL;

  /* Rounded up, like the floor above and for the same reason: a dead time
     that rounded down is under what was asked for, and the direction that is
     wrong is the one that shortens it. */
  uint32_t counts = (uint32_t)((((uint64_t)ns * PS_PER_NS) + ps - 1ULL) / ps);
  const uint8_t floor_counts = Board_PwmDeadTimeFloor();

  if (counts < floor_counts)
  {
    counts = floor_counts;
  }

  if ((counts + board_pwm_s.skew) > BOARD_PWM_DTG_MAX)
  {
    why = "that dead time plus its skew is past DTG's linear range - ask "
          "for 535 ns or less, which is already six times what this "
          "bridge needs";
  }
  else
  {
    const uint32_t masked = Board_IrqHold();
    board_pwm_s.deadtime = (uint8_t)counts;
    TIM1->BDTR = (TIM1->BDTR & ~TIM_BDTR_DTG) | counts;
    Board_IrqRelease(masked);
  }
  return why;
}

const char *Board_PwmSetDeadTime(uint32_t ns)
{
  const char *why;

  if (!Board_PwmReady())
  {
    why = "TIM1 is not running, so there is no dead time to set - the "
          "board has not finished starting";
  }
  else
  {
    const uint32_t ps = dts_ps();

    why = (ps == 0UL) ? "the timer clock reads zero, so a dead time in nanoseconds "
                        "cannot be worked out"
                      : set_dead_counts(ns, ps);
  }
  return why;
}

/* The skew, and why the update runs twice a period. */
const char *Board_PwmSetDeadTimeSkew(int8_t counts)
{
  const uint8_t floor_counts = Board_PwmDeadTimeFloor();
  const int32_t low = (int32_t)board_pwm_s.deadtime - ((counts < 0) ? -counts : counts);
  const int32_t high = (int32_t)board_pwm_s.deadtime + ((counts < 0) ? -counts : counts);
  const char   *why = NULL;

  if (low < (int32_t)floor_counts)
  {
    why = "that skew would take one of the two dead times under the 20 ns "
          "floor - raise the dead time first, or skew it less";
  }
  else if (high > (int32_t)BOARD_PWM_DTG_MAX)
  {
    why = "that skew would take one of the two dead times past DTG's "
          "linear range - lower the dead time first, or skew it less";
  }
  else
  {
    const uint32_t masked = Board_IrqHold();
    board_pwm_s.skew = (uint8_t)((counts < 0) ? -counts : counts);
    board_pwm_s.skew_up = (counts >= 0);
    /* The skew wants both updates, so the drive's triples go back to being
       landed; without it they go straight in again. */
    if (board_pwm_s.drive_owns)
    {
      if (board_pwm_s.skew != 0U)
      {
        board_pwm_leave_direct();
      }
      else if (!board_pwm_s.direct)
      {
        board_pwm_s.to_direct = true;
      }
      else
      {
        /* Straight in already. */
      }
    }
    board_pwm_update_irq((board_pwm_s.skew != 0U) || board_pwm_s.dither
                         || (board_pwm_s.drive_owns && !board_pwm_s.direct));

    if (board_pwm_s.skew == 0U)
    {
      /* Back to the one number, or the last half-period's value would stay. */
      TIM1->BDTR = (TIM1->BDTR & ~TIM_BDTR_DTG) | board_pwm_s.deadtime;
    }
    Board_IrqRelease(masked);
  }
  return why;
}

int8_t Board_PwmDeadTimeSkew(void)
{
  return board_pwm_s.skew_up ? (int8_t)board_pwm_s.skew : (int8_t)-(int8_t)board_pwm_s.skew;
}
