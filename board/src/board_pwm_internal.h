/** board_pwm_internal.h - Shared TIM1 gate-driver state across board_pwm units. */
#ifndef BOARD_PWM_INTERNAL_H
#define BOARD_PWM_INTERNAL_H

#include "board_limits.h"
#include "board.h"
#include "board_irq.h"
#include "stm32h7xx.h"

#include <stdbool.h>
#include <stdint.h>

/* The six outputs' enables: clear, OSSR holds each output at its inactive
   level - both switches of every leg off, the bridge open. */
#define CCER_OUTPUTS (TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E \
                      | TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE)

/** The stage's state: the compares as mirrored, the fine duty and its
    residue, the alternating triples, the dead-time skew, the counted hold,
    the arm, and the drive's next triple. */
typedef struct
{
  /** Compare value per phase, mirrored so a read does not race the timer. */
  uint16_t duty[BOARD_PWM_PHASES];

  /** What was asked for, in ticks Q16.16, and the fraction not yet spent. */
  uint32_t want_q16[BOARD_PWM_PHASES];
  uint32_t residue[BOARD_PWM_PHASES];
  volatile bool dither;

  /** Two triples the update interrupt swaps between, one per PWM period, and
      which of them the next period gets. */
  uint16_t alt[2][BOARD_PWM_PHASES];
  volatile bool alternate;
  volatile uint8_t alt_next;

  volatile uint8_t skew;          /* DTG counts, one way then the other */
  volatile bool skew_up;          /* true: the up-count edge gets more */
  volatile uint8_t deadtime;      /* what was asked for, in DTG counts */
  volatile uint8_t half;          /* which half of the period this is */

  /* Periods left of a counted hold, 0 when free-running. */
  volatile uint32_t countdown;

  /** Set by Board_PwmEnable, cleared by Board_PwmDisable. A break clears MOE alone: whether the stage is armed is
      Board_PwmIsEnabled's to say. */
  volatile bool armed;

  /** TIM1's ARR once it is clocked and counting: CubeMX's init sets both and
      nothing here changes either, so a period's calls read it here. */
  volatile uint32_t arr;

  /** The drive's next triple, left by ADC3's interrupt and committed by
      TIM1's update at the underflow. */
  uint16_t next[BOARD_PWM_PHASES];
  volatile bool next_pending;
  volatile bool drive_owns;

  /** The bridge open since the drive let go, and whether the drive's first
      triple since has landed - in force from the overflow after it. */
  volatile bool open;
  volatile bool landed;

  /** RCR 1: update at overflow alone, UIE off; entered at underflow. */
  volatile bool direct;
  volatile bool to_direct;

  /** The lease (gate op 11), main()'s alone: its stated ms, 0 the default's; the tick motion last renewed
      it at; a renewal the next pass stamps; whether one runs, an armed stage's alone; whether one ran out, sticky
      until stated or armed again. */
  uint32_t lease_ms;
  uint32_t leased_at;
  bool renewed;
  bool leased;
  bool lapsed;
} board_pwm_internal_t;

extern board_pwm_internal_t board_pwm_s;

void board_pwm_leave_direct(void);
void board_pwm_update_irq(bool wanted);

#endif /* BOARD_PWM_INTERNAL_H */
