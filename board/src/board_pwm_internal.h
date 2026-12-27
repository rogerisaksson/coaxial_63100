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

/** Who writes the compares, one at a time: the stage's one state, entered through board_pwm_enter alone. A break
    clears MOE and leaves it: whether the stage is armed is Board_PwmIsEnabled's to say. */
typedef enum
{
  STAGE_OFF = 0,     /**< let go: every duty none */
  STAGE_HELD,        /**< a triple stands: the zero it is armed at, or the host's whole ticks, counted or not */
  STAGE_DITHERED,    /**< the host's fraction, a sigma-delta a period */
  STAGE_ALTERNATED,  /**< the host's two triples, one a period */
  STAGE_DRIVEN       /**< the drive's */
} board_pwm_stage_t;

/** The stage's state: who writes the compares, the compares as mirrored, the
    fine duty and its residue, the alternating triples, the dead-time skew,
    the counted hold, and the drive's next triple. */
typedef struct
{
  volatile board_pwm_stage_t stage;

  /** Compare value per phase, mirrored so a read does not race the timer. */
  uint16_t duty[BOARD_PWM_PHASES];

  /** What was asked for, in ticks Q16.16, and the fraction not yet spent. */
  uint32_t want_q16[BOARD_PWM_PHASES];
  uint32_t residue[BOARD_PWM_PHASES];

  /** Two triples the update interrupt swaps between, one per PWM period, and
      which of them the next period gets. */
  uint16_t alt[2][BOARD_PWM_PHASES];
  volatile uint8_t alt_next;

  volatile uint8_t skew;          /* DTG counts, one way then the other */
  volatile bool skew_up;          /* true: the up-count edge gets more */
  volatile uint8_t deadtime;      /* what was asked for, in DTG counts */
  volatile uint8_t half;          /* which half of the period this is */

  /* Periods left of a counted hold, 0 when free-running. */
  volatile uint32_t countdown;

  /** TIM1's ARR once it is clocked and counting: CubeMX's init sets both and
      nothing here changes either, so a period's calls read it here. */
  volatile uint32_t arr;

  /** The drive's next triple, left by ADC3's interrupt and committed by
      TIM1's update at the underflow. */
  uint16_t next[BOARD_PWM_PHASES];
  volatile bool next_pending;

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

/** The compares to `stage`, what the one before was writing gone with it - its counted hold, the drive's triple to
    come, its direct writes. Called under Board_IrqHold. */
void board_pwm_enter(board_pwm_stage_t stage);
void board_pwm_leave_direct(void);
/** TIM1's update interrupt on where the stage as it stands has work for it, off where not. Called under Board_IrqHold,
    after whatever changed the stage. */
void board_pwm_update_irq(void);

#endif /* BOARD_PWM_INTERNAL_H */
