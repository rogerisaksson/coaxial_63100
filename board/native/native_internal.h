/** native_internal.h - Shared silicon and plant state across board/native units. */
#ifndef NATIVE_INTERNAL_H
#define NATIVE_INTERNAL_H

#include "board.h"
#include "board_drive.h"
#include "board_hw.h"
#include "board_irq.h"
#include "board_power.h"
#include "board_units.h"
#include "link.h"
#include "modbus_map.h"
#include "native.h"
#include "world_heat.h"
#include "world_parts.h"
#include "world_sto.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The world core's flat bridge (world/src/world_emu.c), in a library of its own that a
   limb's boards share. */
typedef void (*native_step_t)(int node, float d0, float d1, float d2, int driven, float ts,
                              float *out);
typedef void (*native_shaft_t)(int node, float *out);

/* TIM1's update interrupt (board/src/board_pwm.c). */
void TIM1_UP_IRQHandler(void);

/* The fake board's stack (board/fake/fake_uart.c). */
void fake_open(void);
void fake_clock_step(uint32_t us);
void fake_console_poll(void);
void fake_advance(uint32_t us);

/* CubeMX's MX_TIM1_Init: ARR 2375, RCR 1, DTG 19, the break on and active low. */
#define NATIVE_ARR         2375U
#define NATIVE_RCR         1U
#define NATIVE_DTG         19U
/* TIM1's kernel is SYSCLK / 2: a tick is two cycles. */
#define NATIVE_TICK_CYCLES 2U
/* A read of the cycle counter, cycles: DWT's load and the loop around it. */
#define NATIVE_READ_CYCLES 8U
/* main()'s loop: a pass at least this often, us. */
#define NATIVE_LOOP_US     20U
/* The A1335's invented turn with no world: one every two virtual seconds, as Renode's. */
#define NATIVE_TURN_S      2.0
#define NATIVE_FULL_CODE   65535.0

/* The heat, Coaxial63100_Plant.cs's: thermal.c's network as the truth (world_heat.c), a step
   a tenth of a thermal second, in a room at 25 C. */
#define HEAT_HZ            10U
#define HEAT_AMBIENT_C     25.0f

/* The STO chain, Coaxial63100_STO.cs's (world_sto.c): the master's pilot on A1/B1, sto.asc's
   PAM8406 at 1.5 V and 5 kHz until the host sets another; PE15 high over FAULTOUT_V. */
#define PILOT_V            1.5f
#define PILOT_HZ           5000.0f
#define FAULTOUT_V         1.65f

typedef enum
{
  EDGE_UNDERFLOW,
  EDGE_OVERFLOW,
  EDGE_TRIGGER
} native_edge_t;

typedef struct
{
  uint64_t cycles;                /* SYSCLK's, since native_open */
  uint64_t told_us;               /* how far the fake's microsecond clock has been told */
  bool     in_isr;

  uint64_t irqs;                  /* the NVIC's enables, a bit an IRQn */
  uint64_t tick_at;               /* the next millisecond: SysTick's, the BNO085's */
  uint64_t end;                   /* where the host's step ends: WFI sleeps no further */
  uint32_t sr;                    /* TIM1's SR, its flags rc_w0 */
  uint32_t rep;                   /* the repetition counter */
  uint32_t active[BOARD_PWM_PHASES];  /* the compares' shadows */
  native_edge_t edge;             /* the next edge, and when */
  uint64_t edge_at;
  uint64_t sto_dma_rem;
  uint64_t over_at;               /* the last overflow */
  uint64_t plant_at;              /* where the plant stands */

  double   squares[BOARD_PWM_PHASES]; /* A^2 s a leg since the heat's last step */
  double   squared_s;                  /* the seconds they cover */
  float    mean_sq[BOARD_PWM_PHASES];  /* A^2 a leg, the last step's */
  double   window[BOARD_PWM_PHASES + 1U]; /* A^2 s a leg and the seconds, since the host looked */
  uint64_t heat_at;
  world_heat_t heat;
  float haste;                        /* the heat's clock, thermal s per virtual s */
  float airspeed;                     /* m/s through the air: the heat flies in it */
  thermal_sense_t seen;

  world_sto_t sto;
  uint64_t sto_at;                    /* where the chain stands, cycles */
  float    pilot[3];                  /* the master's amplitude V and Hz, the far end's noise V */
  bool     keepalive;                 /* PA10 */
  bool     faultout;                  /* U11's Y: PE15, BKIN */
} native_state_t;

/* This board's node in its world, and its shaft unwrapped: the electrical angle over the
   pole pairs, as Coaxial63100_Plant.cs turns the A1335. */
typedef struct
{
  native_step_t  step;
  native_shaft_t shaft;
  int      node;
  double   pole_pairs;
  double   electrical;
  double   mechanical;
  double   speed;          /* rad/s mechanical */
  bool     posed;          /* the body's plant poses the shaft (native_body_set_kinematics) */
  bool     set;
  double   degrees;
} native_world_state_t;

extern TIM_TypeDef  native_tim1;
extern TIM_TypeDef  native_tim7;
extern RCC_TypeDef  native_rcc;
extern uint16_t     native_ts_cal[2];
extern uint32_t     native_primask;

extern native_state_t       native_n;
extern native_world_state_t native_w;
extern world_afe_t          native_afe_state;

uint32_t native_cycles_per_us(void);
uint64_t native_cycles_per_ms(void);
void native_sto_to(void);
void native_reconcile(void);

#endif /* NATIVE_INTERNAL_H */
