/** native.c - The board's silicon on this host: the clock, TIM1, ADC1-3, the front end. */

/* Over the world core's plant, a board a node of it (native_world). board/src's files run
   on it as built for the part, main()'s loop as main.c's USER CODE has it. TIM1 counts
   centre-aligned on SYSCLK's cycles, its compares preloaded and landed at the updates its
   repetition counter lets through, its update interrupt run there; OC5REF's edge on the
   down-count converts the injected groups and runs ADC3's interrupt; a meter read converts
   its channel. The plant steps between edges on the compares in force. The front end is
   board/emu/Coaxial63100_AFE.cs's - the schematic's networks, LTspice's phase transfer, the
   board's spread, the converter's noise -, the heat the plant's; the A1335 reads its shaft,
   the BNO085 ticks each millisecond (native_a1335.c, native_bno085.c, native_io.c). The
   rest of the board API is the fake board's: fake_board.c. A read of the cycle counter or the
   tick moves the clock, so a spin ends, and runs the interrupts due unless PRIMASK holds
   them. Driven by tools/cores/native.py. */
#include "native_internal.h"

#include <math.h>
#include <string.h>

TIM_TypeDef  native_tim1;
TIM_TypeDef  native_tim7;
RCC_TypeDef  native_rcc;

uint16_t native_ts_cal[2];
uint32_t native_primask;

native_state_t       native_n;
native_world_state_t native_w;
world_afe_t          native_afe_state;

/* Where main()'s loop is held to, cycles: time and the interrupts run, no pass (native_stall). */
static uint64_t native_stalled_to;

/* The code `adc` converts on `channel`: AFE_ON off, the reference unpowered, mid-scale. */
uint32_t native_afe_code(uint8_t adc, uint32_t channel)
{
  /* The wiring, ADC1 = 0: board_adc.c's table as the schematic has it. */
  static const struct
  {
    uint8_t     adc;
    uint32_t    channel;
    world_pin_t pin;
  } WIRED[] =
  {
    { 2U, ADC_CHANNEL_1,          WORLD_PIN_U },
    { 0U, ADC_CHANNEL_3,          WORLD_PIN_V },
    { 1U, ADC_CHANNEL_4,          WORLD_PIN_W },
    { 2U, ADC_CHANNEL_10,         WORLD_PIN_DCBUS },
    { 0U, ADC_CHANNEL_9,          WORLD_PIN_NTC },
    { 0U, ADC_CHANNEL_18,         WORLD_PIN_RAIL5 },
    { 0U, ADC_CHANNEL_19,         WORLD_PIN_VGATE },
    { 2U, ADC_CHANNEL_TEMPSENSOR, WORLD_PIN_DIE },
    { 1U, ADC_CHANNEL_5,          WORLD_PIN_CLEVEL },
    { 2U, ADC_CHANNEL_11,         WORLD_PIN_CINJ },
  };
  world_pin_t pin = WORLD_PIN_NONE;

  for (uint32_t k = 0U; k < (sizeof(WIRED) / sizeof(WIRED[0])); k++)
  {
    if ((WIRED[k].adc == adc) && (WIRED[k].channel == channel))
    {
      pin = WIRED[k].pin;
    }
  }
  native_afe_state.powered = Board_AfeOn();
  return world_afe_code(&native_afe_state, pin);
}

/* ---- the clock and the plant -------------------------------------------------------- */

uint32_t native_cycles_per_us(void)
{
  return SystemCoreClock / 1000000U;
}

static void native_clock_to(uint64_t at)
{
  const bool     on = at > native_n.cycles;
  const uint64_t us = on ? (at / native_cycles_per_us()) : 0U;

  if (on)
  {
    __atomic_store_n(&native_n.cycles, at, __ATOMIC_RELAXED);
  }
  if (us > native_n.told_us)
  {
    fake_clock_step((uint32_t)(us - native_n.told_us));
    native_n.told_us = us;
  }
}

/* MOE set, the six outputs enabled and the drivers supplied: the 2EDL8034's outputs follow
   TIM1; one leg open alone is not modelled. */
static bool native_driven(void)
{
  const uint32_t outputs = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE
                         | TIM_CCER_CC3E | TIM_CCER_CC3NE;

  return ((TIM1->BDTR & TIM_BDTR_MOE) != 0U) && ((TIM1->CCER & outputs) == outputs)
         && (native_afe_state.gate >= WORLD_STO_UVLO);
}

int native_bridge(void)
{
  return native_driven() ? 1 : 0;
}

/* TIM1's break: BKIN (PE15) active at BKP with BKE set sets BIF and holds MOE clear, AOE off;
   BIF clears only once BKIN has let go. */
static void native_break(void)
{
  const bool active = native_n.faultout == ((TIM1->BDTR & TIM_BDTR_BKP) != 0U);

  if (((TIM1->BDTR & TIM_BDTR_BKE) != 0U) && active)
  {
    native_n.sr |= TIM_SR_BIF;
    TIM1->SR = native_n.sr;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
  }
}

/* PA10 edges retired by TIM7 -> DMA1_Stream2 over `elapsed` cycles. */
static uint32_t native_sto_dma_edges(uint64_t elapsed)
{
  uint32_t got = 0U;

  if (((TIM7->CR1 & TIM_CR1_CEN) != 0U) && ((TIM7->DIER & TIM_DIER_UDE) != 0U)
      && ((DMA1_Stream2->CR & DMA_SxCR_EN) != 0U) && (DMA1_Stream2->NDTR != 0U))
  {
    const uint64_t per = (uint64_t)(TIM7->ARR + 1U) * (uint64_t)(TIM7->PSC + 1U) * NATIVE_TICK_CYCLES;
    const uint64_t tot = elapsed + native_n.sto_dma_rem;
    const uint64_t want = (per > 0U) ? (tot / per) : 0U;
    const uint32_t ndtr = DMA1_Stream2->NDTR;

    got = (want < (uint64_t)ndtr) ? (uint32_t)want : ndtr;
    native_n.sto_dma_rem = (got < ndtr) ? (tot - ((uint64_t)got * per)) : 0U;
    DMA1_Stream2->NDTR = ndtr - got;
    DMA1_Stream2->CR &= (got < ndtr) ? UINT32_MAX : ~DMA_SxCR_EN;
  }
  else
  {
    native_n.sto_dma_rem = 0U;
  }
  return got;
}

/* The chain on to the clock, PA10 as it stands: Cinj, Clevel and +15V7 into the front end,
   FAULTOUT onto PE15 and the break. */
void native_sto_to(void)
{
  if (native_n.cycles > native_n.sto_at)
  {
    const uint64_t elapsed = native_n.cycles - native_n.sto_at;
    const uint32_t dma_edges = native_sto_dma_edges(elapsed);
    const world_sto_in_t in =
    {
      native_n.pilot[0], native_n.pilot[1], native_n.pilot[2], (float)native_afe_state.dc,
      native_powered(), native_n.keepalive, dma_edges, NULL
    };
    world_sto_out_t out;

    world_sto_step(&native_n.sto, &in, (float)((double)elapsed / (double)SystemCoreClock), &out);
    /* an odd count leaves PA10 turned */
    native_n.keepalive = ((dma_edges & 1U) != 0U) ? !native_n.keepalive : native_n.keepalive;
    native_n.sto_at = native_n.cycles;
    native_afe_state.cinj = out.cinj;
    native_afe_state.clevel = out.clevel;
    native_afe_state.gate = out.vgate;
    native_n.faultout = out.faultout > FAULTOUT_V;
    native_break();
  }
}

void native_keepalive(bool level)
{
  if (level != native_n.keepalive)
  {
    native_sto_to();
    native_n.keepalive = level;
  }
}

bool native_faultout(void)
{
  return native_n.faultout;
}

/* The heat's step on the duties, MOE, the legs' mean squares, the link and the shaft: the
   NTC's element and the two dies read off the network. */
static void native_heat(void)
{
  const float dt = 1.0f / (float)HEAT_HZ;
  const float arr = (float)((TIM1->ARR != 0U) ? TIM1->ARR : 1U);
  thermal_load_t load;

  (void)memset(&load, 0, sizeof load);
  load.afe_on = native_powered();
  load.switching = native_driven();
  for (uint8_t leg = 0U; leg < BOARD_PWM_PHASES; leg++)
  {
    load.duty[leg] = (float)native_n.active[leg] / arr;
    /* Over the seconds the squares cover: a plant step across heat steps gives each its mean. */
    if (native_n.squared_s > 0.0)
    {
      const double mean = native_n.squares[leg] / native_n.squared_s;

      native_n.mean_sq[leg] = (float)mean;
    }
    load.phase_sq[leg] = native_n.mean_sq[leg];
    native_n.squares[leg] = 0.0;
  }
  native_n.squared_s = 0.0;
  load.link_volts = (float)native_afe_state.dc;
  load.link_amps = -1.0f;
  load.speed_rpm = (float)(fabs(native_w.speed) * 60.0 / TAU_D);
  load.airspeed_m_s = native_n.airspeed;
  world_heat_step(&native_n.heat, &load, dt, &native_n.seen);
  native_afe_state.ntc_c = native_n.seen.ntc_c;
  native_afe_state.die_c = native_n.seen.mcu_c;
}

/* The legs' currents and the link, A and V, `ts` s on over the compares in force: the body's, or the world's; false, and
   `got` as it was, where there is no plant: no current flows. */
static bool native_stage_on(float ts, float got[4])
{
  const float arr = (float)((TIM1->ARR != 0U) ? TIM1->ARR : 1U);
  bool        plant = true;

  if (native_body_is_attached())
  {
    native_body_step((float)native_n.active[0] / arr, (float)native_n.active[1] / arr,
                     (float)native_n.active[2] / arr, native_driven(), ts, got);
  }
  else if (native_w.step != NULL)
  {
    float shaft[3];

    native_w.step(native_w.node, (float)native_n.active[0] / arr, (float)native_n.active[1] / arr,
                  (float)native_n.active[2] / arr, native_driven() ? 1 : 0, ts, got);
    native_w.shaft(native_w.node, shaft);
    double turned = (double)shaft[0] - native_w.electrical;

    turned -= TAU_D * floor((turned / TAU_D) + 0.5);
    native_w.electrical = (double)shaft[0];
    native_w.mechanical += turned / native_w.pole_pairs;
    native_w.speed = (double)shaft[1];
  }
  else
  {
    plant = false;
  }
  return plant;
}

/* The plant on to `at` on the compares in force, the front end's inputs after it. */
static void native_plant_to(uint64_t at)
{
  if (at > native_n.plant_at)
  {
    const uint64_t span = at - native_n.plant_at;
    const float ts = (float)span / (float)SystemCoreClock;
    float got[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    const bool plant = native_stage_on(ts, got);

    for (uint8_t leg = 0U; leg < BOARD_PWM_PHASES; leg++)
    {
      native_afe_state.amps[leg] = got[leg];
      native_n.squares[leg] += (double)got[leg] * (double)got[leg] * (double)ts;
    }
    native_n.squared_s += (double)ts;
    for (uint8_t leg = 0U; leg < BOARD_PWM_PHASES; leg++)
    {
      native_n.window[leg] += (double)got[leg] * (double)got[leg] * (double)ts;
    }
    native_n.window[BOARD_PWM_PHASES] += (double)ts;
    native_afe_state.dc = plant ? (double)got[3] : native_afe_state.dc;
    native_n.plant_at = at;
    const double per_step = (double)SystemCoreClock / ((double)HEAT_HZ * native_n.haste);
    const uint64_t raw_step = (uint64_t)per_step;
    const uint64_t step = (raw_step > 0U) ? raw_step : 1U;

    while ((native_n.plant_at - native_n.heat_at) >= step)
    {
      native_n.heat_at += step;
      native_heat();
    }
  }
}

/* ---- TIM1 and the injected groups --------------------------------------------------- */

/* SR's flags are rc_w0: a write of 0 clears one, of 1 leaves it - `SR = ~UIF` clears UIF;
   the break then as BKIN stands. */
void native_reconcile(void)
{
  native_n.sr &= TIM1->SR;
  TIM1->SR = native_n.sr;
  native_break();
}

/* The update: the compares taken up, UIF set, the interrupt where DIER lets it. */
static void native_taken_up(void)
{
  native_n.rep = TIM1->RCR;
  native_n.active[0] = TIM1->CCR1;
  native_n.active[1] = TIM1->CCR2;
  native_n.active[2] = TIM1->CCR3;
  native_reconcile();
  native_n.sr |= TIM_SR_UIF;
  TIM1->SR = native_n.sr;
  if ((TIM1->DIER & TIM_DIER_UIE) != 0U)
  {
    native_irq(TIM1_UP_IRQn, TIM1_UP_IRQHandler);
  }
}

/* An overflow or an underflow: DIR turns, and the update if the repetition counter is out. */
static void native_update(bool overflow)
{
  TIM1->CNT = overflow ? TIM1->ARR : 0U;
  TIM1->CR1 = overflow ? (TIM1->CR1 | TIM_CR1_DIR) : (TIM1->CR1 & ~TIM_CR1_DIR);
  if (native_n.rep != 0U)
  {
    native_n.rep--;
  }
  else
  {
    native_taken_up();
  }
}

/* The edge after `done`, which fell at `at`. */
static void native_schedule(native_edge_t done, uint64_t at)
{
  const uint32_t arr = (TIM1->ARR != 0U) ? TIM1->ARR : 1U;
  const uint64_t half = (uint64_t)arr * NATIVE_TICK_CYCLES;
  const bool trigger = ((TIM1->CR2 & TIM_CR2_MMS2) == TIM_TRGO2_OC5REF)
                       && (TIM1->CCR5 != 0U) && (TIM1->CCR5 <= arr);

  switch (done)
  {
    case EDGE_UNDERFLOW:
      native_n.edge = EDGE_OVERFLOW;
      native_n.edge_at = at + half;
      break;
    case EDGE_OVERFLOW:
      native_n.over_at = at;
      native_n.edge = trigger ? EDGE_TRIGGER : EDGE_UNDERFLOW;
      native_n.edge_at = at + (trigger ? ((uint64_t)(arr - TIM1->CCR5) * NATIVE_TICK_CYCLES) : half);
      break;
    default:
      native_n.edge = EDGE_UNDERFLOW;
      native_n.edge_at = native_n.over_at + half;
      break;
  }
}

static void native_edge(void)
{
  const native_edge_t edge = native_n.edge;
  const uint64_t at = native_n.edge_at;

  native_plant_to(at);
  native_n.in_isr = true;
  if (edge == EDGE_TRIGGER)
  {
    native_adc_convert();
  }
  else
  {
    native_update(edge == EDGE_OVERFLOW);
  }
  native_n.in_isr = false;
  native_schedule(edge, at);
}

uint64_t native_cycles_per_ms(void)
{
  return SystemCoreClock / 1000U;
}

/* SysTick's millisecond: the BNO085's, and the chain's where main() stalls - a stalled main() steps none of its own, and
   the burst's lapse drops MOE within one as on the board. */
static void native_millisecond(void)
{
  native_n.tick_at += native_cycles_per_ms();
  bno085_tick();
  if (native_n.cycles < native_stalled_to)
  {
    native_sto_to();
  }
}

/* The clock on to `target`: the timer's edges and the parts' milliseconds before it run. */
static void native_until(uint64_t target)
{
  for (;;)
  {
    const uint64_t edge = ((TIM1->CR1 & TIM_CR1_CEN) != 0U) ? native_n.edge_at : UINT64_MAX;
    const uint64_t next = (edge < native_n.tick_at) ? edge : native_n.tick_at;

    if (next > target)
    {
      break;
    }
    native_clock_to(next);
    if (next == native_n.tick_at)
    {
      native_millisecond();
    }
    else
    {
      native_edge();
    }
  }
  native_clock_to(target);
}

/* ---- what the parts and the board layer call ---------------------------------------- */

void native_wait(uint64_t cycles)
{
  const uint64_t at = native_n.cycles + cycles;

  native_reconcile();
  if (!native_n.in_isr && (native_primask == 0U))
  {
    native_until(at);
    native_io_poll();
  }
  else
  {
    native_clock_to(at);
  }
}

bool native_irq_enabled(int irq)
{
  return (irq >= 0) && (irq < 64) && (((native_n.irqs >> (unsigned)irq) & 1U) != 0U);
}

void native_irq(int irq, void (*handler)(void))
{
  if (native_irq_enabled(irq))
  {
    const bool was = native_n.in_isr;

    native_n.in_isr = true;
    handler();
    native_n.in_isr = was;
    native_reconcile();
  }
}

bool native_powered(void)
{
  return Board_AfeOn();
}

double native_angle_celsius(void)
{
  return native_n.seen.afe_c;
}

/* The magnet's mechanical angle, degrees: as set, the plant's - a limb world's, or the body's as it poses the
   shaft -, or an invented turn. */
double native_shaft_degrees(void)
{
  double degrees;

  if (native_w.set)
  {
    degrees = native_w.degrees;
  }
  else if ((native_w.step != NULL) || native_w.posed)
  {
    degrees = native_w.mechanical * RAD_TO_DEG_D;
  }
  else
  {
    degrees = 360.0 * ((double)native_n.cycles / (double)SystemCoreClock) / NATIVE_TURN_S;
  }
  return degrees;
}

uint32_t Board_Cycles(void)
{
  native_wait(NATIVE_READ_CYCLES);
  return (uint32_t)native_n.cycles;
}

/* Asleep until an interrupt - SysTick's millisecond, the timer's edge where one is on - no
   further than the host's step; it runs as PRIMASK lets it. */
void native_wfi(void)
{
  uint64_t at = native_n.tick_at;
  const bool timer = (((TIM1->DIER & TIM_DIER_UIE) != 0U) && native_irq_enabled(TIM1_UP_IRQn))
                     || native_adc_armed();

  if (timer && (native_n.edge_at < at))
  {
    at = native_n.edge_at;
  }
  if (native_n.end < at)
  {
    at = native_n.end;
  }
  native_clock_to(at);
}

uint32_t HAL_GetTick(void)
{
  native_wait(NATIVE_READ_CYCLES);
  return (uint32_t)(native_n.cycles / native_cycles_per_ms());
}

void HAL_Delay(uint32_t ms)
{
  native_wait((uint64_t)ms * native_cycles_per_ms());
}

void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t preempt, uint32_t sub)
{
  (void)irq;
  (void)preempt;
  (void)sub;
}

void HAL_NVIC_EnableIRQ(IRQn_Type irq)
{
  if (((int)irq >= 0) && ((int)irq < 64))
  {
    native_n.irqs |= (uint64_t)1U << (unsigned)irq;
  }
}

void HAL_NVIC_DisableIRQ(IRQn_Type irq)
{
  if (((int)irq >= 0) && ((int)irq < 64))
  {
    native_n.irqs &= ~((uint64_t)1U << (unsigned)irq);
  }
}

/* One pass of main()'s loop, as main.c's USER CODE runs it. */
static void native_loop(void)
{
  native_sto_to();
  Board_StoKeepalive();
  Board_PowerPoll();
  link_poll();
  Board_AnglePoll();
  if (!link_busy())
  {
    Board_ImuPoll();
    Board_DaqPoll();
    Board_ThermalPoll();
  }
  link_poll();
  if (!link_busy())
  {
    Board_StoIdle();
  }
  fake_console_poll();
  native_io_poll();
  native_reconcile();
}

/* The exchange's clock `us` on: the edges in it run, and a pass of main()'s loop at least
   every NATIVE_LOOP_US - none while main() is held (native_stall). */
void fake_advance(uint32_t us)
{
  const uint64_t end = native_n.cycles + (uint64_t)us * native_cycles_per_us();

  native_n.end = end;
  do
  {
    const uint64_t pass = native_n.cycles + (uint64_t)NATIVE_LOOP_US * native_cycles_per_us();

    native_until((pass < end) ? pass : end);
    if (native_n.cycles >= native_stalled_to)
    {
      native_loop();
    }
  } while (native_n.cycles < end);
}

void native_stall(uint32_t us)
{
  native_stalled_to = native_n.cycles + ((uint64_t)us * native_cycles_per_us());
}
