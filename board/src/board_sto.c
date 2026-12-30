/** board_sto.c - What the board can see of the Safe Torque Off chain. */
#include "board.h"
#include "board_hw.h"
#include "dev_serial.h"

#include <string.h>

/** Signal names in the channel table, which is the only place that says
    which ADC and which pin each one is on. */
#define STO_PILOT  "Cinj"
#define STO_LEVEL  "Clevel"
#define STO_SUPPLY "Vgate"

/** Non-circular TIM7 -> DMAMUX1 -> DMA1_Stream2 -> GPIOA->BSRR keepalive burst
    while AFE_ON is up or MOE is set: 1024 edges at 200 kHz = 5.12 ms. main()
    re-arms the stream once fewer than 768 edges (3.84 ms) remain, while
    sleeping in WFI between SysTicks when idle or servicing brief SPI/IMU waits;
    if main() stalls, DMA exhausts the burst in <= 5.12 ms and stops in
    hardware, collapsing Clevel in 130 us without touching TIM1_CH3. */
#define STO_DMA_HZ      200000U
#define STO_DMA_EDGES   1024U
#define STO_DMA_REARM   768U
#define STO_DMA_STREAM  DMA1_Stream2
#define STO_DMA_MUX     DMAMUX1_Channel2
#define STO_DMA_FLAGS   (DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 \
                         | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2)
#define STO_DMA_CR      (DMA_SxCR_PSIZE_1 | DMA_SxCR_MSIZE_1 \
                         | DMA_SxCR_MINC | DMA_SxCR_DIR_0)
#define STO_DMA_SPINS   65536U

static bool STO_Find(const char *signal, uint8_t *index)
{
  const uint8_t count = Board_AdcCount();
  board_chan_t info;
  bool         found = false;

  for (uint8_t i = 0U; i < count; i++)
  {
    if (Board_AdcChan(i, &info) && (info.signal != NULL)
        && (strcmp(info.signal, signal) == 0))
    {
      *index = i;
      found = true;
      break;
    }
  }
  return found;
}

/* Board_AdcRead refuses a NULL, and passing one here made pilot_ok and level_ok read false for
   every call ever made. */
static bool STO_ReadOne(const char *signal, int32_t *raw, int32_t *microvolts, int32_t *scaled)
{
  uint8_t index;
  bool    read = false;

  if (STO_Find(signal, &index))
  {
    read = Board_AdcRead(index, raw, microvolts, scaled);
  }
  return read;
}

/** The STO chain's state: the keepalive's edges, the worst gap, and the last
    pilot and level readings. */
static struct
{
  uint32_t keepalive;
  uint32_t worst_gap;
  uint32_t dma_seen;     /* NDTR snapshot from the last accounting pass */
  bool     dma_ready;    /* TIM7 + DMA1_Stream2 configured */
  bool     dma_on;       /* TIM7 + DMA1_Stream2 currently pumping PA10 */
} s;

/** Cycles between edges: 200 kHz of edges is the 100 kHz square wave the
    model in electronic_simulations/sto drives MCU_PWM with. */
static uint32_t sto_edge_cycles(void)
{
  static uint32_t cached;

  if (cached == 0U)
  {
    cached = SystemCoreClock / STO_DMA_HZ;
  }
  return cached;
}

static void sto_dma_account(void)
{
  if (s.dma_on)
  {
    const uint32_t rem = STO_DMA_STREAM->NDTR;
    const uint32_t done = (s.dma_seen >= rem) ? (s.dma_seen - rem) : 0U;

    s.keepalive += done;
    s.dma_seen = rem;

    const uint32_t edge = (done > 0U) ? sto_edge_cycles() : 0U;

    s.worst_gap = (edge > s.worst_gap) ? edge : s.worst_gap;
  }
}

static void sto_dma_wait_off(void)
{
  for (uint32_t spins = 0U;
       (spins < STO_DMA_SPINS) && ((STO_DMA_STREAM->CR & DMA_SxCR_EN) != 0U);
       spins++)
  {
  }
}

static void sto_dma_init(void)
{
  static uint32_t s_dma_bsrr[STO_DMA_EDGES] __attribute__((section(".buffers")));

  if (!s.dma_ready)
  {
    for (uint32_t i = 0U; i < STO_DMA_EDGES; i++)
    {
      s_dma_bsrr[i] = ((i & 1U) == 0U) ? (uint32_t)GPIO_PIN_10
                                       : ((uint32_t)GPIO_PIN_10 << GPIO_BSRR_BR0_Pos);
    }
    __HAL_RCC_DMA1_CLK_ENABLE();
    RCC->APB1LENR |= RCC_APB1LENR_TIM7EN;
    (void)RCC->APB1LENR;

    STO_DMA_STREAM->CR = 0U;
    sto_dma_wait_off();
    STO_DMA_MUX->CCR = DMA_REQUEST_TIM7_UP;
    STO_DMA_STREAM->PAR = (uint32_t)(uintptr_t)&GPIOA->BSRR;
    /* misra-deviation(11.4): a fixed hardware address, DMA1 stream 2, its M0AR the edges' address */
    STO_DMA_STREAM->M0AR = (uint32_t)(uintptr_t)s_dma_bsrr;

    /* APB1 timer kernel is 2 * PCLK1 = HCLK = SystemCoreClock / 2 (237.5 MHz). */
    const uint32_t tim_hz = SystemCoreClock / 2U;
    const uint32_t ticks = (tim_hz >= STO_DMA_HZ) ? (tim_hz / STO_DMA_HZ) : 1U;

    TIM7->CR1 = 0U;
    TIM7->PSC = 0U;
    TIM7->ARR = (ticks > 1U) ? (ticks - 1U) : 1U;
    TIM7->CNT = 0U;
    TIM7->SR = 0U;
    TIM7->DIER = TIM_DIER_UDE;
    s.dma_ready = true;
  }
}

static void sto_dma_rearm(void)
{
  sto_dma_init();
  sto_dma_account();          /* nothing where none pumps */

  const bool on = s.dma_on;
  const bool pumping = on && ((STO_DMA_STREAM->CR & DMA_SxCR_EN) != 0U) && (s.dma_seen >= STO_DMA_REARM);

  if (on && !pumping)
  {
    STO_DMA_STREAM->CR = 0U;
    sto_dma_wait_off();
    sto_dma_account();
  }
  if (!pumping)
  {
    DMA1->LIFCR = STO_DMA_FLAGS;
    STO_DMA_STREAM->NDTR = STO_DMA_EDGES;
    s.dma_seen = STO_DMA_EDGES;
    s.dma_on = true;
    STO_DMA_STREAM->CR = STO_DMA_CR | DMA_SxCR_EN;
    TIM7->CR1 = TIM_CR1_CEN;
  }
}

static void sto_dma_stop(void)
{
  if (s.dma_on)
  {
    TIM7->CR1 = 0U;
    STO_DMA_STREAM->CR = 0U;
    sto_dma_wait_off();
    sto_dma_account();
    s.dma_on = false;
  }
}

void Board_StoKeepalive(void)
{
  /* Idle with AFE_ON low and MOE clear: main() sleeps in WFI between frames,
     so the chain is already down; keeping PA10 quiet while a frame holds
     main() out of WFI avoids waking the STO circuit on idle bystanders. */
  if (!Board_AfeOn() && !Board_PwmIsEnabled())
  {
    sto_dma_stop();
  }
  else
  {
    /* AFE_ON up or MOE set: renew the finite non-circular DMA keepalive burst so
       PA10 keeps pumping across WFI sleeps and brief SPI/IMU waits while still
       stopping in hardware within <= 5.12 ms if main() stalls. */
    sto_dma_rearm();
  }
}

void Board_StoKeepaliveReset(void)
{
  s.worst_gap = 0U;
}

/* The core asleep till its next wake. Masked across the test and the WFI: an interrupt landing between them still
   wakes it, and is taken once unmasked. With AFE_ON up and MOE clear, TIM7+DMA1_Stream2 keeps pumping PA10 under
   main()'s finite lease while the core sleeps until SysTick, a UART byte, or another wake. */
static void slept(void)
{
  __disable_irq();
  if (!Board_PwmIsEnabled() && !Board_DaqRunning() && !dev_uart_rx_pending())
  {
    __DSB();
    __WFI();
  }
  __enable_irq();
}

void Board_StoIdle(void)
{
  if (!Board_PwmIsEnabled() && !Board_DaqRunning() && !Board_AngleBusy())
  {
    slept();
  }
}

void Board_StoState(board_sto_state_t *out)
{
  if (out != NULL)
  {
    sto_dma_account();
    (void)memset(out, 0, sizeof(*out));

    /* Both channels come through the AFE's reference, so with AFE_ON low they
       read exact mid-scale and mean nothing. */
    int32_t raw;
    int32_t microvolts;
    int32_t scaled;

    out->afe_on = Board_AfeOn();
    out->pilot_ok = STO_ReadOne(STO_PILOT, &out->pilot_raw,
                                &out->pilot_microvolts, &scaled);
    out->level_ok = STO_ReadOne(STO_LEVEL, &out->level_raw,
                                &out->level_microvolts, &scaled);
    out->supply_ok = STO_ReadOne(STO_SUPPLY, &raw, &microvolts,
                                 &out->supply_millivolts);

    /* The one thing the hardware settles by itself, and the line it latched off. */
    out->stopped = Board_PwmFault();
    out->nfault = Board_Pe15();

    /* Reported, not judged: how fast the loop is turning is a fact, and
       whether it is fast enough belongs where the thresholds are. */
    out->keepalive = s.keepalive;
    out->worst_gap = s.worst_gap;
  }
}
