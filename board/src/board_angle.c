/** board_angle.c - Allegro A1335 magnetic angle sensor on SPI4. */
#include "board_limits.h"
#include "board.h"
#include "board_hw.h"
#include "board_irq.h"
#include "board_power.h"
#include "board_units.h"

#include <string.h>

/* PE4 as plain GPIO, and only after HAL_SPI_Init: MspInit hands PE2, PE4,
   PE5 and PE6 to SPI4 as alternate function, so a chip select configured
   ahead of the init is taken straight back. */
#define ANGLE_CS_PORT GPIOE
#define ANGLE_CS_PIN  GPIO_PIN_4

/* Registers. */
/* All ones: what an absent or unpowered part clocks out. */
#define ANGLE_SILENT    0xFFFFU
#define ANGLE_REG_ANG   0x20U
#define ANGLE_REG_STA   0x22U
#define ANGLE_REG_ERR   0x24U
#define ANGLE_REG_TSEN  0x28U
#define ANGLE_TEMP_LSB_PER_K 8.0f   /* TSEN counts kelvin in eighths */

/* Figure 31's fields, from the bottom of a 20-bit word. */
#define ANGLE_ADDR_SHIFT 12U
#define ANGLE_DATA_SHIFT 4U
#define ANGLE_RW_SHIFT   18U

/* Figure 31 names this bit R/W and never says which way round. */
#define ANGLE_RW_READ    0U
#define ANGLE_RW_WRITE   1U
#define ANGLE_REG_MASK   0x3FU    /* a 6-bit register address */
#define ANGLE_CRC_MASK   0x0FU    /* the 4-bit CRC a reply ends with */
#define ANGLE_TEMP_MASK  0x0FFFU  /* TSEN's 12-bit count */
#define ANGLE_ID_SHIFT   12U      /* a reply's top four bits name its register */
#define ANGLE_ID_TSEN    0xFU

/* A reply is the register asked up to three packets before it, not the one
   before as the manual's read cycle has it: on the bench a read's second
   packet answered the read before it, a few instructions behind its first,
   1 us or 200 us - TSEN with ANG's twelve bits, a die at -241.77 C.
   A read asks four times; the poll drops its first two replies
   behind another register's. */
#define ANGLE_ASKS       4U
#define ANGLE_STALE      2U
#define ANGLE_SPI_TIMEOUT_MS 100U

/** The angle sensor's state: the link, the latest word and its register, and
    the hold. */
static struct
{
  bool ready;
  bool dma;                 /* the streams pointed at SPI4 */
  uint32_t kernel_hz;
  uint32_t bitrate_hz;
  uint32_t cr1;             /* CR1 and CFG1 as HAL_SPI_Init left them */
  uint32_t cfg1;

  /* The loop's own record. */
  board_angle_state_t state;

  /* Where the poll loop looks. */
  uint8_t poll_reg;
} s = {
  .poll_reg = ANGLE_REG_ANG
};

/* The CRC a reply should end with: x^4 + x + 1, seed 0xF, over its sixteen data bits MSB
   first - board/emu's and board/native's A1335, and coaxial.devices.angle.crc4. */
static uint8_t crc4(uint16_t value)
{
  uint8_t crc = 0xFU;

  for (int8_t bit = 15; bit >= 0; bit--)
  {
    const uint8_t top = (uint8_t)(((crc >> 3) & 1U) ^ ((value >> (uint8_t)bit) & 1U));

    crc = (uint8_t)(((uint8_t)(crc << 1) & 0xFU) ^ ((top != 0U) ? 0x3U : 0U));
  }
  return crc;
}

static uint32_t prescaler_under(uint32_t limit_hz)
{
  s.kernel_hz = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI4);
  return board_spi_prescaler(s.kernel_hz, limit_hz, &s.bitrate_hz);
}

/* When chip select last went up: tCS_IDLE between frames. */
static uint32_t s_up_at;

static void cs(bool low)
{
  HAL_GPIO_WritePin(ANGLE_CS_PORT, ANGLE_CS_PIN,
                    low ? GPIO_PIN_RESET : GPIO_PIN_SET);
  if (!low)
  {
    s_up_at = Board_Cycles();
  }
}

static void settle(void)
{
  board_spin_us(ANGLE_SETTLE_US);
}

/* One packet in, one packet out, chip select down across both. */
#define ANGLE_WORDS 4U          /* 4 x 5 bits = the 20-bit packet */
#define ANGLE_WORD_BITS 5U
#define ANGLE_WORD_MASK 0x1FU

/* SPI4's words by DMA1: stream 0 receives, stream 1 sends (DMAMUX1 channels
   0 and 1), in AXI SRAM - DMA1 reaches it, not DTCM. The receiver's end
   interrupts: main() starts a packet and finds it in later. */
#define ANGLE_DMA_RX    DMA1_Stream0
#define ANGLE_DMA_TX    DMA1_Stream1
#define ANGLE_DMA_IRQ   DMA1_Stream0_IRQn
#define ANGLE_DMA_PRIO  6U
#define ANGLE_DMA_FLAGS (DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 \
                         | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0 | DMA_LIFCR_CTCIF1 \
                         | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1 \
                         | DMA_LIFCR_CFEIF1)
/* Bytes, the memory side stepping: in (DIR 00) and out (DIR 01). */
#define ANGLE_DMA_CR_RX (DMA_SxCR_MINC | DMA_SxCR_TCIE)
#define ANGLE_DMA_CR_TX (DMA_SxCR_MINC | DMA_SxCR_DIR_0)
#define ANGLE_DMA_STOP_SPINS 1024U

static uint8_t s_tx[ANGLE_WORDS] __attribute__((section(".buffers")));
static uint8_t s_rx[ANGLE_WORDS] __attribute__((section(".buffers")));
static volatile bool s_done;

void DMA1_Stream0_IRQHandler(void)
{
  DMA1->LIFCR = DMA_LIFCR_CTCIF0;
  s_done = true;
}

static void dma_stop(void)
{
  ANGLE_DMA_RX->CR = 0U;
  ANGLE_DMA_TX->CR = 0U;
  for (uint32_t spin = 0U;
       (spin < ANGLE_DMA_STOP_SPINS)
       && (((ANGLE_DMA_RX->CR | ANGLE_DMA_TX->CR) & DMA_SxCR_EN) != 0U);
       spin++)
  {
  }
  DMA1->LIFCR = ANGLE_DMA_FLAGS;
  NVIC_ClearPendingIRQ(ANGLE_DMA_IRQ);
}

static void dma_init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();
  dma_stop();
  DMAMUX1_Channel0->CCR = DMA_REQUEST_SPI4_RX;
  DMAMUX1_Channel1->CCR = DMA_REQUEST_SPI4_TX;
  ANGLE_DMA_RX->PAR  = (uint32_t)&SPI4->RXDR;
  /* misra-deviation(11.4): a fixed hardware address, DMA1 stream 0, its M0AR the buffer's address */
  ANGLE_DMA_RX->M0AR = (uint32_t)s_rx;
  ANGLE_DMA_TX->PAR  = (uint32_t)&SPI4->TXDR;
  /* misra-deviation(11.4): a fixed hardware address, DMA1 stream 1, its M0AR the buffer's address */
  ANGLE_DMA_TX->M0AR = (uint32_t)s_tx;
  /* Written back each packet rather than read: a register read is cheap on
     the part and costly in the emulator. */
  s.cr1  = SPI4->CR1;
  s.cfg1 = SPI4->CFG1;
  HAL_NVIC_SetPriority(ANGLE_DMA_IRQ, ANGLE_DMA_PRIO, 0U);
  HAL_NVIC_EnableIRQ(ANGLE_DMA_IRQ);
  s.dma = true;
}

/* One packet started, RM0433's order for SPI with DMA: the receiver's
   requests, both streams, the transmitter's, SPE, CSTART. s_done when in. */
static void xfer_start(uint32_t out)
{
  /* Most significant five bits first, right-aligned in each byte: below
     eight bits the peripheral takes the low bits of the buffer element. */
  for (uint8_t i = 0U; i < ANGLE_WORDS; i++)
  {
    s_tx[i] = (uint8_t)((out >> (ANGLE_WORD_BITS * (ANGLE_WORDS - 1U - i))) & ANGLE_WORD_MASK);
  }
  s_done = false;
  DMA1->LIFCR = ANGLE_DMA_FLAGS;
  SPI4->CR2 = ANGLE_WORDS;                             /* TSIZE */
  SPI4->CFG1 = s.cfg1 | SPI_CFG1_RXDMAEN;
  ANGLE_DMA_RX->NDTR = ANGLE_WORDS;
  ANGLE_DMA_RX->CR = ANGLE_DMA_CR_RX | DMA_SxCR_EN;
  ANGLE_DMA_TX->NDTR = ANGLE_WORDS;
  ANGLE_DMA_TX->CR = ANGLE_DMA_CR_TX | DMA_SxCR_EN;
  SPI4->CFG1 = s.cfg1 | SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN;
  SPI4->CR1 = s.cr1 | SPI_CR1_SPE;
  SPI4->CR1 = s.cr1 | SPI_CR1_SPE | SPI_CR1_CSTART;
}

/* The packet's end: EOT cleared, SPE and the requests down. */
static void xfer_close(void)
{
  SPI4->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
  SPI4->CR1 = s.cr1;
  SPI4->CFG1 = s.cfg1;
}

/* A packet given up: the streams stopped, then the end. */
static void xfer_abort(void)
{
  if (s.dma)
  {
    dma_stop();
    xfer_close();
    s_done = false;
  }
}

static uint32_t timeout_cycles(void)
{
  return ANGLE_SPI_TIMEOUT_MS * (SystemCoreClock / MS_PER_S);
}

static uint32_t settle_cycles(void)
{
  return ANGLE_SETTLE_US * (SystemCoreClock / US_PER_S);
}

/* Chip select up a settle: the next packet is a frame of its own. */
static bool up_a_settle(void)
{
  return (uint32_t)(Board_Cycles() - s_up_at) >= settle_cycles();
}

/* A read due: back to back under the drive or the DAQ, else one every 1/ANGLE_IDLE_HZ by
   CYCCNT - nothing reads the angle faster than a page with both off. The beat keeps its phase
   and stands one period owed: main() wakes from WFI on SysTick, a period apart, and a beat laid
   at each read's own instant read every other wake (the bench 498.4 a second, Renode 503.3,
   566-575 under a link's wakes). */
static bool read_due(void)
{
  static uint32_t last;
  const uint32_t now = Board_Cycles();
  const uint32_t period = SystemCoreClock / ANGLE_IDLE_HZ;
  const uint32_t since = now - last;
  const bool     idle = !Board_PwmIsEnabled() && !Board_DaqRunning();
  const bool     beat = idle && (since >= period);

  if (beat)
  {
    last = (since < (2U * period)) ? (last + period) : (now - period);
  }
  return beat || !idle;
}

/* The 20 bits the last packet brought back. */
static uint32_t word_in(void)
{
  uint32_t got = 0U;

  for (uint8_t i = 0U; i < ANGLE_WORDS; i++)
  {
    got = (got << ANGLE_WORD_BITS) | (uint32_t)(s_rx[i] & ANGLE_WORD_MASK);
  }
  return got;
}

/* A read's frame: SYNC, bit 19, is 0. */
static uint32_t read_frame(uint8_t reg)
{
  return ((uint32_t)ANGLE_RW_READ << ANGLE_RW_SHIFT)
       | (((uint32_t)reg & ANGLE_REG_MASK) << ANGLE_ADDR_SHIFT);
}

/* The poll's read, stepped from main(): two packets, each chip select down,
   a settle, the transfer, a settle, chip select up, and a settle up before
   the second - nothing waited for in place. */
typedef enum
{
  STEP_IDLE = 0,
  STEP_SETUP,     /* chip select down, settling */
  STEP_XFER,      /* the transfer in flight */
  STEP_HOLD,      /* in, settling before chip select goes up */
  STEP_GAP        /* chip select up between the two packets */
} angle_step_t;

static struct
{
  angle_step_t step;
  uint8_t  packet;
  uint8_t  reg;
  uint8_t  stale;     /* replies still another register's, dropped */
  uint32_t at;
} r = { .stale = ANGLE_STALE };

static bool waited(uint32_t cycles)
{
  return (uint32_t)(Board_Cycles() - r.at) >= cycles;
}

/* The poll's read given up where it stands: the bus back, chip select up. */
static void read_abort(void)
{
  if (r.step != STEP_IDLE)
  {
    xfer_abort();
    cs(false);
    r.step = STEP_IDLE;
  }
}

/* A packet's hold over. The first's reply comes back on the second, a gap behind it; the second's is taken, but where
   it is still another register's. */
static void hold_over(uint32_t *got, bool *in)
{
  const bool first = r.packet == 0U;
  const bool stale = !first && (r.stale > 0U);

  if (first)
  {
    r.packet = 1U;
    r.at = Board_Cycles();
  }
  r.step = first ? STEP_GAP : STEP_IDLE;
  r.stale = stale ? (uint8_t)(r.stale - 1U) : r.stale;
  if (!first && !stale)
  {
    *got = word_in();
    *in = true;
  }
}

static bool step_hold(uint32_t *got, bool *in)
{
  const bool idle = !waited(settle_cycles());

  if (!idle)
  {
    cs(false);
    hold_over(got, in);
  }
  return idle;
}

static bool step_xfer(bool *failed)
{
  const bool done = s_done;

  if (done)
  {
    xfer_close();
    r.at = Board_Cycles();
    r.step = STEP_HOLD;
  }
  else if (waited(timeout_cycles()))
  {
    read_abort();
    *failed = true;
  }
  else
  {
    /* Still clocking. */
  }
  return !done;
}

static bool step_idle(void)
{
  bool idle = false;

  if (!up_a_settle() || !read_due())
  {
    idle = true;
  }
  else
  {
    r.reg = s.poll_reg;
    r.packet = 0U;
    cs(true);
    r.at = Board_Cycles();
    r.step = STEP_SETUP;
  }
  return idle;
}

/* The read as far as it goes without waiting: true with the reply's 20 bits
   once both packets are in; *failed if a transfer never finished. */
static bool read_step(uint32_t *got, bool *failed)
{
  bool idle = false;          /* waiting on the bus or the clock: nothing more this call */
  bool in = false;            /* the reply's 20 bits are in */

  *failed = false;
  while (!idle && !in)
  {
    switch (r.step)
    {
    case STEP_IDLE:
      idle = step_idle();
      break;

    case STEP_SETUP:
      if (!waited(settle_cycles()))
      {
        idle = true;
      }
      else
      {
        xfer_start(read_frame(r.reg));
        r.at = Board_Cycles();
        r.step = STEP_XFER;
      }
      break;

    case STEP_XFER:
      idle = step_xfer(failed);
      break;

    case STEP_HOLD:
      idle = step_hold(got, &in);
      break;

    case STEP_GAP:
      if (!up_a_settle())
      {
        idle = true;
      }
      else
      {
        cs(true);
        r.at = Board_Cycles();
        r.step = STEP_SETUP;
      }
      break;

    default:
      r.step = STEP_IDLE;
      idle = true;
      break;
    }
  }
  return in;
}

/* SPI4 as the A1335 takes it: four 5-bit words, mode 3, the fastest rate the part allows. */
static bool spi_init(void)
{
  hspi4.Init.BaudRatePrescaler = prescaler_under(ANGLE_MAX_HZ);
  /* Four 5-bit words, not one 20-bit one. */
  hspi4.Init.DataSize     = SPI_DATASIZE_5BIT;
  hspi4.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  /* Mode 3, and set here because CubeMX's is not what runs: this re-inits
     the peripheral, so the .ioc value is overwritten. */
  hspi4.Init.CLKPolarity  = SPI_POLARITY_HIGH;    /* CPOL = 1 */
  hspi4.Init.CLKPhase     = SPI_PHASE_2EDGE;      /* CPHA = 1 */
  hspi4.Init.NSS          = SPI_NSS_SOFT;
  hspi4.Init.NSSPMode     = SPI_NSS_PULSE_DISABLE;
  hspi4.Init.FirstBit     = SPI_FIRSTBIT_MSB;

  return HAL_SPI_Init(&hspi4) == HAL_OK;
}

bool Board_AngleInit(void)
{
  GPIO_InitTypeDef gpio = {0};
  bool ready = false;

  __HAL_RCC_GPIOE_CLK_ENABLE();
  read_abort();

  /* Re-init rather than patch: HAL latches the mode into CFG1/CFG2 at
     HAL_SPI_Init, so changing the struct alone would configure nothing. */
  if ((HAL_SPI_DeInit(&hspi4) == HAL_OK) && spi_init())
  {
    dma_init();

    gpio.Pin = ANGLE_CS_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = 0U;
    HAL_GPIO_Init(ANGLE_CS_PORT, &gpio);
    cs(false);

    r.stale = ANGLE_STALE;
    s.ready = true;
    ready = true;
  }
  return ready;
}

bool Board_AngleReady(void)
{
  /* Losing AFE_ON means losing the part, not pausing it: what it was told is
     gone with its supply, so the next command re-initialises rather than
     carrying on. */
  if (!Board_AfeOn())
  {
    s.ready = false;
  }
  return s.ready;
}

void Board_AngleClock(uint32_t *kernel_hz, uint32_t *bitrate_hz)
{
  if (kernel_hz != NULL)  { *kernel_hz = s.kernel_hz; }
  if (bitrate_hz != NULL) { *bitrate_hz = s.bitrate_hz; }
}

/* The transfer awaited, the pump fed meanwhile: whether it was done within its time. */
static bool xfer_ended(void)
{
  const uint32_t t0 = Board_Cycles();
  bool late = false;

  while (!s_done && !late)
  {
    late = (uint32_t)(Board_Cycles() - t0) >= timeout_cycles();
    if (!late)
    {
      Board_StoKeepalive();
    }
  }
  return !late;
}

/* One packet, waited for: the host's reads and writes. A poll's read in
   flight gives the bus up first. */
static bool packet_sent(uint32_t out, uint32_t *in)
{
  read_abort();
  r.stale = ANGLE_STALE;
  while (!up_a_settle())
  {
  }

  cs(true);
  settle();
  xfer_start(out);

  const bool ended = xfer_ended();

  if (ended)
  {
    xfer_close();
    settle();
  }
  else
  {
    xfer_abort();
  }
  cs(false);
  if (ended && (in != NULL))
  {
    *in = word_in();
  }
  return ended;
}

static bool packet(uint32_t out, uint32_t *in)
{
  return s.ready && packet_sent(out, in);
}

bool Board_AngleRead(uint8_t reg, uint16_t *value, uint8_t *crc)
{
  uint32_t got = 0U;
  bool     read = true;

  const uint32_t frame = read_frame(reg);

  for (uint8_t ask = 0U; read && (ask < ANGLE_ASKS); ask++)
  {
    read = packet(frame, (ask == (ANGLE_ASKS - 1U)) ? &got : NULL);
  }

  if (read && (value != NULL))
  {
    *value = (uint16_t)((got >> ANGLE_DATA_SHIFT) & 0xFFFFU);
  }
  if (read && (crc != NULL))
  {
    *crc = (uint8_t)(got & ANGLE_CRC_MASK);
  }
  return read;
}

/** The A1335's own die, centi-degrees C. */
bool Board_AngleDie(int32_t *centidegc)
{
  uint16_t counts = 0U;
  bool     read = false;

  if ((centidegc != NULL) && Board_AfeOn() && Board_AngleRead(ANGLE_REG_TSEN, &counts, NULL) &&
      ((counts >> ANGLE_ID_SHIFT) == ANGLE_ID_TSEN))
  {
    /* Another register's reply is no temperature. */
    const uint32_t eighths = (uint32_t)counts & ANGLE_TEMP_MASK;
    const float    kelvin = (float)eighths / ANGLE_TEMP_LSB_PER_K;
    const float    centi = (kelvin - KELVIN_AT_ZERO_C) * CENTI_PER_UNIT;

    *centidegc = (int32_t)centi;
    read = true;
  }
  return read;
}

bool Board_AngleWrite(uint8_t reg, uint8_t value)
{
  const uint32_t frame = ((uint32_t)ANGLE_RW_WRITE << ANGLE_RW_SHIFT)
                       | (((uint32_t)reg & ANGLE_REG_MASK) << ANGLE_ADDR_SHIFT)
                       | ((uint32_t)value << ANGLE_DATA_SHIFT);

  return packet(frame, NULL);
}

static void note(uint8_t err)
{
  const uint32_t masked = Board_IrqHold();

  s.state.error = err;
  if (err != BOARD_ANGLE_ERR_NONE)
  {
    s.state.errors++;
  }
  Board_IrqRelease(masked);
}

/* The part's supply went: the loop is off, nothing is held, and the error
   says why - once, not every poll. */
static void power_lost(void)
{
  if (s.state.loop != BOARD_ANGLE_LOOP_OFF)
  {
    read_abort();
    r.stale = ANGLE_STALE;
    {
      const uint32_t masked = Board_IrqHold();

      s.state.loop = BOARD_ANGLE_LOOP_OFF;
      s.state.have = false;
      s.ready = false;
      Board_IrqRelease(masked);
    }
    note(BOARD_ANGLE_ERR_POWER);
  }
}

/* A reply's 20 bits into the state: all ones refused as silence, the CRC judged, the ring
   fed. */
static void took(uint32_t got)
{
  const uint16_t value = (uint16_t)((got >> ANGLE_DATA_SHIFT) & 0xFFFFU);
  const uint8_t  crc = (uint8_t)(got & ANGLE_CRC_MASK);

  /* Silence is not a reading: its low twelve bits would be a plausible angle. */
  if (value == ANGLE_SILENT)
  {
    const uint32_t masked = Board_IrqHold();

    s.state.have = false;
    Board_IrqRelease(masked);
    note(BOARD_ANGLE_ERR_SILENT);
  }
  else
  {
    const bool bad_crc = (crc != crc4(value));
    {
      const uint32_t masked = Board_IrqHold();

      s.state.reg   = r.reg;
      s.state.value = value;
      s.state.crc   = crc;
      s.state.have  = true;
      s.state.updates++;
      s.state.crc_errors += bad_crc ? 1U : 0U;
      Board_IrqRelease(masked);
    }

    const int16_t logged[3] = { (int16_t)value, (int16_t)crc,
                                (int16_t)r.reg };
    Board_LogPush(BOARD_LOG_SOURCE_ANGLE, logged, 3U);
    note(BOARD_ANGLE_ERR_NONE);
  }
}

/* The part brought up and its reads begun; one that does not come up is tried again next time round. */
static void reads_begun(void)
{
  const bool up = Board_AngleInit();

  if (up)
  {
    const uint32_t masked = Board_IrqHold();

    s.state.loop = BOARD_ANGLE_LOOP_RUN;
    Board_IrqRelease(masked);
  }
  note(up ? BOARD_ANGLE_ERR_NONE : BOARD_ANGLE_ERR_INIT);
}

void Board_AnglePoll(void)
{
  uint32_t got = 0U;
  bool failed = false;

  /* AFE_ON powers this part too, the same way it powers the BNO08X. */
  if (!Board_AfeOn())
  {
    power_lost();
  }
  else if (s.state.loop == BOARD_ANGLE_LOOP_HELD)
  {
    read_abort();                  /* the host is configuring it */
  }
  /* Not during the observer's borrow: the part goes with it. A host's hold beside it keeps
     the part up, and the reads on. */
  else if (Board_PowerAlone(BOARD_RAIL_AFE, BOARD_USER_THERMAL))
  {
    read_abort();
  }
  else if (s.state.loop == BOARD_ANGLE_LOOP_OFF)
  {
    reads_begun();
  }
  else if (read_step(&got, &failed))
  {
    took(got);
  }
  else if (failed)
  {
    note(BOARD_ANGLE_ERR_READ);
  }
  else
  {
    /* Still reading. */
  }
}

void Board_AngleState(board_angle_state_t *out)
{
  if (out != NULL)
  {
    const uint32_t masked = Board_IrqHold();

    *out = s.state;
    Board_IrqRelease(masked);
  }
}

bool Board_AngleBusy(void)
{
  return r.step != STEP_IDLE;
}

void Board_AngleHold(void)
{
  {
    const uint32_t masked = Board_IrqHold();

    s.state.loop = BOARD_ANGLE_LOOP_HELD;
    Board_IrqRelease(masked);
  }
  read_abort();

  /* A hold hands the host a part that is up, the way the IMU's does: one
     that lands before the bus is configured leaves every later command
     refused for a reason that has nothing to do with the part. */
  if (!s.ready && !Board_AngleInit())
  {
    note(BOARD_ANGLE_ERR_INIT);
  }
}

void Board_AngleResume(void)
{
  const uint32_t masked = Board_IrqHold();

  s.state.loop = s.ready ? BOARD_ANGLE_LOOP_RUN : BOARD_ANGLE_LOOP_OFF;
  Board_IrqRelease(masked);
}

bool Board_AnglePollReg(uint8_t reg)
{
  bool set = false;

  if (reg <= ANGLE_REG_MASK)       /* six address bits, Figure 31 */
  {
    read_abort();
    r.stale = ANGLE_STALE;
    {
      const uint32_t masked = Board_IrqHold();

      s.poll_reg = reg;
      s.state.have = false;
      Board_IrqRelease(masked);
    }
    set = true;
  }
  return set;
}

uint8_t Board_AnglePollRegGet(void)
{
  return s.poll_reg;
}
