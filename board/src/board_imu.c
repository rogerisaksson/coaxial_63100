/** board_imu.c - BNO08X on SPI2: bytes only, no meaning. */
#include "board_limits.h"
#include "board.h"
#include "board_hw.h"
#include "board_imu_internal.h"
#include "board_power.h"
#include "shtp.h"
#include "board_units.h"

#include <string.h>

/* Every feature asked for, not the last one. */
#define IMU_FEATURES 4U

/** The IMU driver's state: the link and its buffers, the part's clocks, the
    latest report, the bring-up stage, the features to set and the re-apply
    that waits for the part to go quiet. */
static struct
{
  bool ready;
  uint8_t seq[6];                 /* one per SHTP channel, section 1.3.1 */

  /* Static, not automatic. */
  uint8_t rx[IMU_BUF];
  uint8_t tx[IMU_BUF];

  uint32_t kernel_hz;
  uint32_t bitrate_hz;

  /* The loop's own record. */
  board_imu_state_t state;

  uint8_t stage;
  uint32_t stage_at;

  uint8_t feature_id_of[IMU_FEATURES];
  uint32_t feature_us_of[IMU_FEATURES];
  uint8_t features;

  /* The most recent, for the command layer's one-feature question. */
  uint8_t feature_id;
  uint32_t feature_us;

  /** Set when a reset has thrown the feature away and it has not been asked
      for again. */
  bool feature_pending;

  /** Which slot the re-apply has got to, since it does one a turn. */
  uint8_t feature_next;
  uint32_t cargoes_at_reset;      /**< to know the part has spoken */
  uint32_t last_cargo_ms;         /**< when the last one arrived */
} s;

static const uint8_t s_zeros[IMU_BUF];

/* The slowest divider that still clears the part's ceiling, chosen from the
   kernel clock the peripheral has rather than from a field in the
   .ioc. */
static uint32_t prescaler_under(uint32_t limit_hz)
{
  s.kernel_hz = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI2);
  return board_spi_prescaler(s.kernel_hz, limit_hz, &s.bitrate_hz);
}

static bool intn_asserted(void)
{
  return HAL_GPIO_ReadPin(IMU_INTN_PORT, IMU_INTN_PIN) == GPIO_PIN_RESET;
}

static bool poll_due(void)
{
  static uint32_t last;
  const uint32_t now = Board_Cycles();
  const uint32_t gap = SystemCoreClock / IMU_POLL_HZ;   /* CYCCNT's rate, no RCC read */
  const bool due = ((now - last) >= gap);

  if (due)
  {
    last = now;
  }
  return due;
}

/** True if the part asserted H_INTN within `ms`. */
static bool wait_intn(uint32_t ms)
{
  const uint32_t start = HAL_GetTick();
  bool asserted = true;

  while (!intn_asserted())
  {
    if ((uint32_t)(HAL_GetTick() - start) > ms)
    {
      asserted = false;
      break;
    }
    Board_StoKeepalive();
  }
  return asserted;
}

static void wake(bool low)
{
  HAL_GPIO_WritePin(IMU_WAKE_PORT, IMU_WAKE_PIN,
                    low ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void cs(bool low)
{
  HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, low ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void settle(void)
{
  board_spin_us(IMU_SETTLE_US);
}

static void imu_delay_ms(uint32_t ms)
{
  Board_StoKeepalive();
  for (uint32_t k = 0U; k < ms; k++)
  {
    HAL_Delay(1U);
    Board_StoKeepalive();
  }
}

/* The part out of a reset: up, and owed again every report asked of it before - its own went with the reset. */
static void risen(void)
{
  s.ready = true;
  s.feature_pending = (s.features != 0U);
  s.feature_next = 0U;
  s.cargoes_at_reset = s.state.cargoes;
}

/* A reset the board gives the part, waited out. */
static void restart(void)
{
  /* Out of the bootloader first: BOOTN is sampled at reset, so it has to be
     high before NRSTN is released, not after. */
  HAL_GPIO_WritePin(IMU_BOOT_PORT, IMU_BOOT_PIN, GPIO_PIN_SET);

  HAL_GPIO_WritePin(IMU_RST_PORT, IMU_RST_PIN, GPIO_PIN_RESET);
  imu_delay_ms(IMU_RESET_HOLD_MS);
  HAL_GPIO_WritePin(IMU_RST_PORT, IMU_RST_PIN, GPIO_PIN_SET);

  /* Nothing waits on H_INTN here: the part is mid-reset and the edge would
     have to be caught to be useful, so the wait is the datasheet's number
     rather than an observation. */
  imu_delay_ms(IMU_RESET_WAIT_MS);
  risen();
}

void Board_ImuReset(void)
{
  s.features = 0U;                 /* the host's own: as from a power-up, nothing asked of the part */
  restart();
}

/* SPI2 as the part takes it: bytes, mode 3, under its ceiling. */
static bool spi_init(void)
{
  /* The one limit a regeneration must not be able to break. */
  hspi2.Init.BaudRatePrescaler = prescaler_under(IMU_MAX_HZ);
  hspi2.Init.DataSize     = SPI_DATASIZE_8BIT;
  /* Mode 3, and set here because CubeMX's is not what runs: this re-inits
     the peripheral, so the .ioc value is overwritten. */
  hspi2.Init.CLKPolarity  = SPI_POLARITY_HIGH;   /* CPOL = 1 */
  hspi2.Init.CLKPhase     = SPI_PHASE_2EDGE;     /* CPHA = 1 */
  hspi2.Init.NSS          = SPI_NSS_SOFT;
  hspi2.Init.NSSPMode     = SPI_NSS_PULSE_DISABLE;
  hspi2.Init.FirstBit     = SPI_FIRSTBIT_MSB;

  return HAL_SPI_Init(&hspi2) == HAL_OK;
}

/* Chip select, WAKE and H_INTN as the part's own pins. */
static void pins_init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* PB12 as a plain output, after HAL_SPI_Init and never before:
     HAL_SPI_MspDeInit runs HAL_GPIO_DeInit over PB12..PB15 and MspInit puts
     all four back as SPI2 alternate function, so a chip select configured
     ahead of the init is handed straight back to the peripheral. */
  gpio.Pin = IMU_CS_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = 0U;
  HAL_GPIO_Init(IMU_CS_PORT, &gpio);
  cs(false);

  __HAL_RCC_GPIOD_CLK_ENABLE();

  gpio.Pin = IMU_WAKE_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IMU_WAKE_PORT, &gpio);
  wake(false);

  /* Pulled up: H_INTN is driven low and released, not driven high. */
  gpio.Pin = IMU_INTN_PIN;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(IMU_INTN_PORT, &gpio);
}

bool Board_ImuBusInit(void)
{
  /* AFE_ON powers the part, not just the analog front end. */
  const bool powered = Board_AfeOn();

  if (powered)
  {
    __HAL_RCC_GPIOB_CLK_ENABLE();
  }
  /* Re-init rather than patch: HAL latches the mode into CFG1/CFG2 at
     HAL_SPI_Init, so changing the struct alone would configure nothing. */
  const bool up = powered && (HAL_SPI_DeInit(&hspi2) == HAL_OK) && spi_init();

  if (up)
  {
    pins_init();
    (void)memset(s.seq, 0, sizeof(s.seq));
    s.ready = true;
  }
  return up;
}

bool Board_ImuInit(void)
{
  /* The bus, then the part. */
  const bool up = Board_ImuBusInit();

  if (up)
  {
    restart();
  }
  return up;
}

bool Board_ImuReady(void)
{
  /* AFE_ON off means the part lost its supply, and a part that has lost its
     supply needs a reset, not a resume: measured, with the AFE switched on
     under a part that was already "ready" the stream never started, and the
     same sequence with a reset after it gave 135 rotation vectors in four
     seconds. */
  if (!Board_AfeOn())
  {
    s.ready = false;
  }
  return s.ready;
}

static bool imu_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
  uint16_t done = 0U;
  bool ok = true;

  while (ok && (done < len))
  {
    const uint16_t n = ((uint16_t)(len - done) > IMU_CHUNK)
                         ? IMU_CHUNK : (uint16_t)(len - done);

    ok = (HAL_SPI_TransmitReceive(&hspi2, &tx[done], &rx[done], n, IMU_SPI_TIMEOUT_MS) == HAL_OK);
    if (ok)
    {
      done = (uint16_t)(done + n);
      Board_StoKeepalive();
    }
  }
  return ok;
}

/* One chip select assertion, however many bytes. */
static bool transfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
  bool ok = false;

  if (s.ready && (len != 0U) && (len <= IMU_BUF))
  {
    const uint8_t *out = (tx != NULL) ? tx : s_zeros;

    cs(true);
    settle();
    ok = (HAL_SPI_TransmitReceive(&hspi2, out, rx, len, IMU_SPI_TIMEOUT_MS) == HAL_OK);
    settle();
    cs(false);
  }
  return ok;
}

/** Drain `extra` remaining cargo bytes off SPI2 in IMU_BUF chunks. */
static bool drain_rest(uint16_t extra)
{
  uint16_t left = extra;
  bool     ok = true;

  while (ok && (left > 0U))
  {
    const uint16_t step = (left > (uint16_t)sizeof(s.rx)) ? (uint16_t)sizeof(s.rx) : left;

    ok = imu_xfer(s_zeros, s.rx, step);
    left = (uint16_t)(left - step);
  }
  return ok;
}

/** One packet in, its `cap` bytes of cargo at the most and their count: whether it came whole. */
static bool packet_in(shtp_header_t *head, uint8_t *cargo, uint16_t cap, uint16_t *len)
{
  /* One chip select assertion for the header and the cargo behind it. */
  cs(true);
  settle();

  const bool     headed = HAL_SPI_TransmitReceive(&hspi2, s_zeros, s.rx,
                                                  SHTP_HEADER_LEN, IMU_SPI_TIMEOUT_MS) == HAL_OK;
  const bool     valid = headed && shtp_parse_header(s.rx, head);
  const bool     laden = valid && (head->length > SHTP_HEADER_LEN);
  const uint16_t rest = laden ? (uint16_t)(head->length - SHTP_HEADER_LEN) : 0U;
  /* Clocked out whole even when the caller cannot hold it: leaving bytes
     in the part desynchronises every later read. */
  const uint16_t take = (rest > (uint16_t)sizeof(s.rx)) ? (uint16_t)sizeof(s.rx) : rest;
  const bool     took = laden && imu_xfer(s_zeros, s.rx, take);

  if (took)
  {
    *len = (take > cap) ? cap : take;
    (void)memcpy(cargo, s.rx, *len);
  }
  const bool unladen = took && ((rest <= take) || drain_rest((uint16_t)(rest - take)));

  settle();
  cs(false);
  return unladen || (valid && !laden);
}

bool Board_ImuRead(uint8_t *channel, uint8_t *cargo, uint16_t cap,
                   uint16_t *len)
{
  const bool    asked = (channel != NULL) && (cargo != NULL) && (len != NULL);
  shtp_header_t head = { 0 };
  bool ok = false;

  if (asked)
  {
    *len = 0U;
  }
  if (asked && s.ready)
  {
    /* No gate here. */
    (void)intn_asserted();

    ok = packet_in(&head, cargo, cap, len);
    *channel = ok ? head.channel : *channel;
  }
  return ok;
}

void Board_ImuClock(uint32_t *kernel_hz, uint32_t *bitrate_hz)
{
  if (kernel_hz != NULL)  { *kernel_hz = s.kernel_hz; }
  if (bitrate_hz != NULL) { *bitrate_hz = s.bitrate_hz; }
}

/** `len` bytes clocked in deliberately without chip select. */
static bool transfer_unselected(uint8_t *out, uint8_t len)
{
  settle();
  const bool ok = imu_xfer(s_zeros, out, len);

  settle();
  return ok;
}

bool Board_ImuProbe(uint8_t *out, uint8_t len, bool select)
{
  bool ok = false;

  /* No upper check: len is a uint8_t and IMU_BUF is 320, so one cannot
     exceed the other. */
  if ((out != NULL) && (len != 0U) && (s.ready || Board_ImuInit()))
  {
    /* Wait the same way a read does. */
    (void)wait_intn(IMU_INTN_WAIT_MS);

    ok = select ? transfer(NULL, out, len) : transfer_unselected(out, len);
  }
  return ok;
}

#define IMU_WAKE_NEVER 0xFFFFU   /* the wake test's answer where none came */

/** The wake line held till the part asserts H_INTN, `budget` ms at the most: the ms it took, or IMU_WAKE_NEVER. */
static uint16_t wake_timed(uint16_t budget)
{
  const uint32_t start = HAL_GetTick();
  bool awake = false;

  wake(true);
  while (!awake && ((uint32_t)(HAL_GetTick() - start) < budget))
  {
    Board_StoKeepalive();
    awake = intn_asserted();
  }
  wake(false);
  return awake ? (uint16_t)(HAL_GetTick() - start) : IMU_WAKE_NEVER;
}

uint16_t Board_ImuWakeTest(uint16_t ms)
{
  const bool ready = s.ready || Board_ImuInit();
  uint16_t   answer = IMU_WAKE_NOT_READY;

  if (ready)
  {
    /* Empty first: H_INTN stays asserted while anything is queued, and a line
       that is already low answers nothing about the wake. */
    (void)Board_ImuDrain(IMU_WAKE_TEST_DRAIN);
  }
  if (ready && intn_asserted())
  {
    answer = IMU_WAKE_BUSY;         /* the answer would be a lie */
  }
  else if (ready)
  {
    answer = wake_timed((ms > IMU_WAKE_CAP) ? IMU_WAKE_CAP : ms);
  }
  else
  {
    /* Not ready. */
  }
  return answer;
}

static uint8_t pin_check_valid(uint8_t pin)
{
  GPIO_InitTypeDef gpio = {0};
  const uint16_t mask = (uint16_t)((uint32_t)1U << pin);
  uint8_t bits = 0U;

  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Chip select deasserted first, and this is not housekeeping. */
  if (pin != BOARD_IMU_SPI_PIN_FIRST)
  {
    GPIO_InitTypeDef cs = {0};

    cs.Pin = GPIO_PIN_12;
    cs.Mode = GPIO_MODE_OUTPUT_PP;
    cs.Pull = GPIO_NOPULL;
    cs.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &cs);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);   /* CSN idle high */
    imu_delay_ms(1U);
  }

  gpio.Pin = mask;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &gpio);

  HAL_GPIO_WritePin(GPIOB, mask, GPIO_PIN_SET);
  imu_delay_ms(1U);
  if (HAL_GPIO_ReadPin(GPIOB, mask) == GPIO_PIN_SET)   { bits |= 0x01U; }

  HAL_GPIO_WritePin(GPIOB, mask, GPIO_PIN_RESET);
  imu_delay_ms(1U);
  if (HAL_GPIO_ReadPin(GPIOB, mask) == GPIO_PIN_RESET) { bits |= 0x02U; }

  /* Released, with the MCU's own pulls. */
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &gpio);
  imu_delay_ms(2U);
  if (HAL_GPIO_ReadPin(GPIOB, mask) == GPIO_PIN_SET)   { bits |= 0x04U; }

  gpio.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &gpio);
  imu_delay_ms(2U);
  if (HAL_GPIO_ReadPin(GPIOB, mask) == GPIO_PIN_RESET) { bits |= 0x08U; }

  /* The pin is left as an input. */
  s.ready = false;
  return bits;
}

uint8_t Board_ImuPinCheck(uint8_t pin)
{
  const bool valid = (pin >= BOARD_IMU_SPI_PIN_FIRST)
                     && (pin < (BOARD_IMU_SPI_PIN_FIRST + BOARD_IMU_SPI_PIN_COUNT));

  return valid ? pin_check_valid(pin) : 0U;
}

static void note(uint8_t err)
{
  imu_note(&s.state, err);
}

/* Where the staged reset has got to: the bus to configure, the wait after one that failed, NRSTN
   held low, the part booting. */
#define IMU_STAGE_BUS   0U
#define IMU_STAGE_AGAIN 1U
#define IMU_STAGE_HOLD  2U
#define IMU_STAGE_WAIT  3U

/** The last Set Feature asked for, so it can be asked for again. */

/** Remember one, replacing an entry for the same report. */
static bool feature_keep(uint8_t report_id, uint32_t interval_us)
{
  bool kept = false;

  for (uint8_t i = 0U; (i < s.features) && !kept; i++)
  {
    if (s.feature_id_of[i] == report_id)
    {
      s.feature_us_of[i] = interval_us;
      kept = true;
    }
  }
  if (!kept && (s.features < IMU_FEATURES))
  {
    s.feature_id_of[s.features] = report_id;
    s.feature_us_of[s.features] = interval_us;
    s.features++;
    kept = true;
  }
  return kept;
}

bool Board_ImuSetFeature(uint8_t report_id, uint32_t interval_us)
{
  uint8_t payload[17];
  bool    set = false;

  if ((shtp_set_feature(payload, sizeof(payload), report_id, interval_us) != 0U) &&
      Board_ImuWrite(SHTP_CH_CONTROL, payload, sizeof(payload)))
  {
    /* Remembered only once it took. */
    s.feature_id = report_id;
    s.feature_us = interval_us;
    (void)feature_keep(report_id, interval_us);
    set = true;
  }
  return set;
}

void Board_ImuFeatureAsked(uint8_t *report_id, uint32_t *interval_us,
                           bool *pending)
{
  *report_id = s.feature_id;
  *interval_us = s.feature_us;
  *pending = s.feature_pending;
}

static void poll_init(void)
{
  switch (s.stage)
  {
    case IMU_STAGE_BUS:
      if (!Board_ImuBusInit())
      {
        note(BOARD_IMU_ERR_INIT);
        s.stage = IMU_STAGE_AGAIN;
        s.stage_at = HAL_GetTick();
      }
      else
      {
        HAL_GPIO_WritePin(IMU_BOOT_PORT, IMU_BOOT_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(IMU_RST_PORT, IMU_RST_PIN, GPIO_PIN_RESET);
        s.ready = false;                /* the part is not up till it has booted: held before, it is reset whole */
        s.stage = IMU_STAGE_HOLD;
        s.stage_at = HAL_GetTick();
      }
      break;

    case IMU_STAGE_AGAIN:
      if ((HAL_GetTick() - s.stage_at) >= IMU_RESET_WAIT_MS)
      {
        s.stage = IMU_STAGE_BUS;
      }
      break;

    case IMU_STAGE_HOLD:
      if ((HAL_GetTick() - s.stage_at) >= IMU_RESET_HOLD_MS)
      {
        HAL_GPIO_WritePin(IMU_RST_PORT, IMU_RST_PIN, GPIO_PIN_SET);
        s.stage = IMU_STAGE_WAIT;
        s.stage_at = HAL_GetTick();
      }
      break;

    default:
      if ((HAL_GetTick() - s.stage_at) >= IMU_RESET_WAIT_MS)
      {
        s.stage = IMU_STAGE_BUS;
        s.state.loop = BOARD_IMU_LOOP_RUN;
        note(BOARD_IMU_ERR_NONE);
        risen();
      }
      break;
  }
}

/* The part lost its supply. */
static void power_lost(void)
{
  if (s.state.loop != BOARD_IMU_LOOP_OFF)
  {
    s.state.loop = BOARD_IMU_LOOP_OFF;
    imu_forget(&s.state);
    s.ready = false;
    s.stage = IMU_STAGE_BUS;
    note(BOARD_IMU_ERR_POWER);
  }
}

/** Nothing queued and a feature still missing: the quiet moment the re-apply
    was waiting for. */
static bool reapply_due(void)
{
  return s.feature_pending && (s.state.cargoes > s.cargoes_at_reset)
         && ((HAL_GetTick() - s.last_cargo_ms) > IMU_QUIET_MS)
         && !intn_asserted();
}

/** One per turn. */
static void reapply_one(void)
{
  const uint8_t slot = s.feature_next;

  /* Not woken for it, the part is reset within the write (`woken_by_retry`): all before this one are owed again. */
  if (Board_ImuSetFeature(s.feature_id_of[slot], s.feature_us_of[slot]) && (s.feature_next == slot))
  {
    s.feature_next++;
    s.feature_pending = (s.feature_next < s.features);
  }
}

/* A read when one is due: its cargo absorbed, a failed one noted. */
static void read_cargo(uint8_t *cargo, uint16_t cap)
{
  uint8_t  channel = 0U;
  uint16_t len = 0U;

  if (!Board_ImuRead(&channel, cargo, cap, &len))
  {
    note(BOARD_IMU_ERR_READ);
  }
  else if (len > 0U)
  {
    s.last_cargo_ms = HAL_GetTick();
    imu_absorb(&s.state, channel, cargo, len);
  }
  else
  {
    /* An empty read. */
  }
}

void Board_ImuPoll(void)
{
  static uint8_t cargo[IMU_BUF];

  if (!Board_AfeOn())
  {
    power_lost();
  }
  /* Not while the host is configuring it, and not during the observer's
     borrow, the rail up for it alone. */
  else if ((s.state.loop == BOARD_IMU_LOOP_HELD)
           || Board_PowerAlone(BOARD_RAIL_AFE, BOARD_USER_THERMAL))
  {
    /* Left alone. */
  }
  else if ((s.state.loop == BOARD_IMU_LOOP_OFF) || (s.state.loop == BOARD_IMU_LOOP_INIT))
  {
    s.state.loop = BOARD_IMU_LOOP_INIT;
    poll_init();
  }
  else if (reapply_due())
  {
    reapply_one();
  }
  /* Nothing waiting is the common case and must cost nothing: one GPIO read
     and out. */
  else if (intn_asserted() || poll_due())
  {
    read_cargo(cargo, (uint16_t)sizeof(cargo));
  }
  else
  {
    /* Nothing waiting. */
  }
}

void Board_ImuState(board_imu_state_t *out)
{
  if (out != NULL)
  {
    *out = s.state;
  }
}

void Board_ImuHold(void)
{
  s.state.loop = BOARD_IMU_LOOP_HELD;
  s.stage = IMU_STAGE_BUS;

  /* A hold that lands mid-staged-reset leaves NRSTN low and the part half
     up, and every command the host then sends is refused or ignored -
     measured: hold, reset, Set Feature, resume, and the loop absorbed
     nothing. */
  if (Board_AfeOn() && !s.ready && !Board_ImuInit())
  {
    note(BOARD_IMU_ERR_INIT);
  }
}

void Board_ImuResume(void)
{
  /* Back to RUN when the part is still up, because the usual hold is to
     enable a report and going through init would reset the part and throw
     that away - measured: hold, Set Feature, resume, and the loop absorbed
     nothing afterwards. */
  s.state.loop = s.ready ? BOARD_IMU_LOOP_RUN : BOARD_IMU_LOOP_INIT;
}

uint8_t Board_ImuDrain(uint8_t limit)
{
  /* Reads through s.rx like everything else and throws the result away, so
     it needs no buffer of its own. */
  static uint8_t scratch[8];
  uint8_t channel = 0U;
  uint16_t len = 0U;
  uint8_t taken = 0U;

  /* One empty read is not the end of the queue. */
  uint8_t quiet = 0U;

  for (uint8_t i = 0U; (i < limit) && (quiet < IMU_QUIET_EMPTIES); i++)
  {
    if (!Board_ImuRead(&channel, scratch, (uint16_t)sizeof(scratch), &len))
    {
      break;
    }
    if (len == 0U)
    {
      quiet++;
      Board_StoKeepalive();
      HAL_Delay(2U);
      Board_StoKeepalive();
      continue;
    }
    quiet = 0U;
    taken++;
  }

  return taken;
}

bool Board_ImuWaitReady(uint32_t ms)
{
  return wait_intn(ms);
}

/* Measured on this board: the part answers a wake in under a millisecond,
   and then now and again does not answer one at all - twice in ten over
   eight seconds, and permanently after it had been left alone for a few
   minutes. */
static bool woken_by_retry(void)
{
  bool woken = false;

  for (uint8_t again = 0U; (again < IMU_WAKE_RETRIES) && !woken; again++)
  {
    wake(false);
    HAL_Delay(IMU_WAKE_RELEASE_MS);
    wake(true);
    woken = wait_intn(IMU_WAKE_WAIT_MS);
  }
  if (!woken)
  {
    wake(false);
    restart();
    (void)Board_ImuDrain(IMU_RESET_DRAIN);
    wake(true);
    woken = wait_intn(IMU_WAKE_WAIT_MS);
  }
  return woken;
}

/** Empty the part before speaking, then WAKE and wait to be let in. */
static void wake_for_write(void)
{
  (void)Board_ImuDrain(IMU_WRITE_DRAIN);
  wake(true);
  if (!wait_intn(IMU_WAKE_WAIT_MS) && !woken_by_retry())
  {
    note(BOARD_IMU_ERR_NOWAKE);
  }
}

/** The built frame out, full duplex: the part clocks its own cargo out while
    this one goes in. */
static bool transfer_frame(size_t n)
{
  cs(true);
  settle();
  wake(false);

  bool ok = HAL_SPI_TransmitReceive(&hspi2, s.tx, s.rx, (uint16_t)n,
                                    IMU_SPI_TIMEOUT_MS) == HAL_OK;

  shtp_header_t incoming;

  if (ok && (n >= SHTP_HEADER_LEN) && shtp_parse_header(s.rx, &incoming) &&
      (incoming.length > (uint16_t)n))
  {
    /* Discarded: this is the tail of something the part was already sending
       when the write went out, and the caller asked to write, not to read. */
    ok = drain_rest((uint16_t)(incoming.length - (uint16_t)n));
  }

  settle();
  cs(false);
  return ok;
}

bool Board_ImuWrite(uint8_t channel, const uint8_t *payload, uint16_t len)
{
  const bool   asked = s.ready && (channel < (uint8_t)(sizeof(s.seq) / sizeof(s.seq[0])));
  const size_t n = asked ? shtp_build(s.tx, sizeof(s.tx), channel, s.seq[channel], payload, len) : 0U;
  const bool   built = (n != 0U) && (n <= IMU_BUF);

  if (built)
  {
    wake_for_write();
  }
  const bool sent = built && transfer_frame(n);

  if (sent)
  {
    /* "Each channel and each direction has its own sequence number", 1.3.1. */
    s.seq[channel]++;
  }
  return sent;
}
