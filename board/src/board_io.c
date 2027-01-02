/** board_io.c - Discrete I/O: AFE_ON and PE15, plus the console-mode request. */
#include "board.h"
#include "board_hw.h"

#include "link.h"

/* Every pin this board uses for something, reserved ones included. */
typedef struct
{
  char        port;
  uint8_t     number;
  const char *pin;
  uint8_t     dir;
  const char *signal;
  bool        usable;    /**< a host may drive it through the test path */
  bool        sampled;   /**< it goes in a DAQ record */
} DigitalDesc;

static const DigitalDesc s_digital[] =
{
  { 'B',  2U, "PB2",  BOARD_DIR_OUT,   "AFE_ON",              true,  true   },
  /* nFAULT: an input as TIM1_BKIN too, and IDR still reads it. */
  { 'E', 15U, "PE15", BOARD_DIR_IN,    "nFAULT/TIM1_BKIN",    false, true   },
  { 'E', 14U, "PE14", BOARD_DIR_OUT,   "UART5_TERM",          true,  false  },
  /* The STO chain's proof that main() is still turning. */
  { 'A', 10U, "PA10", BOARD_DIR_OUT,   "KEEPALIVE",           true,  true   },
  /* The six gate signals. */
  { 'E',  8U, "PE8",  BOARD_DIR_OUT,   "TIM1_CH1N/PWMUL",     false, true   },
  { 'E',  9U, "PE9",  BOARD_DIR_OUT,   "TIM1_CH1/PWMUH",      false, true   },
  { 'E', 10U, "PE10", BOARD_DIR_OUT,   "TIM1_CH2N/PWMVL",     false, true   },
  { 'E', 11U, "PE11", BOARD_DIR_OUT,   "TIM1_CH2/PWMVH",      false, true   },
  { 'E', 12U, "PE12", BOARD_DIR_OUT,   "TIM1_CH3N/PWMWL",     false, true   },
  { 'E', 13U, "PE13", BOARD_DIR_OUT,   "TIM1_CH3/PWMWH",      false, true   },
  { 'B', 10U, "PB10", BOARD_DIR_OUT,   "USART3_TX",           false, false  },
  { 'B', 11U, "PB11", BOARD_DIR_IN,    "USART3_RX",           false, false  },
  { 'A', 13U, "PA13", BOARD_DIR_INOUT, "JTMS/SWDIO",          false, false  },
  { 'A', 14U, "PA14", BOARD_DIR_IN,    "JTCK/SWCLK",          false, false  },
  { 'A', 15U, "PA15", BOARD_DIR_IN,    "JTDI",                false, false  },
  { 'B',  3U, "PB3",  BOARD_DIR_OUT,   "JTDO/TRACESWO",       false, false  },
  { 'B',  4U, "PB4",  BOARD_DIR_IN,    "NJTRST",              false, false  },
  { 'B', 12U, "PB12", BOARD_DIR_OUT,   "SPI2_NSS/H_CSN",      false, false  },
  { 'B', 13U, "PB13", BOARD_DIR_OUT,   "SPI2_SCK",            false, false  },
  { 'B', 14U, "PB14", BOARD_DIR_IN,    "SPI2_MISO",           false, false  },
  { 'B', 15U, "PB15", BOARD_DIR_OUT,   "SPI2_MOSI",           false, false  },
  { 'D',  8U, "PD8",  BOARD_DIR_IN,    "IMU H_INTN",          false, false  },
  { 'D',  9U, "PD9",  BOARD_DIR_OUT,   "IMU PS0/WAKE",        false, false  },
  { 'D', 10U, "PD10", BOARD_DIR_OUT,   "IMU NRSTN",           false, false  },
  { 'D', 11U, "PD11", BOARD_DIR_OUT,   "IMU BOOTN",           false, false  },
  { 'E',  2U, "PE2",  BOARD_DIR_OUT,   "SPI4_SCK",            false, false  },
  { 'E',  4U, "PE4",  BOARD_DIR_OUT,   "SPI4_NSS/A1335_CS",   false, false  },
  { 'E',  5U, "PE5",  BOARD_DIR_IN,    "SPI4_MISO",           false, false  },
  { 'E',  6U, "PE6",  BOARD_DIR_OUT,   "SPI4_MOSI",           false, false  },
};

/* What is fitted, as against what it is wired to. */
typedef struct
{
  const char *name;
  const char *what;
  const char *where;
  const char *power;
  uint8_t     probe;
} PartDesc;

#define PART_PROBE_NONE 0U
#define PART_PROBE_AFE  1U
#define PART_PROBE_IMU  2U
#define PART_PROBE_ANGLE 3U

static const PartDesc s_parts[] =
{
  { "STM32H753VIT6", "the MCU, 475 MHz", "U3", "", PART_PROBE_NONE },
  { "BNO085", "9-axis IMU, SHTP", "SPI2, U13", "AFE_ON", PART_PROBE_IMU },
  { "A1335", "magnetic angle sensor", "SPI4, U14", "AFE_ON",
    PART_PROBE_ANGLE },
  { "AFE", "phase chains + ADC ref", "PB2 switches it", "", PART_PROBE_AFE },
  { "UART5 termination", "120 ohm across the pair", "PE14 switches it", "",
    PART_PROBE_NONE },
  { "2EDL8034 x3", "half bridge gate drivers", "PE8..PE13, TIM1",
    "STO chain", PART_PROBE_NONE },
  { "IAUCN10S7N021", "bridge FETs, 63 V 100 A", "HalfBridge x3",
    "STO chain", PART_PROBE_NONE },
  { "NTC", "thermistor", "ADC3", "AFE_ON", PART_PROBE_AFE },
  { "DC link divider", "49.9k/2.2k, 78.15 V FS", "ADC", "AFE_ON",
    PART_PROBE_AFE },
  { "USART3", "console or Modbus RTU", "PB10/PB11", "", PART_PROBE_NONE },
};

uint8_t Board_PartCount(void)
{
  return (uint8_t)(sizeof(s_parts) / sizeof(s_parts[0]));
}

/* Powered and answering, powered and silent, or unpowered. */
static uint8_t probed(bool ready)
{
  return !Board_AfeOn() ? BOARD_PART_UNPOWERED
                        : (ready ? BOARD_PART_READY : BOARD_PART_SILENT);
}

bool Board_Part(uint8_t index, board_part_t *info)
{
  bool known = false;

  if ((index < Board_PartCount()) && (info != NULL))
  {
    const PartDesc *p = &s_parts[index];

    info->name  = p->name;
    info->what  = p->what;
    info->where = p->where;
    info->power = p->power;
    switch (p->probe)
    {
      case PART_PROBE_AFE:   info->state = probed(true);               break;
      case PART_PROBE_IMU:   info->state = probed(Board_ImuReady());   break;
      case PART_PROBE_ANGLE: info->state = probed(Board_AngleReady()); break;
      default:               info->state = BOARD_PART_UNKNOWN;         break;  /* no value expected */
    }
    known = true;
  }
  return known;
}

uint8_t Board_DigitalCount(void)
{
  return (uint8_t)(sizeof(s_digital) / sizeof(s_digital[0]));
}

bool Board_DigitalChan(uint8_t index, board_dchan_t *info)
{
  bool known = false;

  if ((index < Board_DigitalCount()) && (info != NULL))
  {
    const DigitalDesc *d = &s_digital[index];

    info->pin    = d->pin;
    info->dir    = d->dir;
    info->signal = d->signal;
    info->usable = d->usable;
    known = true;
  }
  return known;
}

uint8_t Board_DigitalSampledCount(void)
{
  uint8_t n = 0U;

  for (uint8_t i = 0U; i < Board_DigitalCount(); i++)
  {
    n = (uint8_t)(n + (s_digital[i].sampled ? 1U : 0U));
  }
  return n;
}

bool Board_DigitalSampledChan(uint8_t slot, board_dchan_t *info)
{
  uint8_t n = 0U;
  bool    found = false;

  for (uint8_t i = 0U; !found && (i < Board_DigitalCount()); i++)
  {
    found = s_digital[i].sampled && (n == slot) && Board_DigitalChan(i, info);
    n = s_digital[i].sampled ? (uint8_t)(n + 1U) : n;
  }
  return found;
}

uint32_t Board_DigitalMask(void)
{
  uint32_t bits = 0U;
  uint8_t slot = 0U;

  /* The SAMPLED rows, not the writable ones. */
  for (uint8_t i = 0U; (i < Board_DigitalCount()) && (slot < 32U); i++)
  {
    const DigitalDesc *d = &s_digital[i];

    if (!d->sampled)
    {
      continue;
    }
    if ((board_port(d->port)->IDR & (1UL << d->number)) != 0U)
    {
      bits |= ((uint32_t)1U << slot);
    }
    slot++;
  }
  return bits;
}

/* The table's row of a pin, NULL where it holds none. */
static const DigitalDesc *pin_row(char port, uint8_t pin)
{
  const DigitalDesc *row = NULL;

  for (uint8_t i = 0U; (row == NULL) && (i < Board_DigitalCount()); i++)
  {
    if ((s_digital[i].port == port) && (s_digital[i].number == pin))
    {
      row = &s_digital[i];
    }
  }
  return row;
}

bool Board_PinUsable(char port, uint8_t pin)
{
  const DigitalDesc *row = pin_row(port, pin);

  /* Not in the table at all: nothing here says what it drives, so no host may - an RS485 pair's driver enable was
     one such, and an amplifier's output on a converter's input. */
  return (row != NULL) && row->usable;
}

bool Board_PinReserved(char port, uint8_t pin)
{
  const DigitalDesc *row = pin_row(port, pin);

  return (row != NULL) && !row->usable;
}

/* PB2 as last written, MX_GPIO_Init's low first: the polls ask three times
   a pass, and a register read is costly in the emulator. */
static volatile bool s_afe_on;

bool Board_AfeOn(void)
{
  return s_afe_on;
}

void Board_SetAfeOn(bool on)
{
  s_afe_on = on;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool Board_Pe15(void)
{
  return (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_15) == GPIO_PIN_SET);
}

void Board_SetTermination(bool closed)
{
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_14, closed ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Board_RequestConsoleMode(void)
{
  link_request_close();
}
