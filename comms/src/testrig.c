/** testrig.c - Raw pin access. */
#include "testrig.h"

#include "board_hw.h"
#include "board_power.h"

/** PB2, AFE_ON: the analog front end's rail, counted by board_power.c - no raw pin. */
#define AFE_RAIL_PORT 'B'
#define AFE_RAIL_PIN  2U
#define AFE_RAIL_BIT  (1UL << AFE_RAIL_PIN)

static bool s_open;

bool testrig_open(void)
{
  return s_open;
}

bool testrig_gate(uint32_t key, bool open)
{
  bool took = false;

  if (key == TESTRIG_KEY)
  {
    s_open = open;
    took = true;
  }
  return took;
}

/* Whether the rig may drive: its gate open, and no stage armed - a pin moved under one is the STO keepalive's, or the
   front end's that the stage is sensed by. */
static bool driving(void)
{
  return s_open && !Board_PwmIsEnabled();
}

/* Which pins are refused is the board's answer, not this file's: one list,
   the pin table the channels command reports, since two lists of what PB10
   is are one edit away from disagreeing. */
bool testrig_pin_allowed(char port, uint8_t pin)
{
  bool allowed = false;

  if ((board_port(port) != NULL) && (pin <= 15U))
  {
    allowed = Board_PinUsable(port, pin);
  }
  return allowed;
}

bool testrig_pin_mode(char port, uint8_t pin, uint8_t mode, uint8_t pull)
{
  static const uint32_t MODE[4] =
  {
    GPIO_MODE_INPUT, GPIO_MODE_OUTPUT_PP, GPIO_MODE_OUTPUT_OD, GPIO_MODE_ANALOG
  };
  static const uint32_t PULL[3] = { GPIO_NOPULL, GPIO_PULLUP, GPIO_PULLDOWN };
  bool done = false;

  const bool is_rail = (port == AFE_RAIL_PORT) && (pin == AFE_RAIL_PIN);

  if (driving() && testrig_pin_allowed(port, pin) && !is_rail
      && (mode <= TESTRIG_MODE_ANALOG) && (pull <= TESTRIG_PULL_DOWN))
  {
    GPIO_InitTypeDef init = { 0 };

    init.Pin   = (uint32_t)(1UL << pin);
    init.Mode  = MODE[mode];
    init.Pull  = PULL[pull];
    init.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(board_port(port), &init);
    done = true;
  }
  return done;
}

bool testrig_pin_read(char port, uint8_t pin, bool *level)
{
  bool read = false;

  /* Reads need no gate: sensing a pin cannot damage anything, and a fixture
     wants this far more often than it wants to drive - one no table names too. */
  if ((board_port(port) != NULL) && (pin <= 15U) && !Board_PinReserved(port, pin))
  {
    *level = (HAL_GPIO_ReadPin(board_port(port), (uint16_t)(1UL << pin)) == GPIO_PIN_SET);
    read = true;
  }
  return read;
}

bool testrig_pin_write(char port, uint8_t pin, bool level)
{
  bool done = false;

  if (!driving() || !testrig_pin_allowed(port, pin))
  {
    /* Not a pin to drive now. */
  }
  else if ((port == AFE_RAIL_PORT) && (pin == AFE_RAIL_PIN))
  {
    /* PB2 is not a signal, it is a rail. */
    done = level ? Board_PowerAcquire(BOARD_RAIL_AFE, BOARD_USER_HOST)
                 : Board_PowerRelease(BOARD_RAIL_AFE, BOARD_USER_HOST);
  }
  else
  {
    HAL_GPIO_WritePin(board_port(port), (uint16_t)(1UL << pin),
                      level ? GPIO_PIN_SET : GPIO_PIN_RESET);
    done = true;
  }
  return done;
}

bool testrig_port_read(char port, uint16_t *value)
{
  GPIO_TypeDef *g = board_port(port);
  bool read = false;

  if (g != NULL)
  {
    *value = (uint16_t)(g->IDR & 0xFFFFU);
    read = true;
  }
  return read;
}

/* `mask` without the pins this board keeps for itself: they are masked off rather than the whole write refused, as a
   fixture driving a bank of outputs should not have to know which bits they are. */
static uint16_t pins_ours(char port, uint16_t mask)
{
  uint16_t ours = mask;

  for (uint8_t pin = 0U; pin < 16U; pin++)
  {
    ours = Board_PinUsable(port, pin) ? ours : (ours & (uint16_t)~(1UL << pin));
  }
  return ours;
}

bool testrig_port_write(char port, uint16_t mask, uint16_t value)
{
  GPIO_TypeDef *g = board_port(port);
  const bool drives = driving() && (g != NULL);
  const uint16_t ours = drives ? pins_ours(port, mask) : 0U;
  const bool rail = (port == AFE_RAIL_PORT) && ((ours & AFE_RAIL_BIT) != 0U);
  const bool level = (value & AFE_RAIL_BIT) != 0U;
  bool ok = drives;

  /* PB2 is the AFE rail, reference-counted by board_power.c, not a raw pin. */
  if (rail)
  {
    ok = level ? Board_PowerAcquire(BOARD_RAIL_AFE, BOARD_USER_HOST)
               : Board_PowerRelease(BOARD_RAIL_AFE, BOARD_USER_HOST);
  }

  if (ok)
  {
    /* BSRR is atomic: set bits in the low half, reset in the high half, no
       read-modify-write and so no window where another writer can interfere. */
    const uint16_t raw = rail ? (uint16_t)(ours & ~AFE_RAIL_BIT) : ours;
    const uint16_t set = (uint16_t)(raw & value);
    const uint16_t clr = (uint16_t)(raw & (uint16_t)~value);

    g->BSRR = (uint32_t)set | ((uint32_t)clr << 16);
  }
  return ok;
}
