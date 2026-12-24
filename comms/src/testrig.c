/** testrig.c - Raw pin access. */
#include "testrig.h"

#include "board_hw.h"
#include "board_power.h"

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

  if (driving() && testrig_pin_allowed(port, pin)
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

  if (driving() && testrig_pin_allowed(port, pin))
  {
    /* PB2 is not a signal, it is a rail. */
    if ((port == 'B') && (pin == 2U))
    {
      done = level ? Board_PowerAcquire(BOARD_RAIL_AFE, BOARD_USER_HOST)
                   : Board_PowerRelease(BOARD_RAIL_AFE, BOARD_USER_HOST);
    }
    else
    {
      HAL_GPIO_WritePin(board_port(port), (uint16_t)(1UL << pin),
                        level ? GPIO_PIN_SET : GPIO_PIN_RESET);
      done = true;
    }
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

bool testrig_port_write(char port, uint16_t mask, uint16_t value)
{
  GPIO_TypeDef *g = board_port(port);
  bool done = false;

  if (driving() && (g != NULL))
  {
    /* Mask off the reserved pins rather than refusing the whole write: a
       fixture driving a bank of outputs should not have to know which bits
       this board keeps for itself. */
    uint16_t safe = mask;
    bool ok = true;

    for (uint8_t pin = 0U; pin < 16U; pin++)
    {
      if (!Board_PinUsable(port, pin))
      {
        safe &= (uint16_t)~(1UL << pin);
      }
    }

    /* PB2 is the AFE rail, reference-counted by board_power.c, not a raw pin. */
    if ((port == 'B') && ((safe & (1U << 2)) != 0U))
    {
      const bool level = (value & (1U << 2)) != 0U;

      ok = level ? Board_PowerAcquire(BOARD_RAIL_AFE, BOARD_USER_HOST)
                 : Board_PowerRelease(BOARD_RAIL_AFE, BOARD_USER_HOST);
      safe &= (uint16_t)~(1UL << 2);
    }

    if (ok)
    {
      /* BSRR is atomic: set bits in the low half, reset in the high half, no
         read-modify-write and so no window where another writer can interfere. */
      const uint16_t set = (uint16_t)(safe & value);
      const uint16_t clr = (uint16_t)(safe & (uint16_t)~value);

      g->BSRR = (uint32_t)set | ((uint32_t)clr << 16);
      done = true;
    }
  }
  return done;
}
