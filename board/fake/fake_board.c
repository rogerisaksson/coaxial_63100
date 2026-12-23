/** fake_board.c - The board API on the host, every call answered neutrally. */

/* No part fitted, nothing read, every out-parameter zeroed, every setting taken (a NULL
   refusal): so the offline suites drive comms/ through its own wire
   (tools/cores/fakeboard.py). Generated once from the prototypes; what a check needs is
   answered by hand - the clocks here, the AFE rail, the PWM, the channel table and the raw
   codes in fake_drivers.c. Here what native:// takes from the fake board too - the console,
   the clock tree, the self test, the test rig -; fake_drivers.c stands in for board/src's
   drivers, which native:// builds in its place (tools/cores/native.py): a function is
   defined once in a build, none weak. The record is board/src/board_cal.c over
   fake_flash.c, the thermal observer board/src/board_thermal.c, the acquisition
   board/src/board_daq.c. */
#include "board/adc.h"
#include "board/clock.h"
#include "board/handover.h"
#include "board/io.h"
#include "board/selftest.h"
#include "board_hw.h"
#include "testrig.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* The console's words on the host's stdout, where the stand-in's printf wrote them. */
void Board_ConsoleWrite(const uint8_t *data, uint16_t len)
{
  /* misra-deviation(21.6): the fake board's console is the host's stdout */
  (void)fwrite(data, 1U, len, stdout);
}

/* The board's clock tree, as its own has it: SYSCLK 475 MHz with HCLK half of it. */
#define FAKE_SYSCLK_HZ 475000000U

uint32_t SystemCoreClock = FAKE_SYSCLK_HZ;

uint32_t Board_AdcClockHz(void)
{
  return (uint32_t)0;
}

void Board_BootStay(void)
{
}

uint32_t Board_HclkHz(void)
{
  return FAKE_SYSCLK_HZ / 2U;
}

uint8_t Board_SelfTest(board_check_t *out, uint8_t capacity)
{
  (void)capacity;
  if (out != NULL)
  {
    (void)memset(out, 0, sizeof *out);
  }
  return (uint8_t)0;
}

uint32_t Board_SysClkHz(void)
{
  return FAKE_SYSCLK_HZ;
}

uint8_t Board_SysClkSource(void)
{
  return (uint8_t)0;
}

void Board_Uid(uint8_t *out)
{
  if (out != NULL)
  {
    (void)memset(out, 0, 12U);         /* three words off UID_BASE */
  }
}

bool testrig_gate(uint32_t key, bool open)
{
  (void)key;
  (void)open;
  return false;
}

bool testrig_open(void)
{
  return false;
}

bool testrig_pin_allowed(char port, uint8_t pin)
{
  (void)port;
  (void)pin;
  return false;
}

bool testrig_pin_mode(char port, uint8_t pin, uint8_t mode, uint8_t pull)
{
  (void)port;
  (void)pin;
  (void)mode;
  (void)pull;
  return false;
}

bool testrig_pin_read(char port, uint8_t pin, bool *level)
{
  (void)port;
  (void)pin;
  if (level != NULL)
  {
    (void)memset(level, 0, sizeof *level);
  }
  return true;
}

bool testrig_pin_write(char port, uint8_t pin, bool level)
{
  (void)port;
  (void)pin;
  (void)level;
  return false;
}

bool testrig_port_read(char port, uint16_t *value)
{
  (void)port;
  if (value != NULL)
  {
    (void)memset(value, 0, sizeof *value);
  }
  return true;
}

bool testrig_port_write(char port, uint16_t mask, uint16_t value)
{
  (void)port;
  (void)mask;
  (void)value;
  return false;
}
