/** fake_uart.c - The host's serial ports, for the fake board. */

/* Bytes in from the host at 115200's pace, a frame out to it, a clock of one tick a
   microsecond that the exchange steps. */
#include "board/adc.h"
#include "board/cal.h"
#include "board/clock.h"
#include "board/daq.h"
#include "board/handover.h"
#include "board/thermal.h"
#include "board_hw.h"
#include "dev_serial.h"
#include "fake.h"
#include "link.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* A character at 115200 8N1: 10 bits, 86.8 us. */
#define FAKE_CHAR_US 87U
#define FAKE_BYTES   4096U

/* How long an exchange waits for its answer: past t3.5 and any handler. */
#define FAKE_WAIT_US 50000U

static struct
{
  uint8_t  in[FAKE_BYTES];
  uint32_t at[FAKE_BYTES];
  uint16_t head;
  uint16_t tail;
  uint8_t  out[FAKE_BYTES];
  uint16_t out_len;
} s_port[DEV_UART_COUNT];

static uint32_t s_clock;
static uint32_t s_char_us = FAKE_CHAR_US;

static bool get(void *ctx, uint8_t *byte, uint32_t *tick)
{
  const uint8_t i = (uint8_t)(uintptr_t)ctx;
  bool          got = false;

  if (s_port[i].head != s_port[i].tail)
  {
    *byte = s_port[i].in[s_port[i].tail];
    *tick = s_port[i].at[s_port[i].tail];
    s_port[i].tail = (uint16_t)((s_port[i].tail + 1U) % FAKE_BYTES);
    got = true;
  }
  return got;
}

static bool fault(void *ctx)
{
  (void)ctx;
  return false;
}

static void put(void *ctx, const uint8_t *data, uint16_t len)
{
  uint8_t i = (uint8_t)(uintptr_t)ctx;
  uint16_t room = (uint16_t)(FAKE_BYTES - s_port[i].out_len);
  uint16_t n = (len < room) ? len : room;

  (void)memcpy(&s_port[i].out[s_port[i].out_len], data, n);
  s_port[i].out_len = (uint16_t)(s_port[i].out_len + n);
}

static uint32_t ticks(void *ctx)
{
  (void)ctx;
  return s_clock;
}

/* Milliseconds. Weak: board/native's moves its clock. */
__attribute__((weak)) uint32_t HAL_GetTick(void)
{
  return s_clock / 1000U;
}

/* The cycle counter: SYSCLK's cycles on the microsecond clock, wrapping as DWT does. Weak:
   board/native's moves its clock. */
__attribute__((weak)) uint32_t Board_Cycles(void)
{
  return s_clock * (SystemCoreClock / 1000000U);
}

/** console.c's one key without its printf, the host's stdout here: 'm' hands the console's
    line to the binary link again after the host gave it back (0x48) - without it a released
    board went silent for every later session in the process. */
void fake_console_poll(void)
{
  const dev_serial_t *dev = dev_uart(0);
  uint8_t rx;
  uint32_t tick = 0U;

  if (!link_active() && dev->get(dev->ctx, &rx, &tick))
  {
    if ((rx == (uint8_t)'m') || (rx == (uint8_t)'M'))
    {
      link_open();
    }
  }
}

/* One pass of main()'s loop, as far as the fake builds it. */
void fake_loop(void)
{
  link_poll();
  if (!link_busy())
  {
    Board_DaqPoll();
    Board_ThermalPoll();
  }
  fake_console_poll();
}

/** The exchange's clock `us` on, a pass of main()'s loop after: weak, board/native
    runs the timer's edges that fall in the step. */
__attribute__((weak)) void fake_advance(uint32_t us)
{
  s_clock += us;
  fake_loop();
}

/** The clock alone `us` on: board/native's, whose own clock this follows. */
void fake_clock_step(uint32_t us)
{
  s_clock += us;
}

static uint32_t ticks_per_us(void *ctx)
{
  (void)ctx;
  return 1U;
}

static void purge(void *ctx)
{
  uint8_t i = (uint8_t)(uintptr_t)ctx;

  s_port[i].tail = s_port[i].head;
}

const dev_serial_t *dev_uart(uint8_t index)
{
  static dev_serial_t devs[DEV_UART_COUNT];
  const dev_serial_t *dev = NULL;

  if (index < DEV_UART_COUNT)
  {
    devs[index] = (dev_serial_t){get, fault, put, ticks, ticks_per_us, purge,
                                 (void *)(uintptr_t)index};
    dev = &devs[index];
  }
  return dev;
}

const char *dev_uart_name(uint8_t index)
{
  static const char *const names[DEV_UART_COUNT] = {"USART3", "USART2", "UART5"};

  return (index < DEV_UART_COUNT) ? names[index] : "?";
}

/* USART2 and UART5 are the RS485 pair: their receivers hear their own transmission, so
   an echo matches all four patterns. */
bool dev_uart_rs485(uint8_t index)
{
  return (index != LINK_CONSOLE) && (index < DEV_UART_COUNT);
}

uint8_t dev_uart_echo(uint8_t index, uint8_t *seen)
{
  bool heard = dev_uart_rs485(index);

  if (seen != NULL)
  {
    *seen = heard ? 4U : 0U;
  }
  return heard ? 0x0FU : 0U;
}

uint32_t dev_uart_dropped(uint8_t index)
{
  (void)index;
  return 0U;
}

uint32_t dev_uart_baud(void)
{
  return 115200U;
}

uint32_t dev_uart_port_baud(uint8_t index)
{
  (void)index;
  return 115200U;
}

bool dev_uart_rx_pending(void)
{
  bool pending = false;

  for (uint8_t i = 0U; (i < DEV_UART_COUNT) && !pending; i++)
  {
    pending = (s_port[i].head != s_port[i].tail);
  }
  return pending;
}

/* The host's side, through ctypes. */

/** The record and the stack up, the console port in binary mode, as a host's 'm' leaves it. */
void fake_open(void)
{
  Board_CalInit();
  Board_BootInit();              /* main()'s order: the handover before link_init */
  (void)memset(s_port, 0, sizeof s_port);
  s_clock = 0U;
  s_char_us = FAKE_CHAR_US;
  link_init();
  Board_ThermalInit();
  link_open();
}

/** Microseconds a byte on the wire takes (87 at 115 200, 1 at 10 Mbit/s). */
void fake_char_us(uint32_t us)
{
  s_char_us = (us > 0U) ? us : 1U;
}

/** A byte in on `port` at the line's pace, the stack pumped as it lands: a bus's share of a
    frame, each board on it hearing it. */
void fake_hear(uint8_t port, uint8_t byte)
{
  if (port < DEV_UART_COUNT)
  {
    fake_advance(s_char_us);
    const uint16_t next = (uint16_t)((s_port[port].head + 1U) % FAKE_BYTES);
    if (next != s_port[port].tail)
    {
      s_port[port].in[s_port[port].head] = byte;
      s_port[port].at[s_port[port].head] = s_clock;
      s_port[port].head = next;
    }
    fake_advance(0U);
  }
}

/** `len` bytes of a frame in on `port` at the line's pace, one call from the host. */
void fake_hear_frame(uint8_t port, const uint8_t *data, uint16_t len)
{
  for (uint16_t k = 0U; k < len; k++)
  {
    fake_hear(port, data[k]);
  }
}

/** What `port` sent since the last call, into `out`; its length. */
uint16_t fake_said(uint8_t port, uint8_t *out, uint16_t cap)
{
  uint16_t n = 0U;

  if ((port < DEV_UART_COUNT) && ((out != NULL) || (cap == 0U)))
  {
    n = (s_port[port].out_len < cap) ? s_port[port].out_len : cap;
    if (n > 0U)
    {
      (void)memcpy(out, s_port[port].out, n);
    }
    const uint16_t rem = (uint16_t)(s_port[port].out_len - n);
    if (rem > 0U)
    {
      (void)memmove(s_port[port].out, &s_port[port].out[n], rem);
    }
    s_port[port].out_len = rem;
  }
  return n;
}

/** `req` in on the console port at the line's pace, the stack pumped until its answer
    is out or FAKE_WAIT_US have passed; the answer into `out`, its length returned. */
uint16_t fake_exchange(const uint8_t *req, uint16_t len, uint8_t *out, uint16_t cap)
{
  s_port[LINK_CONSOLE].out_len = 0U;
  for (uint16_t k = 0U; k < len; k++)
  {
    fake_hear(LINK_CONSOLE, req[k]);
  }
  for (uint32_t waited = 0U; (waited < FAKE_WAIT_US) && (s_port[LINK_CONSOLE].out_len == 0U);
       waited += 100U)
  {
    fake_advance(100U);
  }
  return fake_said(LINK_CONSOLE, out, cap);
}
