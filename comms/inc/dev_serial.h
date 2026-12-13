/** dev_serial.h - Byte serial device, the bottom of the comms stack. */
#ifndef DEV_SERIAL_H
#define DEV_SERIAL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** A port's own state, laid by the device that serves it (dev_uart.c's USART, the fake
    board's host port): the stack hands it back to the port's calls and never reads it. */
typedef struct dev_port dev_port_t;

typedef struct
{
  /** Take one received byte and the tick it arrived at.
      @return False when the receiver is empty. */
  bool (*get)(dev_port_t *ctx, uint8_t *byte, uint32_t *tick);

  /** Test and clear any sticky receive error.
      @return True if the receiver had faulted, in which case the caller must */
  bool (*fault)(dev_port_t *ctx);

  /** Send a whole frame. Blocking; the line is half duplex by convention. */
  void (*put)(dev_port_t *ctx, const uint8_t *data, uint16_t len);

  /** Free-running counter, wrapping at 2^32. */
  uint32_t (*ticks)(dev_port_t *ctx);

  /** Ticks per microsecond, for deriving protocol silence intervals. */
  uint32_t (*ticks_per_us)(dev_port_t *ctx);

  /** Discard anything buffered and clear all error flags. */
  void (*purge)(dev_port_t *ctx);

  dev_port_t *ctx;
} dev_serial_t;

/** The board's three serial ports, in link.h's order: 0 USART3 on the debug
    probe's VCP, 1 USART2 and 2 UART5 on RS485. */
#define DEV_UART_COUNT 3U

const dev_serial_t *dev_uart(uint8_t index);

/** What the schematic calls the port, for the console and for 0x47. */
const char *dev_uart_name(uint8_t index);

/** True for the two whose receiver hears their own transmission - RE is tied
    to GND on both transceivers, so their put() purges afterwards. */
bool dev_uart_rs485(uint8_t index);

/** Transmit four patterns on `index` and report which came back. */
uint8_t dev_uart_echo(uint8_t index, uint8_t *seen);

/** Bytes the receive ring had no room for, since boot. */
uint32_t dev_uart_dropped(uint8_t index);

/** The rate all three run. Not what the .ioc carries on the RS485 pair. */
uint32_t dev_uart_baud(void);

/** One port's actual rate: USART3 is always 115200 (the recovery path), the
    RS485 pair follows the calibration record's `link_baud`. */
uint32_t dev_uart_port_baud(uint8_t index);

/** Re-init USART2 and UART5 at `baud` - the record's value, applied from
    main() after the record loads and before link_init(). */
bool dev_uart_set_rs485_baud(uint32_t baud);

/** True if any serial port has an unread received byte or pending error. */
bool dev_uart_rx_pending(void);

#ifdef __cplusplus
}
#endif

#endif /* DEV_SERIAL_H */
