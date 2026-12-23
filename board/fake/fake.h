/** fake.h - What board/fake's ports and clock give the host's ctypes and board/native. */
#ifndef FAKE_H
#define FAKE_H

#include <stdint.h>

/* fake_uart.c: one pass of main()'s loop, as far as the fake builds it; the console's key; the
   clock alone `us` on; the clock's microseconds. The exchange's clock `us` on with a pass after:
   fake_drivers.c's, and native.c's in its place, which runs the timer's edges in the step. */
void fake_loop(void);
void fake_console_poll(void);
void fake_advance(uint32_t us);
void fake_clock_step(uint32_t us);
uint32_t fake_clock_us(void);

/* fake_uart.c, the host's side through ctypes: the record and the stack up; a byte's time on
   the wire; bytes in on a port at the line's pace; what a port sent; a request on the console
   port and its answer. */
void fake_open(void);
void fake_char_us(uint32_t us);
void fake_hear(uint8_t port, uint8_t byte);
void fake_hear_frame(uint8_t port, const uint8_t *data, uint16_t len);
uint16_t fake_said(uint8_t port, uint8_t *out, uint16_t cap);
uint16_t fake_exchange(const uint8_t *req, uint16_t len, uint8_t *out, uint16_t cap);

#endif /* FAKE_H */
