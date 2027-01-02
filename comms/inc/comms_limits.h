/** comms_limits.h - The wire's fixed numbers: reply sizes, part timeouts. */
#ifndef COMMS_LIMITS_H
#define COMMS_LIMITS_H

#include "board_limits.h"

/* ---- THE SERIAL LINK --------------------------------------------------- */

/* One rate for all three. */

#define DEV_UART_BAUD 115200U

/* The RS485 ports' slowest and fastest rate, as board_cal.c bounds the record's (CAL_BAUD_MIN, CAL_BAUD_MAX): below,
   the RTU silences outgrow the deadman's; above, nothing on the bench has been measured. */
#define LINK_RS485_BAUD_LEAST 9600U
#define LINK_RS485_BAUD_MOST  921600U

/* One Modbus RTU frame is 256 bytes at most; 512 keeps room past the sentinel slot. */

#define DEV_RING 512U

/** Bytes a port gives the link in one main-loop pass: at 10 Mbit a byte a microsecond outruns
    one a pass; the bound keeps a pass short for the STO keepalive. */
#define LINK_TAKE_MAX 32U

/* A character on the wire: start, eight of data, parity, stop. */
#define LINK_BITS_PER_CHAR 11U

/* ---- THE IMU, THROUGH A MODBUS REPLY ----------------------------------- */

/* What one Modbus reply can carry. */

#define IMU_CARGO 200U

/* Per read attempt, and eight of them: 40 ms worst case for a part that
   never answers. */

#define IMU_ANSWER_WAIT_MS 5U

/* The relation that matters, and the reason both files exist in one place: a
   cargo larger than the reply is truncated, and the board layer drops the
   rest rather than leaving it to desynchronise the next read. */
_Static_assert(IMU_CARGO <= IMU_BUF,
               "a Modbus reply cannot carry more than the driver read");

#endif /* COMMS_LIMITS_H */
