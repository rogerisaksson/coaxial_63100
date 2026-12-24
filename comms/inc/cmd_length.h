/** cmd_length.h - A request's length, and whether it may be broadcast, by its own bytes. */
#ifndef CMD_LENGTH_H
#define CMD_LENGTH_H

#include <stdbool.h>
#include <stdint.h>

/** Full PDU length of the request these bytes begin, or 0 when the bytes so
    far cannot prove it. */
uint16_t cmd_request_length(const uint8_t *pdu, uint16_t have);

/** Full PDU length of the standard answer these bytes begin - another node's, heard on the bus -, or 0
    when the bytes so far cannot prove it: a custom command's answers are their own shapes. */
uint16_t cmd_answer_length(const uint8_t *pdu, uint16_t have);

/** Whether every unit on the bus may act on this whole request at once, `len` bytes: the joints' banks written, each
    unit its slice, and the clock's latch. Any other - an arming, a bypass, a calibration, a unit id, a reset - is
    one board's, asked by its address. */
bool cmd_request_shared(const uint8_t *pdu, uint16_t len);

#endif
