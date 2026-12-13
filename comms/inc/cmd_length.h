/** cmd_length.h - The request-length oracle mb_rtu's early path asks. */
#ifndef CMD_LENGTH_H
#define CMD_LENGTH_H

#include <stdint.h>

/** Full PDU length of the request these bytes begin, or 0 when the bytes so
    far cannot prove it. */
uint16_t cmd_request_length(const uint8_t *pdu, uint16_t have);

/** Full PDU length of the standard answer these bytes begin - another node's, heard on the bus -, or 0
    when the bytes so far cannot prove it: a custom command's answers are their own shapes. */
uint16_t cmd_answer_length(const uint8_t *pdu, uint16_t have);

#endif
