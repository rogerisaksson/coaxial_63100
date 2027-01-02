/** modbus_rtu.h - Modbus RTU transport: framing, addressing, CRC. */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "modbus_slave.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Maximum RTU ADU: unit id + 253 PDU bytes + 2 CRC. */
#define MB_RTU_ADU_MAX 256U

/** Smallest possible ADU: unit id + function code + CRC. */
#define MB_RTU_ADU_MIN 4U

/** Broadcast address. Acted upon, never answered. */
#define MB_RTU_BROADCAST 0U

/** The highest unit address a server may have: 248..255 are reserved (MODBUS over Serial Line V1.02). */
#define MB_RTU_UNIT_MOST 247U

/** Diagnostic counters, named as in MODBUS over Serial Line V1.02. */
typedef struct
{
  uint32_t bus_message;        /**< every frame seen on the bus */
  uint32_t bus_comm_error;     /**< CRC failures and framing/overrun drops */
  uint32_t server_message;     /**< frames addressed to this unit */
  uint32_t server_exception;   /**< exception responses sent */
  uint32_t server_no_response; /**< frames handled with no reply */
  uint32_t char_overrun;       /**< frames lost to a UART overrun */
} mb_rtu_counters_t;

/** A length oracle, for ending a frame without the silence: a request's, or an answer's. */
typedef uint16_t (*mb_rtu_length_fn)(const uint8_t *pdu, uint16_t have);

/** Whether a request may be asked of every unit at once: @p pdu whole, @p len bytes. */
typedef bool (*mb_rtu_shared_fn)(const uint8_t *pdu, uint16_t len);

/** What the receiver has, each past the one before it till the frame is taken. */
typedef enum
{
  MB_RTU_IDLE = 0,             /**< nothing: the next byte begins a frame */
  MB_RTU_RECEIVING,            /**< a frame coming in, whole so far */
  MB_RTU_BAD,                  /**< one to be thrown away: a gap between two characters, or more than it can hold */
  MB_RTU_OVERRUN               /**< one the UART lost bytes of, or framed wrong */
} mb_rtu_rx_t;

typedef struct
{
  mb_slave_t *slave;
  uint8_t     unit_id;
  mb_rtu_length_fn length_hint;   /**< NULL: every frame waits t3.5 */
  mb_rtu_length_fn answer_hint;   /**< NULL: another node's answer waits t3.5 */
  mb_rtu_shared_fn shared;        /**< NULL: any request is acted on by broadcast */

  uint32_t t15_ticks;
  uint32_t t35_ticks;

  uint8_t  rx[MB_RTU_ADU_MAX];
  uint16_t rx_len;
  mb_rtu_rx_t receiver;
  uint32_t last_event_ticks;

  uint8_t  tx[MB_RTU_ADU_MAX];
  uint16_t tx_len;

  mb_rtu_counters_t counters;
} mb_rtu_t;

/** Initialise the transport.
    @param  unit_id       This server address, 1..247. Never 0.
    @param  baud          Line rate, used to derive the silence intervals.
    @param  bits_per_char Bit times per character. The specification assumes 11
    @param  ticks_per_us  Ticks of the injected counter per microsecond. */
void mb_rtu_init(mb_rtu_t *rtu, mb_slave_t *slave, uint8_t unit_id,
                 uint32_t baud, uint8_t bits_per_char, uint32_t ticks_per_us);

/** Feed one received byte. */
void mb_rtu_on_byte(mb_rtu_t *rtu, uint8_t byte, uint32_t now_ticks);

/** Feed a contiguous burst of received bytes stamped at the same tick. */
void mb_rtu_on_bytes(mb_rtu_t *rtu, const uint8_t *bytes, size_t len, uint32_t now_ticks);

/** Install the request-length oracle (NULL removes it). */
void mb_rtu_set_length_hint(mb_rtu_t *rtu, mb_rtu_length_fn hint);

/** Install the answer-length oracle (NULL removes it): another node's frame closed on its proven shape. */
void mb_rtu_set_answer_hint(mb_rtu_t *rtu, mb_rtu_length_fn hint);

/** Install the rule of what a broadcast may ask (NULL removes it): one it refuses is another's frame, not
    executed and not answered. */
void mb_rtu_set_shared(mb_rtu_t *rtu, mb_rtu_shared_fn shared);

/** Report a UART receive error: overrun, framing, parity or noise. */
void mb_rtu_on_error(mb_rtu_t *rtu, uint32_t now_ticks);

/** Advance the state machine; call as often as possible.
    @param  out  Receives a pointer to the response frame, if any.
    @return Response frame length, or 0 if there is nothing to send. */
size_t mb_rtu_service(mb_rtu_t *rtu, uint32_t now_ticks, const uint8_t **out);

/** True while a frame is being received or is awaiting its closing silence. */
bool mb_rtu_busy(const mb_rtu_t *rtu);

/** True once the installed oracle proves the frame in `rtu` whole with valid CRC. */
bool mb_rtu_proven(const mb_rtu_t *rtu);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_RTU_H */
