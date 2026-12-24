/** modbus_rtu.c - Modbus RTU framing state machine. */
#include "modbus_rtu.h"
#include "modbus_crc.h"

#include <string.h>

/* Wrap-safe elapsed ticks. */
static uint32_t elapsed(uint32_t now, uint32_t then)
{
  return (uint32_t)(now - then);
}

/* The silences t1.5 and t3.5: known(MODBUS over Serial Line V1.02, 2.5.1.1: 750 and 1750 us above 19200 baud, else
   1.5 and 3.5 characters of 11 bits). */
void mb_rtu_init(mb_rtu_t *rtu, mb_slave_t *slave, uint8_t unit_id,
                 uint32_t baud, uint8_t bits_per_char, uint32_t ticks_per_us)
{
  uint32_t t15_us;
  uint32_t t35_us;
  const uint32_t per_us = (ticks_per_us == 0U) ? 1U : ticks_per_us;

  (void)memset(rtu, 0, sizeof(*rtu));

  rtu->slave   = slave;
  rtu->unit_id = unit_id;

  if (baud > 19200U)
  {
    /* V1.02 recommends these fixed values above 19200 baud rather than the
       derived ones, because the derived silences become so short that the
       processing overhead of measuring them dominates. */
    t15_us = 750U;
    t35_us = 1750U;
  }
  else
  {
    /* Character time in microseconds, rounded up so the silence is never
       computed shorter than the specification requires. */
    const uint32_t bits = (bits_per_char == 0U) ? 11U : (uint32_t)bits_per_char;
    const uint32_t rate = (baud == 0U) ? 1U : baud;
    /* 1000000U, not UL: on ARM and Windows unsigned long is 32 bits and this
       always computed in uint32_t; an LP64 host test widened it to 64 and
       -Wconversion rightly flagged the narrowing back. */
    const uint32_t char_us = ((bits * 1000000U) + (rate - 1U)) / rate;

    t15_us = ((char_us * 3U) + 1U) / 2U;   /* 1.5 characters */
    t35_us = ((char_us * 7U) + 1U) / 2U;   /* 3.5 characters */
  }

  rtu->t15_ticks = t15_us * per_us;
  rtu->t35_ticks = t35_us * per_us;

  /* Idle, not draining. */
  rtu->receiving = false;
  rtu->frame_bad = false;
  rtu->rx_len    = 0U;
  rtu->length_hint = NULL;
  rtu->answer_hint = NULL;
}

void mb_rtu_set_length_hint(mb_rtu_t *rtu, mb_rtu_length_fn hint)
{
  rtu->length_hint = hint;
}

void mb_rtu_set_answer_hint(mb_rtu_t *rtu, mb_rtu_length_fn hint)
{
  rtu->answer_hint = hint;
}

void mb_rtu_set_shared(mb_rtu_t *rtu, mb_rtu_shared_fn shared)
{
  rtu->shared = shared;
}

/** True when an oracle can already prove this frame whole: the length it
    names has arrived exactly and the CRC over it checks. A frame for this
    node is a request; one for another node a request or that node's answer
    - its address is the same either way -, so the answer's oracle proves it
    too, and the frame is closed unserved: the next one on the bus is heard
    at once, not after t3.5 of silence. */
static bool frame_proven(const mb_rtu_t *rtu)
{
  bool proven = false;

  if ((rtu->length_hint != NULL) && !rtu->frame_bad && !rtu->saw_overrun
      && (rtu->rx_len >= MB_RTU_ADU_MIN))
  {
    const bool     ours   = (rtu->rx[0] == rtu->unit_id) || (rtu->rx[0] == MB_RTU_BROADCAST);
    const uint16_t have   = (uint16_t)(rtu->rx_len - 1U);
    const uint16_t asked  = rtu->length_hint(&rtu->rx[1], have);
    const uint16_t answer = ((!ours) && (rtu->answer_hint != NULL))
                              ? rtu->answer_hint(&rtu->rx[1], have) : 0U;
    const bool     whole  = ((asked != 0U) && (rtu->rx_len == (uint16_t)(asked + 3U)))
                         || ((answer != 0U) && (rtu->rx_len == (uint16_t)(answer + 3U)));

    proven = whole && (modbus_crc_check(rtu->rx, rtu->rx_len) != 0);
  }
  return proven;
}

void mb_rtu_on_byte(mb_rtu_t *rtu, uint8_t byte, uint32_t now_ticks)
{
  /* A gap longer than t1.5 inside a frame means the frame is not a frame. */
  if (rtu->receiving
      && (elapsed(now_ticks, rtu->last_event_ticks) > rtu->t15_ticks))
  {
    rtu->frame_bad = true;
  }
  if (!rtu->receiving)
  {
    rtu->receiving = true;
    rtu->rx_len    = 0U;
    rtu->frame_bad = false;
  }

  if (rtu->rx_len < MB_RTU_ADU_MAX)
  {
    rtu->rx[rtu->rx_len] = byte;
    rtu->rx_len++;
  }
  else
  {
    /* Longer than any legal ADU. */
    rtu->frame_bad = true;
  }

  rtu->last_event_ticks = now_ticks;
}

void mb_rtu_on_bytes(mb_rtu_t *rtu, const uint8_t *bytes, size_t len, uint32_t now_ticks)
{
  if (len > 0U)
  {
    if (rtu->receiving
        && (elapsed(now_ticks, rtu->last_event_ticks) > rtu->t15_ticks))
    {
      rtu->frame_bad = true;
    }
    if (!rtu->receiving)
    {
      rtu->receiving = true;
      rtu->rx_len    = 0U;
      rtu->frame_bad = false;
    }

    const size_t avail = (size_t)MB_RTU_ADU_MAX - (size_t)rtu->rx_len;
    const size_t copy  = (len <= avail) ? len : avail;

    if (copy > 0U)
    {
      (void)memcpy(&rtu->rx[rtu->rx_len], bytes, copy);
      rtu->rx_len = (uint16_t)(rtu->rx_len + (uint16_t)copy);
    }
    if (len > avail)
    {
      rtu->frame_bad = true;
    }

    rtu->last_event_ticks = now_ticks;
  }
}

void mb_rtu_on_error(mb_rtu_t *rtu, uint32_t now_ticks)
{
  rtu->frame_bad   = true;
  rtu->saw_overrun = true;
  rtu->receiving   = true;   /* force the drain-and-discard path */
  rtu->last_event_ticks = now_ticks;
}

bool mb_rtu_busy(const mb_rtu_t *rtu)
{
  return rtu->receiving;
}

/* The closed frame taken out of the receiver, which goes back to idle: its
   length, and whether a framing error or an overrun marked it. */
static uint16_t take_frame(mb_rtu_t *rtu, bool *bad, bool *overrun)
{
  const uint16_t len = rtu->rx_len;

  *bad     = rtu->frame_bad;
  *overrun = rtu->saw_overrun;

  rtu->receiving   = false;
  rtu->frame_bad   = false;
  rtu->saw_overrun = false;
  rtu->rx_len      = 0U;
  return len;
}

/* Whether the checked frame of `len` bytes asks this server: by its address, or
   as every server where the rule of a broadcast lets the request by. */
static bool addressed(const mb_rtu_t *rtu, uint16_t len)
{
  bool ours = (rtu->rx[0] == rtu->unit_id);

  if (rtu->rx[0] == MB_RTU_BROADCAST)
  {
    ours = (rtu->shared == NULL) || rtu->shared(&rtu->rx[1], (uint16_t)(len - 3U));
  }
  return ours;
}

/* Counted, checked and addressed: true for a whole frame meant for this
   server. */
static bool frame_ours(mb_rtu_t *rtu, uint16_t len, bool bad, bool overrun)
{
  bool ours = false;

  if (len != 0U)
  {
    rtu->counters.bus_message++;

    if (overrun)
    {
      rtu->counters.char_overrun++;
    }
    if (!bad && (len >= MB_RTU_ADU_MIN) && (modbus_crc_check(rtu->rx, len) != 0))
    {
      if (addressed(rtu, len))
      {
        rtu->counters.server_message++;
        ours = true;
      }
    }
    else
    {
      rtu->counters.bus_comm_error++;
    }
  }
  return ours;
}

/* The PDU - the frame less the unit id and the two CRC bytes - executed, and
   the reply built behind the unit id with the CRC appended. */
static size_t answer(mb_rtu_t *rtu, uint16_t len, const uint8_t **out)
{
  const uint8_t  addr    = rtu->rx[0];
  const uint8_t *pdu     = &rtu->rx[1];
  const size_t   pdu_len = (size_t)len - 3U;

  const size_t rsp_len = mb_slave_execute(rtu->slave, pdu, pdu_len,
                                          &rtu->tx[1], MB_RTU_ADU_MAX - 3U);
  size_t sent = 0U;

  if (rsp_len != 0U)
  {
    if ((rtu->tx[1] & 0x80U) != 0U)
    {
      rtu->counters.server_exception++;
    }
    if (addr != MB_RTU_BROADCAST)
    {
      rtu->tx[0] = rtu->unit_id;
      rtu->tx_len = (uint16_t)modbus_crc_append(rtu->tx, rsp_len + 1U);

      *out = rtu->tx;
      sent = rtu->tx_len;
    }
    else
    {
      rtu->counters.server_no_response++;
    }
  }
  else
  {
    rtu->counters.server_no_response++;
  }
  return sent;
}

size_t mb_rtu_service(mb_rtu_t *rtu, uint32_t now_ticks, const uint8_t **out)
{
  size_t sent = 0U;

  *out = NULL;

  /* A frame ends when the line has been quiet for t3.5 - or the moment the
     oracle proves it whole, which is where the spec's fixed silence stops
     being paid on a frame whose own bytes already say everything the silence
     would. */
  if (rtu->receiving
      && ((elapsed(now_ticks, rtu->last_event_ticks) >= rtu->t35_ticks) || frame_proven(rtu)))
  {
    bool bad;
    bool overrun;
    const uint16_t len = take_frame(rtu, &bad, &overrun);

    if (frame_ours(rtu, len, bad, overrun))
    {
      sent = answer(rtu, len, out);
    }
  }
  return sent;
}
