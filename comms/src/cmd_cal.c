/** cmd_cal.c - Device 3: the calibration record. */
#include "cmd.h"
#include "board.h"
#include "wire.h"

/** Parameters op 0 carries, fixed by its shape; op 8 pages them all. */
#define CAL_GET_PARAMS 15U

/** Parameters one op 8 reply carries: 60 x 4 = 240 bytes, plus three. */
#define CAL_PAGE 60U

/** op 0 - the whole record, plus whether flash holds one. */
static cmd_status_t h_cal_get(rd_t *in, wr_t *out)
{
  const board_cal_t *cal = Board_Cal();

  (void)in;

  wr_u8(out, (uint8_t)(Board_CalStored() ? 1U : 0U));
  wr_u16(out, cal->version);
  wr_u8(out, (uint8_t)CAL_GET_PARAMS);

  for (uint8_t id = 0U; id < CAL_GET_PARAMS; id++)
  {
    uint32_t value = 0U;

    (void)Board_CalGetParam(id, &value);
    wr_u32(out, value);
  }

  wr_u8(out, (uint8_t)BOARD_CAL_CHANNELS);

  for (uint8_t i = 0U; i < BOARD_CAL_CHANNELS; i++)
  {
    int32_t offset = 0;
    int32_t gain = 0;

    (void)Board_CalChannel(i, &offset, &gain);
    wr_i32(out, offset);
    wr_i32(out, gain);
  }

  /* The thermal envelope, appended so an older host stops reading above it
     and still parses everything else. */
  wr_u8(out, (uint8_t)BOARD_THERMAL_NODES);

  for (uint8_t i = 0U; i < (uint8_t)BOARD_THERMAL_NODES; i++)
  {
    wr_i32(out, cal->soa_limit_centi[i]);
  }
  wr_u32(out, cal->soa_throttle_ppm);

  return CMD_OK;
}

/** @brief op 8 - every scalar parameter, paged from `first`. */
static cmd_status_t h_cal_params(rd_t *in, wr_t *out)
{
  const uint8_t first = (rd_left(in) > 0U) ? rd_u8(in) : 0U;
  cmd_status_t st;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (first > (uint8_t)BOARD_CAL_PARAM_COUNT)
  {
    st = CMD_ERR_VALUE;
  }
  else
  {
    uint8_t count = (uint8_t)(BOARD_CAL_PARAM_COUNT - first);

    count = (count > CAL_PAGE) ? CAL_PAGE : count;
    wr_u8(out, (uint8_t)BOARD_CAL_PARAM_COUNT);
    wr_u8(out, first);
    wr_u8(out, count);
    for (uint8_t id = first; id < (uint8_t)(first + count); id++)
    {
      uint32_t value = 0U;

      (void)Board_CalGetParam(id, &value);
      wr_u32(out, value);
    }
    st = wr_ok(out) ? CMD_OK : CMD_ERR_DEVICE;
  }
  return st;
}

/** @brief op 1 - one scalar parameter. */
static cmd_status_t h_cal_set_param(rd_t *in, wr_t *out)
{
  const uint8_t  id = rd_u8(in);
  const uint32_t value = rd_u32(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  (void)out;

  if (rd_ok(in))
  {
    st = Board_CalSetParam(id, value) ? CMD_OK : CMD_ERR_VALUE;
  }
  return st;
}

/** @brief op 2 - one channel's offset and gain trim, both at once. */
static cmd_status_t h_cal_set_channel(rd_t *in, wr_t *out)
{
  const uint8_t index = rd_u8(in);
  const int32_t offset = rd_i32(in);
  const int32_t gain = rd_i32(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  (void)out;

  if (rd_ok(in))
  {
    st = Board_CalSetChannel(index, offset, gain) ? CMD_OK : CMD_ERR_VALUE;
  }
  return st;
}

/** op 3 - measure the channel now and keep the reading as its offset. */
static cmd_status_t h_cal_zero(rd_t *in, wr_t *out)
{
  const uint8_t index = rd_u8(in);
  int32_t measured = 0;
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (index >= BOARD_CAL_CHANNELS)
  {
    st = CMD_ERR_VALUE;
  }
  else if (!Board_CalZero(index, &measured))
  {
    st = CMD_ERR_DEVICE;        /* the conversion did not complete */
  }
  else
  {
    wr_i32(out, measured);
  }
  return st;
}

/** op 4 - trim the gain so the channel reports `reference`. */
static cmd_status_t h_cal_span(rd_t *in, wr_t *out)
{
  const uint8_t index = rd_u8(in);
  const int32_t reference = rd_i32(in);
  int32_t measured = 0;
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (index >= BOARD_CAL_CHANNELS)
  {
    st = CMD_ERR_VALUE;
  }
  else if (!Board_CalSpan(index, reference, &measured))
  {
    st = CMD_ERR_DEVICE;
  }
  else
  {
    wr_i32(out, measured);
  }
  return st;
}

/** op 5 - commit to flash. */
static cmd_status_t h_cal_save(rd_t *in, wr_t *out)
{
  cmd_status_t st = CMD_ERR_DEVICE;

  (void)in;

  if (Board_CalSave())
  {
    wr_u8(out, 1U);
    st = CMD_OK;
  }
  return st;
}

/** @brief op 6 - re-read flash, discarding uncommitted edits. */
static cmd_status_t h_cal_load(rd_t *in, wr_t *out)
{
  cmd_status_t st = CMD_ERR_DEVICE;    /* nothing valid stored; record untouched */

  (void)in;

  if (Board_CalLoad())
  {
    (void)Board_ThermalIdentReset();     /* the observer on the record's network */
    wr_u8(out, 1U);
    st = CMD_OK;
  }
  return st;
}

/** op 7 - back to the schematic's numbers. */
static cmd_status_t h_cal_defaults(rd_t *in, wr_t *out)
{
  (void)in;

  Board_CalDefaults();
  (void)Board_ThermalIdentReset();
  wr_u8(out, 1U);
  return CMD_OK;
}

cmd_status_t cmd_cal_op(uint8_t op, rd_t *in, wr_t *out)
{
  cmd_status_t answer;

  switch (op)
  {
    case CAL_OP_GET:         answer = h_cal_get(in, out);         break;
    case CAL_OP_SET_PARAM:   answer = h_cal_set_param(in, out);   break;
    case CAL_OP_SET_CHANNEL: answer = h_cal_set_channel(in, out); break;
    case CAL_OP_ZERO:        answer = h_cal_zero(in, out);        break;
    case CAL_OP_SPAN:        answer = h_cal_span(in, out);        break;
    case CAL_OP_SAVE:        answer = h_cal_save(in, out);        break;
    case CAL_OP_LOAD:        answer = h_cal_load(in, out);        break;
    case CAL_OP_DEFAULTS:    answer = h_cal_defaults(in, out);    break;
    case CAL_OP_PARAMS:      answer = h_cal_params(in, out);      break;
    default:                 answer = CMD_ERR_VALUE;              break;
  }
  return answer;
}
