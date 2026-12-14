/** cmd_length.c - Request-length oracle: where a PDU ends by its own bytes. */
#include "cmd_length.h"

#include "cmd.h"
#include "modbus_slave.h"

/** Standard Modbus request lengths, from the specification: these shapes are
    the protocol's own and cannot drift with this repository. */
#define MB_REQ_ADDR_VALUE_LEN 5U   /* fc, u16 address, u16 quantity or value */
#define MB_REQ_MULTI_HEAD     6U   /* the same and a byte count, then that many bytes */
#define MB_REQ_RW_HEAD       10U   /* fc, read's u16 address and quantity, write's, a byte count, its bytes */

static uint16_t standard_length(const uint8_t *pdu, uint16_t have)
{
  uint16_t len = 0U;

  switch (pdu[0])
  {
    case MB_FC_READ_COILS:
    case MB_FC_READ_DISCRETE_INPUTS:
    case MB_FC_READ_HOLDING_REGS:
    case MB_FC_READ_INPUT_REGS:
    case MB_FC_WRITE_SINGLE_COIL:
    case MB_FC_WRITE_SINGLE_REG:
      len = MB_REQ_ADDR_VALUE_LEN;
      break;
    case MB_FC_WRITE_MULTIPLE_COILS:
    case MB_FC_WRITE_MULTIPLE_REGS:
      len = (have >= MB_REQ_MULTI_HEAD)
              ? (uint16_t)(MB_REQ_MULTI_HEAD + pdu[MB_REQ_MULTI_HEAD - 1U]) : 0U;
      break;
    case MB_FC_READ_WRITE_REGS:
      len = (have >= MB_REQ_RW_HEAD) ? (uint16_t)(MB_REQ_RW_HEAD + pdu[MB_REQ_RW_HEAD - 1U]) : 0U;
      break;
    default:
      break;
  }
  return len;
}

/** Standard Modbus answer lengths, from the specification: a read's byte count
    after its function code, a write's echo, an exception's code. */
#define MB_ANS_COUNT_HEAD 2U   /* fc, byte count, then that many bytes */
#define MB_ANS_ECHO_LEN   5U   /* fc, u16 address, u16 quantity or value */
#define MB_ANS_EXCEPTION  2U   /* fc | 0x80, code */
#define MB_FC_EXCEPTION   0x80U

uint16_t cmd_answer_length(const uint8_t *pdu, uint16_t have)
{
  uint16_t len = 0U;

  if ((pdu != NULL) && (have != 0U))
  {
    if ((pdu[0] & MB_FC_EXCEPTION) != 0U)
    {
      len = MB_ANS_EXCEPTION;
    }
    else
    {
      switch (pdu[0])
      {
        case MB_FC_READ_COILS:
        case MB_FC_READ_DISCRETE_INPUTS:
        case MB_FC_READ_HOLDING_REGS:
        case MB_FC_READ_INPUT_REGS:
        case MB_FC_READ_WRITE_REGS:
          len = (have >= MB_ANS_COUNT_HEAD) ? (uint16_t)(MB_ANS_COUNT_HEAD + pdu[1]) : 0U;
          break;
        case MB_FC_WRITE_SINGLE_COIL:
        case MB_FC_WRITE_SINGLE_REG:
        case MB_FC_WRITE_MULTIPLE_COILS:
        case MB_FC_WRITE_MULTIPLE_REGS:
          len = MB_ANS_ECHO_LEN;
          break;
        default:
          break;
      }
    }
  }
  return len;
}

#define DEVICE_HEAD 3U   /* fc, device, op: every 0x6E request starts so */

static uint16_t device_drive_length(uint8_t op)
{
  uint16_t len = 0U;

  switch (op)
  {
    case DRIVE_OP_STATE:        len = DEVICE_HEAD;      break;
    case DRIVE_OP_MODE:         len = DEVICE_HEAD + 1U; break;   /* u8 mode */
    case DRIVE_OP_SETPOINT:     len = DEVICE_HEAD + 5U; break;   /* u8 id, i32 */
    case DRIVE_OP_SETPOINTS:    len = DEVICE_HEAD;      break;
    case DRIVE_OP_THETA:        len = DEVICE_HEAD + 4U; break;   /* i32 */
    case DRIVE_OP_CYCLES_RESET: len = DEVICE_HEAD;      break;
    case DRIVE_OP_MODEL:        len = DEVICE_HEAD;      break;
    case DRIVE_OP_MODEL_RESET:  len = DEVICE_HEAD;      break;
    default:                    break;
  }
  return len;
}

static uint16_t device_ctrl_length(uint8_t op)
{
  uint16_t len = 0U;

  switch (op)
  {
    case CTRL_OP_STATE: len = DEVICE_HEAD;      break;
    case CTRL_OP_WIRE:  len = DEVICE_HEAD + 4U; break;   /* u8, u8, u16 hz */
    case CTRL_OP_CLEAR: len = DEVICE_HEAD;      break;
    case CTRL_OP_RUN:   len = DEVICE_HEAD + 1U; break;   /* u8 on */
    default:            break;
  }
  return len;
}

static uint16_t device_daq_length(uint8_t op, uint16_t have)
{
  uint16_t len = 0U;

  /* Op 4's `want` is optional: three bytes might be whole, so three
     proves nothing; the fourth settles it. */
  if (op == DAQ_OP_READ)
  {
    len = (have > DEVICE_HEAD) ? (DEVICE_HEAD + 1U) : 0U;
  }
  else if ((op == DAQ_OP_STATE) || (op == DAQ_OP_START) || (op == DAQ_OP_STOP)
           || (op == DAQ_OP_LAYOUT) || (op == DAQ_OP_LIVE))
  {
    len = DEVICE_HEAD;
  }
  else
  {
    /* A shape the fixed table does not hold. */
  }
  return len;
}

/** The audited fixed shapes behind 0x6E. */
static uint16_t device_length(const uint8_t *pdu, uint16_t have)
{
  const uint8_t device = pdu[1];
  const uint8_t op     = pdu[2];
  uint16_t len = 0U;

  switch (device)
  {
    case DEVICE_CAL:
      len = (op == CAL_OP_SET_PARAM) ? (DEVICE_HEAD + 5U) : ((op == CAL_OP_GET) ? DEVICE_HEAD : 0U);
      break;
    case DEVICE_GATE_DRIVERS:
      /* Op 2 has two shapes since MINOR 8 - u16 x3, or that plus a u32 period count. */
      len = (op == GATEDRIVERS_OP_DUTY) ? ((have >= 10U) ? 13U : 0U)
                                        : ((op == GATEDRIVERS_OP_STATE) ? DEVICE_HEAD : 0U);
      break;
    case DEVICE_DAQ:
      len = device_daq_length(op, have);
      break;
    case DEVICE_TIME:
      len = ((op == TIME_OP_LATCH) || (op == TIME_OP_READ)) ? DEVICE_HEAD : 0U;
      break;
    case DEVICE_THERMAL:
      len = ((op == THERMAL_OP_STATE) || (op == THERMAL_OP_BUDGET)) ? DEVICE_HEAD : 0U;
      break;
    case DEVICE_POWER:
      len = (op == 0U) ? DEVICE_HEAD : 0U;   /* the rails have one op */
      break;
    case DEVICE_DRIVE:
      len = device_drive_length(op);
      break;
    case DEVICE_CTRL:
      len = device_ctrl_length(op);
      break;
    case DEVICE_AERO:
      if (op == AERO_OP_LAY)
      {
        len = (uint16_t)DEVICE_HEAD + (uint16_t)AERO_LAY_BYTES;
      }
      else if (op == AERO_OP_STEP)
      {
        len = (uint16_t)DEVICE_HEAD + (uint16_t)AERO_STEP_BYTES;
      }
      else
      {
        /* Unknown aero op. */
      }
      break;
    default:
      break;
  }
  return len;
}

uint16_t cmd_request_length(const uint8_t *pdu, uint16_t have)
{
  uint16_t len = 0U;

  if ((pdu != NULL) && (have != 0U))
  {
    if (pdu[0] == CMD_DEVICE)
    {
      /* 0x6E's ops carry no req_len column anywhere - the table above is the
         one hand-maintained answer, and the suite's prefix sweep is what keeps
         it honest. */
      len = (have >= DEVICE_HEAD) ? device_length(pdu, have) : 0U;
    }
    else
    {
      /* Every other custom command states its own request length in the dispatch
         table - the same row the handler is found by, so this cannot drift from
         what dispatch enforces. */
      const cmd_desc_t *d = cmd_find(pdu[0]);

      if (d != NULL)
      {
        len = (d->req_len == CMD_LEN_VARIABLE) ? 0U
                                               : (uint16_t)(1U + d->req_len);
      }
      else
      {
        len = standard_length(pdu, have);
      }
    }
  }
  return len;
}
