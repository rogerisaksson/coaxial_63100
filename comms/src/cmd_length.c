/** cmd_length.c - Where a request ends, and whether a broadcast may ask it, by its own bytes. */
#include "cmd_length.h"

#include "board_joint.h"
#include "boot.h"
#include "cmd.h"
#include "modbus_slave.h"

/** Standard Modbus request and answer lengths, from the specification: these shapes are
    the protocol's own and cannot drift with this repository. */
#define MB_REQ_ADDR_VALUE_LEN  5U   /* fc, u16 address, u16 quantity or value */
#define MB_REQ_MULTI_HEAD      6U   /* the same and a byte count, then that many bytes */
#define MB_REQ_RW_HEAD        10U   /* fc, read's u16 address and quantity, write's, a byte count, its bytes */
#define MB_ANS_COUNT_HEAD      2U   /* fc, byte count, then that many bytes */
#define MB_ANS_ECHO_LEN        5U   /* fc, u16 address, u16 quantity or value */
#define MB_ANS_EXCEPTION       2U   /* fc | 0x80, code */
#define MB_FC_EXCEPTION     0x80U
#define DEVICE_HEAD            3U   /* fc, device, op: every 0x6E request starts so */

typedef struct
{
  uint8_t fc;
  uint8_t base_len;
  uint8_t count_idx; /* 0 = fixed length; otherwise pdu[count_idx] bytes follow base_len */
} mb_shape_t;

typedef struct
{
  uint8_t device;
  uint8_t op;
  uint8_t min_have;
  uint8_t len;
} dev_shape_t;

static uint16_t shape_lookup(const mb_shape_t *table, uint16_t count, const uint8_t *pdu, uint16_t have)
{
  const mb_shape_t *row = NULL;

  for (uint16_t i = 0U; (row == NULL) && (i < count); i++)
  {
    row = (table[i].fc == pdu[0]) ? &table[i] : NULL;
  }
  const bool fixed = (row != NULL) && (row->count_idx == 0U);
  const bool counted = (row != NULL) && !fixed && (have >= row->base_len);
  const uint16_t more = counted ? (uint16_t)pdu[row->count_idx] : 0U;

  return (fixed || counted) ? (uint16_t)((uint16_t)row->base_len + more) : 0U;
}

/* A custom command's length, its code and its request, as its row states it: 0 where that is not told. */
static uint16_t desc_length(const cmd_desc_t *d)
{
  return (d->req_len == CMD_LEN_VARIABLE) ? 0U : (uint16_t)(1U + d->req_len);
}

uint16_t cmd_answer_length(const uint8_t *pdu, uint16_t have)
{
  static const mb_shape_t k_std_ans[] = {
    { MB_FC_READ_COILS,           MB_ANS_COUNT_HEAD, 1U },
    { MB_FC_READ_DISCRETE_INPUTS, MB_ANS_COUNT_HEAD, 1U },
    { MB_FC_READ_HOLDING_REGS,    MB_ANS_COUNT_HEAD, 1U },
    { MB_FC_READ_INPUT_REGS,      MB_ANS_COUNT_HEAD, 1U },
    { MB_FC_READ_WRITE_REGS,      MB_ANS_COUNT_HEAD, 1U },
    { MB_FC_WRITE_SINGLE_COIL,    MB_ANS_ECHO_LEN,   0U },
    { MB_FC_WRITE_SINGLE_REG,     MB_ANS_ECHO_LEN,   0U },
    { MB_FC_WRITE_MULTIPLE_COILS, MB_ANS_ECHO_LEN,   0U },
    { MB_FC_WRITE_MULTIPLE_REGS,  MB_ANS_ECHO_LEN,   0U },
  };
  uint16_t len = 0U;

  if ((pdu == NULL) || (have == 0U))
  {
    /* Nothing received yet. */
  }
  else if ((pdu[0] & MB_FC_EXCEPTION) != 0U)
  {
    len = MB_ANS_EXCEPTION;
  }
  else
  {
    len = shape_lookup(k_std_ans, (uint16_t)(sizeof(k_std_ans) / sizeof(k_std_ans[0])), pdu, have);
  }
  return len;
}

static uint16_t dev_shape_lookup(const dev_shape_t *table, uint16_t count, const uint8_t *pdu, uint16_t have)
{
  const uint8_t device = pdu[1];
  const uint8_t op     = pdu[2];
  uint16_t len = 0U;

  for (uint16_t i = 0U; i < count; i++)
  {
    if ((table[i].device == device) && (table[i].op == op))
    {
      len = (have >= table[i].min_have) ? (uint16_t)table[i].len : 0U;
      break;
    }
  }
  return len;
}

static uint16_t device_length(const uint8_t *pdu, uint16_t have)
{
  /** The audited fixed shapes behind 0x6E: (device, op, min_have, total_len). */
  static const dev_shape_t k_dev_shapes[] = {
    { DEVICE_CAL,          CAL_OP_SET_PARAM,      DEVICE_HEAD,      DEVICE_HEAD + 5U },
    { DEVICE_CAL,          CAL_OP_GET,            DEVICE_HEAD,      DEVICE_HEAD },
    /* Op 2 has two shapes since MINOR 8 - u16 x3, or that plus a u32 period count. */
    { DEVICE_GATE_DRIVERS, GATEDRIVERS_OP_DUTY,   10U,              13U },
    { DEVICE_GATE_DRIVERS, GATEDRIVERS_OP_STATE,  DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_GATE_DRIVERS, GATEDRIVERS_OP_LEASE,  DEVICE_HEAD,      DEVICE_HEAD + 4U },
#if defined(CMD_TEST_OPS)
    /* A test build's alone: a Release image holds no row of the op, as no handler (test_emulator's census). */
    { DEVICE_GATE_DRIVERS, GATEDRIVERS_OP_STALL,  DEVICE_HEAD,      DEVICE_HEAD + 1U },
#endif
    /* Op 4's `want` is optional: three bytes might be whole; the fourth settles it. */
    { DEVICE_DAQ,          DAQ_OP_READ,           DEVICE_HEAD + 1U, DEVICE_HEAD + 1U },
    { DEVICE_DAQ,          DAQ_OP_STATE,          DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_DAQ,          DAQ_OP_START,          DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_DAQ,          DAQ_OP_STOP,           DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_DAQ,          DAQ_OP_LAYOUT,         DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_DAQ,          DAQ_OP_LIVE,           DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_TIME,         TIME_OP_LATCH,         DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_TIME,         TIME_OP_READ,          DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_THERMAL,      THERMAL_OP_STATE,      DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_THERMAL,      THERMAL_OP_BUDGET,     DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_POWER,        0U,                    DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_DRIVE,        DRIVE_OP_STATE,        DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_DRIVE,        DRIVE_OP_MODE,         DEVICE_HEAD,      DEVICE_HEAD + 1U },
    { DEVICE_DRIVE,        DRIVE_OP_SETPOINT,     DEVICE_HEAD,      DEVICE_HEAD + 5U },
    { DEVICE_DRIVE,        DRIVE_OP_SETPOINTS,    DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_DRIVE,        DRIVE_OP_THETA,        DEVICE_HEAD,      DEVICE_HEAD + 4U },
    { DEVICE_DRIVE,        DRIVE_OP_CYCLES_RESET, DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_DRIVE,        DRIVE_OP_MODEL,        DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_DRIVE,        DRIVE_OP_MODEL_RESET,  DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_BOOT,         BOOT_OP_STATE,         DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_BOOT,         BOOT_OP_STAY,          DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_CTRL,         CTRL_OP_STATE,         DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_CTRL,         CTRL_OP_WIRE,          DEVICE_HEAD,      DEVICE_HEAD + 4U },
    { DEVICE_CTRL,         CTRL_OP_CLEAR,         DEVICE_HEAD,      DEVICE_HEAD },
    { DEVICE_CTRL,         CTRL_OP_RUN,           DEVICE_HEAD,      DEVICE_HEAD + 1U },
    { DEVICE_WBC,          WBC_OP_TICK,           DEVICE_HEAD,      DEVICE_HEAD + 1U },
    { DEVICE_WBC,          WBC_OP_STEP,           DEVICE_HEAD,      DEVICE_HEAD + 1U },
    { DEVICE_WBC,          WBC_OP_SWUNG,          DEVICE_HEAD,      DEVICE_HEAD + 2U },
    { DEVICE_AERO,         AERO_OP_LAY,           DEVICE_HEAD,      (uint8_t)(DEVICE_HEAD + AERO_LAY_BYTES) },
    { DEVICE_AERO,         AERO_OP_STEP,          DEVICE_HEAD,      (uint8_t)(DEVICE_HEAD + AERO_STEP_BYTES) },
  };
  return dev_shape_lookup(k_dev_shapes, (uint16_t)(sizeof(k_dev_shapes) / sizeof(k_dev_shapes[0])), pdu, have);
}

uint16_t cmd_request_length(const uint8_t *pdu, uint16_t have)
{
  static const mb_shape_t k_std_req[] = {
    { MB_FC_READ_COILS,           MB_REQ_ADDR_VALUE_LEN, 0U },
    { MB_FC_READ_DISCRETE_INPUTS, MB_REQ_ADDR_VALUE_LEN, 0U },
    { MB_FC_READ_HOLDING_REGS,    MB_REQ_ADDR_VALUE_LEN, 0U },
    { MB_FC_READ_INPUT_REGS,      MB_REQ_ADDR_VALUE_LEN, 0U },
    { MB_FC_WRITE_SINGLE_COIL,    MB_REQ_ADDR_VALUE_LEN, 0U },
    { MB_FC_WRITE_SINGLE_REG,     MB_REQ_ADDR_VALUE_LEN, 0U },
    { MB_FC_WRITE_MULTIPLE_COILS, MB_REQ_MULTI_HEAD,     MB_REQ_MULTI_HEAD - 1U },
    { MB_FC_WRITE_MULTIPLE_REGS,  MB_REQ_MULTI_HEAD,     MB_REQ_MULTI_HEAD - 1U },
    { MB_FC_READ_WRITE_REGS,      MB_REQ_RW_HEAD,        MB_REQ_RW_HEAD - 1U },
  };
  uint16_t len = 0U;

  if ((pdu == NULL) || (have == 0U))
  {
    /* Nothing received yet. */
  }
  else if (pdu[0] == CMD_DEVICE)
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

    len = (d != NULL) ? desc_length(d)
                      : shape_lookup(k_std_req, (uint16_t)(sizeof(k_std_req) / sizeof(k_std_req[0])), pdu, have);
  }
  return len;
}

/* Whether the `n` registers from `at` lie in the span of `words` from `first`. */
static bool within(uint32_t at, uint32_t n, uint32_t first, uint32_t words)
{
  return (at >= first) && ((at + n) <= (first + words));
}

bool cmd_request_shared(const uint8_t *pdu, uint16_t len)
{
  bool shared = false;

  if ((pdu != NULL) && (len >= DEVICE_HEAD) && (pdu[0] == CMD_DEVICE))
  {
    shared = (pdu[1] == (uint8_t)DEVICE_TIME) && (pdu[2] == (uint8_t)TIME_OP_LATCH);
  }
  else if ((pdu != NULL) && (len >= MB_REQ_MULTI_HEAD) && (pdu[0] == MB_FC_WRITE_MULTIPLE_REGS))
  {
    const uint32_t at = ((uint32_t)pdu[1] << 8) | (uint32_t)pdu[2];
    const uint32_t n = ((uint32_t)pdu[3] << 8) | (uint32_t)pdu[4];

    /* The four banks of a pass lie one after another, the current's past the state's registers. */
    shared = within(at, n, BOARD_JOINT_SETPOINT, (BOARD_JOINT_BANKS - 1U) * BOARD_JOINT_BANK_WORDS)
             || within(at, n, BOARD_JOINT_CURRENT, BOARD_JOINT_BANK_WORDS);
  }
  else
  {
    /* One board's. */
  }
  return shared;
}
