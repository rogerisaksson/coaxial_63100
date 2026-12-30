/** modbus_map.c - This board as a Modbus data model. */
#include "modbus_map.h"
#include "board.h"
#include "board_joint.h"
#include "board_power.h"
#include "modbus_rtu.h"

#include <stddef.h>
#include <stdint.h>

/* Live unit address. */
static uint8_t s_unit_id = 1U;

uint8_t modbus_map_unit_id(void)
{
  return s_unit_id;
}

bool modbus_map_set_unit_id(uint8_t id)
{
  bool valid = false;

  /* 0 is broadcast and 248..255 are reserved, so neither may be an address. */
  if ((id >= 1U) && (id <= MB_RTU_UNIT_MOST))
  {
    s_unit_id = id;
    valid = true;
  }
  return valid;
}

/* ---- the input register space ------------------------------------------ */

/* One row per span of input registers: where it starts, how many words it
   holds, and the reader that produces one of them from its offset. */
typedef mb_exception_t (*ireg_reader_t)(const mb_rtu_t *rtu, uint16_t offset,
                                        uint16_t *out);

typedef struct
{
  uint16_t base;
  uint16_t (*words)(void);
  ireg_reader_t read;
} ireg_span_t;

/* The high word first, matching the big-endian convention every other
   multi-register value on the wire follows. */
static uint16_t word_of(uint32_t value, uint16_t which)
{
  return (which == 0U) ? (uint16_t)(value >> 16) : (uint16_t)(value & 0xFFFFU);
}

static uint16_t clamp_u16(int32_t value)
{
  const int32_t most = (int32_t)UINT16_MAX;
  const int32_t held = (value < 0) ? 0 : ((value > most) ? most : value);
  return (uint16_t)held;
}

static int16_t clamp_i16(int32_t value)
{
  const int32_t held = (value < INT16_MIN) ? INT16_MIN
                       : ((value > INT16_MAX) ? INT16_MAX : value);
  return (int16_t)held;
}

static uint16_t adc_words(void)
{
  return (uint16_t)Board_AdcCount();
}

static uint16_t one_word(void)
{
  return 1U;
}

static uint16_t two_words(void)
{
  return 2U;
}

static uint16_t counter_word_count(void)
{
  return (uint16_t)MB_IREG_COUNTERS_WORDS;
}

static mb_exception_t read_adc(const mb_rtu_t *rtu, uint16_t offset, uint16_t *out)
{
  int32_t raw = 0;
  int32_t uv = 0;
  int32_t scaled = 0;
  mb_exception_t ex = MB_EX_SERVER_DEVICE_FAILURE;

  (void)rtu;
  if (Board_AdcRead((uint8_t)offset, &raw, &uv, &scaled))
  {
    /* Truncating to 16 bits is lossless for both cases: single-ended codes are
       0..65535 and differential codes are -32768..32767, and the master knows
       from the map which reading to interpret as signed. */
    *out = word_of((uint32_t)raw, 1U);
    ex = MB_EX_NONE;
  }
  return ex;
}

static mb_exception_t read_dcbus(const mb_rtu_t *rtu, uint16_t offset, uint16_t *out)
{
  int32_t dc_raw = 0;
  int32_t mv = 0;
  mb_exception_t ex = MB_EX_SERVER_DEVICE_FAILURE;

  (void)rtu;
  (void)offset;
  if (Board_DcBus(&dc_raw, &mv))
  {
    *out = clamp_u16(mv);
    ex = MB_EX_NONE;
  }
  return ex;
}

static mb_exception_t read_ntc(const mb_rtu_t *rtu, uint16_t offset, uint16_t *out)
{
  int32_t ntc_raw = 0;
  int32_t cc = 0;
  mb_exception_t ex = MB_EX_SERVER_DEVICE_FAILURE;

  (void)rtu;
  (void)offset;
  if (Board_Ntc(&ntc_raw, &cc))
  {
    *out = word_of((uint32_t)clamp_i16(cc), 1U);
    ex = MB_EX_NONE;
  }
  return ex;
}

static mb_exception_t read_sysclk(const mb_rtu_t *rtu, uint16_t offset, uint16_t *out)
{
  (void)rtu;
  *out = word_of(Board_SysClkHz(), offset);
  return MB_EX_NONE;
}

static mb_exception_t read_hclk(const mb_rtu_t *rtu, uint16_t offset, uint16_t *out)
{
  (void)rtu;
  *out = word_of(Board_HclkHz(), offset);
  return MB_EX_NONE;
}

/** Word `offset` of the transport's counters `c`, two words each. */
static mb_exception_t counter_word(const mb_rtu_counters_t *c, uint16_t offset, uint16_t *out)
{
  const uint32_t counters[] = {
    c->bus_message,
    c->bus_comm_error,
    c->server_message,
    c->server_exception,
    c->server_no_response,
    c->char_overrun,
  };
  const uint16_t idx = (uint16_t)(offset / 2U);
  const bool     here = idx < (uint16_t)(sizeof(counters) / sizeof(counters[0]));

  if (here)
  {
    *out = word_of(counters[idx], (uint16_t)(offset & 1U));
  }
  return here ? MB_EX_NONE : MB_EX_ILLEGAL_DATA_ADDRESS;
}

/* The counters live in the transport, not here, so the model carries the
   mb_rtu_t as its context. */
static mb_exception_t read_counter(const mb_rtu_t *rtu, uint16_t offset, uint16_t *out)
{
  return (rtu != NULL) ? counter_word(&rtu->counters, offset, out) : MB_EX_SERVER_DEVICE_FAILURE;
}

/* The span an address falls in, its offset within it written back; NULL for
   a hole. */
static const ireg_span_t *span_of(uint16_t addr, uint16_t *offset)
{
  static const ireg_span_t s_input_spans[] = {
    { MB_IREG_ADC_BASE,      adc_words,          read_adc     },
    { MB_IREG_DCBUS_MV,      one_word,           read_dcbus   },
    { MB_IREG_NTC_CENTI_C,   one_word,           read_ntc     },
    { MB_IREG_SYSCLK_HI,     two_words,          read_sysclk  },
    { MB_IREG_HCLK_HI,       two_words,          read_hclk    },
    { MB_IREG_COUNTERS_BASE, counter_word_count, read_counter },
  };
  const ireg_span_t *found = NULL;

  for (size_t i = 0U; i < (sizeof(s_input_spans) / sizeof(s_input_spans[0])); i++)
  {
    const ireg_span_t *span = &s_input_spans[i];
    const uint16_t words = span->words();
    if ((addr >= span->base) && (addr < (uint16_t)(span->base + words)))
    {
      *offset = (uint16_t)(addr - span->base);
      found = span;
      break;
    }
  }
  return found;
}

static bool input_reg_mapped(uint16_t addr)
{
  uint16_t offset = 0U;
  return span_of(addr, &offset) != NULL;
}

/** Whether every input register of the span is mapped. */
static bool inputs_mapped(uint16_t addr, uint16_t qty)
{
  bool mapped = true;

  for (uint16_t i = 0U; mapped && (i < qty); i++)
  {
    mapped = input_reg_mapped((uint16_t)(addr + i));
  }
  return mapped;
}

/** Whether every holding register of the span is one of the map's own words, or the joint's (board_joint.h): a bank's
    every unit's slice, the state, the config. */
static bool holdings_mapped(uint16_t addr, uint16_t qty, bool for_write)
{
  bool mapped = true;

  for (uint16_t i = 0U; mapped && (i < qty); i++)
  {
    const uint16_t at = (uint16_t)(addr + i);
    const bool     joint = for_write ? Board_JointWritable(at) : Board_JointReadable(at);

    mapped = joint || (at < MB_HREG_COUNT);
  }
  return mapped;
}

#define MB_ADDRESSES 0x10000UL   /* the addresses a table has */

/* A read of several registers must either succeed wholly or fail wholly, so
   every address in the span is checked before any value is produced. */
static mb_exception_t validate_range(void *ctx, mb_table_t table, uint16_t addr,
                                     uint16_t qty, bool for_write)
{
  const uint32_t end = (uint32_t)addr + (uint32_t)qty;
  const bool     read_only = for_write && ((table == MB_TABLE_INPUT_REG) || (table == MB_TABLE_DISCRETE_INPUT));
  bool           mapped = false;

  (void)ctx;
  switch (table)
  {
    case MB_TABLE_INPUT_REG:
      mapped = inputs_mapped(addr, qty);
      break;

    case MB_TABLE_HOLDING_REG:
      mapped = holdings_mapped(addr, qty, for_write) && (end <= MB_ADDRESSES);
      break;

    case MB_TABLE_COIL:
      mapped = end <= (uint32_t)MB_COIL_COUNT;
      break;

    case MB_TABLE_DISCRETE_INPUT:
      mapped = end <= (uint32_t)MB_DIN_COUNT;
      break;

    default:
      mapped = false;
      break;
  }
  return read_only ? MB_EX_ILLEGAL_FUNCTION : (mapped ? MB_EX_NONE : MB_EX_ILLEGAL_DATA_ADDRESS);
}

/* ---- reads ------------------------------------------------------------- */

static mb_exception_t read_hreg(uint16_t addr, uint16_t *out)
{
  mb_exception_t ex = MB_EX_NONE;

  switch (addr)
  {
    case MB_HREG_UNIT_ID:
      *out = (uint16_t)s_unit_id;
      break;

    case MB_HREG_COMMAND:
      /* Write-only in effect: reading it back as 0 makes it obvious that no
         command is pending, rather than echoing a stale one. */
      *out = 0U;
      break;

    default:
      if (Board_JointReadable(addr))
      {
        *out = Board_JointRead(addr);
      }
      else
      {
        ex = MB_EX_ILLEGAL_DATA_ADDRESS;
      }
      break;
  }
  return ex;
}

static mb_exception_t read_reg(void *ctx, mb_table_t table, uint16_t addr, uint16_t *out)
{
  uint16_t offset = 0U;
  const ireg_span_t *span = (table == MB_TABLE_INPUT_REG) ? span_of(addr, &offset) : NULL;
  mb_exception_t ex = MB_EX_ILLEGAL_DATA_ADDRESS;

  if (table == MB_TABLE_HOLDING_REG)
  {
    ex = read_hreg(addr, out);
  }
  else if (span != NULL)
  {
    /* misra-deviation(11.5): the data model's context, handed back as the RTU laid in it */
    ex = span->read((const mb_rtu_t *)ctx, offset, out);
  }
  else
  {
    /* Not a register table, or no span of one. */
  }
  return ex;
}

static mb_exception_t read_bit(void *ctx, mb_table_t table, uint16_t addr, bool *out)
{
  mb_exception_t ex = MB_EX_NONE;

  (void)ctx;

  if ((table == MB_TABLE_COIL) && (addr == MB_COIL_AFE_ON))
  {
    *out = Board_AfeOn();
  }
  else if ((table == MB_TABLE_DISCRETE_INPUT) && (addr == MB_DIN_PE15))
  {
    *out = Board_Pe15();
  }
  else
  {
    ex = MB_EX_ILLEGAL_DATA_ADDRESS;
  }
  return ex;
}

/* ---- writes ------------------------------------------------------------ */

/* Whether write_reg would accept this value, with no side effect - shared by
   the actual write and by validate_reg_value, so a multi-register write (FC
   0x10) can check every value in its span before applying any of them. */
static mb_exception_t check_hreg_value(uint16_t addr, uint16_t value)
{
  mb_exception_t ex;

  switch (addr)
  {
    case MB_HREG_UNIT_ID:
      /* 0 and 248..255 are not addresses. */
      ex = ((value >= 1U) && (value <= MB_RTU_UNIT_MOST))
           ? MB_EX_NONE : MB_EX_ILLEGAL_DATA_VALUE;
      break;

    case MB_HREG_COMMAND:
      switch (value)
      {
        case 0U:                    /* no-op, so a block write spanning this register does not have to
           invent one */
        case MB_CMD_CONSOLE_MODE:
        case MB_CMD_CLEAR_COUNTERS:
          ex = MB_EX_NONE;
          break;
        default:
          ex = MB_EX_ILLEGAL_DATA_VALUE;
          break;
      }
      break;

    case BOARD_JOINT_GATE:
      ex = (value <= BOARD_JOINT_GATE_SHORT) ? MB_EX_NONE : MB_EX_ILLEGAL_DATA_VALUE;
      break;

    default:
      ex = Board_JointWritable(addr) ? MB_EX_NONE : MB_EX_ILLEGAL_DATA_ADDRESS;
      break;
  }
  return ex;
}

static mb_exception_t validate_reg_value(void *ctx, uint16_t addr, uint16_t value)
{
  (void)ctx;
  return check_hreg_value(addr, value);
}

/** Holding register 1: a command. */
static mb_exception_t run_command(mb_rtu_t *rtu, uint16_t value)
{
  mb_exception_t ex = MB_EX_NONE;

  if (value == 0U)
  {
    /* The no-op. */
  }
  else if (value == MB_CMD_CONSOLE_MODE)
  {
    Board_RequestConsoleMode();
  }
  else if (value != MB_CMD_CLEAR_COUNTERS)
  {
    ex = MB_EX_ILLEGAL_DATA_VALUE;         /* unreachable, see above */
  }
  else if (rtu == NULL)
  {
    ex = MB_EX_SERVER_DEVICE_FAILURE;
  }
  else
  {
    rtu->counters.bus_message        = 0U;
    rtu->counters.bus_comm_error     = 0U;
    rtu->counters.server_message     = 0U;
    rtu->counters.server_exception   = 0U;
    rtu->counters.server_no_response = 0U;
    rtu->counters.char_overrun       = 0U;
  }
  return ex;
}

static mb_exception_t write_reg(void *ctx, uint16_t addr, uint16_t value)
{
  mb_exception_t ex = check_hreg_value(addr, value);

  if (ex != MB_EX_NONE)
  {
    /* Refused, as validate_reg_value refuses it. */
  }
  else if (addr == MB_HREG_UNIT_ID)
  {
    (void)modbus_map_set_unit_id((uint8_t)value);   /* known valid: above */
  }
  else if (addr == MB_HREG_COMMAND)
  {
    /* misra-deviation(11.5): the data model's context, handed back as the RTU laid in it */
    ex = run_command((mb_rtu_t *)ctx, value);
  }
  else
  {
    ex = (mb_exception_t)Board_JointWrite(s_unit_id, addr, value);
  }
  return ex;
}

static mb_exception_t write_bit(void *ctx, uint16_t addr, bool value)
{
  mb_exception_t ex = MB_EX_ILLEGAL_DATA_ADDRESS;

  (void)ctx;

  if (addr == MB_COIL_AFE_ON)
  {
    /* Through the reference count, like every other way of asking for this
       rail. */
    (void)(value ? Board_PowerAcquire(BOARD_RAIL_AFE, BOARD_USER_HOST)
                 : Board_PowerRelease(BOARD_RAIL_AFE, BOARD_USER_HOST));
    ex = MB_EX_NONE;
  }
  return ex;
}

/* ---- identity ---------------------------------------------------------- */

static const char *server_id(void *ctx, uint8_t *run)
{
  (void)ctx;

  /* 0xFF is the specified value for "ON", meaning the server is running. */
  *run = 0xFFU;
  return "coaxial_63100 STM32H753 rev1";
}

/* ---- the model -------------------------------------------------------- */

const mb_data_model_t *modbus_map_model(
    void *rtu_ctx,
    mb_exception_t (*user_function)(void *ctx, uint8_t fc,
                                    const uint8_t *req, size_t req_len,
                                    uint8_t *rsp, size_t rsp_cap, size_t *rsp_len))
{
  static mb_data_model_t s_model;

  s_model.user_function      = user_function;
  s_model.validate_range     = validate_range;
  s_model.read_reg           = read_reg;
  s_model.write_reg          = write_reg;
  s_model.validate_reg_value = validate_reg_value;
  s_model.read_bit           = read_bit;
  s_model.write_bit          = write_bit;
  s_model.server_id          = server_id;
  s_model.ctx                = rtu_ctx;

  return &s_model;
}
