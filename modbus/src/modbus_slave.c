/** modbus_slave.c - Portable Modbus server PDU engine. */
#include "modbus_slave.h"

#include <string.h>

/* Quantity limits from MODBUS Application Protocol V1.1b3. */
#define MB_MAX_READ_BITS   2000U
#define MB_MAX_READ_REGS    125U
#define MB_MAX_WRITE_BITS  1968U
#define MB_MAX_WRITE_REGS   123U
/* FC 0x17's own: its write's count, the specification's 0x79. */
#define MB_MAX_RW_WRITE_REGS 121U

#define MB_COIL_ON          0xFF00U   /* the two values a single-coil write may carry */
#define MB_COIL_OFF         0x0000U
#define MB_WRITE_SINGLE_LEN 5U        /* fc, address, value - echoed back whole */
#define MB_SERVER_ID_HEAD   3U        /* fc, byte count, run indicator */
#define MB_SERVER_ID_MAX    249U

/* The two ranges the specification reserves for user-defined functions. */
#define MB_FC_USER_A_FIRST  65U
#define MB_FC_USER_A_LAST   72U
#define MB_FC_USER_B_FIRST  100U
#define MB_FC_USER_B_LAST   110U

static uint16_t rd_u16(const uint8_t *p)
{
  /* Every 16-bit field in a PDU is big-endian. */
  return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static void wr_u16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v >> 8);
  p[1] = (uint8_t)(v & 0xFFU);
}

static size_t make_exception(uint8_t *rsp, uint8_t fc, mb_exception_t ex)
{
  rsp[0] = (uint8_t)(fc | 0x80U);
  rsp[1] = (uint8_t)ex;
  return 2U;
}

/* True if [addr, addr+qty) would run past the end of the address space. */
static bool span_overflows(uint16_t addr, uint16_t qty)
{
  return ((uint32_t)addr + (uint32_t)qty) > 0x10000UL;
}

static mb_exception_t check_span(const mb_slave_t *s, mb_table_t table,
                                 uint16_t addr, uint16_t qty, bool for_write)
{
  mb_exception_t ex = MB_EX_ILLEGAL_DATA_ADDRESS;

  if (!span_overflows(addr, qty) && (s->model->validate_range != NULL))
  {
    ex = s->model->validate_range(s->model->ctx, table, addr, qty, for_write);
  }
  return ex;
}

/* ---- bit reads: FC 0x01, 0x02 ------------------------------------------ */

static size_t do_read_bits(mb_slave_t *s, mb_table_t table, uint8_t fc,
                           const uint8_t *req, uint8_t *rsp, size_t rsp_cap)
{
  const uint16_t addr = rd_u16(&req[1]);
  const uint16_t qty  = rd_u16(&req[3]);
  const uint8_t nbytes = (uint8_t)((qty + 7U) / 8U);
  mb_exception_t ex;

  if ((qty < 1U) || (qty > MB_MAX_READ_BITS))
  {
    ex = MB_EX_ILLEGAL_DATA_VALUE;
  }
  else if (s->model->read_bit == NULL)
  {
    ex = MB_EX_ILLEGAL_FUNCTION;
  }
  else
  {
    ex = check_span(s, table, addr, qty, false);
  }

  /* The quantity limits above already guarantee this fits a 253-byte PDU, so
     a buffer too small to hold the answer is this server's problem and not
     the request's: SERVER DEVICE FAILURE, not ILLEGAL DATA VALUE. */
  if ((ex == MB_EX_NONE) && ((2U + (size_t)nbytes) > rsp_cap))
  {
    ex = MB_EX_SERVER_DEVICE_FAILURE;
  }

  const uint16_t items = (ex == MB_EX_NONE) ? qty : 0U;

  if (ex == MB_EX_NONE)
  {
    rsp[0] = fc;
    rsp[1] = nbytes;
    (void)memset(&rsp[2], 0, nbytes);
  }
  for (uint16_t i = 0U; (i < items) && (ex == MB_EX_NONE); i++)
  {
    bool bit = false;

    ex = s->model->read_bit(s->model->ctx, table, (uint16_t)(addr + i), &bit);
    if ((ex == MB_EX_NONE) && bit)
    {
      /* Bits pack LSB-first within each byte: the item at the starting
         address is bit 0 of the first data byte. */
      rsp[2U + (i / 8U)] |= (uint8_t)(1U << (i % 8U));
    }
  }

  return (ex == MB_EX_NONE) ? (2U + (size_t)nbytes) : make_exception(rsp, fc, ex);
}

/* ---- register reads: FC 0x03, 0x04 ------------------------------------- */

static size_t do_read_regs(mb_slave_t *s, mb_table_t table, uint8_t fc,
                           const uint8_t *req, uint8_t *rsp, size_t rsp_cap)
{
  const uint16_t addr = rd_u16(&req[1]);
  const uint16_t qty  = rd_u16(&req[3]);
  mb_exception_t ex;

  if ((qty < 1U) || (qty > MB_MAX_READ_REGS))
  {
    ex = MB_EX_ILLEGAL_DATA_VALUE;
  }
  else if (s->model->read_reg == NULL)
  {
    ex = MB_EX_ILLEGAL_FUNCTION;
  }
  else
  {
    ex = check_span(s, table, addr, qty, false);
  }

  if ((ex == MB_EX_NONE) && ((2U + ((size_t)qty * 2U)) > rsp_cap))
  {
    ex = MB_EX_SERVER_DEVICE_FAILURE;
  }

  const uint16_t items = (ex == MB_EX_NONE) ? qty : 0U;

  if (ex == MB_EX_NONE)
  {
    rsp[0] = fc;
    rsp[1] = (uint8_t)(qty * 2U);
  }
  for (uint16_t i = 0U; (i < items) && (ex == MB_EX_NONE); i++)
  {
    uint16_t v = 0U;

    ex = s->model->read_reg(s->model->ctx, table, (uint16_t)(addr + i), &v);
    if (ex == MB_EX_NONE)
    {
      wr_u16(&rsp[2U + (i * 2U)], v);
    }
  }

  return (ex == MB_EX_NONE) ? (2U + ((size_t)qty * 2U)) : make_exception(rsp, fc, ex);
}

/* ---- FC 0x05 write single coil ----------------------------------------- */

static size_t do_write_single_coil(mb_slave_t *s, const uint8_t *req, uint8_t *rsp)
{
  const uint16_t addr = rd_u16(&req[1]);
  const uint16_t val  = rd_u16(&req[3]);
  mb_exception_t ex;

  /* The spec allows exactly two values here. */
  if ((val != MB_COIL_ON) && (val != MB_COIL_OFF))
  {
    ex = MB_EX_ILLEGAL_DATA_VALUE;
  }
  else if (s->model->write_bit == NULL)
  {
    ex = MB_EX_ILLEGAL_FUNCTION;
  }
  else
  {
    ex = check_span(s, MB_TABLE_COIL, addr, 1U, true);
  }

  if (ex == MB_EX_NONE)
  {
    ex = s->model->write_bit(s->model->ctx, addr, (val == MB_COIL_ON));
  }

  if (ex == MB_EX_NONE)
  {
    /* A successful write echoes the request verbatim. */
    (void)memcpy(rsp, req, MB_WRITE_SINGLE_LEN);
  }
  return (ex == MB_EX_NONE) ? MB_WRITE_SINGLE_LEN : make_exception(rsp, MB_FC_WRITE_SINGLE_COIL, ex);
}

/* ---- FC 0x06 write single register ------------------------------------- */

static size_t do_write_single_reg(mb_slave_t *s, const uint8_t *req, uint8_t *rsp)
{
  const uint16_t addr = rd_u16(&req[1]);
  const uint16_t val  = rd_u16(&req[3]);
  mb_exception_t ex = MB_EX_ILLEGAL_FUNCTION;

  if (s->model->write_reg != NULL)
  {
    ex = check_span(s, MB_TABLE_HOLDING_REG, addr, 1U, true);
  }

  if (ex == MB_EX_NONE)
  {
    ex = s->model->write_reg(s->model->ctx, addr, val);
  }

  if (ex == MB_EX_NONE)
  {
    (void)memcpy(rsp, req, MB_WRITE_SINGLE_LEN);
  }
  return (ex == MB_EX_NONE) ? MB_WRITE_SINGLE_LEN : make_exception(rsp, MB_FC_WRITE_SINGLE_REG, ex);
}

/* ---- FC 0x0F write multiple coils -------------------------------------- */

static size_t do_write_multi_coils(mb_slave_t *s, const uint8_t *req, size_t req_len,
                                   uint8_t *rsp)
{
  const uint16_t addr   = rd_u16(&req[1]);
  const uint16_t qty    = rd_u16(&req[3]);
  const uint8_t  nbytes = req[5];
  mb_exception_t ex;

  if ((qty < 1U) || (qty > MB_MAX_WRITE_BITS) ||
      (nbytes != (uint8_t)((qty + 7U) / 8U)))
  {
    ex = MB_EX_ILLEGAL_DATA_VALUE;
  }
  else if (req_len != (6U + (size_t)nbytes))
  {
    /* The byte count must also agree with what actually arrived, or the loop
       below would read past the end of the frame. */
    ex = MB_EX_ILLEGAL_DATA_VALUE;
  }
  else if (s->model->write_bit == NULL)
  {
    ex = MB_EX_ILLEGAL_FUNCTION;
  }
  else
  {
    ex = check_span(s, MB_TABLE_COIL, addr, qty, true);
  }

  if (ex == MB_EX_NONE)
  {
    uint16_t i = 0U;

    while ((ex == MB_EX_NONE) && (i < qty))
    {
      const bool bit = ((req[6U + (i / 8U)] >> (i % 8U)) & 1U) != 0U;

      ex = s->model->write_bit(s->model->ctx, (uint16_t)(addr + i), bit);
      i++;
    }
  }

  if (ex == MB_EX_NONE)
  {
    rsp[0] = MB_FC_WRITE_MULTIPLE_COILS;
    wr_u16(&rsp[1], addr);
    wr_u16(&rsp[3], qty);
  }
  return (ex == MB_EX_NONE) ? 5U : make_exception(rsp, MB_FC_WRITE_MULTIPLE_COILS, ex);
}

/* ---- FC 0x10 write multiple registers ---------------------------------- */

static size_t do_write_multi_regs(mb_slave_t *s, const uint8_t *req, size_t req_len,
                                  uint8_t *rsp)
{
  const uint16_t addr   = rd_u16(&req[1]);
  const uint16_t qty    = rd_u16(&req[3]);
  const uint8_t  nbytes = req[5];
  mb_exception_t ex;

  if ((qty < 1U) || (qty > MB_MAX_WRITE_REGS) || (nbytes != (uint8_t)(qty * 2U)))
  {
    ex = MB_EX_ILLEGAL_DATA_VALUE;
  }
  else if (req_len != (6U + (size_t)nbytes))
  {
    ex = MB_EX_ILLEGAL_DATA_VALUE;
  }
  else if (s->model->write_reg == NULL)
  {
    ex = MB_EX_ILLEGAL_FUNCTION;
  }
  else
  {
    ex = check_span(s, MB_TABLE_HOLDING_REG, addr, qty, true);
  }

  /* check_span only proves every address in the span is writable, not that
     every VALUE in the request is. */
  if ((ex == MB_EX_NONE) && (s->model->validate_reg_value != NULL))
  {
    uint16_t i = 0U;

    while ((ex == MB_EX_NONE) && (i < qty))
    {
      ex = s->model->validate_reg_value(s->model->ctx, (uint16_t)(addr + i),
                                        rd_u16(&req[6U + (i * 2U)]));
      i++;
    }
  }

  if (ex == MB_EX_NONE)
  {
    uint16_t i = 0U;

    while ((ex == MB_EX_NONE) && (i < qty))
    {
      ex = s->model->write_reg(s->model->ctx, (uint16_t)(addr + i),
                               rd_u16(&req[6U + (i * 2U)]));
      i++;
    }
  }

  if (ex == MB_EX_NONE)
  {
    rsp[0] = MB_FC_WRITE_MULTIPLE_REGS;
    wr_u16(&rsp[1], addr);
    wr_u16(&rsp[3], qty);
  }
  return (ex == MB_EX_NONE) ? 5U : make_exception(rsp, MB_FC_WRITE_MULTIPLE_REGS, ex);
}

/* ---- FC 0x17 read/write multiple registers ------------------------------ */

/* The write first, then the read, as the specification orders them: one transaction that tells a server and
   hears back from it. Every value is checked before any is written, and the read's span before the write. */
/* Whether a read/write request's counts and byte count are out of range or disagree with its length. */
static bool rw_misshaped(uint16_t r_qty, uint16_t w_qty, uint8_t nbytes, size_t req_len)
{
  return (r_qty < 1U) || (r_qty > MB_MAX_READ_REGS) || (w_qty < 1U) || (w_qty > MB_MAX_RW_WRITE_REGS)
         || (nbytes != (uint8_t)(w_qty * 2U)) || (req_len != (10U + (size_t)nbytes));
}

static size_t do_read_write_regs(mb_slave_t *s, const uint8_t *req, size_t req_len, uint8_t *rsp,
                                 size_t rsp_cap)
{
  const uint16_t r_addr = rd_u16(&req[1]);
  const uint16_t r_qty  = rd_u16(&req[3]);
  const uint16_t w_addr = rd_u16(&req[5]);
  const uint16_t w_qty  = rd_u16(&req[7]);
  const uint8_t  nbytes = req[9];
  mb_exception_t ex;
  uint16_t i = 0U;

  if (rw_misshaped(r_qty, w_qty, nbytes, req_len))
  {
    ex = MB_EX_ILLEGAL_DATA_VALUE;
  }
  else if ((s->model->write_reg == NULL) || (s->model->read_reg == NULL))
  {
    ex = MB_EX_ILLEGAL_FUNCTION;
  }
  else
  {
    ex = check_span(s, MB_TABLE_HOLDING_REG, r_addr, r_qty, false);
  }
  if (ex == MB_EX_NONE)
  {
    ex = check_span(s, MB_TABLE_HOLDING_REG, w_addr, w_qty, true);
  }
  if ((ex == MB_EX_NONE) && ((2U + ((size_t)r_qty * 2U)) > rsp_cap))
  {
    ex = MB_EX_SERVER_DEVICE_FAILURE;
  }
  while ((ex == MB_EX_NONE) && (i < w_qty) && (s->model->validate_reg_value != NULL))
  {
    ex = s->model->validate_reg_value(s->model->ctx, (uint16_t)(w_addr + i), rd_u16(&req[10U + (i * 2U)]));
    i++;
  }
  i = 0U;
  while ((ex == MB_EX_NONE) && (i < w_qty))
  {
    ex = s->model->write_reg(s->model->ctx, (uint16_t)(w_addr + i), rd_u16(&req[10U + (i * 2U)]));
    i++;
  }
  if (ex == MB_EX_NONE)
  {
    rsp[0] = MB_FC_READ_WRITE_REGS;
    rsp[1] = (uint8_t)(r_qty * 2U);
  }
  i = 0U;
  while ((ex == MB_EX_NONE) && (i < r_qty))
  {
    uint16_t v = 0U;

    ex = s->model->read_reg(s->model->ctx, MB_TABLE_HOLDING_REG, (uint16_t)(r_addr + i), &v);
    if (ex == MB_EX_NONE)
    {
      wr_u16(&rsp[2U + (i * 2U)], v);
    }
    i++;
  }
  return (ex == MB_EX_NONE) ? (2U + ((size_t)r_qty * 2U)) : make_exception(rsp, MB_FC_READ_WRITE_REGS, ex);
}

/* ---- FC 0x11 report server id ------------------------------------------ */

static size_t do_report_server_id(mb_slave_t *s, uint8_t *rsp, size_t rsp_cap)
{
  const bool told = s->model->server_id != NULL;
  uint8_t run = 0xFFU;
  const char *id = told ? s->model->server_id(s->model->ctx, &run) : NULL;
  size_t n;

  if (!told)
  {
    n = make_exception(rsp, MB_FC_REPORT_SERVER_ID, MB_EX_ILLEGAL_FUNCTION);
  }
  else if (id == NULL)
  {
    n = make_exception(rsp, MB_FC_REPORT_SERVER_ID, MB_EX_SERVER_DEVICE_FAILURE);
  }
  else
  {
    size_t idlen = strlen(id);

    /* Layout is fc, byte count, run indicator, then the id. */
    const size_t room = (rsp_cap > MB_SERVER_ID_HEAD) ? (rsp_cap - MB_SERVER_ID_HEAD) : 0U;
    idlen = (idlen > room) ? room : idlen;
    idlen = (idlen > MB_SERVER_ID_MAX) ? MB_SERVER_ID_MAX : idlen;

    rsp[0] = MB_FC_REPORT_SERVER_ID;
    rsp[1] = (uint8_t)(1U + idlen);
    rsp[2] = run;
    (void)memcpy(&rsp[MB_SERVER_ID_HEAD], id, idlen);
    n = MB_SERVER_ID_HEAD + idlen;
  }
  return n;
}

/* ---- dispatch ---------------------------------------------------------- */

/* One uniform signature so the function codes can live in a table instead of
   a switch. */
typedef size_t (*mb_fc_fn)(mb_slave_t *s, const uint8_t *req, size_t len,
                           uint8_t *rsp, size_t cap);

static size_t fc_read_coils(mb_slave_t *s, const uint8_t *req, size_t len,
                            uint8_t *rsp, size_t cap)
{
  (void)len;
  return do_read_bits(s, MB_TABLE_COIL, MB_FC_READ_COILS, req, rsp, cap);
}

static size_t fc_read_discrete(mb_slave_t *s, const uint8_t *req, size_t len,
                               uint8_t *rsp, size_t cap)
{
  (void)len;
  return do_read_bits(s, MB_TABLE_DISCRETE_INPUT, MB_FC_READ_DISCRETE_INPUTS, req, rsp, cap);
}

static size_t fc_read_holding(mb_slave_t *s, const uint8_t *req, size_t len,
                              uint8_t *rsp, size_t cap)
{
  (void)len;
  return do_read_regs(s, MB_TABLE_HOLDING_REG, MB_FC_READ_HOLDING_REGS, req, rsp, cap);
}

static size_t fc_read_input(mb_slave_t *s, const uint8_t *req, size_t len,
                            uint8_t *rsp, size_t cap)
{
  (void)len;
  return do_read_regs(s, MB_TABLE_INPUT_REG, MB_FC_READ_INPUT_REGS, req, rsp, cap);
}

static size_t fc_write_coil(mb_slave_t *s, const uint8_t *req, size_t len,
                            uint8_t *rsp, size_t cap)
{
  (void)len; (void)cap;
  return do_write_single_coil(s, req, rsp);
}

static size_t fc_write_reg(mb_slave_t *s, const uint8_t *req, size_t len,
                           uint8_t *rsp, size_t cap)
{
  (void)len; (void)cap;
  return do_write_single_reg(s, req, rsp);
}

static size_t fc_write_coils(mb_slave_t *s, const uint8_t *req, size_t len,
                             uint8_t *rsp, size_t cap)
{
  (void)cap;
  return do_write_multi_coils(s, req, len, rsp);
}

static size_t fc_write_regs(mb_slave_t *s, const uint8_t *req, size_t len,
                            uint8_t *rsp, size_t cap)
{
  (void)cap;
  return do_write_multi_regs(s, req, len, rsp);
}

static size_t fc_read_write_regs(mb_slave_t *s, const uint8_t *req, size_t len,
                                 uint8_t *rsp, size_t cap)
{
  return do_read_write_regs(s, req, len, rsp, cap);
}

static size_t fc_server_id(mb_slave_t *s, const uint8_t *req, size_t len,
                           uint8_t *rsp, size_t cap)
{
  (void)req; (void)len;
  return do_report_server_id(s, rsp, cap);
}

typedef struct
{
  uint8_t  fc;
  uint8_t  len_min;    /**< shortest acceptable request PDU */
  uint8_t  len_exact;  /**< exact length required, or 0 if variable */
  mb_fc_fn fn;
} mb_fc_desc_t;

static const mb_fc_desc_t *fc_find(uint8_t fc)
{
  /* len_min 6 for the two block writes is deliberate: a request for zero items
     carries a zero byte count and no data, which is a well-formed 6-byte PDU
     declaring an illegal quantity. */
  static const mb_fc_desc_t FC_TABLE[] =
  {
    { MB_FC_READ_COILS,           5U, 5U, fc_read_coils    },
    { MB_FC_READ_DISCRETE_INPUTS, 5U, 5U, fc_read_discrete },
    { MB_FC_READ_HOLDING_REGS,    5U, 5U, fc_read_holding  },
    { MB_FC_READ_INPUT_REGS,      5U, 5U, fc_read_input    },
    { MB_FC_WRITE_SINGLE_COIL,    5U, 5U, fc_write_coil    },
    { MB_FC_WRITE_SINGLE_REG,     5U, 5U, fc_write_reg     },
    { MB_FC_WRITE_MULTIPLE_COILS, 6U, 0U, fc_write_coils   },
    { MB_FC_WRITE_MULTIPLE_REGS,  6U, 0U, fc_write_regs    },
    { MB_FC_REPORT_SERVER_ID,     1U, 1U, fc_server_id     },
    { MB_FC_READ_WRITE_REGS,     10U, 0U, fc_read_write_regs },
  };
  const mb_fc_desc_t *found = NULL;
  size_t i = 0U;

  while ((found == NULL) && (i < (sizeof(FC_TABLE) / sizeof(FC_TABLE[0]))))
  {
    if (FC_TABLE[i].fc == fc)
    {
      found = &FC_TABLE[i];
    }
    i++;
  }
  return found;
}

/* The ranges the specification reserves for user-defined functions. */
static bool fc_is_user_defined(uint8_t fc)
{
  return ((fc >= MB_FC_USER_A_FIRST) && (fc <= MB_FC_USER_A_LAST))
         || ((fc >= MB_FC_USER_B_FIRST) && (fc <= MB_FC_USER_B_LAST));
}

static size_t run_user_function(mb_slave_t *s, uint8_t fc, const uint8_t *req,
                                size_t req_len, uint8_t *rsp, size_t rsp_cap)
{
  size_t n = 0U;
  size_t out = 0U;             /* the function's silence is the transport's */

  const mb_exception_t ex = s->model->user_function(s->model->ctx, fc,
                                                    &req[1], req_len - 1U,
                                                    &rsp[1], rsp_cap - 1U, &n);

  if (ex == MB_EX_NONE)
  {
    rsp[0] = fc;
    out = n + 1U;
  }
  else if (ex != MB_NO_REPLY)
  {
    out = make_exception(rsp, fc, ex);
  }
  else
  {
    /* MB_NO_REPLY: nothing goes back. */
  }
  return out;
}

void mb_slave_init(mb_slave_t *slave, const mb_data_model_t *model)
{
  slave->model = model;
}

/* One lookup, no switch; a request this server cannot take is not answered. */
size_t mb_slave_execute(mb_slave_t *slave, const uint8_t *req, size_t req_len,
                        uint8_t *rsp, size_t rsp_cap)
{
  const bool          asked = (slave != NULL) && (slave->model != NULL) && (req_len >= 1U) && (rsp_cap >= 5U);
  const uint8_t       fc = asked ? req[0] : 0U;
  const mb_fc_desc_t *d = asked ? fc_find(fc) : NULL;
  size_t              n = 0U;

  if (!asked)
  {
    /* No request, or no room for an answer. */
  }
  else if ((d == NULL) && fc_is_user_defined(fc) && (slave->model->user_function != NULL))
  {
    n = run_user_function(slave, fc, req, req_len, rsp, rsp_cap);
  }
  else if (d == NULL)
  {
    /* Intelligible, but not something this server can do. */
    n = make_exception(rsp, fc, MB_EX_ILLEGAL_FUNCTION);
  }
  else if ((req_len >= (size_t)d->len_min)
           && ((d->len_exact == 0U) || (req_len == (size_t)d->len_exact)))
  {
    n = d->fn(slave, req, req_len, rsp, rsp_cap);
  }
  else
  {
    /* Short of its function's PDU, or not its exact length. */
  }
  return n;
}
