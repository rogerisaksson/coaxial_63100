/** cmd_test.c - Test fixture commands: link echo and raw pin access. */
#include "cmd.h"
#include "testrig.h"

/* What an echo may carry, bytes: a response payload's room once the unit id, the function code and the CRC are
   accounted for. */
#define ECHO_MOST 250U

static cmd_status_t h_gate(rd_t *in, wr_t *out)
{
  const uint32_t key  = rd_u32(in);
  const uint8_t  open = rd_u8(in);
  cmd_status_t   st = CMD_OK;

  if (open > 1U)
  {
    st = CMD_ERR_VALUE;
  }
  else if (!testrig_gate(key, open != 0U))
  {
    /* Wrong key. The gate keeps its previous state. */
    st = CMD_ERR_VALUE;
  }
  else
  {
    wr_u8(out, testrig_open() ? 1U : 0U);
  }
  return st;
}

static cmd_status_t h_echo(rd_t *in, wr_t *out)
{
  const uint16_t n = rd_left(in);
  cmd_status_t   st = CMD_ERR_VALUE;

  if (n <= ECHO_MOST)
  {
    for (uint16_t i = 0U; i < n; i++)
    {
      wr_u8(out, rd_u8(in));
    }
    st = CMD_OK;
  }
  return st;
}

static cmd_status_t h_pin_mode(rd_t *in, wr_t *out)
{
  const char    port = (char)rd_u8(in);
  const uint8_t pin  = rd_u8(in);
  const uint8_t mode = rd_u8(in);
  const uint8_t pull = rd_u8(in);
  cmd_status_t  st = CMD_OK;

  (void)out;

  if (!testrig_pin_allowed(port, pin))
  {
    st = CMD_ERR_VALUE;
  }
  else if (!testrig_open())
  {
    st = CMD_ERR_DEVICE;
  }
  else if (!testrig_pin_mode(port, pin, mode, pull))
  {
    st = CMD_ERR_VALUE;
  }
  else
  {
    /* Set. */
  }
  return st;
}

static cmd_status_t h_pin_read(rd_t *in, wr_t *out)
{
  const char    port = (char)rd_u8(in);
  const uint8_t pin  = rd_u8(in);
  bool          level = false;
  cmd_status_t  st = CMD_ERR_VALUE;

  if (testrig_pin_read(port, pin, &level))
  {
    wr_u8(out, level ? 1U : 0U);
    st = CMD_OK;
  }
  return st;
}

static cmd_status_t h_pin_write(rd_t *in, wr_t *out)
{
  const char    port  = (char)rd_u8(in);
  const uint8_t pin   = rd_u8(in);
  const uint8_t level = rd_u8(in);
  cmd_status_t  st = CMD_OK;

  if ((level > 1U) || !testrig_pin_allowed(port, pin))
  {
    st = CMD_ERR_VALUE;
  }
  else if (!testrig_open())
  {
    st = CMD_ERR_DEVICE;
  }
  else if (!testrig_pin_write(port, pin, level != 0U))
  {
    st = CMD_ERR_VALUE;
  }
  else
  {
    /* Read the pin back rather than echoing what was asked for. */
    bool actual = false;

    (void)testrig_pin_read(port, pin, &actual);
    wr_u8(out, actual ? 1U : 0U);
  }
  return st;
}

static cmd_status_t h_port_read(rd_t *in, wr_t *out)
{
  const char port = (char)rd_u8(in);
  uint16_t   idr  = 0U;
  cmd_status_t st = CMD_ERR_VALUE;

  if (testrig_port_read(port, &idr))
  {
    wr_u16(out, idr);
    st = CMD_OK;
  }
  return st;
}

static cmd_status_t h_port_write(rd_t *in, wr_t *out)
{
  const char     port  = (char)rd_u8(in);
  const uint16_t mask  = rd_u16(in);
  const uint16_t value = rd_u16(in);
  uint16_t       idr   = 0U;
  cmd_status_t   st = CMD_OK;

  if (!testrig_open())
  {
    st = CMD_ERR_DEVICE;
  }
  else if (!testrig_port_write(port, mask, value))
  {
    st = CMD_ERR_VALUE;
  }
  else
  {
    (void)testrig_port_read(port, &idr);
    wr_u16(out, idr);
  }
  return st;
}

const cmd_desc_t *cmd_test_table(uint8_t *count)
{
  static const cmd_desc_t TEST_TABLE[] =
  {
    { CMD_TEST_GATE,  "test_gate",  5U,               h_gate       },
    { CMD_ECHO,       "echo",       CMD_LEN_VARIABLE, h_echo       },
    { CMD_PIN_MODE,   "pin_mode",   4U,               h_pin_mode   },
    { CMD_PIN_READ,   "pin_read",   2U,               h_pin_read   },
    { CMD_PIN_WRITE,  "pin_write",  3U,               h_pin_write  },
    { CMD_PORT_READ,  "port_read",  1U,               h_port_read  },
    { CMD_PORT_WRITE, "port_write", 5U,               h_port_write },
  };

  *count = (uint8_t)(sizeof(TEST_TABLE) / sizeof(TEST_TABLE[0]));
  return TEST_TABLE;
}
