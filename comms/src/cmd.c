/** cmd.c - Command dispatch. */
#include "cmd.h"

/* Every table, in one list. */
typedef const cmd_desc_t *(*cmd_table_fn)(uint8_t *count);

typedef struct
{
  cmd_table_fn fn;
  const char  *name;
  const char  *what;
} cmd_table_desc_t;

/* Each table is a subsystem, named here so the board can say what it is made
   of. */
static const cmd_table_desc_t TABLES[] =
{
  { cmd_board_table, "board", "ADC channels, digital I/O, clocks, self test" },
  { cmd_test_table,  "testrig", "gated raw pin access for a fixture" },
  { cmd_device_table, "device",
    "BNO08X on SPI2, A1335 on SPI4, three serial ports" },
};

#define CMD_TABLE_COUNT (sizeof(TABLES) / sizeof(TABLES[0]))

uint8_t cmd_group_count(void)
{
  return (uint8_t)CMD_TABLE_COUNT;
}

const cmd_group_t *cmd_group(uint8_t index)
{
  /* Filled on demand rather than held as a second table: the command count
     is the table's own and would go stale the moment one is added. */
  static cmd_group_t group;
  const cmd_group_t *found = NULL;

  if (index < CMD_TABLE_COUNT)
  {
    uint8_t n = 0U;
    (void)TABLES[index].fn(&n);

    group.name = TABLES[index].name;
    group.what = TABLES[index].what;
    group.commands = n;
    found = &group;
  }
  return found;
}

uint16_t cmd_count(void)
{
  uint16_t total = 0U;

  for (size_t t = 0U; t < CMD_TABLE_COUNT; t++)
  {
    uint8_t n = 0U;
    (void)TABLES[t].fn(&n);
    total = (uint16_t)(total + n);
  }

  return total;
}

const cmd_desc_t *cmd_at(uint16_t index)
{
  const cmd_desc_t *found = NULL;
  uint16_t left = index;

  for (size_t t = 0U; t < CMD_TABLE_COUNT; t++)
  {
    uint8_t n = 0U;
    const cmd_desc_t *tab = TABLES[t].fn(&n);

    if (left < (uint16_t)n)
    {
      found = &tab[left];
      break;
    }

    left = (uint16_t)(left - n);
  }

  return found;
}

const cmd_desc_t *cmd_find(uint8_t code)
{
  const uint16_t n = cmd_count();
  const cmd_desc_t *found = NULL;

  for (uint16_t i = 0U; i < n; i++)
  {
    const cmd_desc_t *d = cmd_at(i);

    if ((d != NULL) && (d->code == code))
    {
      found = d;
      break;
    }
  }

  return found;
}

/* A command's handler run on its request: one that read past it was given a malformed one, and a handler whose response
   did not fit is a firmware bug - both better reported than half answered. */
static cmd_status_t handled(const cmd_desc_t *d, const uint8_t *req, uint16_t req_len,
                            uint8_t *rsp, uint16_t rsp_cap, uint16_t *rsp_len)
{
  rd_t in;
  wr_t out;

  rd_init(&in, req, req_len);
  wr_init(&out, rsp, rsp_cap);

  cmd_status_t st = d->fn(&in, &out);

  if (st != CMD_OK)
  {
    /* The handler's own refusal stands. */
  }
  else if (!rd_ok(&in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (!wr_ok(&out))
  {
    st = CMD_ERR_DEVICE;
  }
  else
  {
    *rsp_len = wr_len(&out);
  }
  return st;
}

/* One lookup, one call; the first check that fails names the refusal. */
cmd_status_t cmd_dispatch(uint8_t code, const uint8_t *req, uint16_t req_len,
                          uint8_t *rsp, uint16_t rsp_cap, uint16_t *rsp_len)
{
  cmd_status_t st = CMD_OK;

  *rsp_len = 0U;

  const cmd_desc_t *d = cmd_find(code);

  if (d == NULL)
  {
    st = CMD_ERR_UNKNOWN;
  }
  else if ((d->req_len != CMD_LEN_VARIABLE) && (req_len != (uint16_t)d->req_len))
  {
    st = CMD_ERR_LENGTH;
  }
  else
  {
    st = handled(d, req, req_len, rsp, rsp_cap, rsp_len);
  }
  return st;
}
