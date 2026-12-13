/** cmd_power.c - The rail reference counts behind 0x6E, device 9. */
#include "board.h"
#include "board_power.h"
#include "cmd.h"
#include "wire.h"

static cmd_status_t h_power_state(wr_t *out)
{
  bool ok = true;

  wr_u8(out, (uint8_t)BOARD_RAIL_COUNT);

  for (uint8_t rail = 0U; ok && (rail < (uint8_t)BOARD_RAIL_COUNT); rail++)
  {
    board_rail_state_t st;

    ok = Board_PowerState((board_rail_t)rail, &st);
    if (ok)
    {
      wr_u8(out, st.on ? 1U : 0U);
      wr_u8(out, st.users);
      wr_u8(out, st.count);
      wr_u8(out, st.blocked ? 1U : 0U);
      wr_u8(out, st.leased);
    }
  }
  return ok ? CMD_OK : CMD_ERR_DEVICE;
}

/* No guard on the gate stage here. */
static cmd_status_t h_power_release_all(wr_t *out)
{
  Board_PowerReleaseAll();
  wr_took(out, NULL);
  return CMD_OK;
}

cmd_status_t cmd_power_op(uint8_t op, rd_t *in, wr_t *out)
{
  cmd_status_t answer;

  (void)in;

  switch (op)
  {
    case POWER_OP_STATE:       answer = h_power_state(out);       break;
    case POWER_OP_RELEASE_ALL: answer = h_power_release_all(out); break;

    default:
      answer = CMD_ERR_VALUE;
      break;
  }
  return answer;
}
