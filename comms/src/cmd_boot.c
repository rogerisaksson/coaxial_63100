/** cmd_boot.c - Device 11 in the application: state and stay. */
#include "board.h"
#include "boot.h"
#include "cmd.h"
#include "wire.h"

/** The state a running application reports: sealed, since it is the image
    that came through the seal, valid, since it is running, and the image as
    the bootloader verified it - what a host compares its own against. */
static cmd_status_t h_boot_state(rd_t *in, wr_t *out)
{
  const board_identity_t id = Board_Identity();
  uint8_t uid[BOOT_UID_BYTES];

  (void)in;
  Board_Uid(uid);
  wr_u8(out, (uint8_t)BOOT_SEALED);
  wr_u8(out, id.type);
  wr_u8(out, id.unit);
  wr_u8(out, id.position);
  wr_u32(out, 0U);
  wr_u32(out, 0U);
  wr_u8(out, 1U);
  wr_bytes(out, uid, BOOT_UID_BYTES);
  wr_u32(out, id.image_bytes);
  wr_u32(out, id.image_crc);
  wr_u8(out, id.flags);
  wr_u8(out, id.boot);
  return CMD_OK;
}

/** The reply goes first; the reset follows once it has left the wire
    (`Board_BootPoll`), and the bootloader finds STAY in the slot. A stage armed is
    disarmed by its host first: a reset under current lets a turning motor go. */
static cmd_status_t h_boot_stay(rd_t *in, wr_t *out)
{
  const bool armed = Board_PwmIsEnabled();

  (void)in;
  wr_took(out, armed ? "the stage is armed - disarm it, then send stay: a reset drops it under current" : NULL);
  if (!armed)
  {
    Board_BootStay();
  }
  return CMD_OK;
}

cmd_status_t cmd_boot_op(uint8_t op, rd_t *in, wr_t *out)
{
  cmd_status_t answer;

  switch (op)
  {
    case BOOT_OP_STATE: answer = h_boot_state(in, out); break;
    case BOOT_OP_STAY:  answer = h_boot_stay(in, out);  break;
    default:
      wr_took(out, "only the bootloader takes an image - send stay, and the "
                   "master finds this node there");
      answer = CMD_OK;
      break;
  }
  return answer;
}
