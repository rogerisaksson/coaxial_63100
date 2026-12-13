/** cmd_angle.c - The A1335's operations behind command 0x6E, device 1. */
#include "cmd.h"
#include "board.h"
#include "wire.h"

/** op 0 - one register, as sixteen data bits and four CRC bits. */
static cmd_status_t h_angle_read(rd_t *in, wr_t *out)
{
  const uint8_t reg = rd_u8(in);
  uint16_t value = 0U;
  uint8_t  crc = 0U;
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (reg > 0x3FU)
  {
    st = CMD_ERR_VALUE;            /* six address bits, Figure 31 */
  }
  else if (!Board_AngleReady() && !Board_AngleInit())
  {
    st = CMD_ERR_DEVICE;
  }
  else if (!Board_AngleRead(reg, &value, &crc))
  {
    st = CMD_ERR_DEVICE;
  }
  else
  {
    wr_u8(out, reg);
    wr_u16(out, value);
    wr_u8(out, crc);
  }
  return st;
}

/** @brief op 1 - eight data bits into one register. */
static cmd_status_t h_angle_write(rd_t *in, wr_t *out)
{
  const uint8_t reg = rd_u8(in);
  const uint8_t value = rd_u8(in);
  cmd_status_t st = CMD_OK;

  (void)out;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (reg > 0x3FU)
  {
    st = CMD_ERR_VALUE;
  }
  else if (!Board_AngleReady() && !Board_AngleInit())
  {
    st = CMD_ERR_DEVICE;
  }
  else if (!Board_AngleWrite(reg, value))
  {
    st = CMD_ERR_DEVICE;
  }
  else
  {
    /* Written. */
  }
  return st;
}

/** op 2 - the poll loop's shared record. */
static cmd_status_t h_angle_latest(rd_t *in, wr_t *out)
{
  board_angle_state_t st;

  (void)in;

  Board_AngleState(&st);

  wr_u8(out, st.loop);
  wr_u8(out, st.error);
  wr_u32(out, st.updates);
  wr_u32(out, st.errors);
  wr_u8(out, st.have ? 1U : 0U);
  wr_u8(out, st.reg);
  wr_u16(out, st.value);
  wr_u8(out, st.crc);
  wr_u32(out, st.crc_errors);

  return CMD_OK;
}

/** ops 3 and 4 - stop the poll loop so the part can be configured, */
static cmd_status_t h_angle_hold(rd_t *in, wr_t *out)
{
  board_angle_state_t st;

  (void)in;

  Board_AngleHold();
  Board_AngleState(&st);
  wr_u8(out, st.loop);
  return CMD_OK;
}

static cmd_status_t h_angle_resume(rd_t *in, wr_t *out)
{
  board_angle_state_t st;

  (void)in;

  Board_AngleResume();
  Board_AngleState(&st);
  wr_u8(out, st.loop);
  return CMD_OK;
}

/** op 5 - which register the loop reads, set or asked. */
static cmd_status_t h_angle_pollreg(rd_t *in, wr_t *out)
{
  cmd_status_t st = CMD_OK;

  if ((rd_left(in) > 0U) && !Board_AnglePollReg(rd_u8(in)))
  {
    st = CMD_ERR_VALUE;
  }
  else
  {
    wr_u8(out, Board_AnglePollRegGet());
  }
  return st;
}

/** @brief op 6 - SPI4's kernel clock and the bitrate derived from it. */
static cmd_status_t h_angle_clock(rd_t *in, wr_t *out)
{
  uint32_t kernel = 0U;
  uint32_t bitrate = 0U;

  (void)in;

  Board_AngleClock(&kernel, &bitrate);
  wr_u32(out, kernel);
  wr_u32(out, bitrate);
  return CMD_OK;
}

/* Whether the host holds the part's loop - what a register read or write
   needs. */
static bool angle_held(void)
{
  board_angle_state_t st;

  Board_AngleState(&st);
  return st.loop == BOARD_ANGLE_LOOP_HELD;
}

cmd_status_t cmd_angle_op(uint8_t op, rd_t *in, wr_t *out)
{
  cmd_status_t answer = CMD_ERR_DEVICE;

  /* Ops that drive SPI4 are refused while the poll loop runs, the same way
     the IMU's are: hold, configure, resume. */
  if (((op != ANGLE_OP_READ) && (op != ANGLE_OP_WRITE)) || angle_held())
  {
    switch (op)
    {
      case ANGLE_OP_READ:    answer = h_angle_read(in, out);    break;
      case ANGLE_OP_WRITE:   answer = h_angle_write(in, out);   break;
      case ANGLE_OP_LATEST:  answer = h_angle_latest(in, out);  break;
      case ANGLE_OP_HOLD:    answer = h_angle_hold(in, out);    break;
      case ANGLE_OP_RESUME:  answer = h_angle_resume(in, out);  break;
      case ANGLE_OP_POLLREG: answer = h_angle_pollreg(in, out); break;
      case ANGLE_OP_CLOCK:   answer = h_angle_clock(in, out);   break;
      default:               answer = CMD_ERR_VALUE;            break;
    }
  }
  return answer;
}
