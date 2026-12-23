/** cmd_device.c - Command 0x6E: dispatch on the device byte. */
#include "board.h"
#include "boot.h"
#include "cmd.h"
#include "dev_serial.h"
#include "wire.h"

void cmd_took_motion(wr_t *out, const char *refusal)
{
  if (refusal == NULL)
  {
    Board_PwmRenew();
  }
  wr_took(out, refusal);
}

/** What the link can carry in records per second at this record size. */
uint32_t cmd_link_records_per_second(uint16_t record_bytes)
{
  const uint32_t baud = dev_uart_baud();
  uint32_t rps = 0U;

  if ((record_bytes != 0U) && (baud != 0U))
  {
    rps = ((baud / 10U) * CMD_LINK_SHARE_PCT / 100U) / record_bytes;
  }
  return rps;
}

static cmd_status_t h_device(rd_t *in, wr_t *out)
{
  const uint8_t device = rd_u8(in);
  const uint8_t op = rd_u8(in);
  cmd_status_t st = CMD_ERR_LENGTH;

  if (rd_ok(in))
  {
    switch (device)
    {
      case DEVICE_IMU:          st = cmd_imu_op(op, in, out);          break;
      case DEVICE_ANGLE:        st = cmd_angle_op(op, in, out);        break;
      case DEVICE_LINK:         st = cmd_link_op(op, in, out);         break;
      case DEVICE_CAL:          st = cmd_cal_op(op, in, out);          break;
      case DEVICE_GATE_DRIVERS: st = cmd_gate_drivers_op(op, in, out); break;
      case DEVICE_LOG:          st = cmd_log_op(op, in, out);          break;
      case DEVICE_DAQ:          st = cmd_daq_op(op, in, out);          break;
      case DEVICE_TIME:         st = cmd_time_op(op, in, out);         break;
      case DEVICE_THERMAL:      st = cmd_thermal_op(op, in, out);      break;
      case DEVICE_POWER:        st = cmd_power_op(op, in, out);        break;
      case DEVICE_DRIVE:        st = cmd_drive_op(op, in, out);        break;
      case DEVICE_CTRL:         st = cmd_ctrl_op(op, in, out);         break;
      case DEVICE_WBC:          st = cmd_wbc_op(op, in, out);          break;
      case DEVICE_AERO:         st = cmd_aero_op(op, in, out);         break;
      case DEVICE_BOOT:         st = cmd_boot_op(op, in, out);         break;
      default:                  st = CMD_ERR_VALUE;                    break;
    }
  }
  return st;
}

const cmd_desc_t *cmd_device_table(uint8_t *count)
{
  static const cmd_desc_t DEVICE_TABLE[] =
  {
    { CMD_DEVICE, "device", CMD_LEN_VARIABLE, h_device },
  };

  *count = (uint8_t)(sizeof(DEVICE_TABLE) / sizeof(DEVICE_TABLE[0]));
  return DEVICE_TABLE;
}
