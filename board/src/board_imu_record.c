/** board_imu_record.c - What the BNO08X's reports said, kept: the poll loop's record. */
#include "board_imu_internal.h"
#include "shtp.h"

void imu_note(board_imu_state_t *rec, uint8_t err)
{
  rec->error = err;
  if (err != BOARD_IMU_ERR_NONE)
  {
    rec->errors++;
    /* Kept, because `error` is cleared by the next good read and a host
       polling at 5 Hz never sees a fault at 400 reports a second. */
    rec->last_fault = err;
  }
}

/* A report's little-endian 16-bit field, two's complement as the part sends it. */
static int16_t le16(const uint8_t *b)
{
  const uint16_t word = (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));

  return (int16_t)word;
}

/** A rotation vector report into the shared record, and the ring. */
static void take_rotation(board_imu_state_t *rec, uint8_t id, const uint8_t *r)
{
  rec->report_id = id;
  rec->status    = r[2];
  rec->i    = le16(&r[4]);
  rec->j    = le16(&r[6]);
  rec->k    = le16(&r[8]);
  rec->real = le16(&r[10]);
  rec->have = true;
  rec->updates++;

  const int16_t logged[4] = { rec->i, rec->j, rec->k, rec->real };
  Board_LogPush(BOARD_LOG_SOURCE_IMU, logged, 4U);
  imu_note(rec, BOARD_IMU_ERR_NONE);
}

/* The three-axis reports share one shape with each other and with the
   rotation vector's first three fields: a five-byte header (id, sequence,
   status, delay) then x, y, z little-endian. */
static void take_vector(board_imu_state_t *rec, const uint8_t *r, int16_t *out, uint8_t *status)
{
  *status = r[2];
  out[0] = le16(&r[4]);
  out[1] = le16(&r[6]);
  out[2] = le16(&r[8]);
  imu_note(rec, BOARD_IMU_ERR_NONE);
}

/* A whole report, by its id, into the record: one this board does not keep passes. */
static void take_report(board_imu_state_t *rec, uint8_t id, const uint8_t *r)
{
  if ((id == SH2_ROTATION_VECTOR) || (id == SH2_GAME_ROTATION_VECTOR))
  {
    take_rotation(rec, id, r);
  }
  else if (id == SH2_REPORT_ACCELEROMETER)
  {
    take_vector(rec, r, rec->accel, &rec->accel_status);
    rec->have_accel = true;
  }
  else if (id == SH2_REPORT_GYROSCOPE)
  {
    take_vector(rec, r, rec->gyro, &rec->gyro_status);
    rec->have_gyro = true;
  }
  else if (id == SH2_REPORT_MAGNETIC_FIELD)
  {
    take_vector(rec, r, rec->mag, &rec->mag_status);
    rec->have_mag = true;
  }
  else
  {
    /* Not one of the four. */
  }
}

void imu_absorb(board_imu_state_t *rec, uint8_t channel, const uint8_t *cargo, uint16_t len)
{
  uint16_t at = 0U;
  bool     more = (channel == SHTP_CH_INPUT) || (channel == SHTP_CH_WAKE);

  rec->cargoes++;
  while (more && (at < len))
  {
    const uint8_t  id = cargo[at];
    const uint16_t step = (uint16_t)shtp_report_len(id);

    /* A zero byte after the last report is padding, not a report. */
    if ((step == 0U) && (id == 0U))
    {
      more = false;
    }
    else if ((step == 0U) || ((at + step) > len))
    {
      /* Which id, because "a report id with no length" and "the cargo was
         cut short" are two different defects and the counter alone cannot
         tell them apart. */
      rec->last_fault_id = id;
      imu_note(rec, BOARD_IMU_ERR_FRAME);
      more = false;
    }
    else
    {
      take_report(rec, id, &cargo[at]);
      at = (uint16_t)(at + step);
    }
  }
}

void imu_forget(board_imu_state_t *rec)
{
  rec->have = false;
  rec->have_accel = false;
  rec->have_gyro = false;
  rec->have_mag = false;
}
