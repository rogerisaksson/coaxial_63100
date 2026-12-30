/** shtp.c - CEVA SHTP framing and SH-2 report decoding. */
#include "shtp.h"

#include <string.h>

/* A Set Feature command's bytes (the SH-2 reference manual's Figure 1-33). */
#define SET_FEATURE_BYTES 17U

/* Little-endian on this wire, unlike Modbus. */
static uint16_t rd_u16(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_u32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr_u32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}

bool shtp_parse_header(const uint8_t *raw, shtp_header_t *out)
{
  const bool given = (raw != NULL) && (out != NULL);
  const uint16_t field = given ? rd_u16(raw) : SHTP_LENGTH_RESERVED;
  bool valid = false;

  /* The reserved field is not a length. */
  if (given && (field != SHTP_LENGTH_RESERVED))
  {
    out->continuation = (field & SHTP_CONTINUATION) != 0U;
    out->length       = (uint16_t)(field & SHTP_LENGTH_MASK);
    out->channel      = raw[2];
    out->seq          = raw[3];

    /* The length counts its own header. */
    valid = (out->length == 0U) || (out->length >= SHTP_HEADER_LEN);
  }
  return valid;
}

size_t shtp_build(uint8_t *buf, size_t cap, uint8_t channel, uint8_t seq,
                  const uint8_t *payload, size_t len)
{
  const bool fits = (buf != NULL) && (len <= (SHTP_LENGTH_MASK - SHTP_HEADER_LEN))
                    && (cap >= SHTP_HEADER_LEN) && (len <= (cap - SHTP_HEADER_LEN));
  const bool given = (len == 0U) || (payload != NULL);
  const size_t total = SHTP_HEADER_LEN + len;

  if (fits)
  {
    buf[0] = (uint8_t)total;
    buf[1] = (uint8_t)(total >> 8);
    buf[2] = channel;
    buf[3] = seq;
  }
  if (fits && (len > 0U) && (payload != NULL))
  {
    (void)memcpy(&buf[SHTP_HEADER_LEN], payload, len);
  }
  /* Bytes told and none given: refused. */
  return (fits && given) ? total : 0U;
}

bool shtp_parse_product_id(const uint8_t *cargo, size_t len,
                           shtp_product_id_t *out)
{
  bool parsed = false;

  /* Figure 1-29: sixteen bytes, and every field after the id is fixed. */
  if ((cargo != NULL) && (out != NULL) && (len >= 16U) &&
      (cargo[0] == SH2_PRODUCT_ID_RESPONSE))
  {
    out->reset_cause = cargo[1];
    out->sw_major    = cargo[2];
    out->sw_minor    = cargo[3];
    out->sw_part     = rd_u32(&cargo[4]);
    out->sw_build    = rd_u32(&cargo[8]);
    out->sw_patch    = rd_u16(&cargo[12]);
    parsed = true;
  }
  return parsed;
}

size_t shtp_report_len(uint8_t report_id)
{
  size_t len = 0U;

  switch (report_id)
  {
    /* Figure 5-2, bytes 4..8: id plus a signed 32-bit base delta. */
    case SH2_REPORT_TIMEBASE:
      len = 5U;
      break;

    /* Ten bytes: id, sequence, status, delay, then three little-endian axes. */
    case SH2_REPORT_ACCELEROMETER:
    case SH2_REPORT_GYROSCOPE:
      len = 10U;
      break;

    /* The same shape: "All input reports have a similar format", section
       1.3.5.2, and these three are three-axis calibrated sensors like the
       two above. */
    case SH2_REPORT_MAGNETIC_FIELD:
    case SH2_REPORT_LINEAR_ACCEL:
    case SH2_REPORT_GRAVITY:
      len = 10U;
      break;

    /* The quaternion reports. */
    case SH2_REPORT_ROTATION_VECTOR:
      len = 14U;                    /* known(the SH-2 reference manual's report length) */
      break;

    case SH2_REPORT_GAME_ROTATION:
      len = 12U;
      break;

    /* Everything else. */
    default:
      len = 0U;
      break;
  }
  return len;
}

size_t shtp_set_feature(uint8_t *buf, size_t cap, uint8_t report_id,
                        uint32_t interval_us)
{
  /* The worked example in Figure 5-1 shows
     the bytes under a header whose length field reads 0x15 - four plus seventeen. */
  size_t built = 0U;

  if ((buf != NULL) && (cap >= SET_FEATURE_BYTES))
  {
    (void)memset(buf, 0, SET_FEATURE_BYTES);
    buf[0] = SH2_SET_FEATURE_COMMAND;
    buf[1] = report_id;
    wr_u32(&buf[5], interval_us);
    built = SET_FEATURE_BYTES;
  }
  return built;
}
