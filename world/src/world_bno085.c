/** world_bno085.c - The Hillcrest BNO085 on SPI2: SHTP framing, reports and tumble in C. */
#include "world_parts.h"
#include "board_units.h"

#include <math.h>
#include <string.h>

#define BNO_HEADER            4U
/* Where each reading starts in the table of WORLD_BNO_READINGS, the accelerometer's three axes first: the gyroscope's,
   the magnetometer's, then the attitude's quaternion, i j k and the real part last. */
#define READ_GYRO             3
#define READ_MAG              6
#define READ_QUAT             9
#define READ_QUAT_REAL        12
/* A report's timebase record: its id and four bytes of delay, none here. */
#define TIMEBASE_BYTES        5U
#define BNO_TICK_HZ           1000U
/* The tumble's turn, s; the part and build the product ids tell; the rotation's told accuracy, rad; the bytes a
   report may take. */
#define BNO_TUMBLE_PERIOD_S   25.6
#define BNO_SW_PART_BASE      10003606U
#define BNO_SW_BUILD          324U
#define BNO_ROT_ACC_RAD       0.05
#define BNO_REPORT_MARGIN     20U
#define BNO_US_PER_S          1000000ULL
#define BNO_Q_MIN             (-32768.0)
#define BNO_Q_MAX             32767.0

#define CHANNEL_EXECUTABLE    1U
#define CHANNEL_CONTROL       2U
#define CHANNEL_INPUT         3U
#define PRODUCT_ID_REQUEST    0xF9U
#define PRODUCT_ID_RESPONSE   0xF8U
#define SET_FEATURE           0xFDU
#define GET_FEATURE           0xFEU
#define GET_FEATURE_RESPONSE  0xFCU
#define COMMAND_REQUEST       0xF2U
#define NO_REQUEST            0x00U
#define SET_FEATURE_LEAST     9U       /* the bytes a request is read of */
#define GET_FEATURE_LEAST     2U
#define COMMAND_REQUEST_LEAST 3U
#define EXECUTABLE_RESET      0x01U
#define PRODUCT_ID_ENTRIES    4U
#define BNO_LENGTH_MASK       0x7FFFU  /* a header's length, the bit of a cargo's continuation off */
#define COMMAND_RESPONSE      0xF1U
#define TIMEBASE              0xFBU
#define ACCELEROMETER         0x01U
#define GYROSCOPE             0x02U
#define MAGNETIC_FIELD        0x03U
#define ROTATION_VECTOR       0x05U
#define GAME_ROTATION_VECTOR  0x08U

void world_bno085_reset(world_bno085_t *b)
{
  b->count = 0U;
  b->tail = 0U;
  b->head = 0U;
  b->in = 0U;
  b->outgoing = NULL;
  b->out_length = 0U;
  (void)memset(b->sequence, 0, sizeof b->sequence);
  (void)memset(b->feature, 0, sizeof b->feature);
  b->features = 0U;
  b->selected = false;
  b->woken = false;
}

void world_bno085_open(world_bno085_t *b)
{
  (void)memset(b, 0, sizeof *b);
  b->roll_rate = TAU_D / BNO_TUMBLE_PERIOD_S;
  b->pitch_rate = (2.0 * TAU_D) / BNO_TUMBLE_PERIOD_S;
  b->attitude[0] = 1.0;
  world_bno085_reset(b);
}

static void bno_send(world_bno085_t *b, uint8_t channel, const uint8_t *cargo, uint32_t length)
{
  const uint32_t total = BNO_HEADER + length;

  if ((b->count >= WORLD_BNO_QUEUE) || (total > WORLD_BNO_PACKET))
  {
    /* the queue full, or the packet past a packet's room: dropped */
  }
  else
  {
    uint8_t *pkt = b->packets[b->tail];

    pkt[0] = (uint8_t)total;
    pkt[1] = (uint8_t)(total >> 8);
    pkt[2] = channel;
    pkt[3] = b->sequence[channel];
    b->sequence[channel]++;
    (void)memcpy(&pkt[BNO_HEADER], cargo, length);
    b->lengths[b->tail] = (uint16_t)total;
    b->tail = (b->tail + 1U) % WORLD_BNO_QUEUE;
    b->count++;
  }
}

static void bno_put_u32(uint8_t *at, uint32_t v)
{
  at[0] = (uint8_t)v;
  at[1] = (uint8_t)(v >> 8);
  at[2] = (uint8_t)(v >> 16);
  at[3] = (uint8_t)(v >> 24);
}

static uint32_t bno_get_u32(const uint8_t *at)
{
  return (uint32_t)at[0] | ((uint32_t)at[1] << 8) | ((uint32_t)at[2] << 16)
         | ((uint32_t)at[3] << 24);
}

static void bno_product_id(world_bno085_t *b, uint8_t entry)
{
  uint8_t cargo[16] = { 0 };

  cargo[0] = PRODUCT_ID_RESPONSE;
  cargo[1] = 1U;
  cargo[2] = 3U;
  cargo[3] = 2U;
  bno_put_u32(&cargo[4], BNO_SW_PART_BASE + entry);
  bno_put_u32(&cargo[8], BNO_SW_BUILD);
  bno_send(b, CHANNEL_CONTROL, cargo, sizeof cargo);
}

static void bno_feature_response(world_bno085_t *b, uint8_t id, uint32_t interval_us)
{
  uint8_t cargo[17] = { 0 };

  cargo[0] = GET_FEATURE_RESPONSE;
  cargo[1] = id;
  bno_put_u32(&cargo[5], interval_us);
  bno_send(b, CHANNEL_CONTROL, cargo, sizeof cargo);
}

static void bno_command_response(world_bno085_t *b, uint8_t command)
{
  uint8_t cargo[16] = { 0 };

  cargo[0] = COMMAND_RESPONSE;
  cargo[2] = command;
  bno_send(b, CHANNEL_CONTROL, cargo, sizeof cargo);
}

static void bno_boot(world_bno085_t *b, bool powered)
{
  static const uint8_t RESET_COMPLETE[1] = { 0x01U };

  world_bno085_reset(b);
  if (powered)
  {
    bno_send(b, CHANNEL_EXECUTABLE, RESET_COMPLETE, sizeof RESET_COMPLETE);
    bno_command_response(b, 0x84U);
  }
}

static void bno_set_feature(world_bno085_t *b, uint8_t id, uint32_t us)
{
  if (id < WORLD_BNO_FEATURES)
  {
    const bool     was = b->feature[id].on;
    const bool     on = us != 0U;
    const uint64_t raw_ticks = ((uint64_t)us * (uint64_t)BNO_TICK_HZ) / BNO_US_PER_S;
    const uint32_t ticks = (raw_ticks > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)raw_ticks;
    const uint32_t every = (ticks > 0U) ? ticks : 1U;

    b->feature[id].on = on;
    b->feature[id].interval = on ? every : b->feature[id].interval;
    b->feature[id].elapsed = on ? 0U : b->feature[id].elapsed;
    b->features += (on ? 1U : 0U) - (was ? 1U : 0U);
    bno_feature_response(b, id, us);
  }
}

/** Feature `id`'s interval as the host reads it, us: none where it is off, or the part has no such. */
static uint32_t bno_interval_us(const world_bno085_t *b, uint8_t id)
{
  uint32_t us = 0U;

  if ((id < WORLD_BNO_FEATURES) && b->feature[id].on)
  {
    const uint64_t raw_us = ((uint64_t)b->feature[id].interval * BNO_US_PER_S) / (uint64_t)BNO_TICK_HZ;

    us = (raw_us > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)raw_us;
  }
  return us;
}

/** The request a control cargo of `length` bytes is: NO_REQUEST where it is empty or cut short of what is read of it. */
static uint8_t bno_request(const uint8_t *cargo, uint32_t length)
{
  const uint8_t id = (length != 0U) ? cargo[0] : NO_REQUEST;
  uint32_t      least = 1U;

  switch (id)
  {
    case SET_FEATURE:
      least = SET_FEATURE_LEAST;
      break;
    case GET_FEATURE:
      least = GET_FEATURE_LEAST;
      break;
    case COMMAND_REQUEST:
      least = COMMAND_REQUEST_LEAST;
      break;
    default:
      break;
  }
  return (length >= least) ? id : NO_REQUEST;
}

/** A control channel's request answered. */
static void bno_controlled(world_bno085_t *b, const uint8_t *cargo, uint32_t length)
{
  switch (bno_request(cargo, length))
  {
    case PRODUCT_ID_REQUEST:
      for (uint8_t entry = 0U; entry < PRODUCT_ID_ENTRIES; entry++)
      {
        bno_product_id(b, entry);
      }
      break;
    case SET_FEATURE:
      bno_set_feature(b, cargo[1], bno_get_u32(&cargo[5]));
      break;
    case GET_FEATURE:
      bno_feature_response(b, cargo[1], bno_interval_us(b, cargo[1]));
      break;
    case COMMAND_REQUEST:
      bno_command_response(b, cargo[2]);
      break;
    default:
      break;
  }
}

static void bno_received(world_bno085_t *b, uint8_t channel, const uint8_t *cargo, uint32_t length,
                         bool powered)
{
  if (channel == CHANNEL_CONTROL)
  {
    bno_controlled(b, cargo, length);
  }
  else if ((channel == CHANNEL_EXECUTABLE) && (length > 0U) && (cargo[0] == EXECUTABLE_RESET))
  {
    bno_boot(b, powered);
  }
  else
  {
    /* another channel's, or an empty cargo: nothing to answer */
  }
}

static void bno_select(world_bno085_t *b, bool powered)
{
  b->selected = true;
  b->woken = false;
  b->in = 0U;
  if (powered && (b->count > 0U))
  {
    b->outgoing = b->packets[b->head];
    b->out_length = b->lengths[b->head];
  }
  else
  {
    b->outgoing = NULL;
    b->out_length = 0U;
  }
}

static void bno_deselect(world_bno085_t *b, bool powered)
{
  b->selected = false;
  if ((b->outgoing != NULL) && (b->in >= b->out_length))
  {
    b->head = (b->head + 1U) % WORLD_BNO_QUEUE;
    b->count--;
  }
  b->outgoing = NULL;
  b->out_length = 0U;
  const bool     headed = powered && (b->in >= BNO_HEADER);
  const uint32_t length = headed ? (((uint32_t)b->incoming[0] | ((uint32_t)b->incoming[1] << 8)) & BNO_LENGTH_MASK)
                                 : 0U;

  if ((length > BNO_HEADER) && (length <= WORLD_BNO_INCOMING) && (b->in >= length))
  {
    bno_received(b, b->incoming[2], &b->incoming[BNO_HEADER], length - BNO_HEADER, powered);
  }
}

void world_bno085_pin(world_bno085_t *b, uint8_t which, bool level, bool powered)
{
  switch (which)
  {
    case 0U:
      if (!level && !b->selected)
      {
        bno_select(b, powered);
      }
      else if (level && b->selected)
      {
        bno_deselect(b, powered);
      }
      else
      {
        /* the line held where it stood: no edge */
      }
      break;
    case 1U:
      b->woken = b->woken || (!level && powered);
      break;
    default:
      if (!level)
      {
        world_bno085_reset(b);
      }
      else
      {
        bno_boot(b, powered);
      }
      break;
  }
}

uint8_t world_bno085_transmit(world_bno085_t *b, uint8_t byte)
{
  const uint32_t at = b->in;
  const bool     told = b->selected && (b->outgoing != NULL) && (at < b->out_length);

  if (b->selected && (at < WORLD_BNO_INCOMING))
  {
    b->incoming[at] = byte;
  }
  b->in += b->selected ? 1U : 0U;
  return told ? b->outgoing[at] : 0U;
}

bool world_bno085_interrupt(const world_bno085_t *b, bool powered)
{
  return !(powered && !b->selected && (b->woken || (b->count > 0U)));
}

bool world_bno085_active(const world_bno085_t *b)
{
  return b->features > 0U;
}

static void bno_times(const double *p, const double *q, double *out)
{
  out[0] = (p[0] * q[0]) - (p[1] * q[1]) - (p[2] * q[2]) - (p[3] * q[3]);
  out[1] = (p[0] * q[1]) + (p[1] * q[0]) + (p[2] * q[3]) - (p[3] * q[2]);
  out[2] = (p[0] * q[2]) - (p[1] * q[3]) + (p[2] * q[0]) + (p[3] * q[1]);
  out[3] = (p[0] * q[3]) + (p[1] * q[2]) - (p[2] * q[1]) + (p[3] * q[0]);
}

static void bno_axis(int axis, double angle, double *q)
{
  q[0] = cos(angle / 2.0);
  q[3] = 0.0;
  q[2] = 0.0;
  q[1] = 0.0;
  q[axis] = sin(angle / 2.0);
}

static void bno_turn(world_bno085_t *b, double dt)
{
  double was[4];
  double pitch[4];
  double roll[4];
  double yaw[4];
  double ry[4];
  double now[4];
  double turn[4];

  b->elapsed += dt;
  (void)memcpy(was, b->attitude, sizeof was);
  bno_axis(2, b->pitch_rate * b->elapsed, pitch);
  bno_axis(1, b->roll_rate * b->elapsed, roll);
  bno_axis(3, b->yaw_rate * b->elapsed, yaw);
  bno_times(roll, yaw, ry);
  bno_times(pitch, ry, now);
  (void)memcpy(b->attitude, now, sizeof now);
  const double conj[4] = { was[0], -was[1], -was[2], -was[3] };

  bno_times(conj, now, turn);
  const double sign = (turn[0] < 0.0) ? -1.0 : 1.0;

  for (int i = 0; i < 3; i++)
  {
    b->body[i] = 2.0 * sign * turn[i + 1] / dt;
  }
}

static double bno_to_body(const world_bno085_t *b, double ex, double ey, double ez, int index)
{
  const double w = b->attitude[0];
  const double x = b->attitude[1];
  const double y = b->attitude[2];
  const double z = b->attitude[3];
  double       out;

  switch (index)
  {
    case 0:
      out = ((1.0 - (2.0 * ((y * y) + (z * z)))) * ex) + (2.0 * ((x * y) + (w * z)) * ey)
            + (2.0 * ((x * z) - (w * y)) * ez);
      break;
    case 1:
      out = (2.0 * ((x * y) - (w * z)) * ex) + ((1.0 - (2.0 * ((x * x) + (z * z)))) * ey)
            + (2.0 * ((y * z) + (w * x)) * ez);
      break;
    default:
      out = (2.0 * ((x * z) + (w * y)) * ex) + (2.0 * ((y * z) - (w * x)) * ey)
            + ((1.0 - (2.0 * ((x * x) + (y * y)))) * ez);
      break;
  }
  return out;
}

double world_bno085_read(const world_bno085_t *b, int index)
{
  static const double FIELD[3] = { 22.0, -3.0, 41.0 };
  double              value = 0.0;

  if ((index < 0) || (index >= WORLD_BNO_READINGS))
  {
    /* Past the table. */
  }
  else if (b->piped)
  {
    value = b->readings[index];
  }
  else if (index < READ_GYRO)
  {
    value = bno_to_body(b, 0.0, 0.0, STANDARD_GRAVITY_D, index);
  }
  else if (index < READ_MAG)
  {
    value = b->body[index - READ_GYRO];
  }
  else if (index < READ_QUAT)
  {
    value = bno_to_body(b, FIELD[0], FIELD[1], FIELD[2], index - READ_MAG);
  }
  else
  {
    value = (index == READ_QUAT_REAL) ? b->attitude[0] : b->attitude[1 + (index - READ_QUAT)];
  }
  return value;
}

void world_bno085_pipe(world_bno085_t *b, int index, double value)
{
  const bool one = (index >= 0) && (index < WORLD_BNO_READINGS);

  /* the first piped: the others stay at what the part reads by itself */
  if (one && !b->piped)
  {
    for (int i = 0; i < WORLD_BNO_READINGS; i++)
    {
      b->readings[i] = world_bno085_read(b, i);
    }
    b->piped = true;
  }
  if (one)
  {
    b->readings[index] = value;
  }
}

void world_bno085_imu(world_bno085_t *b, const double *readings)
{
  (void)memcpy(b->readings, readings, sizeof b->readings);
  b->piped = true;
}

static uint32_t bno_q(uint8_t *at, double value, double scale)
{
  const double q = floor((value * scale) + 0.5);
  const int16_t v = (int16_t)(!(q >= BNO_Q_MIN) ? BNO_Q_MIN : ((q > BNO_Q_MAX) ? BNO_Q_MAX : q));

  at[0] = (uint8_t)v;
  at[1] = (uint8_t)((uint16_t)v >> 8);
  return 2U;
}

static uint32_t bno_report(world_bno085_t *b, uint8_t id, uint8_t *out)
{
  uint32_t n = 4U;

  out[0] = id;
  out[1] = b->feature[id].sequence;
  b->feature[id].sequence++;
  out[2] = 3U;
  out[3] = 0U;
  switch (id)
  {
    case ACCELEROMETER:
    case GYROSCOPE:
    case MAGNETIC_FIELD:
    {
      const int first = (id == ACCELEROMETER) ? 0 : (id == GYROSCOPE) ? 3 : 6;
      const double scale = (id == ACCELEROMETER) ? 256.0 : (id == GYROSCOPE) ? 512.0 : 16.0;

      for (int k = 0; k < 3; k++)
      {
        n += bno_q(&out[n], world_bno085_read(b, first + k), scale);
      }
      break;
    }
    case ROTATION_VECTOR:
    case GAME_ROTATION_VECTOR:
      for (int k = READ_QUAT; k < WORLD_BNO_READINGS; k++)
      {
        n += bno_q(&out[n], world_bno085_read(b, k), 16384.0);
      }
      if (id == ROTATION_VECTOR)
      {
        n += bno_q(&out[n], BNO_ROT_ACC_RAD, 4096.0);
      }
      break;
    default:
      for (int k = 0; k < 3; k++)
      {
        n += bno_q(&out[n], 0.0, 1.0);
      }
      break;
  }
  return n;
}

/** The features due this tick, reported behind the packet's time base: the count of its bytes. */
static uint32_t bno_due(world_bno085_t *b, uint8_t reports[WORLD_BNO_PACKET - BNO_HEADER])
{
  uint32_t n = TIMEBASE_BYTES;

  (void)memset(reports, 0, TIMEBASE_BYTES);
  reports[0] = TIMEBASE;
  for (uint8_t id = 0U; id < WORLD_BNO_FEATURES; id++)
  {
    if (!b->feature[id].on)
    {
      continue;
    }
    b->feature[id].elapsed++;
    if ((b->feature[id].elapsed < b->feature[id].interval)
        || ((n + BNO_REPORT_MARGIN) > (WORLD_BNO_PACKET - BNO_HEADER)))
    {
      continue;
    }
    b->feature[id].elapsed = 0U;
    n += bno_report(b, id, &reports[n]);
  }
  return n;
}

void world_bno085_tick(world_bno085_t *b, bool powered)
{
  uint8_t    reports[WORLD_BNO_PACKET - BNO_HEADER];
  const bool on = b->features != 0U;
  uint32_t   n = 0U;

  if (on && !powered)
  {
    world_bno085_reset(b);
  }
  if (on && powered)
  {
    bno_turn(b, 1.0 / (double)BNO_TICK_HZ);
    n = bno_due(b, reports);
  }
  if (n > TIMEBASE_BYTES)
  {
    bno_send(b, CHANNEL_INPUT, reports, n);
  }
}
