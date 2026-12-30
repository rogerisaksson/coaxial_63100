/** cmd_board.c - Board commands 0x41-0x48, 0x6B-0x6D. */
#include <string.h>

#include "cmd.h"
#include "board.h"
#include "board_power.h"
#include "link.h"
#include "version.h"

/* The build stamp's one unit (version.h). */
const char fw_build[sizeof FW_BUILD_STRING] = FW_BUILD_STRING;

/* What a channel's row takes of a reply beside its two names, bytes: ADC, channel, differential, unit, the raw code,
   the microvolts and the scaled value, and each name's length. */
#define ADC_ROW_BYTES 18U

/* The version query, and the one command whose layout is frozen. */
static cmd_status_t h_version(rd_t *in, wr_t *out)
{
  (void)in;

  wr_u8(out, CMD_PROTO_MAJOR);
  wr_u8(out, CMD_PROTO_MINOR);
  wr_u8(out, FW_VERSION_MAJOR);
  wr_u8(out, FW_VERSION_MINOR);
  wr_u8(out, FW_VERSION_PATCH);
  wr_str(out, FW_DEVICE_NAME);
  wr_str(out, FW_MCU_NAME);
  wr_str(out, fw_build);
  wr_u16(out, cmd_count());
  /* Appended, which is the one thing this record allows. */
  wr_str(out, FW_DEVICE_DESCRIPTION);
  wr_str(out, FW_DEVICE_TYPE);

  return CMD_OK;
}

static bool adc_count_fit(uint8_t start, uint8_t total, uint16_t room, uint8_t *count)
{
  uint16_t left = room;
  uint8_t  n = 0U;
  bool     ok = true;
  bool     fits = true;

  for (uint8_t i = start; ok && fits && (i < total); i++)
  {
    board_chan_t c;

    ok = Board_AdcChan(i, &c);

    const uint16_t cost = ok ? (uint16_t)(ADC_ROW_BYTES + (uint16_t)strlen(c.pin) + (uint16_t)strlen(c.signal)) : 0U;

    fits = ok && (cost <= left);
    left = fits ? (uint16_t)(left - cost) : left;
    n = fits ? (uint8_t)(n + 1U) : n;
  }
  *count = n;
  return ok;
}

static bool adc_write_rows(wr_t *out, uint8_t start, uint8_t n)
{
  bool ok = true;

  for (uint8_t i = start; ok && (i < (uint8_t)(start + n)); i++)
  {
    board_chan_t c;
    int32_t      raw = 0;
    int32_t      uv = 0;
    int32_t      scaled = 0;

    ok = Board_AdcChan(i, &c) && Board_AdcRead(i, &raw, &uv, &scaled);
    if (ok)
    {
      wr_u8(out, c.adc_index);
      wr_u8(out, c.channel);
      wr_str(out, c.pin);
      wr_u8(out, c.differential ? 1U : 0U);
      wr_str(out, c.signal);
      wr_i32(out, raw);
      wr_i32(out, uv);
      wr_u8(out, c.unit);
      wr_i32(out, scaled);
    }
  }
  return ok;
}

/** The table's rows from `start` as far as one reply holds, their count before them. Counted first, then written, because
    the count leads the rows and a writer that ran out halfway would have already sent the wrong one. */
static cmd_status_t adc_rows_told(wr_t *out, uint8_t start, uint8_t total)
{
  uint8_t    n = 0U;
  const bool counted = adc_count_fit(start, total, (uint16_t)(wr_room(out) - 2U), &n);

  if (counted)
  {
    wr_u8(out, n);
  }
  const bool ok = counted && adc_write_rows(out, start, n);

  if (ok)
  {
    /* Appended, so a host that stops at the rows reads what it always did. */
    wr_u8(out, total);
  }
  return !ok ? CMD_ERR_DEVICE : (wr_ok(out) ? CMD_OK : CMD_ERR_LENGTH);
}

static cmd_status_t h_adc_table(rd_t *in, wr_t *out)
{
  /* Optional start index, so the table is not bounded by one reply: a row is
     ADC_ROW_BYTES plus its names against a 252 cap, and seven channels came to
     197 while nine came to 254. */
  const uint8_t start = (rd_left(in) > 0U) ? rd_u8(in) : 0U;
  const uint8_t total = Board_AdcCount();
  cmd_status_t  st = CMD_OK;

  if (start >= total)
  {
    wr_u8(out, 0U);
    wr_u8(out, total);
  }
  else
  {
    st = adc_rows_told(out, start, total);
  }
  return st;
}

/* The AFE's switch, the break input and how many hold the rail: the tail
   the scan and the switch both answer with. */
static void wr_afe(wr_t *out)
{
  board_rail_state_t rail;

  wr_u8(out, Board_AfeOn() ? 1U : 0U);
  wr_u8(out, Board_Pe15() ? 1U : 0U);
  wr_u8(out, Board_PowerState(BOARD_RAIL_AFE, &rail) ? rail.users : 0U);
}

static cmd_status_t h_adc_scan(rd_t *in, wr_t *out)
{
  int32_t u = 0;
  int32_t v = 0;
  int32_t w = 0;
  int32_t dc_raw = 0;
  int32_t dc_mv = 0;
  int32_t ntc_raw = 0;
  int32_t ntc_cc = 0;
  cmd_status_t st = CMD_OK;

  (void)in;

  if (!Board_PhaseRaw(&u, &v, &w))
  {
    st = CMD_ERR_DEVICE;
  }
  else if (!Board_DcBus(&dc_raw, &dc_mv))
  {
    st = CMD_ERR_DEVICE;
  }
  else
  {
    /* The NTC needs the reference, which the AFE powers. */
    const bool ntc_ok = Board_Ntc(&ntc_raw, &ntc_cc);

    wr_i32(out, u);
    wr_i32(out, v);
    wr_i32(out, w);
    wr_i32(out, dc_raw);
    wr_i32(out, dc_mv);
    wr_i32(out, ntc_raw);
    wr_i32(out, ntc_ok ? ntc_cc : 0);
    wr_afe(out);
  }
  return st;
}

static cmd_status_t h_adc_noise(rd_t *in, wr_t *out)
{
  const uint8_t  adc     = rd_u8(in);
  const uint16_t samples = rd_u16(in);
  int32_t  mean_uv = 0;
  int32_t  min_raw = 0;
  int32_t  max_raw = 0;
  uint32_t span    = 0U;
  uint32_t sd_uv   = 0U;
  cmd_status_t st = CMD_OK;

  if ((adc < 1U) || (adc > 3U))
  {
    st = CMD_ERR_VALUE;
  }
  else if ((samples < 1U) || (samples > BOARD_ADC_BURST_MAX))
  {
    st = CMD_ERR_VALUE;
  }
  else if (!Board_AdcNoise(adc, samples, &mean_uv, &min_raw, &max_raw, &span, &sd_uv))
  {
    st = CMD_ERR_DEVICE;
  }
  else
  {
    wr_u16(out, samples);
    wr_i32(out, mean_uv);
    wr_i32(out, min_raw);
    wr_i32(out, max_raw);
    wr_u32(out, span);
    wr_u32(out, sd_uv);
  }
  return st;
}

static cmd_status_t h_clock(rd_t *in, wr_t *out)
{
  (void)in;

  wr_u32(out, Board_SysClkHz());
  wr_u32(out, Board_HclkHz());
  wr_u32(out, Board_Cycles());
  wr_u32(out, link_ticks_per_us());
  wr_u8(out, Board_SysClkSource());
  /* Appended: what the converters run at after the prescaler. */
  wr_u32(out, Board_AdcClockHz());

  return CMD_OK;
}

/** What `h_afe` is asked for. */
#define AFE_ASK_READ   0U
#define AFE_ASK_OFF    1U
#define AFE_ASK_ON     2U
#define AFE_ASK_TOGGLE 3U

static cmd_status_t h_afe(rd_t *in, wr_t *out)
{
  const uint8_t action = rd_u8(in);
  const bool    known = action <= AFE_ASK_TOGGLE;
  const bool    lit = (action == AFE_ASK_TOGGLE) && Board_AfeOn();
  const bool    off = (action == AFE_ASK_OFF) || lit;
  const bool    on = (action == AFE_ASK_ON) || ((action == AFE_ASK_TOGGLE) && !lit);

  /* Through the reference count, not the pin. */
  if (off)
  {
    (void)Board_PowerRelease(BOARD_RAIL_AFE, BOARD_USER_HOST);
  }
  if (on)
  {
    (void)Board_PowerAcquire(BOARD_RAIL_AFE, BOARD_USER_HOST);
  }
  if (known)
  {
    wr_afe(out);
  }
  return known ? CMD_OK : CMD_ERR_VALUE;
}

static cmd_status_t h_analog_burst(rd_t *in, wr_t *out)
{
  const uint16_t mask     = rd_u16(in);
  const uint16_t samples  = rd_u16(in);
  const uint32_t interval = rd_u32(in);
  board_burst_t stats[BOARD_BURST_MAX_CHAN];
  uint8_t       count = 0U;
  uint32_t      elapsed = 0U;
  uint16_t      locked = 0U;
  cmd_status_t  st = CMD_OK;

  /* The three limits Board_AdcBurst enforces, checked here as well, so that
     its own false can mean what h_adc_noise's already does: the device
     failed, not the request. */
  if ((mask == 0U) || (samples < 1U) || (samples > BOARD_BURST_MAX_SAMPLES) ||
      (((uint64_t)samples * (uint64_t)interval) > (uint64_t)BOARD_BURST_MAX_US))
  {
    st = CMD_ERR_VALUE;
  }
  else if (!Board_AdcBurst(mask, samples, interval, stats, &count, &elapsed, &locked))
  {
    st = CMD_ERR_DEVICE;
  }
  else
  {
    wr_u16(out, samples);
    wr_u32(out, elapsed);
    wr_u8(out, count);

    for (uint8_t i = 0U; i < count; i++)
    {
      wr_u8(out, stats[i].index);
      wr_i32(out, stats[i].mean_milliraw);
      wr_i32(out, stats[i].min_raw);
      wr_i32(out, stats[i].max_raw);
      wr_u32(out, stats[i].sd_milliraw);
    }
    wr_u16(out, locked);
  }
  return st;
}

static cmd_status_t h_self_test(rd_t *in, wr_t *out)
{
  (void)in;

  board_check_t checks[BOARD_SELFTEST_MAX];
  const uint8_t count = Board_SelfTest(checks, BOARD_SELFTEST_MAX);

  wr_u8(out, count);

  for (uint8_t i = 0U; i < count; i++)
  {
    wr_str(out, checks[i].name);
    wr_u8(out, checks[i].status);
    wr_i32(out, checks[i].value);
  }

  return CMD_OK;
}

static cmd_status_t h_link_stats(rd_t *in, wr_t *out)
{
  (void)in;

  link_stats_t s;
  link_stats(&s);

  wr_u8(out, s.unit_id);
  wr_u32(out, s.t15_ticks);
  wr_u32(out, s.t35_ticks);
  wr_u32(out, s.bus_message);
  wr_u32(out, s.bus_comm_error);
  wr_u32(out, s.server_message);
  wr_u32(out, s.server_exception);
  wr_u32(out, s.server_no_response);
  wr_u32(out, s.char_overrun);

  return CMD_OK;
}

static cmd_status_t h_console(rd_t *in, wr_t *out)
{
  (void)in;
  (void)out;

  Board_RequestConsoleMode();
  return CMD_OK;
}

#define CHANNELS_ANALOG   0U
#define CHANNELS_DIGITAL  1U
#define CHANNELS_RESERVED 2U
/* What the board is made of, rather than what it is wired to. */
#define CHANNELS_SUBSYSTEMS 3U
/* What is fitted, rather than what it can do. */
#define CHANNELS_PARTS 4U

/* Enough room for the longest record the table can hold, checked before each
   one rather than after: wr_t's overflow flag is sticky, and a truncated
   record answered 0x04 instead of the parts that did fit. */
#define PART_RECORD_MAX 96U

/* A pin, its direction and its signal name, with room to spare. */
#define PIN_RECORD_MAX 40U

/** Kind 0: every analog channel, in the channel table's order. */
static cmd_status_t analog_rows(wr_t *out)
{
  const uint8_t analog = Board_AdcCount();
  cmd_status_t st = CMD_OK;

  wr_u8(out, analog);

  for (uint8_t i = 0U; i < analog; i++)
  {
    board_chan_t c;

    if (!Board_AdcChan(i, &c))
    {
      st = CMD_ERR_DEVICE;
      break;
    }

    wr_u8(out, i);
    wr_u8(out, c.adc_index);
    wr_u8(out, c.channel);
    wr_str(out, c.pin);
    wr_u8(out, BOARD_DIR_IN);       /* an ADC channel is an input, always */
    wr_u8(out, c.differential ? 1U : 0U);
    wr_str(out, c.signal);
    wr_u8(out, c.unit);
  }

  return st;
}

static uint8_t pin_matching(uint8_t rows, bool want_io)
{
  uint8_t matching = 0U;

  for (uint8_t i = 0U; i < rows; i++)
  {
    board_dchan_t d;

    if (Board_DigitalChan(i, &d) && (d.usable == want_io))
    {
      matching++;
    }
  }
  return matching;
}

/** A pin's record told in `out`: false, nothing told, where it has no room for one. */
static bool pin_told(wr_t *out, const board_dchan_t *d)
{
  const bool room = (out->len + PIN_RECORD_MAX) <= out->cap;

  if (room)
  {
    wr_str(out, d->pin);
    wr_u8(out, d->dir);
    wr_str(out, d->signal);
  }
  return room;
}

/** The pins that match from the `first`, told as far as the reply holds, `sent` of them: false where one did not read. */
static bool pins_told(wr_t *out, uint8_t rows, uint8_t first, bool want_io, uint8_t *sent)
{
  uint8_t seen = 0U;
  bool    ok = true;
  bool    full = false;

  for (uint8_t i = 0U; ok && (!full) && (i < rows); i++)
  {
    board_dchan_t d;

    ok = Board_DigitalChan(i, &d);

    const bool matches = ok && (d.usable == want_io);
    const bool asked = matches && (seen >= first);
    const bool told = asked && pin_told(out, &d);

    seen = matches ? (uint8_t)(seen + 1U) : seen;
    full = asked && !told;
    *sent = told ? (uint8_t)(*sent + 1U) : *sent;
  }
  return ok;
}

/** Kinds 1 and 2, paged from an optional `first`. */
static cmd_status_t pin_page(rd_t *in, wr_t *out, bool want_io)
{
  const uint8_t rows = Board_DigitalCount();
  const uint8_t first = (rd_left(in) > 0U) ? rd_u8(in) : 0U;
  const uint8_t matching = pin_matching(rows, want_io);
  uint8_t       sent = 0U;
  cmd_status_t  st = CMD_ERR_VALUE;

  if (first <= matching)
  {
    wr_u8(out, matching);
    wr_u8(out, first);
    wr_u8(out, 0U);              /* how many follow - filled in below */

    uint8_t   *count_at = &out->buf[out->len - 1U];
    const bool ok = pins_told(out, rows, first, want_io, &sent);

    *count_at = ok ? sent : *count_at;
    st = ok ? CMD_OK : CMD_ERR_DEVICE;
  }
  return st;
}

/** Kind 3: the subsystems, one per command table. */
static cmd_status_t subsystem_rows(wr_t *out)
{
  const uint8_t groups = cmd_group_count();
  cmd_status_t st = CMD_OK;

  wr_u8(out, groups);

  for (uint8_t i = 0U; i < groups; i++)
  {
    const cmd_group_t *g = cmd_group(i);

    if (g == NULL)
    {
      st = CMD_ERR_DEVICE;
      break;
    }

    wr_str(out, g->name);
    wr_str(out, g->what);
    wr_u8(out, g->commands);
  }

  return st;
}

/** The parts from the `first`, told as far as the reply holds, `sent` of them: false where one did not read. */
static bool parts_told(wr_t *out, uint8_t first, uint8_t total, uint8_t *sent)
{
  bool ok = true;

  for (uint8_t i = first; ok && (i < total) && ((out->len + PART_RECORD_MAX) <= out->cap); i++)
  {
    board_part_t part;

    ok = Board_Part(i, &part);
    if (ok)
    {
      wr_str(out, part.name);
      wr_str(out, part.what);
      wr_str(out, part.where);
      wr_str(out, part.power);
      wr_u8(out, part.state);
      *sent = (uint8_t)(*sent + 1U);
    }
  }
  return ok;
}

/** Kind 4: the fitted parts, paged from an optional `first`. */
static cmd_status_t parts_page(rd_t *in, wr_t *out)
{
  const uint8_t total = Board_PartCount();
  const uint8_t first = (rd_left(in) > 0U) ? rd_u8(in) : 0U;
  uint8_t sent = 0U;
  cmd_status_t st = CMD_ERR_VALUE;

  if (first <= total)
  {
    wr_u8(out, total);
    wr_u8(out, first);
    wr_u8(out, 0U);              /* how many follow - filled in below */

    uint8_t   *count_at = &out->buf[out->len - 1U];
    const bool ok = parts_told(out, first, total, &sent);

    *count_at = ok ? sent : *count_at;
    st = ok ? CMD_OK : CMD_ERR_DEVICE;
  }
  return st;
}

static cmd_status_t h_channels(rd_t *in, wr_t *out)
{
  cmd_status_t st = CMD_ERR_LENGTH;

  /* The map, and only the map - no reading. */
  if (rd_left(in) >= 1U)
  {
    switch (rd_u8(in))
    {
      case CHANNELS_ANALOG:     st = analog_rows(out);         break;
      case CHANNELS_DIGITAL:    st = pin_page(in, out, true);  break;
      case CHANNELS_RESERVED:   st = pin_page(in, out, false); break;
      case CHANNELS_SUBSYSTEMS: st = subsystem_rows(out);      break;
      case CHANNELS_PARTS:      st = parts_page(in, out);      break;
      default:                  st = CMD_ERR_VALUE;            break;
    }
  }
  return st;
}

/* The whole command set, in one place. */
const cmd_desc_t *cmd_board_table(uint8_t *count)
{
  static const cmd_desc_t CMD_TABLE[] =
  {
    { CMD_VERSION,    "version",    0U,               h_version    },
    /* Variable: an optional start index, so the table is not bounded by one
       reply. */
    { CMD_ADC_TABLE,  "adc_table",  CMD_LEN_VARIABLE, h_adc_table  },
    { CMD_ADC_SCAN,   "adc_scan",   0U,               h_adc_scan   },
    { CMD_ADC_NOISE,  "adc_noise",  3U,               h_adc_noise  },
    { CMD_CLOCK,      "clock",      0U,               h_clock      },
    { CMD_AFE,        "afe",        1U,               h_afe        },
    { CMD_LINK_STATS, "link_stats", 0U,               h_link_stats },
    { CMD_ANALOG_BURST, "analog_burst", 8U,          h_analog_burst },
    { CMD_SELF_TEST,  "self_test",  0U,               h_self_test  },
    /* Variable: the kind byte, and a start index behind it for the paged
       sections. */
    { CMD_CHANNELS,   "channels",   CMD_LEN_VARIABLE, h_channels   },
    { CMD_CONSOLE,    "console",    0U,               h_console    },
  };

  *count = (uint8_t)(sizeof(CMD_TABLE) / sizeof(CMD_TABLE[0]));
  return CMD_TABLE;
}
