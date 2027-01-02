/** daq.c - The acquisition engine - see daq.h. */
#include "daq.h"
#include "daq_sums.h"
#include "board_units.h"

#include <math.h>
#include <string.h>

#define DUTY_FULL        255U      /* a pin high for the whole window */
#define IMU_SENSORS      0x0FU     /* the four sensor bits the IMU serves */

/* ---- the guard ---------------------------------------------------------- */

static uint32_t held(const daq_t *d)
{
  return (d->guard.hold != NULL) ? d->guard.hold() : 0U;
}

static void released(const daq_t *d, uint32_t masked)
{
  if (d->guard.release != NULL)
  {
    d->guard.release(masked);
  }
}

/* ---- set-up ------------------------------------------------------------- */

void daq_init(daq_t *d, uint8_t *buf, uint32_t bytes, const daq_guard_t *guard,
              daq_snapshot_fn snapshot, void *ctx)
{
  (void)memset(d, 0, sizeof(*d));
  d->buf = buf;
  d->bytes = bytes;
  if (guard != NULL)
  {
    d->guard = *guard;
  }
  d->snapshot = snapshot;
  d->ctx = ctx;
  d->tone.x = 1.0f;
}

void daq_set_ladder(daq_t *d, const daq_ladder_t *ladder)
{
  d->ladder = *ladder;
}

/* ---- the ring ----------------------------------------------------------- */

static uint32_t room(const daq_t *d)
{
  const uint32_t head = d->head;
  const uint32_t tail = d->tail;

  return (head >= tail) ? (d->bytes - head + tail) : (tail - head);
}

uint32_t daq_available(const daq_t *d)
{
  const uint32_t head = d->head;
  const uint32_t tail = d->tail;
  const uint32_t used = (head >= tail) ? (head - tail)
                                       : (d->bytes - tail + head);

  return (d->stride != 0U) ? (used / d->stride) : 0U;
}

uint32_t daq_capacity(const daq_t *d)
{
  return (d->stride != 0U) ? (d->bytes / d->stride) : 0U;
}

/* Wraps at the end of the buffer, not at a record boundary: the stride
   divides nothing in particular and rounding the buffer down to whole
   records for every possible stride wastes more than it saves. */
static void put(daq_t *d, const uint8_t *src, uint16_t len)
{
  const uint32_t whole = len;
  const uint32_t to_end = d->bytes - d->head;
  const uint32_t first = (whole < to_end) ? whole : to_end;

  (void)memcpy(&d->buf[d->head], src, first);
  (void)memcpy(d->buf, &src[first], whole - first);
  d->head = (d->head + whole) % d->bytes;
}

/* The mirror of put: a record out of the ring, in at most two runs. */
static void get(const daq_t *d, uint32_t from, uint8_t *dst, uint16_t len)
{
  const uint32_t whole = len;
  const uint32_t to_end = d->bytes - from;
  const uint32_t first = (whole < to_end) ? whole : to_end;

  (void)memcpy(dst, &d->buf[from], first);
  (void)memcpy(&dst[first], d->buf, whole - first);
}

/* Big endian, like every other u32 this board puts on the wire. */
static uint16_t put_be32(uint8_t *dst, uint16_t at, uint32_t v)
{
  dst[at] = (uint8_t)((v >> 24) & 0xFFU);
  dst[at + 1U] = (uint8_t)((v >> 16) & 0xFFU);
  dst[at + 2U] = (uint8_t)((v >> 8) & 0xFFU);
  dst[at + 3U] = (uint8_t)(v & 0xFFU);
  return (uint16_t)(at + 4U);
}

static uint16_t put_be16(uint8_t *dst, uint16_t at, uint16_t v)
{
  dst[at] = (uint8_t)((v >> 8) & 0xFFU);
  dst[at + 1U] = (uint8_t)(v & 0xFFU);
  return (uint16_t)(at + 2U);
}

uint16_t daq_take(daq_t *d, uint8_t *out, uint16_t max_records)
{
  const uint16_t most = ((out != NULL) && (d->stride != 0U)) ? max_records : 0U;
  uint16_t taken = 0U;
  bool more = true;

  while (more && (taken < most))
  {
    const uint32_t masked = held(d);

    more = daq_available(d) != 0U;
    if (more)
    {
      get(d, d->tail, &out[(uint32_t)taken * d->stride], d->stride);
      d->tail = (d->tail + d->stride) % d->bytes;
    }
    released(d, masked);
    taken = (uint16_t)(taken + (more ? 1U : 0U));
  }
  return taken;
}

/* ---- the window --------------------------------------------------------- */

/** The accumulators back to empty: the next window starts here. */
static void clear_window(daq_t *d)
{
  (void)memset(d->acc, 0, sizeof(d->acc));
  (void)memset(d->dacc, 0, sizeof(d->dacc));
  d->acc_n = 0U;
}

static uint8_t sensor_count(uint16_t mask)
{
  uint8_t n = 0U;

  for (uint8_t b = 0U; b < DAQ_MAX_SENSORS; b++)
  {
    n = (uint8_t)(n + ((mask >> b) & 1U));
  }
  return n;
}

/* ---- the ladder --------------------------------------------------------- */

/** No rung held, none climbed: the chain is whoever's sets it next. */
static void drop_ladder(daq_t *d)
{
  d->rungs_held = 0U;
  d->rung = 0U;
  d->low_for = 0U;
  d->rung_changes = 0U;
}

/** Take rung `n`: its whole design, and the accumulate that goes with it. */
static void take_rung(daq_t *d, uint8_t n)
{
  if ((n < d->rungs_held) && (n != d->rung))
  {
    d->rung = n;
    d->chain = d->rungs[n];
    d->task.accumulate = d->rung_boxcar[n];
    d->filtering = (d->chain.sections > 0U) || (d->chain.decimate > 1U);
    d->rung_changes++;
    d->low_for = 0U;

    /* Primed, not zeroed. */
    for (uint8_t f = 0U; f < d->task.fields; f++)
    {
      filter_prime(&d->chain, &d->filter[f], (float)d->pending[f]);
    }
    clear_window(d);
  }
}

/** The ring's pressure judged against its `capacity` records: up a rung at the climb's mark, down one once it has stood
    at the fall's or under for the ladder's own count of records. */
static void ladder_judged(daq_t *d, uint32_t capacity)
{
  const uint32_t held_records = daq_available(d);
  /* The lower of the two: a fraction of a small ring, a fixed backlog of a
     large one. */
  const uint32_t climb_part = (capacity * d->ladder.climb_at) / d->ladder.eighths;
  const uint32_t fall_part = (capacity * d->ladder.fall_at) / d->ladder.eighths;
  const uint32_t fall_max = d->ladder.climb_max / d->ladder.eighths;
  const uint32_t climb = (climb_part > d->ladder.climb_max) ? d->ladder.climb_max : climb_part;
  const uint32_t fall = (fall_part > fall_max) ? fall_max : fall_part;
  const bool up = held_records >= climb;
  const bool low = !up && (held_records <= fall);
  const uint32_t lows = d->low_for + 1U;
  const bool down = low && (lows >= d->ladder.fall_after);

  if (up)
  {
    take_rung(d, (uint8_t)(d->rung + 1U));
  }
  else
  {
    d->low_for = (low && !down) ? lows : 0U;
  }
  if (down && (d->rung > 0U))
  {
    take_rung(d, (uint8_t)(d->rung - 1U));
  }
}

/** One record's worth of pressure on the ring, and what it costs. */
static void ladder_step(daq_t *d)
{
  const uint32_t capacity = ((d->rungs_held < 2U) || !d->task.adapt || (d->ladder.eighths == 0U))
                            ? 0U : daq_capacity(d);

  if (capacity != 0U)
  {
    ladder_judged(d, capacity);
  }
}

/* ---- records ------------------------------------------------------------ */

/* The record into the ring, or counted as dropped when it does not fit - and
   the high-water mark of what the host has yet to take. */
static void put_record(daq_t *d, const uint8_t *rec)
{
  if (room(d) > d->stride)
  {
    put(d, rec, d->stride);
    d->produced++;

    const uint32_t waiting = daq_available(d);

    d->worst = (waiting > d->worst) ? waiting : d->worst;
  }
  else
  {
    d->dropped++;
  }
}

/** The sensors asked for, one snapshot of them all, into `rec` from `at`: where they end. */
static uint16_t put_sensors(daq_t *d, uint8_t *rec, uint16_t from)
{
  int16_t words[DAQ_MAX_SENSORS][DAQ_SENSOR_WORDS] = {0};
  uint16_t at = from;

  if (d->snapshot != NULL)
  {
    d->snapshot(d->ctx, d->task.sensors, words);
  }
  for (uint8_t b = 0U; b < DAQ_MAX_SENSORS; b++)
  {
    if ((d->task.sensors & (1U << b)) == 0U)
    {
      continue;
    }
    for (uint8_t w = 0U; w < DAQ_SENSOR_WORDS; w++)
    {
      at = put_be16(rec, at, (uint16_t)words[b][w]);
    }
  }
  return at;
}

static void push_record(daq_t *d)
{
  uint8_t rec[DAQ_RECORD_MAX];
  uint16_t at = put_be32(rec, 0U, d->first_at);

  for (uint8_t f = 0U; f < d->task.fields; f++)
  {
    at = put_be32(rec, at, (uint32_t)d->acc[f]);
  }

  /* 0..255 of the window, so a host divides by 255 and gets the fraction of
     it the pin was high for. */
  const uint32_t n = (d->acc_n > 0U) ? d->acc_n : 1U;

  for (uint8_t p = 0U; (p < d->task.pins) && (p < DAQ_MAX_PINS); p++)
  {
    rec[at] = (uint8_t)((((uint32_t)d->dacc[p] * DUTY_FULL) + (n / 2U)) / n);
    at++;
  }

  /* The sensor snapshots, after the pins and before the count: an appended
     field, seen only by a host that asked for it, read once so the fields
     are one instant. */
  if (d->task.sensors != 0U)
  {
    at = put_sensors(d, rec, at);
  }

  /* The divisor travels with the sum. */
  at = put_be16(rec, at, d->acc_n);

  const uint32_t masked = held(d);

  put_record(d, rec);
  released(d, masked);

  clear_window(d);

  if ((d->task.records != 0U) && (d->produced >= d->task.records))
  {
    d->running = false;
    d->done = true;
  }
  ladder_step(d);
}

/* ---- the chain ---------------------------------------------------------- */

/** The filter's answer for one field, or the sum unchanged. */
static bool filtered(daq_t *d, uint8_t field, int32_t sum, uint16_t count,
                     int32_t *out)
{
  float y = 0.0f;

  /* The mean, not the sum: the task's accumulate is the chain's first stage
     and has already run, so what goes into the biquads is what came out of
     it. */
  const bool got = filter_push_value(&d->chain, &d->filter[field],
                                     (float)sum / (float)count, &y);

  if (got)
  {
    *out = daq_sum_of(y * (float)count);
  }
  return got;
}

/* One sweep into the sums - the digital word's bits too, when the task
   carries pins. */
static void accumulate(daq_t *d, const int32_t *values, uint32_t digital)
{
  for (uint8_t f = 0U; f < d->task.fields; f++)
  {
    d->acc[f] += values[f];
  }
  for (uint8_t p = 0U; (p < d->task.pins) && (p < DAQ_MAX_PINS); p++)
  {
    d->dacc[p] = (uint16_t)(d->dacc[p] + (uint16_t)((digital >> p) & 1U));
  }
  d->acc_n++;
}

/** The boxcar has dumped; the shaping and the decimation happen here, and
    only what comes out of them becomes a record. */
static bool shaped_ready(daq_t *d)
{
  bool ready = false;

  for (uint8_t f = 0U; f < d->task.fields; f++)
  {
    int32_t shaped = 0;

    if (filtered(d, f, d->acc[f], d->acc_n, &shaped))
    {
      d->acc[f] = shaped;
      ready = true;
    }
  }
  return ready;
}

/** Whether the window is over with the sweep at `at`: by the clock, or by its count. */
static bool window_over(const daq_t *d, uint32_t at)
{
  return (d->task.accumulate == 0U) ? ((uint32_t)(at - d->first_at) >= d->task.interval_cycles)
                                    : (d->acc_n >= d->task.accumulate);
}

/** Whether a window over is a record: as it stands by the clock or unfiltered, else as the chain's decimation has it. */
static bool window_kept(daq_t *d)
{
  return (d->task.accumulate == 0U) || !d->filtering || shaped_ready(d);
}

/** A window over: a record of it, or none where the decimation swallows it - the accumulator starts the next one. */
static void daq_window_closed(daq_t *d)
{
  if (window_kept(d))
  {
    push_record(d);
  }
  else
  {
    clear_window(d);
  }
}

/** A sweep the task takes into its window: one begun with it stands at `at` with the pins as they stood then - not
    summed, not OR-ed across the window. */
static void window_fed(daq_t *d, const int32_t *values, uint32_t at, uint32_t digital)
{
  const bool begun = (d->acc_n == 0U);

  d->skip = (d->task.decimate > 0U) ? (uint16_t)(d->task.decimate - 1U) : 0U;
  d->triggers++;
  d->first_at = begun ? at : d->first_at;
  d->first_digital = begun ? digital : d->first_digital;

  /* Saturate, do not wrap. */
  if (d->acc_n < DAQ_MAX_ADDITIONS)
  {
    accumulate(d, values, digital);
  }
}

void daq_feed(daq_t *d, const int32_t *values, uint32_t at, uint32_t digital)
{
  /* A finite task done, or stopped: nothing; a sweep decimated away: counted down. */
  const bool taken = d->running && (d->skip == 0U);
  bool       over = false;

  if (taken)
  {
    window_fed(d, values, at, digital);
    over = window_over(d, at);
  }
  else if (d->running)
  {
    d->skip--;
  }
  else
  {
    /* Not running. */
  }

  if (over)
  {
    daq_window_closed(d);
  }
}

void daq_window(daq_t *d, const int32_t *sums, uint16_t count, uint32_t at,
                const uint8_t *duties)
{
  if (d->running && (count != 0U))
  {
    d->first_at = at;
    d->acc_n = count;
    d->triggers += (uint32_t)count * (uint32_t)d->task.decimate;
    for (uint8_t f = 0U; f < d->task.fields; f++)
    {
      d->acc[f] = sums[f];
      d->pending[f] = sums[f] / (int32_t)count;
    }
    const uint8_t pins = (duties != NULL) ? d->task.pins : 0U;

    for (uint8_t p = 0U; (p < pins) && (p < DAQ_MAX_PINS); p++)
    {
      d->dacc[p] = (uint16_t)((((uint32_t)duties[p] * count) + (DUTY_FULL / 2U)) / DUTY_FULL);
    }
    daq_window_closed(d);
  }
}

bool daq_trigger_due(daq_t *d, uint32_t now)
{
  bool due = true;

  if (d->task.interval_cycles == 0U)
  {
    /* No interval. */
  }
  else if ((uint32_t)(now - d->last_trigger) < d->task.interval_cycles)
  {
    due = false;
  }
  else
  {
    d->last_trigger = now;
  }
  return due;
}

void daq_sweep_begin(daq_t *d, uint32_t at, uint32_t digital)
{
  d->pending_at = at;
  d->pending_digital = digital;
}

bool daq_sweep_put(daq_t *d, int32_t raw)
{
  bool swept = false;

  d->pending[d->next_field] = raw;
  d->next_field++;
  if (d->next_field >= d->task.fields)
  {
    d->next_field = 0U;
    swept = true;
  }
  return swept;
}

void daq_sweep_close(daq_t *d, uint32_t now)
{
  /* Closed by the clock: nothing gates the triggers. */
  if ((d->task.accumulate == 0U) || daq_trigger_due(d, now))
  {
    daq_feed(d, d->pending, d->pending_at, d->pending_digital);
  }
}

/* ---- the task ----------------------------------------------------------- */

void daq_begin(daq_t *d, const daq_task_t *task)
{
  d->task = *task;
  d->task.fields = (d->task.fields > DAQ_MAX_CHANNELS) ? DAQ_MAX_CHANNELS : d->task.fields;
  d->task.pins = (d->task.pins > DAQ_MAX_PINS) ? DAQ_MAX_PINS : d->task.pins;
  d->task.accumulate = (d->task.accumulate > DAQ_MAX_ADDITIONS) ? DAQ_MAX_ADDITIONS : d->task.accumulate;
  d->task.decimate = (d->task.decimate == 0U) ? 1U : d->task.decimate;
  d->stride = (uint16_t)DAQ_RECORD_BYTES(d->task.fields, d->task.pins,
                                         sensor_count(d->task.sensors));
  d->head = 0U;
  d->tail = 0U;
  d->dropped = 0U;
  d->produced = 0U;
  d->done = false;
  d->skip = 0U;
  d->next_field = 0U;
  d->live_any = 0U;
  (void)memset(d->live, 0, sizeof(d->live));
  (void)memset(d->filter, 0, sizeof(d->filter));
  clear_window(d);
  /* A new task forgets the ladder, the rung's chain with it: it was designed
     against a stride, and the stride is what just changed. The rung alone
     forgotten, a task summed on a chain two rungs up. */
  if (d->rungs_held > 0U)
  {
    filter_pass_through(&d->chain);
    d->filtering = false;
  }
  drop_ladder(d);
}

bool daq_start(daq_t *d, uint32_t now)
{
  bool started = false;

  if ((d->stride != 0U) && !d->running)
  {
    d->head = 0U;
    d->tail = 0U;
    d->dropped = 0U;
    d->produced = 0U;
    d->worst = 0U;
    d->done = false;
    d->tone.at = now;
    d->tone.owed = 0U;
    (void)memset(d->filter, 0, sizeof(d->filter));
    d->skip = 0U;
    d->next_field = 0U;
    d->live_any = 0U;
    (void)memset(d->live, 0, sizeof(d->live));
    clear_window(d);
    d->running = true;
    started = true;
  }
  return started;
}

void daq_stop(daq_t *d)
{
  d->running = false;
}

void daq_lose_power(daq_t *d)
{
  const uint32_t masked = held(d);

  d->running = false;
  d->head = 0U;
  d->tail = 0U;
  d->next_field = 0U;
  d->acc_n = 0U;
  (void)memset(d->acc, 0, sizeof(d->acc));
  d->live_any = 0U;
  (void)memset(d->live, 0, sizeof(d->live));
  released(d, masked);
}

/* ---- the chain, the ladder and the generator, as the host sets them ----- */

/** `count` biquads and what they thin by, into `chain` laid anew: the sections untouched where there are none. */
static void chain_laid(filter_design_t *chain, const filter_biquad_t *sections, uint8_t count, uint16_t decimate)
{
  filter_pass_through(chain);
  chain->decimate = decimate;
  chain->sections = count;
  if (count > 0U)
  {
    (void)memcpy(chain->biquad, sections, (size_t)count * sizeof(chain->biquad[0]));
  }
}

const char *daq_set_filter(daq_t *d, const filter_biquad_t *sections,
                           uint8_t count, uint16_t decimate)
{
  const char *why = NULL;

  if (d->running)
  {
    why = "a task is running - stop it first, because coefficients "
          "changing under a half-drained buffer hand out records of "
          "two filters with nothing to say which was which";
  }
  else if (count > FILTER_MAX_SECTIONS)
  {
    why = "the board runs four biquads - an eighth-order Bessel. Ask "
          "the design for a lower order";
  }
  else if (decimate == 0U)
  {
    why = "decimate counts filtered samples per record, so the "
          "smallest is 1";
  }
  else
  {
    chain_laid(&d->chain, sections, count, decimate);
    /* The task's accumulate is the boxcar. One first stage. */
    d->chain.boxcar = 1U;
    drop_ladder(d);              /* one chain, a filter's or a ladder's: no stale rung to climb into */
    d->filtering = (count > 0U) || (decimate > 1U);
    (void)memset(d->filter, 0, sizeof(d->filter));
  }
  return why;
}

const char *daq_set_rung(daq_t *d, uint8_t rung, uint16_t boxcar,
                         const filter_biquad_t *sections, uint8_t count,
                         uint16_t decimate)
{
  const char *why = NULL;

  if (d->running)
  {
    why = "a task is running - stop it first, because a ladder that "
          "changed under a half-drained buffer hands out records of "
          "two designs with nothing to say which was which";
  }
  else if (rung >= DAQ_LADDER)
  {
    why = "the board holds four rungs - ask the ladder for fewer, or "
          "a wider step between them";
  }
  else if (rung > d->rungs_held)
  {
    why = "rungs are built from the bottom: send 0, then 1, and so on, "
          "so there is never a gap the board would climb into";
  }
  else if (count > FILTER_MAX_SECTIONS)
  {
    why = "the board runs four biquads - an eighth-order Bessel";
  }
  else if ((decimate == 0U) || (boxcar == 0U))
  {
    why = "a rung needs a boxcar and a decimation of at least 1 each";
  }
  else if (boxcar > DAQ_MAX_ADDITIONS)
  {
    why = "boxcar is at most 32767 additions per window";
  }
  else
  {
    chain_laid(&d->rungs[rung], sections, count, decimate);
    d->rung_boxcar[rung] = boxcar;

    /* Rung 0 forgets what was above it, so a host that rebuilds the ladder
       cannot leave a stale rung for the board to climb into. */
    d->rungs_held = (rung == 0U) ? 1U : (uint8_t)(rung + 1U);
  }
  if ((why == NULL) && (rung == 0U))
  {
    d->rung = 0U;
    d->chain = d->rungs[0];
    d->task.accumulate = boxcar;
    d->filtering = (count > 0U) || (decimate > 1U);
    (void)memset(d->filter, 0, sizeof(d->filter));
  }
  return why;
}

uint32_t daq_triggers_per_record(const daq_t *d)
{
  const uint32_t accumulate = (d->task.accumulate != 0U)
                              ? (uint32_t)d->task.accumulate : 1U;
  const uint32_t decimate = (d->task.decimate != 0U)
                            ? (uint32_t)d->task.decimate : 1U;
  const uint32_t shaped = d->filtering ? (uint32_t)d->chain.decimate : 1U;

  return accumulate * decimate * shaped;
}

/* ---- the live accumulator ----------------------------------------------- */

/** One sample into a field's slot: its extremes, and its sum until it saturates. */
static void slot_insert(daq_slot_t *slot, int32_t value)
{
  const bool first = slot->additions == 0U;

  slot->lowest = (first || (value < slot->lowest)) ? value : slot->lowest;
  slot->highest = (first || (value > slot->highest)) ? value : slot->highest;
  if (slot->additions < DAQ_MAX_ADDITIONS)
  {
    slot->sum += value;
    slot->additions++;
  }
}

/** One sample into the live accumulator, for one field. */
void daq_live_insert(daq_t *d, uint8_t field, int32_t value, uint32_t at,
                     uint32_t digital)
{
  if (field < DAQ_MAX_CHANNELS)
  {
    const uint32_t masked = held(d);

    d->live_first = (d->live_any == 0U) ? at : d->live_first;
    slot_insert(&d->live[field], value);
    d->live_any = 1U;
    d->live_last = at;
    d->live_digital = digital;

    released(d, masked);
  }
}

void daq_take_live(daq_t *d, daq_live_t *out)
{
  /* Under the guard because a feed on the timer's interrupt writes these: a
     reader that caught the count from one trigger and a sum from the next
     would report a mean that was never taken. */
  const uint32_t masked = held(d);

  out->fresh = (d->live_any != 0U);
  out->first = d->live_first;
  out->last = d->live_last;
  out->digital = d->live_digital;
  (void)memcpy(out->slot, d->live, sizeof(out->slot));
  (void)memset(d->live, 0, sizeof(d->live));
  d->live_any = 0U;

  released(d, masked);
}
