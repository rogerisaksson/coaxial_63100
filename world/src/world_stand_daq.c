/** world_stand_daq.c - A stand-in board's acquisition engine and its STO chain, in memory the host lays
    (coaxial.simulated, world_stand.h). */
#include "world_stand.h"

#include "world_drive.h"
#include "world_sto.h"

#include <math.h>
#include <string.h>

/* The keepalive's edges a second, and the FAULTOUT level read as high, V. */
#define STO_PUMP_EDGES_HZ   200000.0f
#define STO_FAULTOUT_HIGH_V 1.6f

struct stand_daq
{
  daq_t daq;
  int16_t sensors[DAQ_MAX_SENSORS][DAQ_SENSOR_WORDS];
};

uint32_t stand_sto_bytes(void)
{
  return (uint32_t)sizeof(world_sto_t);
}

void stand_sto_init(world_sto_t *mem)
{
  world_sto_init(mem);
}

void stand_sto_step(world_sto_t *mem, float dt, const float *in, int pumping, float *out)
{
  world_sto_out_t pins;
  double left = (isfinite(dt) && (dt > 0.0f)) ? (double)dt : 0.0;
  bool going;

  /* One substep at the least; then on while time is left, the time falls and the chain is not
     held. */
  do
  {
    const float step = (left > 100e-6) ? 100e-6f : ((left > 0.0) ? (float)left : 1e-6f);
    const uint32_t edges = (pumping != 0) ? (uint32_t)(step * STO_PUMP_EDGES_HZ) : 0U;
    const world_sto_in_t chain =
    {
      in[0], in[1], in[2], in[3], in[4] != 0.0f,
      (pumping != 0) ? !mem->pin : mem->pin,
      edges, NULL
    };

    world_sto_step(mem, &chain, step, &pins);
    going = (left - (double)step) < left;
    if (going)
    {
      left -= (double)step;
      going = (left > 0.0) && !mem->held;
    }
  } while (going);
  out[0] = pins.cinj;
  out[1] = pins.clevel;
  out[2] = (pins.faultout > STO_FAULTOUT_HIGH_V) ? 1.0f : 0.0f;
  out[3] = pins.vgate;
}

static void stand_daq_snapshot(void *ctx, uint16_t mask,
                               int16_t words[DAQ_MAX_SENSORS][DAQ_SENSOR_WORDS])
{
  /* misra-deviation(11.5): the acquisition's snapshot context, handed back as the stand's own */
  const stand_daq_t *s = (const stand_daq_t *)ctx;

  (void)mask;
  (void)memcpy(words, s->sensors, sizeof(s->sensors));
}

uint32_t stand_daq_bytes(void)
{
  return (uint32_t)sizeof(stand_daq_t);
}

void stand_daq_init(stand_daq_t *mem, uint8_t *ring, uint32_t bytes)
{
  const daq_ladder_t ladder = { 3U, 1U, 8U, 128U, 4U };

  (void)memset(mem, 0, sizeof(*mem));
  daq_init(&mem->daq, ring, bytes, NULL, stand_daq_snapshot, mem);
  daq_set_ladder(&mem->daq, &ladder);
}

void stand_daq_begin(stand_daq_t *mem, const daq_task_t *task)
{
  daq_task_t laid = *task;

  laid.fields = (laid.fields <= DAQ_MAX_CHANNELS) ? laid.fields : DAQ_MAX_CHANNELS;
  daq_begin(&mem->daq, &laid);
}

int stand_daq_start(stand_daq_t *mem, uint32_t now)
{
  return daq_start(&mem->daq, now) ? 1 : 0;
}

void stand_daq_stop(stand_daq_t *mem)
{
  daq_stop(&mem->daq);
}

const char *stand_daq_set_filter(stand_daq_t *mem, const filter_biquad_t *coeffs, uint8_t count,
                                 uint16_t decimate)
{
  return daq_set_filter(&mem->daq, coeffs, count, decimate);
}

const char *stand_daq_set_rung(stand_daq_t *mem, uint8_t rung, uint16_t boxcar,
                               const filter_biquad_t *coeffs, uint8_t count, uint16_t decimate)
{
  daq_t *d = &mem->daq;
  const char *said = NULL;

  if ((rung == 0U) && (boxcar == 0U))
  {
    d->rungs_held = 0U;
  }
  else
  {
    said = daq_set_rung(d, rung, boxcar, coeffs, count, decimate);
  }
  return said;
}

const char *stand_daq_set_tone(stand_daq_t *mem, const daq_tone_ask_t *ask,
                               uint32_t cycles_per_second, uint32_t now)
{
  return daq_set_tone(&mem->daq, ask, cycles_per_second, now);
}

int stand_daq_tone_on(const stand_daq_t *mem)
{
  return mem->daq.tone.on ? 1 : 0;
}

uint32_t stand_daq_tone_cycles(const stand_daq_t *mem)
{
  return mem->daq.tone.cycles;
}

void stand_daq_tone_poll(stand_daq_t *mem, uint32_t now, uint32_t burst)
{
  daq_tone_poll(&mem->daq, now, burst);
}

uint32_t stand_daq_triggers_per_record(const stand_daq_t *mem)
{
  return daq_triggers_per_record(&mem->daq);
}

void stand_daq_window(stand_daq_t *mem, const int32_t *sums, uint16_t count, uint32_t at,
                      const uint8_t *duties, const int16_t *sensors)
{
  daq_t *d = &mem->daq;
  const bool was_running = d->running;

  if ((count > 0U) && (d->triggers == 0U) && d->filtering)
  {
    for (uint8_t f = 0U; f < d->task.fields; f++)
    {
      filter_prime(&d->chain, &d->filter[f], (float)sums[f] / (float)count);
    }
  }
  if (sensors != NULL)
  {
    (void)memcpy(mem->sensors, sensors, sizeof(mem->sensors));
  }
  d->running = true;
  daq_window(d, sums, count, at, duties);
  if (!was_running)
  {
    d->running = false;
  }
}

uint16_t stand_daq_take(stand_daq_t *mem, uint8_t *out, uint16_t max_records)
{
  return daq_take(&mem->daq, out, max_records);
}

void stand_daq_live_insert(stand_daq_t *mem, uint8_t field, int32_t value, uint32_t at,
                           uint32_t digital)
{
  daq_live_insert(&mem->daq, field, value, at, digital);
}

int stand_daq_take_live(stand_daq_t *mem, uint32_t *meta, int32_t *slots)
{
  daq_live_t live;

  daq_take_live(&mem->daq, &live);
  meta[0] = live.first;
  meta[1] = live.last;
  meta[2] = live.digital;
  for (uint32_t f = 0U; f < DAQ_MAX_CHANNELS; f++)
  {
    slots[(f * 4U) + 0U] = live.slot[f].sum;
    slots[(f * 4U) + 1U] = (int32_t)live.slot[f].additions;
    slots[(f * 4U) + 2U] = live.slot[f].lowest;
    slots[(f * 4U) + 3U] = live.slot[f].highest;
  }
  return live.fresh ? 1 : 0;
}

void stand_daq_state(const stand_daq_t *mem, uint32_t *out)
{
  const daq_t *d = &mem->daq;

  out[0] = d->running ? 1U : 0U;
  out[1] = d->done ? 1U : 0U;
  out[2] = d->stride;
  out[3] = d->task.fields;
  out[4] = daq_available(d);
  out[5] = d->produced;
  out[6] = d->dropped;
  out[7] = daq_capacity(d);
  out[8] = d->worst;
  out[9] = d->rung;
  out[10] = d->rungs_held;
  out[11] = d->rung_changes;
  out[12] = d->task.accumulate;
  out[13] = d->chain.sections;
  out[14] = (d->chain.decimate != 0U) ? d->chain.decimate : 1U;
}

uint32_t stand_mirror_bytes(uint32_t which)
{
  static const uint32_t bytes[] = { (uint32_t)sizeof(world_stand_start_t), (uint32_t)sizeof(daq_task_t),
                                    (uint32_t)sizeof(daq_tone_ask_t), (uint32_t)sizeof(world_drives_t) };

  return (which < (sizeof(bytes) / sizeof(bytes[0]))) ? bytes[which] : 0U;
}
