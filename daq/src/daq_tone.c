/** daq_tone.c - The engine's own test signal: a sine or a ramp fed as samples - see daq.h. */
#include "daq.h"
#include "daq_sums.h"
#include "board_units.h"

#include <math.h>

/* The rotating unit vector drifts off length by rounding: every
   TONE_RENORM_MASK + 1 samples it is put back, unless it has collapsed. */
#define TONE_RENORM_MASK 1023U
#define TONE_TINY        1e-6f

const char *daq_set_tone(daq_t *d, const daq_tone_ask_t *ask,
                         uint32_t cycles_per_second, uint32_t now)
{
  daq_tone_t *t = &d->tone;
  const char *why = NULL;

  if (ask->hz == 0U)
  {
    t->on = false;
  }
  else if (ask->rate_hz == 0U)
  {
    why = "a generator needs a sample rate to be anything at all";
  }
  else if (ask->kind > DAQ_TONE_RAMP)
  {
    why = "kind is 0 for a sine or 1 for a ramp";
  }
  else if ((ask->kind == DAQ_TONE_RAMP) && (ask->amplitude < 2))
  {
    why = "a ramp counts up to `amplitude`, so it needs at least 2";
  }
  else if ((ask->kind == DAQ_TONE_SINE) && (ask->hz > (ask->rate_hz / 2U)))
  {
    why = "a tone at or past half its own sample rate is an alias of "
          "something else - ask for a higher rate or a lower tone";
  }
  else
  {
    t->kind = ask->kind;
    if (ask->kind == DAQ_TONE_RAMP)
    {
      t->step = ask->hz;
      t->mod = ask->amplitude;
    }
    else
    {
      const float step = TWO_PI_F * (float)ask->hz / (float)ask->rate_hz;

      t->cos_step = cosf(step);
      t->sin_step = sinf(step);
      t->x = 1.0f;
      t->y = 0.0f;
      t->amp = (float)ask->amplitude;
    }
    t->offset = (float)ask->offset;
    t->cycles = cycles_per_second / ask->rate_hz;
    t->at = now;
    t->owed = 0U;
    t->n = 0U;
    t->on = true;
  }
  return why;
}

static void tone_renormalise(daq_tone_t *t, float x, float y)
{
  const float size = sqrtf((x * x) + (y * y));

  if (size > TONE_TINY)
  {
    t->x = x / size;
    t->y = y / size;
  }
}

/** One tone sample: the unit vector turned by one step, renormalised every
    1024 so the rotation's magnitude cannot creep; or the ramp, integer all
    the way so a host computes the same value rather than something within a
    tolerance of it. */
static int32_t tone_next(daq_tone_t *t)
{
  int32_t out = 0;

  if (t->kind == DAQ_TONE_RAMP)
  {
    const uint32_t n = t->n;
    const uint64_t step_val = ((uint64_t)n * (uint64_t)t->step) % (uint64_t)(uint32_t)t->mod;
    const int64_t  sum = (int64_t)t->offset + (int64_t)step_val;

    t->n++;
    if (sum >= INT32_MAX)
    {
      out = INT32_MAX;
    }
    else if (sum <= INT32_MIN)
    {
      out = INT32_MIN;
    }
    else
    {
      out = (int32_t)sum;
    }
  }
  else
  {
    const float x = (t->x * t->cos_step) - (t->y * t->sin_step);
    const float y = (t->x * t->sin_step) + (t->y * t->cos_step);

    t->x = x;
    t->y = y;
    t->n++;
    if ((t->n & TONE_RENORM_MASK) == 0U)
    {
      tone_renormalise(t, x, y);
    }
    const float val = t->offset + (t->amp * t->y);

    /* Not a number, or past every float: 0. */
    if (isfinite(val) != 0)
    {
      const float clamped = (val < DAQ_SUM_MIN_F)
                            ? DAQ_SUM_MIN_F
                            : ((val > DAQ_SUM_MAX_F) ? DAQ_SUM_MAX_F : val);

      out = (int32_t)nearbyintf(clamped);
    }
  }
  return out;
}

void daq_tone_poll(daq_t *d, uint32_t now, uint32_t burst)
{
  daq_tone_t *t = &d->tone;

  if (t->on && d->running && (t->cycles != 0U))
  {
    /* Exactly the samples the elapsed time owed, and the remainder is carried
       rather than dropped: a generator that rounded down every turn would run
       slow by a fraction of a sample per poll, and a host checking phase would
       see the drift and call it a lost record. */
    const uint64_t elapsed = (uint64_t)(uint32_t)(now - t->at) + (uint64_t)t->owed;
    const uint64_t owed64 = elapsed / (uint64_t)t->cycles;
    uint32_t owed = (owed64 > (uint64_t)burst) ? burst : (uint32_t)owed64;

    t->owed = (uint32_t)(elapsed % (uint64_t)t->cycles);
    t->at = now;

    /* A burst is bounded so one long gap cannot hold the caller's loop past
       what it can afford; what the clamp drops is dropped rather than owed, or
       the debt would burst again next turn. */
    if (owed > burst)
    {
      owed = burst;
    }
    for (uint32_t i = 0U; i < owed; i++)
    {
      const int32_t sample = tone_next(t);

      for (uint8_t f = 0U; f < d->task.fields; f++)
      {
        d->pending[f] = sample;
      }
      daq_feed(d, d->pending, now, 0U);
    }
  }
}
