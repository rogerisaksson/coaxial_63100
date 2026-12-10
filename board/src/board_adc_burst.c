/** board_adc_burst.c - ADC zero/span calibration trims, Welford noise and paced bursts. */
#include "board_adc_internal.h"

#include <math.h>
#include <stddef.h>

/* Zero and span here: both take a reading. */

/* The row a zero or a span acts on, with the record's offset and gain for
   it; NULL past the table, with nowhere to report, or with no record. */
static const AdcChannelDesc *cal_row(uint8_t index, const int32_t *measured,
                                     int32_t *offset, int32_t *gain)
{
  if ((index >= Board_AdcCount()) || (measured == NULL) ||
      !Board_CalChannel(index, offset, gain))
  {
    return NULL;
  }
  return board_adc_row(index);
}

bool Board_CalZero(uint8_t index, int32_t *measured)
{
  int32_t offset = 0;
  int32_t gain = 0;
  int32_t raw = 0;
  float   v;
  const AdcChannelDesc *d = cal_row(index, measured, &offset, &gain);

  /* The uncorrected read on purpose: the offset is what the ADC said with
     nothing applied, and measuring it through the old offset would fold the
     previous zero into the new one. */
  if ((d == NULL) || !board_adc_read_row(d, &raw, &v))
  {
    return false;
  }

  *measured = raw;
  return Board_CalSetChannel(index, raw, gain);
}

bool Board_CalSpan(uint8_t index, int32_t reference, int32_t *measured)
{
  int32_t offset = 0;
  int32_t gain = 0;
  int32_t raw = 0;
  float   v;
  const AdcChannelDesc *d = cal_row(index, measured, &offset, &gain);

  /* A gain trim is a scale factor, so it only means something where the
     reported quantity is linear in the code. */
  if ((d == NULL) || ((d->unit != ADC_UNIT_PHASE) && (d->unit != ADC_UNIT_DCBUS))
      || !board_adc_read_row(d, &raw, &v))
  {
    return false;
  }

  const int64_t diff64 = (int64_t)raw - (int64_t)offset;
  const int32_t after = (diff64 < (int64_t)INT32_MIN) ? INT32_MIN
                        : ((diff64 > (int64_t)INT32_MAX) ? INT32_MAX : (int32_t)diff64);

  *measured = after;

  const float volts = board_adc_code_to_volts(after, d->singleDiff);
  const float now = (d->unit == ADC_UNIT_PHASE)
                    ? (board_adc_phase_amps(volts) * MILLI_PER_UNIT)
                    : (board_adc_dcbus_volts(volts) * MILLI_PER_UNIT);

  /* No finite factor turns nothing into something. */
  if ((now > -1.0f) && (now < 1.0f))
  {
    return false;
  }

  const float ppm = (((float)reference / now) - 1.0f) * PPM_PER_UNIT;

  /* Board_CalSetChannel refuses <= -1e6 for the sign flip; this catches the
     other end, where a reference off by orders of magnitude would store a
     factor nobody could later recognise as a mistake. */
  if ((ppm <= -PPM_PER_UNIT) || (ppm >= 1000.0f * PPM_PER_UNIT))
  {
    return false;
  }

  return Board_CalSetChannel(index, offset, (int32_t)ppm);
}

/** Welford's running mean and spread with the extremes, in one pass: no
    sample buffer however long the run. */
typedef struct
{
  double   mean;
  double   m2;
  int32_t  lo;
  int32_t  hi;
  uint32_t n;
} welford_t;

#define WELFORD_EMPTY { 0.0, 0.0, INT32_MAX, INT32_MIN, 0U }

static void welford_add(welford_t *w, int32_t raw)
{
  const double d = (double)raw - w->mean;

  w->n++;
  w->mean += d / (double)w->n;
  w->m2 += d * ((double)raw - w->mean);
  w->lo = (raw < w->lo) ? raw : w->lo;
  w->hi = (raw > w->hi) ? raw : w->hi;
}

/** The sample standard deviation, in the samples' own unit. */
static double welford_sd(const welford_t *w)
{
  return (w->n > 1U) ? sqrt(w->m2 / (double)(w->n - 1U)) : 0.0;
}

bool Board_AdcNoise(uint8_t adc_index, uint16_t samples,
                    int32_t *mean_uv, int32_t *min_raw, int32_t *max_raw,
                    uint32_t *span_raw, uint32_t *stddev_uv)
{
  uint8_t index;

  /* Which ADC carries which phase is the pinout's answer, and the table
     already holds it - these are its rows, not a second mapping. */
  if (adc_index == 1U) { index = CH_PHASE_V; }
  else if (adc_index == 2U) { index = CH_PHASE_W; }
  else if (adc_index == 3U) { index = CH_PHASE_U; }
  else { return false; }

  if ((samples < 1U) || (samples > BOARD_ADC_BURST_MAX))
  {
    return false;
  }

  welford_t w = WELFORD_EMPTY;

  for (uint16_t i = 0U; i < samples; i++)
  {
    int32_t raw;
    float   v;

    /* Statistics over a set with a failed conversion in it are not
       statistics. */
    if (!board_adc_read_index(index, &raw, &v))
    {
      return false;
    }
    welford_add(&w, raw);
  }

  /* One LSB of a differential reading is VREF/32768. */
  const double lsb_uv = ((double)board_adc_cal_vref() / (double)ADC_HALF_CODES)
                         * (double)MICRO_PER_UNIT;

  *mean_uv   = (int32_t)(w.mean * lsb_uv);
  *min_raw   = w.lo;
  *max_raw   = w.hi;
  *span_raw  = (uint32_t)(w.hi - w.lo);
  *stddev_uv = (uint32_t)(welford_sd(&w) * lsb_uv);

  return true;
}

/* Wall-clock pacing from the cycle counter. */
static void wait_until(uint32_t start_cycles, uint32_t target_cycles)
{
  while ((uint32_t)(Board_Cycles() - start_cycles) < target_cycles)
  {
    /* busy wait: a burst is a deliberate blocking measurement, the STO chain fed through it */
    Board_StoKeepalive();
  }
}

bool Board_AdcBurst(uint16_t mask, uint16_t samples, uint32_t interval_us,
                    board_burst_t *out, uint8_t *count, uint32_t *elapsed_us,
                    uint16_t *locked)
{
  const uint8_t  total   = Board_AdcCount();
  const uint32_t per_us  = SystemCoreClock / US_PER_S;

  if ((samples < 1U) || (samples > BOARD_BURST_MAX_SAMPLES) || (mask == 0U))
  {
    return false;
  }

  /* Refuse a burst that would outlive the master's timeout rather than
     starting one and leaving the link silent for a minute. */
  if (((uint64_t)samples * (uint64_t)interval_us) > (uint64_t)BOARD_BURST_MAX_US)
  {
    return false;
  }

  uint8_t n = 0U;

  *locked = 0U;
  for (uint8_t i = 0U; i < total; i++)
  {
    if ((mask & (uint16_t)(1U << i)) == 0U)
    {
      continue;
    }
    /* read_index's test: under the drive, what the injected group latches; the rest
       named locked - refused whole, a burst said only 04. */
    if (Board_SyncArmed() && !Board_AdcInjected(i))
    {
      *locked |= (uint16_t)(1U << i);
      continue;
    }

    out[n].index = i;
    n++;
  }

  if (n == 0U)
  {
    *count = 0U;
    *elapsed_us = 0U;
    return *locked != 0U;
  }

  welford_t acc[BOARD_BURST_MAX_CHAN];

  for (uint8_t c = 0U; c < n; c++)
  {
    acc[c] = (welford_t)WELFORD_EMPTY;
  }
  const uint32_t t0 = Board_Cycles();
  const uint32_t step = interval_us * per_us;

  for (uint16_t sample_i = 0U; sample_i < samples; sample_i++)
  {
    for (uint8_t c = 0U; c < n; c++)
    {
      int32_t raw = 0;
      float   v;

      if (!board_adc_read_index(out[c].index, &raw, &v))
      {
        return false;
      }
      welford_add(&acc[c], raw);
    }

    if (step != 0U)
    {
      wait_until(t0, (uint32_t)(step * (uint32_t)(sample_i + 1U)));
    }
  }

  const uint32_t elapsed_cycles = (uint32_t)(Board_Cycles() - t0);

  for (uint8_t c = 0U; c < n; c++)
  {
    out[c].min_raw       = acc[c].lo;
    out[c].max_raw       = acc[c].hi;
    out[c].mean_milliraw = (int32_t)(acc[c].mean * 1000.0);
    out[c].sd_milliraw   = (uint32_t)(welford_sd(&acc[c]) * 1000.0);
  }

  *count      = n;
  *elapsed_us = elapsed_cycles / per_us;

  return true;
}
