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
  const AdcChannelDesc *row = NULL;

  if ((index < Board_AdcCount()) && (measured != NULL) &&
      Board_CalChannel(index, offset, gain))
  {
    row = board_adc_row(index);
  }
  return row;
}

bool Board_CalZero(uint8_t index, int32_t *measured)
{
  int32_t offset = 0;
  int32_t gain = 0;
  int32_t raw = 0;
  float   v;
  const AdcChannelDesc *d = cal_row(index, measured, &offset, &gain);
  bool zeroed = false;

  /* The uncorrected read on purpose: the offset is what the ADC said with
     nothing applied, and measuring it through the old offset would fold the
     previous zero into the new one. */
  if ((d != NULL) && board_adc_read_row(d, &raw, &v))
  {
    *measured = raw;
    zeroed = Board_CalSetChannel(index, raw, gain);
  }
  return zeroed;
}

#define CAL_GAIN_MOST 1000.0f   /* a trim's factor at the most */

/** The trim that takes a reading of `now` to the `reference`, in `ppm`: false where no finite factor does - none turns
    nothing into something - or one past CAL_GAIN_MOST would. Board_CalSetChannel refuses <= -1e6 for the sign flip;
    this catches the other end, where a reference off by orders of magnitude would store a factor nobody could later
    recognise as a mistake. */
static bool trim_of(float now, int32_t reference, float *ppm)
{
  const bool something = !((now > -1.0f) && (now < 1.0f));

  *ppm = something ? ((((float)reference / now) - 1.0f) * PPM_PER_UNIT) : 0.0f;
  return something && !((*ppm <= -PPM_PER_UNIT) || (*ppm >= (CAL_GAIN_MOST * PPM_PER_UNIT)));
}

bool Board_CalSpan(uint8_t index, int32_t reference, int32_t *measured)
{
  int32_t offset = 0;
  int32_t gain = 0;
  int32_t raw = 0;
  float   v;
  const AdcChannelDesc *d = cal_row(index, measured, &offset, &gain);
  bool spanned = false;

  /* A gain trim is a scale factor, so it only means something where the
     reported quantity is linear in the code. */
  if ((d != NULL) && ((d->unit == ADC_UNIT_PHASE) || (d->unit == ADC_UNIT_DCBUS))
      && board_adc_read_row(d, &raw, &v))
  {
    const int64_t diff64 = (int64_t)raw - (int64_t)offset;
    const int32_t after = (diff64 < (int64_t)INT32_MIN) ? INT32_MIN
                          : ((diff64 > (int64_t)INT32_MAX) ? INT32_MAX : (int32_t)diff64);

    *measured = after;

    const float volts = board_adc_code_to_volts(after, d->singleDiff);
    const float now = (d->unit == ADC_UNIT_PHASE)
                      ? (board_adc_phase_amps(volts) * MILLI_PER_UNIT)
                      : (board_adc_dcbus_volts(volts) * MILLI_PER_UNIT);

    float ppm = 0.0f;

    spanned = trim_of(now, reference, &ppm) && Board_CalSetChannel(index, offset, (int32_t)ppm);
  }
  return spanned;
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
  const uint32_t dof = w->n - 1U;      /* the degrees of freedom, where there are two samples */

  return (w->n > 1U) ? sqrt(w->m2 / (double)dof) : 0.0;
}

/** `samples` blocking reads of row `index` into `w`: false where one failed - statistics over a set with a failed
    conversion in it are not statistics. */
static bool noise_read(uint8_t index, uint16_t samples, welford_t *w)
{
  bool read = true;

  for (uint16_t i = 0U; read && (i < samples); i++)
  {
    int32_t raw;
    float   v;

    read = board_adc_read_index(index, &raw, &v);
    if (read)
    {
      welford_add(w, raw);
    }
  }
  return read;
}

bool Board_AdcNoise(uint8_t adc_index, uint16_t samples,
                    int32_t *mean_uv, int32_t *min_raw, int32_t *max_raw,
                    uint32_t *span_raw, uint32_t *stddev_uv)
{
  /* Which ADC carries which phase is the pinout's answer, and the table
     already holds it - these are its rows, not a second mapping. */
  static const uint8_t PHASE_ROW[] = { 0U, CH_PHASE_V, CH_PHASE_W, CH_PHASE_U };
  const bool asked = (adc_index >= 1U) && (adc_index < (uint8_t)sizeof(PHASE_ROW))
                     && (samples >= 1U) && (samples <= BOARD_ADC_BURST_MAX);
  welford_t  w = WELFORD_EMPTY;
  const bool read = asked && noise_read(PHASE_ROW[adc_index], samples, &w);

  if (read)
  {
    /* One LSB of a differential reading is VREF/32768. */
    const double  lsb_uv = ((double)board_adc_cal_vref() / (double)ADC_HALF_CODES)
                           * (double)MICRO_PER_UNIT;
    const double  mean = w.mean * lsb_uv;
    const double  sd = welford_sd(&w) * lsb_uv;
    const int32_t span = w.hi - w.lo;

    *mean_uv   = (int32_t)mean;
    *min_raw   = w.lo;
    *max_raw   = w.hi;
    *span_raw  = (uint32_t)span;
    *stddev_uv = (uint32_t)sd;
  }
  return read;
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

/* `samples` passes over the `n` rows of `out`, `step` cycles apart from the first, their
   statistics laid into `out` and the cycles they took into `elapsed`; false where a conversion
   failed, the burst refused whole. */
static bool burst_sample(board_burst_t *out, uint8_t n, uint16_t samples, uint32_t step,
                         uint32_t *elapsed)
{
  welford_t acc[BOARD_BURST_MAX_CHAN];
  bool      read = true;

  for (uint8_t c = 0U; c < n; c++)
  {
    acc[c] = (welford_t)WELFORD_EMPTY;
  }
  const uint32_t t0 = Board_Cycles();

  for (uint16_t sample_i = 0U; read && (sample_i < samples); sample_i++)
  {
    for (uint8_t c = 0U; read && (c < n); c++)
    {
      int32_t raw = 0;
      float   v;

      read = board_adc_read_index(out[c].index, &raw, &v);
      if (read)
      {
        welford_add(&acc[c], raw);
      }
    }

    if (read && (step != 0U))
    {
      const uint32_t passes = (uint32_t)sample_i + 1U;

      wait_until(t0, step * passes);
    }
  }

  if (read)
  {
    *elapsed = (uint32_t)(Board_Cycles() - t0);
    for (uint8_t c = 0U; c < n; c++)
    {
      const double mean_milli = acc[c].mean * 1000.0;
      const double sd_milli = welford_sd(&acc[c]) * 1000.0;

      out[c].min_raw       = acc[c].lo;
      out[c].max_raw       = acc[c].hi;
      out[c].mean_milliraw = (int32_t)mean_milli;
      out[c].sd_milliraw   = (uint32_t)sd_milli;
    }
  }
  return read;
}

/** The rows of `mask` a burst can read, into `out`: how many; the others of it, those the drive latches, named in
    `locked` - refused whole, a burst said only 04. */
static uint8_t burst_rows(uint16_t mask, board_burst_t *out, uint16_t *locked)
{
  const uint8_t total = Board_AdcCount();
  uint8_t       n = 0U;

  *locked = 0U;
  for (uint8_t i = 0U; i < total; i++)
  {
    if ((mask & ((uint32_t)1U << i)) == 0U)
    {
      continue;
    }
    /* read_index's test: under the drive, what the injected group latches. */
    if (Board_SyncArmed() && !Board_AdcInjected(i))
    {
      *locked |= (uint16_t)((uint32_t)1U << i);
      continue;
    }

    out[n].index = i;
    n++;
  }
  return n;
}

bool Board_AdcBurst(uint16_t mask, uint16_t samples, uint32_t interval_us,
                    board_burst_t *out, uint8_t *count, uint32_t *elapsed_us,
                    uint16_t *locked)
{
  const uint32_t per_us = SystemCoreClock / US_PER_S;
  uint32_t       elapsed_cycles = 0U;
  /* Refuse a burst that would outlive the master's timeout rather than
     starting one and leaving the link silent for a minute. */
  const bool     asked = (samples >= 1U) && (samples <= BOARD_BURST_MAX_SAMPLES) && (mask != 0U)
                         && (((uint64_t)samples * (uint64_t)interval_us) <= (uint64_t)BOARD_BURST_MAX_US);
  const uint8_t  n = asked ? burst_rows(mask, out, locked) : 0U;
  const bool     none = asked && (n == 0U);
  const bool     sampled = (n != 0U) && burst_sample(out, n, samples, interval_us * per_us, &elapsed_cycles);

  if (none || sampled)
  {
    *count      = n;
    *elapsed_us = elapsed_cycles / per_us;
  }
  return sampled || (none && (*locked != 0U));
}
