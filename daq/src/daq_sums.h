/** daq_sums.h - The limits a record's sum is held to, for the engine and its test signal. */
#ifndef DAQ_SUMS_H
#define DAQ_SUMS_H

#include <math.h>
#include <stdint.h>

#define DAQ_SUM_MIN_F    (-2147483648.0f)   /* counts: INT32_MIN, a float's exactly */
#define DAQ_SUM_MAX_F    2147483520.0f      /* counts: the largest float under INT32_MAX, 2^31 - 128 */

/** `x` counts as a record's sum: rounded and held within one, 0 where it is no number or past every float. */
static inline int32_t daq_sum_of(float x)
{
  const float least = (x < DAQ_SUM_MIN_F) ? DAQ_SUM_MIN_F : x;
  const float held = (x > DAQ_SUM_MAX_F) ? DAQ_SUM_MAX_F : least;

  return (isfinite(x) != 0) ? (int32_t)nearbyintf(held) : 0;
}

#endif /* DAQ_SUMS_H */
