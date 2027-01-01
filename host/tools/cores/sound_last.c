/** sound_last.c - the last step of every sound: what lies under and over what is heard, softly let go. */
#include "sound_last.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define ONE_PI 3.141592653589793
/* Where 3 dB are let go, Hz: under what an ear hears, where it is a cone's way alone, and over it. */
#define SL_UNDER_HZ 15.0
#define SL_OVER_HZ  24000.0

size_t sl_bytes(void)
{
  return sizeof(sl_last_t);
}

void sl_begin(sl_last_t *last, double rate)
{
  /* a pair's place over its corner's and one over its Q: Butterworth's four poles, then Bessel's four, which ring the least */
  static const double pairs[SL_PAIRS][2] = {{1.0, 1.8477591}, {1.0, 0.76536686}, {1.43017, 1.9159474}, {1.60336, 1.2414064}};
  const double        corners[2] = {lm_tan_near((ONE_PI * SL_UNDER_HZ) / rate), lm_tan_near((ONE_PI * SL_OVER_HZ) / rate)};
  (void)memset(last, 0, sizeof(*last));
  for (uint32_t k = 0U; k < SL_LANES; k++)
  {
    const uint32_t pair = k / SL_SIDES;
    const uint32_t end = pair / 2U;
    const double   turn = pairs[pair][0] * corners[end];
    last->turn[k] = (float)turn;
    last->damp[k] = (float)pairs[pair][1];
    last->part[k] = (float)(1.0 / (1.0 + (turn * (turn + pairs[pair][1]))));
    last->over[k] = (end == 0U) ? 1.0f : 0.0f;
  }
}

void sl_let(sl_last_t *last, float *x, size_t frames)
{
  for (size_t i = 0U; i < frames; i++)
  {
    float *here = &x[SL_SIDES * i];
    float  in[SL_LANES];
    (void)memcpy(in, here, SL_SIDES * sizeof(float));
    (void)memcpy(&in[SL_SIDES], last->passed, (SL_LANES - SL_SIDES) * sizeof(float));
    for (size_t k = 0U; k < SL_LANES; k++)
    {
      const float v1 = (last->low1[k] + (last->turn[k] * (in[k] - last->low2[k]))) * last->part[k];
      const float v2 = last->low2[k] + (last->turn[k] * v1);
      last->low1[k] = (2.0f * v1) - last->low1[k];
      last->low2[k] = (2.0f * v2) - last->low2[k];
      last->passed[k] = v2 + (last->over[k] * ((in[k] - (last->damp[k] * v1)) - (2.0f * v2)));
    }
    for (size_t k = 0U; k < SL_SIDES; k++)
    {
      here[k] = fmaxf(-1.0f, fminf(1.0f, last->passed[(SL_LANES - SL_SIDES) + k]));
    }
  }
}
