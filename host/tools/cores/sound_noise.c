/** sound_noise.c - a craft's noise lanes and its tones: white noise shaped a lane, heard as late as its way is long; sines on a hub's turn. */
#include "sound.h"

#include <math.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* White noise of one's rms: a uniform word's over the half of its span. */
#define SD_WHITE 8.0654896e-10f
/* A hump's two poles about its middle: the low one's and the high one's Hz of its. */
#define SD_UNDER 0.5
#define SD_OVER  1.3
/* A hump's bounds: the least heard, Hz, and the most, of the samples a second - its high pole under half of them. */
#define SD_HUMP_LEAST 20.0
#define SD_HUMP_MOST  0.3

/** A pole's share a sample at `hz` of `rate`. */
static float sd_pole(double hz, double rate)
{
  const double x = (TWO_PI * hz) / rate;
  return (float)(x / (1.0 + x));
}

/** One over the rms of white noise of one's through a lane's two poles: its lowpass `over` less that one's `under`. */
static float sd_whole(double over, double under)
{
  const double a = 1.0 - over;
  const double b = 1.0 - under;
  const double a1 = a + b;
  const double a2 = -(a * b);
  const double r0 = (1.0 - a2) / ((1.0 + a2) * (((1.0 - a2) * (1.0 - a2)) - (a1 * a1)));
  const double r1 = (a1 / (1.0 - a2)) * r0;
  return (float)(1.0 / ((over * b) * sqrt(2.0 * (r0 - r1))));
}

/** ... and through a gust's two alike. */
static float sd_slow_whole(double slow)
{
  const double a = 1.0 - slow;
  const double left = 1.0 - (a * a);
  return (float)(sqrt(((left * left) * left) / (1.0 + (a * a))) / (slow * slow));
}

/** Every lane a stretch on by the craft's state now heard: into the ring its blade's hiss or the airframe's shedding, white
    noise between the two poles of its hump; beside it the blade's gusts, two slow poles. Each brought to an rms of one as it
    goes in: scaled as it came out, a new state's hump stepped a blade's load and cracked. */
void sd_hissed(sd_engine_t *e)
{
  const double  rate = e->air[SD_A_RATE];
  const double *state = e->states[e->heard_row];
  float        over[SD_LANES];
  float        under[SD_LANES];
  float        whole[SD_LANES];
  float        slow[SD_LANES];
  float        full[SD_LANES];
  for (uint32_t k = 0U; k < SD_LANES; k++)
  {
    const uint32_t hub = k / SD_BLADES;
    const uint32_t body = k - (SD_HUBS * SD_BLADES);
    const double  *of = (hub < SD_HUBS) ? &state[SD_HUB + (hub * SD_OF_HUB)] : &state[SD_FRAME + (2U * body)];
    const double   hump = fmin(fmax((hub < SD_HUBS) ? of[SD_H_HUMP] : of[1], SD_HUMP_LEAST), SD_HUMP_MOST * rate);
    over[k] = sd_pole(SD_OVER * hump, rate);
    under[k] = sd_pole(SD_UNDER * hump, rate);
    whole[k] = sd_whole((double)over[k], (double)under[k]);
    slow[k] = sd_pole((hub < SD_HUBS) ? fmax(of[SD_H_GUSTS], 1.0) : 1.0, rate);
    full[k] = sd_slow_whole((double)slow[k]);
  }
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    float *restrict ring = e->ring[(e->at + (uint32_t)i) % SD_RING];
    float *restrict gust = e->gusts[i];
    for (size_t k = 0U; k < SD_LANES; k++)
    {
      uint32_t x = e->dice[k];
      x ^= x << 13U;
      x ^= x >> 17U;
      x ^= x << 5U;
      e->dice[k] = x;
      const float w = (float)(int32_t)x * SD_WHITE;
      e->low[k] += over[k] * ((whole[k] * w) - e->low[k]);
      e->lower[k] += under[k] * (e->low[k] - e->lower[k]);
      ring[k] = e->low[k] - e->lower[k];
      e->gust1[k] += slow[k] * ((full[k] * w) - e->gust1[k]);
      e->gust2[k] += slow[k] * (e->gust1[k] - e->gust2[k]);
      gust[k] = e->gust2[k];
    }
  }
}

/** Lane `lane` of this stretch heard `lag` samples late, by `env`, into `out`. */
void sd_lagged(const sd_engine_t *e, uint32_t lane, const float *restrict lag, const float *restrict env, float *restrict out)
{
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float    whole = floorf(lag[i]);
    const float    part = lag[i] - whole;
    const uint32_t at = (e->at + (uint32_t)i) - (uint32_t)whole;
    const float    a = e->ring[at % SD_RING][lane];
    const float    b = e->ring[(at - 1U) % SD_RING][lane];
    out[i] += env[i] * (a + ((b - a) * part));
  }
}

/** A hub's tones on its turn past its `whole` ones, each its order's: its Pa at 1 m over how far it is. A motor geared 10.1 to 1
    has no order that is whole: what its tone has gone in the whole turns is told with it. */
void sd_toned(const sd_engine_t *e, const double *orders, double whole, float *restrict out)
{
  const float *restrict turn = e->rows[SD_T_TURN];
  const float *restrict far = e->rows[SD_T_FAR];
  for (uint32_t m = 0U; m < SD_TONES; m++)
  {
    const float  order = (float)orders[m];
    const double gone = orders[m] * whole;
    const float  past = (float)(gone - floor(gone));
    const float *restrict loud = e->rows[SD_T_TONES + m];
    if (order > 0.0f)
    {
      for (size_t i = 0U; i < SD_STRETCH; i++)
      {
        out[i] += (loud[i] * sd_sin_turn((order * turn[i]) + past)) / far[i];
      }
    }
  }
}
