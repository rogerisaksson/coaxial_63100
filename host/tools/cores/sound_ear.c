/** sound_ear.c - what reaches a head's two ears of a sound's ways, and how loud an ear has it: too low let go, weighed, used to. */
#include "sound.h"

#include <math.h>
#include <string.h>

#define ONE_PI 3.141592653589793
#define TWO_PI 6.283185307179586
/* An ear's middle in its ring, samples: more than a head's lag either way. */
#define SD_MIDDLE 40.0
/* What is under this many Hz is let go, a steady load's own pressure with it: a desk's loudspeaker gives little there and an ear has
   75 dB of it as 39, yet a wing's beat of it pressed all the rest down under the soft bound 34 times a second. */
#define SD_LEAST_HZ 60.0
/* One over the two pairs' Q, Butterworth's of four poles. */
#define SD_DAMPED_1 1.847759065022573
#define SD_DAMPED_2 0.7653668647301796
/* The A curve (IEC 61672-1): its poles, Hz, four that take what is under them and two what is over; its gain, one at 1 kHz. */
#define SD_UNDER_POLES 4U
#define SD_WEIGHT 1.2589

/** A pair of poles under `e->low_tan`, one over their Q `damped`: what of `x` is over them. */
static double sd_over_pair(const sd_engine_t *e, double *kept, double damped, double x)
{
  const double g = e->low_tan;
  const double v1 = (kept[0] + (g * (x - kept[1]))) / (1.0 + (g * (g + damped)));
  const double v2 = kept[1] + (g * v1);
  kept[0] = (2.0 * v1) - kept[0];
  kept[1] = (2.0 * v2) - kept[1];
  return (x - (damped * v1)) - v2;
}

/** The pressure `y` at an ear as the ear weighs it: the A curve's six poles one after another, `kept` theirs. */
static double sd_weighed(const sd_engine_t *e, double *kept, double y)
{
  double x = y;
  for (uint32_t k = 0U; k < SD_POLES; k++)
  {
    const double v = (x - kept[k]) * e->poles[k];
    const double under = v + kept[k];
    kept[k] = under + v;
    x = (k < SD_UNDER_POLES) ? (x - under) : under;
  }
  return SD_WEIGHT * x;
}

/** The ears' poles laid by the engine's samples a second. */
void sd_eared(sd_engine_t *e)
{
  static const double hz[SD_POLES] = {20.598997, 20.598997, 107.65265, 737.86223, 12194.217, 12194.217};
  const double rate = e->air[SD_A_RATE];
  e->low_tan = tan((ONE_PI * SD_LEAST_HZ) / rate);
  for (uint32_t k = 0U; k < SD_POLES; k++)
  {
    const double g = tan((ONE_PI * hz[k]) / rate);
    e->poles[k] = g / (1.0 + g);
  }
}

/** An ear's pressure at place `at` of its ring along way `w`, `back` samples late, under the shelf of the head's shadow:
    twice the sound's speed over the head's radius its corner. */
static double sd_shaded(sd_engine_t *e, uint32_t ear, uint32_t w, double back, double treble)
{
  const double   whole = floor(back);
  const uint32_t j = e->ear_at - (uint32_t)whole;
  const double   a = (double)e->ears[w][j % SD_EAR];
  const double   b = (double)e->ears[w][(j - 1U) % SD_EAR];
  const double   x = a + ((b - a) * (back - whole));
  const double   corner = (2.0 * e->air[SD_A_C]) / (e->air[SD_A_HEAD] * e->air[SD_A_RATE]);
  const double   y = ((((corner + (2.0 * treble)) * x) + ((corner - (2.0 * treble)) * e->shade_in[ear][w]))
                    - ((corner - 2.0) * e->shade_out[ear][w]))
                   / (corner + 2.0);
  e->shade_in[ear][w] = x;
  e->shade_out[ear][w] = y;
  return y;
}

/** The head as if it had stood in a flight's first sample before: what a flight before it left there would step. */
void sd_settled(sd_engine_t *e)
{
  double whole = 0.0;
  for (uint32_t w = 0U; w < SD_WAYS; w++)
  {
    const double p = (double)e->heard[w][0];
    const double given = p * ((w == 0U) ? 1.0 : e->air[SD_A_FLOOR]);
    whole += given;
    e->dull[w] = p;
    for (uint32_t i = 0U; i < SD_EAR; i++)
    {
      e->ears[w][i] = (float)given;
    }
    for (uint32_t k = 0U; k < 2U; k++)
    {
      e->shade_in[k][w] = given;
      e->shade_out[k][w] = given;
    }
  }
  (void)memset(e->lows, 0, sizeof(e->lows));
  (void)memset(e->weight, 0, sizeof(e->weight));
  e->lows[0][0][1] = whole;
  e->lows[1][0][1] = whole;
}

/** Both ways' stretch from end `a` at the head's two ears: dulled by the air each has come through, the floor's by the floor;
    `gain` to `next` over the stretch, held under one softly; the weighed pressure's mean square given back, Pa2. */
double sd_headphones(sd_engine_t *e, uint32_t a, double gain, double next, float *out)
{
  const double rate = e->air[SD_A_RATE];
  double       pole[SD_WAYS];
  double       square = 0.0;
  for (uint32_t w = 0U; w < SD_WAYS; w++)
  {
    const double hz = e->air[SD_A_FAR] / sqrt(e->frame[a + 1U][w][SD_F_FAR]);
    const double x = (TWO_PI * ((w == 0U) ? hz : fmin(hz, e->air[SD_A_DULL]))) / rate;
    pole[w] = x / (1.0 + x);
  }
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const double into = (double)e->into[i];
    double       felt[2] = {0.0, 0.0};
    e->ear_at++;
    for (uint32_t w = 0U; w < SD_WAYS; w++)
    {
      const double *from = e->frame[a][w];
      const double *to = e->frame[a + 1U][w];
      e->dull[w] += pole[w] * ((double)e->heard[w][e->from + i] - e->dull[w]);
      e->ears[w][e->ear_at % SD_EAR] = (float)(e->dull[w] * ((w == 0U) ? 1.0 : e->air[SD_A_FLOOR]));
      for (uint32_t k = 0U; k < 2U; k++)
      {
        const double back = SD_MIDDLE + (from[SD_F_LAG + k] + ((to[SD_F_LAG + k] - from[SD_F_LAG + k]) * into));
        const double treble = from[SD_F_SHADE + k] + ((to[SD_F_SHADE + k] - from[SD_F_SHADE + k]) * into);
        felt[k] += sd_shaded(e, k, w, back, treble);
      }
    }
    for (uint32_t k = 0U; k < 2U; k++)
    {
      const double y = sd_over_pair(e, e->lows[k][1], SD_DAMPED_2, sd_over_pair(e, e->lows[k][0], SD_DAMPED_1, felt[k]));
      const double loud = y * (gain + ((next - gain) * into));
      const double weighed = sd_weighed(e, e->weight[k], y);
      square += (0.5 * weighed) * weighed;
      out[(2U * i) + k] = (float)(loud / sqrt(1.0 + (loud * loud)));
    }
  }
  return square / (double)SD_STRETCH;
}
