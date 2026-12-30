/** sound_skin.c - a beating wing's skin: a film that snaps over as each stroke begins, and rings as a slack drum on its spar. */
#include "sound.h"

#include <math.h>

#include "sound_libm.h"

#define ONE_PI 3.141592653589793
/* The film's beats over its first, held along its spar and at its ribs, and its spar's own, the last; one over the Q of each - the air on either side of so
   light a thing -, and how much of a snap each has. */
static const double sd_drums[SD_FORKS] = {1.0, 1.59, 2.3, 0.45};
static const double sd_dulls[SD_FORKS] = {0.22, 0.25, 0.3, 0.12};
static const float  sd_rattled[SD_FORKS] = {1.0f, 0.6f, 0.4f, 0.8f};
/* The air turns the film over at this share of a stroke's most speed, within so much of that; what a pulse of that shape is at the most, over one. No
   two snaps are as hard: by the air's own unrest, so many times. */
#define SD_OVER_AT 0.35f
#define SD_OVER_IN 0.12f
#define SD_CREST   3.0792014f
#define SD_VARIES  0.35f

/** What the skin of the wing of `lane` adds to its load along way `way`, a share of its mean: at every other sample into `out`. Once a stroke it is thrown
    over to the other side, and stopped there. */
void sd_skinned(sd_engine_t *e, uint32_t hub, uint32_t way, uint32_t lane, float *restrict out)
{
  const double         *laid = e->laid[hub];
  const double          rate = 0.5 * e->air[SD_A_RATE];
  const double          uneven = (((lane - e->lane[hub]) % 2U) == 0U) ? laid[SD_L_UNEVEN] : -laid[SD_L_UNEVEN];
  const float           hard = (float)laid[SD_L_SNAPS];
  const float *restrict c = e->rows[SD_R_COS];
  const float *restrict s = e->rows[SD_R_SIN];
  const float *restrict buffets = e->unrest.buffets;
  float *restrict       held1 = e->forks[way][lane][0];
  float *restrict       held2 = e->forks[way][lane][1];
  float                 turn[SD_FORKS];
  float                 damp[SD_FORKS];
  float                 part[SD_FORKS];
  for (uint32_t n = 0U; n < SD_FORKS; n++)
  {
    const double at = lm_tan_near((ONE_PI * ((laid[SD_L_SKIN] * sd_drums[n]) * (1.0 + uneven))) / rate);
    turn[n] = (float)at;
    damp[n] = (float)sd_dulls[n];
    part[n] = (float)(1.0 / (1.0 + (at * (at + sd_dulls[n]))));
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float way_up = copysignf(1.0f, c[j]);
    const float u = (fabsf(c[j]) - SD_OVER_AT) / SD_OVER_IN;
    const float round = 1.0f + (u * u);
    const float begins = fminf(1.0f, fmaxf(0.0f, -(way_up * s[j]) * 4.0f));
    out[j] = (((hard * way_up) * begins) * ((SD_CREST * u) / (round * round))) * fmaxf(0.0f, 1.0f + (SD_VARIES * buffets[j]));
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    float sum = 0.0f;
    for (size_t n = 0U; n < SD_FORKS; n++)
    {
      const float over = ((out[j] - ((damp[n] + turn[n]) * held1[n])) - held2[n]) * part[n];
      const float band = held1[n] + (turn[n] * over);
      const float under = held2[n] + (turn[n] * band);
      held1[n] = band + (turn[n] * over);
      held2[n] = under + (turn[n] * band);
      sum += sd_rattled[n] * band;
    }
    out[j] += sum;
  }
}
