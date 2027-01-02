/** sound_struck.c - what a craft's limbs strike. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define ONE_PI 3.141592653589793
#define TWO_PI 6.283185307179586

/** What is struck laid by its numbers `ground` (SD_GROUND): each sole's beat, then the boards'. */
void sd_grounded(sd_engine_t *e, const double *ground)
{
  sd_ground_t *g = &e->ground;
  const double rate = e->air[SD_A_RATE];
  for (uint32_t of = 0U; of < ((1U + SD_BEATS) * SD_LIMBS); of++)
  {
    const uint32_t b = of / SD_LIMBS;
    const uint32_t k = of % SD_LIMBS;
    const double  *sole = &ground[SD_G_SOLES + (2U * k)];
    const double   hz = (b == 0U) ? sole[0] : ((ground[SD_G_BOARD] * (double)b) * (double)b);
    const double   turn = lm_tan_near((ONE_PI * hz) / rate);
    const double   damp = (b == 0U) ? sole[1] : ground[SD_G_RINGS];
    g->turn[b][k] = (float)turn;
    g->damp[b][k] = (float)damp;
    g->part[b][k] = (float)(1.0 / (1.0 + (turn * (turn + damp))));
  }
  for (uint32_t k = 0U; k < SD_LIMBS; k++)
  {
    const double beat = TWO_PI * ground[SD_G_SOLES + (2U * k)];
    g->tread[k] = (float)((ground[SD_G_TREAD] * beat) * sqrt(beat));
  }
  g->loud = (float)ground[SD_G_LOUD];
  g->there = ground[SD_G_LOUD] > 0.0;
  e->strikes[0] = g->there; /* what lies on the floor comes one way alone */
}

/** Every limb as if it had borne what it bears at the block's first sample for long. */
void sd_rested(sd_engine_t *e)
{
  sd_ground_t *g = &e->ground;
  (void)memset(g->held1, 0, sizeof(g->held1));
  for (uint32_t b = 0U; b <= SD_BEATS; b++)
  {
    (void)memcpy(g->held2[b], e->borne[0], sizeof(g->held2[b]));
  }
  (void)memset(e->struck, 0, sizeof(e->struck));
}

/** How much each beat of the boards has of each limb. */
static void sd_under(sd_engine_t *e)
{
  sd_ground_t  *g = &e->ground;
  const double *limb = &e->states[e->heard_row][SD_LIMB];
  for (uint32_t k = 0U; k < SD_LIMBS; k++)
  {
    const double hard = limb[k * SD_OF_LIMB];
    const double along = limb[(k * SD_OF_LIMB) + 1U];
    for (uint32_t b = 0U; b < SD_BEATS; b++)
    {
      const uint32_t beat = b + 1U;
      const double   times = (double)beat;
      g->under[b][k] = (float)((hard / times) * (double)sd_sin_turn((float)((0.5 * times) * along)));
    }
    g->hisses[k] = (float)hard * g->tread[k];
  }
}

/** One of the sole's or the boards' beats a sample on under `x`, a limb a lane. */
static inline void sd_beaten_on(sd_ground_t *g, uint32_t b, const float *restrict x, float *restrict low, float *restrict goes, float *restrict high)
{
  const float *restrict turn = g->turn[b];
  const float *restrict damp = g->damp[b];
  const float *restrict part = g->part[b];
  float *restrict       held1 = g->held1[b];
  float *restrict       held2 = g->held2[b];
  for (size_t k = 0U; k < SD_LIMBS; k++)
  {
    const float over = ((x[k] - ((damp[k] + turn[k]) * held1[k])) - held2[k]) * part[k];
    const float band = held1[k] + (turn[k] * over);
    const float under = held2[k] + (turn[k] * band);
    held1[k] = band + (turn[k] * over);
    held2[k] = under + (turn[k] * band);
    low[k] = under;
    goes[k] = band;
    high[k] = over;
  }
}

/** A stretch of what the limbs strike, as it is heard a metre off, into its ring. */
void sd_struck(sd_engine_t *e)
{
  sd_ground_t   *g = &e->ground;
  const uint32_t lane = (e->body + SD_BODY) - 1U;
  if ((e->begun == 0U) && (e->from == 0U))
  {
    sd_rested(e);
  }
  sd_under(e);
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    float given[SD_LIMBS];
    float low[SD_LIMBS];
    float goes[SD_LIMBS];
    float high[SD_LIMBS];
    float heard = 0.0f;
    float hiss = 0.0f;
    sd_beaten_on(g, 0U, e->borne[e->from + i], given, goes, high);
    for (size_t k = 0U; k < SD_LIMBS; k++)
    {
      const float pressed = fmaxf(goes[k], 0.0f);
      hiss += (g->hisses[k] * pressed) * sqrtf(pressed);
    }
    for (uint32_t b = 0U; b < SD_BEATS; b++)
    {
      sd_beaten_on(g, b + 1U, given, low, goes, high);
      for (size_t k = 0U; k < SD_LIMBS; k++)
      {
        heard += g->under[b][k] * high[k];
      }
    }
    e->struck[(e->at + (uint32_t)i) % SD_RING] = (g->loud * heard) + (hiss * e->noise[i][lane]);
  }
}
