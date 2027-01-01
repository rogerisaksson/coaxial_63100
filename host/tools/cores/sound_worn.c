/** sound_worn.c - a drive heard turn after turn, no tooth of it like the next. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define ONE_PI 3.141592653589793
#define TWO_PI 6.283185307179586
/* A line told: its sound, its cycles in all the turns laid, how loud, where it begins. */
#define SD_OF_LINE 4U
/* What rolls told: its rms, and the shares a place of the poles under it and over it. */
#define SD_OF_ROLL 3U
/* A beat of the frame's told: its Hz, one over its Q, how loud. */
#define SD_OF_RING 3U
#define SD_ROUGH   1664525U
#define SD_BARE    1e-30

/** A `line` laid round: a wave turned on a place at a time. */
static void sd_lined(sd_worn_t *w, const double *line)
{
  const uint32_t in = (uint32_t)line[0] % SD_WEARS;
  const double   on = (TWO_PI * line[1]) / (double)SD_WORN;
  const double   c = lm_cos_near(on);
  const double   s = lm_sin_near(on);
  double         x = line[2] * lm_cos_near(TWO_PI * line[3]);
  double         y = line[2] * lm_sin_near(TWO_PI * line[3]);
  for (uint32_t n = 0U; n < SD_WORN; n++)
  {
    const double was = x;
    w->laid[n][in] += (float)x;
    x = (was * c) - (y * s);
    y = (was * s) + (y * c);
  }
}

/** How rough the place `n` is, one either way: the same each time round. */
static double sd_rough(uint32_t in, uint32_t n)
{
  uint32_t x = (SD_ROUGH + in) * ((n * 2U) + 1U);
  x ^= x >> 15U;
  x *= 2246822519U;
  x ^= x >> 13U;
  x *= 3266489917U;
  x ^= x >> 16U;
  return ((double)x * (double)SD_A_WORD * 2.0) - 1.0;
}

/** What is rough at the next place through three poles over it and one under. */
static double sd_waved(double *stands, const double *roll, double rough)
{
  stands[0] += roll[2] * (rough - stands[0]);
  stands[1] += roll[2] * (stands[0] - stands[1]);
  stands[2] += roll[2] * (stands[1] - stands[2]);
  stands[3] += roll[1] * (stands[2] - stands[3]);
  return stands[2] - stands[3];
}

/** What rolls laid round: twice, for its end to go on into its beginning. */
static void sd_rolled(sd_worn_t *w, uint32_t in, const double *roll)
{
  double stands[4] = {0.0, 0.0, 0.0, 0.0};
  double square = SD_BARE;
  for (uint32_t n = 0U; n < SD_WORN; n++)
  {
    (void)sd_waved(stands, roll, sd_rough(in, n));
  }
  for (uint32_t n = 0U; n < SD_WORN; n++)
  {
    const double y = sd_waved(stands, roll, sd_rough(in, n));
    w->round[n] = (float)y;
    square += y * y;
  }
  const float loud = (float)(roll[0] / sqrt(square / (double)SD_WORN));
  for (uint32_t n = 0U; n < SD_WORN; n++)
  {
    w->laid[n][in] += loud * w->round[n];
  }
}

/** A drive laid: what comes round in `turns` of its hub (tools.cores.sound_worn). */
void sd_wears(sd_engine_t *e, double turns, const double *lines, uint32_t many, const double *rolls, const double *rings)
{
  sd_worn_t *w = &e->worn;
  (void)memset(w, 0, sizeof(*w));
  for (uint32_t k = 0U; k < many; k++)
  {
    sd_lined(w, &lines[k * SD_OF_LINE]);
  }
  for (uint32_t in = 0U; in < SD_WEARS; in++)
  {
    sd_rolled(w, in, &rolls[in * SD_OF_ROLL]);
  }
  (void)memcpy(w->laid[SD_WORN], w->laid[0], sizeof(w->laid[0]));
  w->turns = turns;
  w->plain = (float)rings[0];
  for (uint32_t m = 0U; m < SD_RINGING; m++)
  {
    const double *ring = &rings[1U + (m * SD_OF_RING)];
    const double  turn = lm_tan_near((ONE_PI * ring[0]) / e->air[SD_A_RATE]);
    w->turn[m] = (float)turn;
    w->part[m] = (float)(1.0 / (1.0 + (turn * (turn + ring[1]))));
    w->loud[m] = (float)(ring[1] * ring[2]);
  }
}

/** Hub `hub`'s stretch of it, past its `whole` turns; each hub's begins elsewhere. */
void sd_worn(sd_engine_t *e, uint32_t hub, double whole)
{
  sd_worn_t            *w = &e->worn;
  const double          of = (whole / w->turns) + ((double)hub / (double)SD_HUBS);
  const double          at = (of - floor(of)) * (double)SD_WORN;
  const uint32_t        from = (uint32_t)at;
  const float           part = (float)(at - (double)from);
  const float           each = (float)((double)SD_WORN / w->turns);
  const float           strays = (float)(1.0 / e->laid[hub][SD_L_ORDERS]);
  const float *restrict turn = e->turn;
  float *restrict       pulls = e->swung[0];
  uint32_t              place[SD_STRETCH];
  float                 past[SD_STRETCH];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float x = part + (each * turn[i]);
    const float down = floorf(x);
    past[i] = x - down;
    place[i] = (from + (uint32_t)(int32_t)down) % SD_WORN;
  }
  for (uint32_t in = 0U; in < SD_WEARS; in++)
  {
    float *restrict heard = w->heard[in];
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      const float a = w->laid[place[i]][in];
      heard[i] = a + ((w->laid[place[i] + 1U][in] - a) * past[i]);
    }
  }
  const float *restrict swings = w->heard[SD_Y_SWINGS];
  const float *restrict off = w->heard[SD_Y_STRAYS];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    pulls[i] *= 1.0f + swings[i];
    w->strayed[i] = turn[i] + (strays * off[i]);
  }
}

/** What of the drives shakes their frame this stretch along way `way`, as that rings of it. */
void sd_resounds(sd_engine_t *e, uint32_t way)
{
  sd_worn_t            *w = &e->worn;
  const float *restrict in = w->driven[way];
  float *restrict       out = &e->pressed[way][e->from];
  float *restrict       low1 = w->held1[way];
  float *restrict       low2 = w->held2[way];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float x = in[i];
    float       rung[SD_RINGING];
    for (size_t m = 0U; m < SD_RINGING; m++)
    {
      const float v1 = (low1[m] + (w->turn[m] * (x - low2[m]))) * w->part[m];
      const float v2 = low2[m] + (w->turn[m] * v1);
      low1[m] = (2.0f * v1) - low1[m];
      low2[m] = (2.0f * v2) - low2[m];
      rung[m] = w->loud[m] * v1;
    }
    const float one = (rung[0] - rung[1]) + (rung[2] - rung[3]); /* a beat against the next: none puts one out */
    const float two = (rung[4] - rung[5]) + (rung[6] - rung[7]);
    out[i] += (w->plain * x) + (one + two);
  }
}
