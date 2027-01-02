/** sound_rolled.c - a craft's wheels as they roll: each by its own measures, all of them into its hollow body. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* How soon a wheel goes round as fast as its craft goes, and how soon its loudness follows what it bears, a share a stretch. */
#define SD_SPINS   0.03f
#define SD_FOLLOWS 0.08f
/* No two wheels are as large, a share either way; all of them as at first after so many turns. */
#define SD_UNLIKE 0.015f
#define SD_TURNED 64.0
/* How loud a wheel rolls, by what a slide is. So little of it is none, Pa. */
#define SD_ROLLS   140.0f
#define SD_NO_ROLL 1e-5f
/* A landing's blow: so many stones by a fall's Pa, through a tyre's and its leg's two poles, Hz; how much its wheels scrub till they go round, by that, and how long they do, s. */
#define SD_STRUCK    72.0f
#define SD_STRUCK_HZ 350.0
#define SD_SCRUBS    0.012f
#define SD_SCRUBS_S  0.007
/* A word of the dice, its low half, and that one's share of a half of its span. */
#define SD_LOW_WORD 0xFFFFU
#define SD_A_LOW    3.0517578e-5f
/* How many of its body's beats its craft's loose things ring as well. */
#define SD_LOOSE_TOO 2U

/** A share no one foresees, one either way: `dice` thrown on. */
static float sd_thrown(uint32_t *dice)
{
  uint32_t x = *dice;
  x ^= x << 13U;
  x ^= x >> 17U;
  x ^= x << 5U;
  *dice = x;
  return (float)(int32_t)x * (2.0f * SD_A_WORD);
}

/** A wave at so many `turns`. */
static float sd_waved(float turns)
{
  return sd_cos_turn(turns - floorf(turns + 0.5f));
}

/** The craft's gear as it is told, SD_GEAR doubles. */
void sd_wheeled(sd_engine_t *e, const double *gear)
{
  sd_gear_t    *g = &e->gear;
  const double *ground = &gear[SD_WHEELS * SD_OF_WHEEL];
  const double *body = &ground[SD_OF_ROAD];
  (void)memset(g, 0, sizeof(*g));
  g->dice = e->unrest.dice ^ 2U;
  for (uint32_t w = 0U; w < SD_WHEELS; w++)
  {
    const double *own = &gear[w * SD_OF_WHEEL];
    g->turns[w] = (float)own[0] * (1.0f + (SD_UNLIKE * sd_thrown(&g->dice)));
    g->soft[w] = (float)own[1];
    g->oddly[w] = (float)own[2];
    g->rolls[w] = SD_ROLLS * (float)own[3];
    g->turned[w] = (double)sd_thrown(&g->dice);
  }
  for (uint32_t k = 0U; k < SD_OF_ROAD; k++)
  {
    g->road[k] = (float)ground[k];
  }
  for (uint32_t k = 0U; k < SD_BODIED; k++)
  {
    g->rings[k][0] = body[3U * k];
    g->rings[k][1] = body[(3U * k) + 1U];
    g->bodied[k] = (float)body[(3U * k) + 2U];
  }
  (void)memcpy(&e->laid[0][SD_L_RINGS], g->rings, SD_LOOSE_TOO * sizeof(g->rings[0]));
}

/** Wheel `w` a stretch on, `on` m a sample, toward so `loud`, into what strikes its craft's body: the stones it goes over and what is finer beside them. */
static void sd_wheel(sd_gear_t *g, uint32_t w, float on, float loud, float *restrict struck)
{
  const float *road = g->road;
  const float  was = g->loud[w];
  const float  goes = (SD_FOLLOWS * (loud - was)) / (float)SD_STRETCH;
  const float  soft = (float)(1.0 - wbc_exp(-((TWO_PI * (double)g->soft[w]) * (double)on)));
  const float  grain = (float)(1.0 - wbc_exp(-((TWO_PI * (double)road[SD_W_GRAIN]) * (double)on)));
  const float  comes = (on > 0.0f) ? ((road[SD_W_HUGS] * road[SD_W_APART]) / on) : 0.0f; /* off the ground it meets none */
  const float  each = g->spins[w] / (float)SD_STRETCH;
  const float  from = (float)g->turned[w];
  const float  oddly = g->oddly[w];
  float        left = g->stone[w];
  float        one = g->bump[0][w];
  float        two = g->bump[1][w];
  float        fine = g->fine[w];
  uint32_t     x = g->dice;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    const float high = ((float)(x & SD_LOW_WORD) * SD_A_LOW) - 1.0f;
    const float far = ((float)(x >> 16U) * SD_A_LOW) - 1.0f;
    const bool  met = left <= on;
    left = met ? (road[SD_W_APART] * (1.0f + (road[SD_W_STREWN] * far))) : (left - on);
    one += soft * ((met ? (1.0f + (oddly * high)) : 0.0f) - one);
    two += soft * (one - two);
    fine += grain * (((float)(int32_t)x * (2.0f * SD_A_WORD)) - fine);
    const float turn = from + (each * (float)i);
    const float sways = (1.0f + (road[SD_W_OUT] * sd_waved(turn))) + (road[SD_W_TWICE] * sd_waved(2.0f * turn));
    const float heard = (was + (goes * (float)i)) * fmaxf(0.0f, sways);
    const float hiss = (road[SD_W_FINER] * fine) * fmaxf(0.0f, (1.0f - road[SD_W_HUGS]) + (comes * two));
    struck[i] += heard * (two + hiss);
  }
  g->dice = x;
  g->stone[w] = left;
  g->bump[0][w] = one;
  g->bump[1][w] = two;
  g->fine[w] = fine;
  g->loud[w] = was + (SD_FOLLOWS * (loud - was));
  g->loud[w] = (g->loud[w] > SD_NO_ROLL) ? g->loud[w] : 0.0f;
  g->turned[w] += (double)g->spins[w];
  g->turned[w] -= (g->turned[w] < SD_TURNED) ? 0.0 : SD_TURNED;
}

/** A blow `hard` that comes through the wheels now, that slip by `slips` of their way till they go round, and what is left of the last. */
static void sd_blown(sd_engine_t *e, float hard, float slips, float *restrict struck)
{
  sd_gear_t  *g = &e->gear;
  const float soft = (float)(1.0 - wbc_exp(-(TWO_PI * SD_STRUCK_HZ) / e->air[SD_A_RATE]));
  const float lasts = (float)wbc_exp(-1.0 / (SD_SCRUBS_S * e->air[SD_A_RATE]));
  float       one = g->blow[0] + (soft * hard);
  float       two = g->blow[1];
  float       scrubs = g->blow[2] + ((SD_SCRUBS * slips) * hard);
  uint32_t    x = g->dice;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    two += soft * (one - two);
    one -= soft * one;
    scrubs *= lasts;
    struck[i] += two + (scrubs * ((float)(int32_t)x * (2.0f * SD_A_WORD)));
  }
  g->dice = x;
  g->blow[0] = one;
  g->blow[1] = two;
  g->blow[2] = scrubs;
}

/** What the wheels strike over a stretch into every beat of their craft's body. */
static void sd_embodied(sd_engine_t *e, const float *restrict struck)
{
  const sd_gear_t  *g = &e->gear;
  const sd_knock_t *n = &e->field.knock;
  for (uint32_t k = 0U; k < SD_BODIED; k++)
  {
    const uint32_t beat = SD_GRAINED + ((k < SD_LOOSE_TOO) ? k : ((SD_SHELLS + k) - SD_LOOSE_TOO));
    const float    takes = (g->bodied[k] * n->turn[beat]) * n->part[beat];
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      e->field.loose.blows[i][beat] += takes * struck[i];
    }
  }
}

/** The wheels a stretch on, those on the ground a bit each of `down`, `on` m a sample and as `loud` all of them, and what `falls` on them, Pa; whether any is heard. */
bool sd_rolled(sd_engine_t *e, uint32_t down, float on, float loud, float falls)
{
  sd_gear_t *g = &e->gear;
  float      struck[SD_STRETCH] = {0.0f};
  float      slips = 0.0f;
  bool       any = false;
  for (uint32_t w = 0U; w < SD_WHEELS; w++)
  {
    const bool  rolls = ((down >> w) & 1U) != 0U;
    const float to = rolls ? (loud * g->rolls[w]) : 0.0f;
    const bool  heard = (to + g->loud[w]) > 0.0f;
    const float goes = (g->turns[w] * on) * (float)SD_STRETCH;
    slips = (rolls && (goes > 0.0f)) ? fmaxf(slips, 1.0f - (g->spins[w] / goes)) : slips;
    g->spins[w] += rolls ? (SD_SPINS * (goes - g->spins[w])) : 0.0f;
    if (heard)
    {
      sd_wheel(g, w, on, to, struck);
    }
    any = any || heard;
  }
  any = any || (falls > 0.0f);
  if (any)
  {
    sd_blown(e, SD_STRUCK * falls, slips, struck);
    sd_embodied(e, struck);
  }
  return any;
}
