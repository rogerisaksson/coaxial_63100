/** sound_unrest.c - what in a craft's air is never even: its noises' bursts, the eddies its blades cut, the air its sound comes through. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* A uniform word's over the half of its span at an rms of one. */
#define SD_EVENLY 8.0654896e-10f
/* The slowest of the scales, Hz, each twice as fast as the one before: a swing in some seconds, and a stretch's own half rate. */
#define SD_SLOWEST_HZ 0.7
/* The eddies a disc's blades cut stand in it as long as its wash takes to carry one through: about so fast they turn over, Hz. Eddy by eddy
   round the disc, by Kolmogorov's law of how much each size has, its number to -5/6; less of a blade is in a smaller one, by a root of that; and a
   blade answers a shorter gust with less, by another's root (Sears). */
#define SD_STANDS_HZ 2.5
#define SD_SIZED     (-1.5833333333333333)
/* What of a blade's unrest is the disc's own standing eddies, met again by the blade after it, its square; the rest is that blade's. */
#define SD_MET_AGAIN 0.65
/* How much of that the wind at an ear has - a head stands in its own still air - and a tree's needles, thousands that each have their own; of the three
   slowest, under 4 Hz, so much of that yet: stands of trees recorded swell by 0.02 to 0.1 of their power an octave there and 0.05 to 0.2 over it. Laid
   as patches that hung still and let go, they crackled. */
#define SD_CALMER 0.4f
#define SD_SOUGHS 0.45f
#define SD_SLOWLY 3U
#define SD_SLOWER_BY 0.5f
/* The scales the air on a way swings by: the slowest of them, from somebody's height of it carried past at a walk. */
#define SD_WAFTS 5U
#define SD_PAST_HZ 8.0
/* ... each one's share of that: one over their root. */
#define SD_WAFTED 0.4472136f

/** A number no one foresees, one's rms: `dice` thrown on. */
static inline float sd_thrown(uint32_t *dice)
{
  uint32_t x = *dice;
  x ^= x << 13U;
  x ^= x >> 17U;
  x ^= x << 5U;
  *dice = x;
  return (float)(int32_t)x * SD_EVENLY;
}

/** What is left of a swing of `hz` a stretch on. */
static float sd_left_of(const sd_engine_t *e, double hz)
{
  return (float)wbc_exp(-((TWO_PI * hz) * (double)SD_STRETCH) / e->air[SD_A_RATE]);
}

/** The unrest laid: how fast each scale turns over, how much of the eddies each size has; its dice, by the engine's own `seed`. */
void sd_unrested(sd_engine_t *e, uint32_t seed)
{
  sd_unrest_t *u = &e->unrest;
  double       square = 0.0;
  for (uint32_t k = 0U; k < SD_SCALES; k++)
  {
    u->keeps[k] = sd_left_of(e, SD_SLOWEST_HZ * (double)(1U << k));
    u->takes[k] = sqrtf(1.0f - (u->keeps[k] * u->keeps[k]));
  }
  for (uint32_t m = 0U; m < SD_EDDIES; m++)
  {
    const double part = wbc_power((double)m + 1.0, SD_SIZED);
    u->sized[m] = (float)part;
    square += part * part;
  }
  for (uint32_t m = 0U; m < SD_EDDIES; m++)
  {
    u->sized[m] *= (float)(1.0 / sqrt(square));
  }
  u->past = 1.0f - sd_left_of(e, SD_PAST_HZ);
  u->stands = sd_left_of(e, SD_STANDS_HZ);
  u->stands_on = sqrtf(1.0f - (u->stands * u->stands));
  u->own = (float)sqrt(1.0 - SD_MET_AGAIN);
  u->again = (float)sqrt(SD_MET_AGAIN);
  u->dice = ((seed + SD_LANES) * 2654435761U) | 1U;
  for (uint32_t k = 0U; k < SD_LANES; k++)
  {
    u->burst[0][k] = 1.0f;
    u->burst[1][k] = 1.0f;
  }
}

/** Each lane's bursts a stretch on: what of its noise comes now, by swings an octave apart that each have as much of its power's logarithm - an
    eddy breaks into eddies, and each has its share of the one before (Kolmogorov and Obukhov, 1962) -, its power's mean one. */
static void sd_burst(sd_engine_t *e)
{
  sd_unrest_t *u = &e->unrest;
  const float  whole = (float)e->air[SD_A_BURSTS];
  (void)memcpy(u->burst[0], u->burst[1], sizeof(u->burst[0]));
  for (uint32_t k = 0U; k < e->lanes; k++)
  {
    const bool  about = e->field.there && (k >= e->field.lane);
    const bool  tree = about && (k < (e->field.lane + SD_LEAVES));
    const float each = whole * (tree ? SD_SOUGHS : (about ? SD_CALMER : 1.0f));
    const float slowly = tree ? SD_SLOWER_BY : 1.0f;
    float       swung = 0.0f;
    float       square = 0.0f;
    for (uint32_t s = 0U; s < SD_SCALES; s++)
    {
      const float has = (s < SD_SLOWLY) ? slowly : 1.0f;
      u->swings[s][k] = (u->keeps[s] * u->swings[s][k]) + (u->takes[s] * sd_thrown(&u->dice));
      swung += has * u->swings[s][k];
      square += has * has;
    }
    u->burst[1][k] = (float)wbc_exp((double)((each * swung) - ((square * each) * each)));
  }
}

/** The eddies that stand in each hub's disc a stretch on. */
static void sd_stood_by(sd_engine_t *e)
{
  sd_unrest_t *u = &e->unrest;
  (void)memcpy(u->eddy[0], u->eddy[1], sizeof(u->eddy[0]));
  for (uint32_t h = 0U; h < e->hubs; h++)
  {
    for (uint32_t m = 0U; m < (2U * SD_EDDIES); m++)
    {
      u->eddy[1][h][m] = (u->stands * u->eddy[1][h][m]) + ((u->stands_on * u->sized[m % SD_EDDIES]) * sd_thrown(&u->dice));
    }
  }
}

/** A stretch's unrest: the noises' bursts, the discs' eddies. */
void sd_stirred(sd_engine_t *e)
{
  sd_burst(e);
  sd_stood_by(e);
}

/** What the unrest adds to blade `b`'s load, a share of it, at every other sample of the stretch: the eddies of its disc by where round that it
    is - the blade after it meets the same -, and its own `lane`'s. */
void sd_buffeted(sd_engine_t *e, uint32_t hub, uint32_t lane)
{
  sd_unrest_t          *u = &e->unrest;
  const float *restrict c = e->blade_c;
  const float *restrict s = e->blade_s;
  const float *restrict into = e->half;
  float *restrict       out = u->buffets;
  const bool            beats = e->laid[hub][SD_L_BEAT] > 0.0; /* a beating wing goes round nothing: what it meets is its own */
  const float           own = beats ? 1.0f : u->own;
  const float           again = beats ? 0.0f : u->again;
  float                 cos_m[SD_HALF];
  float                 sin_m[SD_HALF];
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    out[j] = own * e->gusts[(2U * j) + 1U][lane];
    cos_m[j] = c[j];
    sin_m[j] = s[j];
  }
  for (uint32_t m = 0U; m < SD_EDDIES; m++)
  {
    const float a = again * u->eddy[0][hub][m];
    const float a_on = again * (u->eddy[1][hub][m] - u->eddy[0][hub][m]);
    const float b = again * u->eddy[0][hub][SD_EDDIES + m];
    const float b_on = again * (u->eddy[1][hub][SD_EDDIES + m] - u->eddy[0][hub][SD_EDDIES + m]);
    for (size_t j = 0U; j < SD_HALF; j++)
    {
      const float x = cos_m[j];
      const float y = sin_m[j];
      out[j] += ((a + (a_on * into[j])) * x) + ((b + (b_on * into[j])) * y);
      cos_m[j] = (x * c[j]) - (y * s[j]);
      sin_m[j] = (y * c[j]) + (x * s[j]);
    }
  }
}

/** The air on way `w` swung on to the next end: how much longer it makes the way, m, for a root of its metres, one's rms, and how fast that goes, a
    second; and how much of its treble it lets through, as far one way as the other. Eddies large enough to bend a way go past it no faster than
    SD_PAST_HZ: smoothed by two poles there. Swung on by leaps 400 times a second, the way had a standing helicopter's blades hiss at 30 dB(A). */
void sd_wafted(sd_engine_t *e, uint32_t end, uint32_t w)
{
  sd_unrest_t       *u = &e->unrest;
  float              strays = 0.0f;
  float              treble = 0.0f;
  for (uint32_t k = 0U; k < SD_WAFTS; k++)
  {
    float *way = u->wafts[w][k];
    way[0] = (u->keeps[k] * way[0]) + (u->takes[k] * sd_thrown(&u->dice));
    way[1] = (u->keeps[k] * way[1]) + (u->takes[k] * sd_thrown(&u->dice));
    strays += SD_WAFTED * way[0];
    treble += SD_WAFTED * way[1];
  }
  float *eased = u->eased[w];
  eased[0] += u->past * (strays - eased[0]);
  eased[1] += u->past * (eased[0] - eased[1]);
  eased[2] += u->past * (treble - eased[2]);
  eased[3] += u->past * (eased[2] - eased[3]);
  u->strays[end][w] = eased[1];
  u->straying[end][w] = (u->past * (eased[0] - eased[1])) * (float)(e->air[SD_A_RATE] / (double)SD_STRETCH);
  u->treble[end][w] = eased[3];
}
