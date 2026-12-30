/** sound_rows.c - a hub's stretch laid in rows off what its ends tell, and its strips' sums made pressure. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* A source's pressure a metre off by its strength: one over four pi of it. */
#define INV_FOUR_PI 0.07957747154594767
/* A slope by the two samples either side, its next ones' less: the first's share and theirs, over the step; a bend's by five. */
#define SD_NEXT   0.6666666666666666
#define SD_AFTER  0.08333333333333333
#define SD_BEND   1.3333333333333333
#define SD_MIDDLE 2.5
/* What blades displace has nothing to be heard over so many times their turn, more by the fourth power of what is left of the sound's speed where they
   have theirs, at the most this much of that; what there is, is its rounding differenced twice, 26 dB from 4 to 12 kHz ten metres off however slow
   they go: a hiss that came up as a rotor ran down. The slowest that is told of, rad/s. */
#define SD_DISPLACES 8.0
#define SD_QUICKEST  0.9
#define SD_CREEPS    1.0
/* The taps that lay a sample between two, by how far off it they stand. */
#define SD_TAP_1 0.5859375f
#define SD_TAP_2 (-0.09765625f)
#define SD_TAP_3 0.01171875f

/** `n` samples on the curve from `a` to `b` whose slopes there are `da` and `db`, over the stretch, `into` how far on each is. */
static void sd_curved(const float *restrict into, const double *of, float *restrict out, size_t n)
{
  const float from = (float)of[0];
  const float s1 = (float)of[2];
  const float s2 = (float)(((3.0 * (of[1] - of[0])) - (2.0 * of[2])) - of[3]);
  const float s3 = (float)((2.0 * (of[0] - of[1])) + (of[2] + of[3]));
  for (size_t i = 0U; i < n; i++)
  {
    const float x = into[i];
    out[i] = from + (x * (s1 + (x * (s2 + (x * s3)))));
  }
}

/** ... between the middle two of four `ends`, its slopes there their neighbours'. */
void sd_smooth(const float *restrict into, const double *ends, float *restrict out, size_t n)
{
  const double of[4] = {ends[1], ends[2], 0.5 * (ends[2] - ends[0]), 0.5 * (ends[3] - ends[1])};
  sd_curved(into, of, out, n);
}

/** A beat's turns `turn` as its wings' mass has them: slower by `slows` of its mean through a stroke's middle, where the mass goes
    fastest, and faster at the stroke's ends, their energy and the motor's one and the same twice a beat. */
static void sd_heaved(float slows, float *restrict turn)
{
  const float by = -slows / (2.0f * SD_TURN_RAD);
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    turn[i] += by * sd_sin_turn(2.0f * turn[i]);
  }
}

/** What the strips are told at every other sample off the turn and the distance: the turn's cosine and sine, one over the distance;
    the air edgewise over the turn's rate. */
static void sd_halved(sd_engine_t *e)
{
  const float *restrict turn = e->turn;
  const float *restrict far = e->far;
  const float *restrict omega = e->rows[SD_T_OMEGA];
  float *restrict       c = e->rows[SD_R_COS];
  float *restrict       s = e->rows[SD_R_SIN];
  float *restrict       near = e->rows[SD_R_NEAR];
  float *restrict       v1 = e->rows[SD_T_EDGE];
  float *restrict       v2 = e->rows[SD_T_EDGE + 1U];
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float t = turn[(2U * j) + 1U];
    const float u = t - floorf(t + 0.5f);
    c[j] = sd_cos_turn(u);
    s[j] = sd_sin_turn(u);
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float slow = 1.0f / omega[j];
    near[j] = 1.0f / far[(2U * j) + 1U];
    v1[j] *= slow;
    v2[j] *= slow;
  }
}

/** What hub `hub`'s blades are told by over the stretch from end `a` along way `way`, at every other sample: what goes smoothly through the
    ends before and after, what does not straight. */
static void sd_laid_rows(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub)
{
  const double *from = e->told[a][way][hub];
  const double *to = e->told[a + 1U][way][hub];
  for (uint32_t k = SD_T_WAY; k < SD_T_OMEGA; k++)
  {
    const double ends[4] = {e->told[a - 1U][way][hub][k], from[k], to[k], e->told[a + 2U][way][hub][k]};
    sd_smooth(e->half, ends, e->rows[k], SD_HALF);
  }
  for (uint32_t k = SD_T_OMEGA; k < SD_T_TONES; k++)
  {
    const float  first = (float)from[k];
    const float  on = (float)(to[k] - from[k]);
    const float *restrict half = e->half;
    float *restrict       row = e->rows[k];
    for (size_t j = 0U; j < SD_HALF; j++)
    {
      row[j] = first + (on * half[j]);
    }
  }
  sd_halved(e);
}

/** Hub `hub`'s stretch of `seconds` along way `way` from end `a`: its turn and its distance a sample a place on the curves their rates
    give - the doppler -, and what its blades are told by where it has any. The whole turns the turn is told past. */
double sd_rowed(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub, double seconds)
{
  const double *from = e->told[a][way][hub];
  const double *to = e->told[a + 1U][way][hub];
  const double  whole = floor(from[SD_T_TURN] / TWO_PI);
  const double  turns[4] = {(from[SD_T_TURN] / TWO_PI) - whole, (to[SD_T_TURN] / TWO_PI) - whole, (from[SD_T_RATE] * seconds) / TWO_PI,
                            (to[SD_T_RATE] * seconds) / TWO_PI};
  const double  goes[4] = {from[SD_T_FAR], to[SD_T_FAR], from[SD_T_GOING] * seconds, to[SD_T_GOING] * seconds};
  sd_curved(e->into, turns, e->turn, SD_STRETCH);
  sd_curved(e->into, goes, e->far, SD_STRETCH);
  if (e->laid[hub][SD_L_SLOWS] > 0.0)
  {
    sd_heaved((float)e->laid[hub][SD_L_SLOWS], e->turn);
  }
  if (e->laid[hub][SD_L_BLADES] > 0.0)
  {
    sd_laid_rows(e, a, way, hub);
  }
  return whole;
}

/** The strips' pressure at every other sample, `out`, off their sums: the load's change over the sound's speed, the near sum itself, the
    volume's second change (Farassat's formulation 1 on the ear's own clock), that through two poles, `share` a sample, that hold what they had in
    `eased`; `k` those three's scales. */
static void sd_pressure(const sd_sums_t *sums, float share, const float *restrict k, float *restrict eased, float *restrict out)
{
  const float *restrict load = sums->load;
  const float *restrict near = sums->near;
  const float *restrict volume = sums->volume;
  const float  k1 = k[0] * (float)SD_NEXT;
  const float  k2 = k[0] * (float)SD_AFTER;
  const float  kn = k[1];
  const float  v0 = k[2] * (float)SD_MIDDLE;
  const float  v1 = k[2] * (float)SD_BEND;
  const float  v2 = k[2] * (float)SD_AFTER;
  float        bend[SD_HALF];
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float slope = (k1 * (load[j + 3U] - load[j + 1U])) - (k2 * (load[j + 4U] - load[j]));
    bend[j] = ((v1 * (volume[j + 3U] + volume[j + 1U])) - (v2 * (volume[j + 4U] + volume[j]))) - (v0 * volume[j + 2U]);
    out[j] = slope + (kn * near[j + 2U]);
  }
  float y = eased[0];
  float z = eased[1];
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    y += share * (bend[j] - y);
    z += share * (y - z);
    out[j] += z;
  }
  eased[0] = y;
  eased[1] = z;
}

/** ... laid at every sample into `out`: at the odd ones as it is, between by six taps. */
static void sd_between(const float *restrict p, float *restrict out)
{
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    out[2U * j] += (SD_TAP_1 * (p[j + 2U] + p[j + 3U])) + ((SD_TAP_2 * (p[j + 1U] + p[j + 4U])) + (SD_TAP_3 * (p[j] + p[j + 5U])));
    out[(2U * j) + 1U] += p[j + 3U];
  }
}

/** The first `kept` of `row` made its last ones, a stretch on; as its first is, where nothing was before. */
static void sd_kept(float *row, size_t kept, bool first)
{
  if (first)
  {
    for (size_t k = 0U; k < kept; k++)
    {
      row[k] = row[kept];
    }
  }
}

/** The share a sample, `half` of them a second, of the poles that what the blades displace goes by at end `end` along way `way`. */
static float sd_displaced(const sd_engine_t *e, uint32_t end, uint32_t way, double half)
{
  double fastest = SD_CREEPS;
  for (uint32_t h = 0U; h < e->hubs; h++)
  {
    const double omega = e->told[end][way][h][SD_T_OMEGA];
    const double left = 1.0 - fmin(SD_QUICKEST, (omega * e->laid[h][SD_L_RADIUS]) / e->air[SD_A_C]);
    fastest = fmax(fastest, omega / ((left * left) * (left * left)));
  }
  const double x = (SD_DISPLACES * fastest) / half;
  return (float)(x / (1.0 + x));
}

/** The stretch's sums along way `way` from end `a`, `rate` samples a second, into what is heard along it, SD_SLOPE and SD_TAPS half samples late; the
    last of them kept for the next - a flight's `first` stretch as if it had stood at its first sample before: from none to a load
    in a sample was a crack of 130 dB. */
void sd_radiated(sd_engine_t *e, uint32_t a, uint32_t way, double rate, bool first)
{
  sd_sums_t   *sums = &e->sums[way];
  float       *smooth = e->smooth[way];
  const double half = 0.5 * rate;
  const float  k[3] = {(float)((INV_FOUR_PI / e->air[SD_A_C]) * half), (float)INV_FOUR_PI, (float)((INV_FOUR_PI * half) * half)};
  sd_kept(sums->load, SD_SLOPE, first);
  sd_kept(sums->near, SD_SLOPE, first);
  sd_kept(sums->volume, SD_SLOPE, first);
  sd_pressure(sums, sd_displaced(e, a, way, half), k, e->displaced[way], &smooth[SD_TAPS]);
  sd_kept(smooth, SD_TAPS, first);
  sd_between(smooth, &e->pressed[way][e->from]);
  (void)memcpy(sums->load, &sums->load[SD_HALF], SD_SLOPE * sizeof(float));
  (void)memcpy(sums->near, &sums->near[SD_HALF], SD_SLOPE * sizeof(float));
  (void)memcpy(sums->volume, &sums->volume[SD_HALF], SD_SLOPE * sizeof(float));
  (void)memcpy(smooth, &smooth[SD_HALF], SD_TAPS * sizeof(float));
}
