/** sound_noise.c - a craft's noise lanes: white noise coloured a lane, heard as late as its way is long. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* White noise of one's rms: a uniform word's over the half of its span. */
#define SD_WHITE 8.0654896e-10f
/* A hump's bounds: the least heard, Hz, and the most, of the samples a second; how many of them are laid an octave (SD_HUMPS). */
#define SD_HUMP_LEAST 20.0
#define SD_HUMP_MOST  0.3
#define SD_AN_OCTAVE  5.0
/* A gust's speed by how much louder it has a wind, a power: a rod's noise goes by its cube. */
#define SD_GUSTS_BY 0.3333333333333333
/* The most a pole stands at, of the samples a second. */
#define SD_POLE_MOST 0.45
/* What a lane remembers of its noise: its two poles and its resonance's two; its loudness's sum doubled so often: 2^20 samples, past
   the slowest pole's. */
#define SD_KEEPS   4U
#define SD_DOUBLED 20U
/* One over the rms of a noise and its cube together, of one's rms. */
#define SD_PAPER   0.213f
/* The least a lane's square is told as: a hub not there has none. */
#define SD_NONE 1e-30

/** A pole's share a sample at `hz` of `rate`. */
static float sd_pole(double hz, double rate)
{
  const double x = (TWO_PI * hz) / rate;
  return (float)(x / (1.0 + x));
}

/** One lane's filter at a hump, each pole a trapezoid's - a step's own flattened out over 4 kHz, 5 dB too bright -: its poles' shares a
    sample, its resonance's turn, one over that one's whole and how much of it is heard. */
typedef struct
{
  double over;
  double under;
  double turn;
  double part;
  double peak;
} sd_filter_t;

static double sd_shared(double hz, double rate)
{
  const double turn = lm_tan_near((0.5 * TWO_PI) * fmin(hz / rate, SD_POLE_MOST));
  return turn / (1.0 + turn);
}

static sd_filter_t sd_filter(const double *colour, double hump, double rate)
{
  const double turn = lm_tan_near(((0.5 * TWO_PI) * hump) / rate);
  sd_filter_t  f;
  f.over = sd_shared(colour[SD_C_OVER] * hump, rate);
  f.under = sd_shared(colour[SD_C_UNDER] * hump, rate);
  f.turn = turn;
  f.part = 1.0 / (1.0 + (turn * (turn + colour[SD_C_DAMP])));
  f.peak = colour[SD_C_PEAK] * colour[SD_C_DAMP];
  return f;
}

/** A sample `w` through the filter `f`, what it `keeps` on: what comes out, as `sd_hissed` lays it a lane. */
static double sd_through(const sd_filter_t *f, double *keeps, double w)
{
  const double over = f->over * (w - keeps[0]);
  const double low = keeps[0] + over;
  const double under = f->under * (low - keeps[1]);
  const double lower = keeps[1] + under;
  const double y = low - lower;
  keeps[0] = low + over;
  keeps[1] = lower + under;
  const double band = (keeps[2] + (f->turn * (y - keeps[3]))) * f->part;
  const double held = keeps[3] + (f->turn * band);
  keeps[2] = (2.0 * band) - keeps[2];
  keeps[3] = (2.0 * held) - keeps[3];
  return y + (f->peak * band);
}

/** `a b a'` into `out`, all SD_KEEPS square. */
static void sd_about(const double a[SD_KEEPS][SD_KEEPS], const double b[SD_KEEPS][SD_KEEPS], double out[SD_KEEPS][SD_KEEPS])
{
  for (uint32_t i = 0U; i < SD_KEEPS; i++)
  {
    double left[SD_KEEPS] = {0.0, 0.0, 0.0, 0.0};
    for (uint32_t k = 0U; k < (SD_KEEPS * SD_KEEPS); k++)
    {
      left[k % SD_KEEPS] += a[i][k / SD_KEEPS] * b[k / SD_KEEPS][k % SD_KEEPS];
    }
    for (uint32_t j = 0U; j < SD_KEEPS; j++)
    {
      out[i][j] = ((left[0] * a[j][0]) + (left[1] * a[j][1])) + ((left[2] * a[j][2]) + (left[3] * a[j][3]));
    }
  }
}

/** `a` times itself in its place. */
static void sd_squared(double a[SD_KEEPS][SD_KEEPS])
{
  double was[SD_KEEPS][SD_KEEPS];
  (void)memcpy(was, a, sizeof(was));
  for (uint32_t k = 0U; k < (SD_KEEPS * SD_KEEPS); k++)
  {
    const double *row = was[k / SD_KEEPS];
    const uint32_t j = k % SD_KEEPS;
    a[k / SD_KEEPS][j] = ((row[0] * was[0][j]) + (row[1] * was[1][j])) + ((row[2] * was[2][j]) + (row[3] * was[3][j]));
  }
}

/** One over the rms of white noise of one's through the filter `f`: what the filter keeps of all the samples before summed by
    doubling, the filter itself asked for its matrix a column at a time. */
static float sd_whole(const sd_filter_t *f)
{
  double on[SD_KEEPS][SD_KEEPS];
  double sum[SD_KEEPS][SD_KEEPS];
  double more[SD_KEEPS][SD_KEEPS];
  double out[SD_KEEPS];
  double struck[SD_KEEPS] = {0.0, 0.0, 0.0, 0.0};
  const double straight = sd_through(f, struck, 1.0);
  double       square = straight * straight;
  for (uint32_t j = 0U; j < SD_KEEPS; j++)
  {
    double keeps[SD_KEEPS] = {0.0, 0.0, 0.0, 0.0};
    keeps[j] = 1.0;
    out[j] = sd_through(f, keeps, 0.0);
    for (uint32_t i = 0U; i < SD_KEEPS; i++)
    {
      on[i][j] = keeps[i];
      sum[i][j] = struck[i] * struck[j];
    }
  }
  for (uint32_t n = 0U; n < SD_DOUBLED; n++)
  {
    sd_about(on, sum, more);
    for (uint32_t k = 0U; k < (SD_KEEPS * SD_KEEPS); k++)
    {
      sum[k / SD_KEEPS][k % SD_KEEPS] += more[k / SD_KEEPS][k % SD_KEEPS];
    }
    sd_squared(on);
  }
  for (uint32_t k = 0U; k < (SD_KEEPS * SD_KEEPS); k++)
  {
    square += (out[k / SD_KEEPS] * sum[k / SD_KEEPS][k % SD_KEEPS]) * out[k % SD_KEEPS];
  }
  return (float)(1.0 / sqrt(fmax(square, SD_NONE)));
}

/** Lane `k` coloured `of` and told by the state's places from `told` on, and how loud it is by its hump. */
void sd_lane(sd_engine_t *e, uint32_t k, const double *of, uint32_t hump, uint32_t gusts)
{
  e->hump[k] = hump;
  e->slow[k] = gusts;
  for (uint32_t c = 0U; c < SD_COLOUR; c++)
  {
    e->colour[c][k] = of[c];
  }
  for (uint32_t h = 0U; h < SD_HUMPS; h++)
  {
    const sd_filter_t f = sd_filter(of, SD_HUMP_LEAST * wbc_exp(SD_LN_2 * ((double)h / SD_AN_OCTAVE)), e->air[SD_A_RATE]);
    e->whole[h][k] = sd_whole(&f);
  }
}

/** The lanes laid, one a blade there is and then the airframe's: a blade's colour its hub's, the airframe's noises' as `body` has them,
    SD_COLOUR each. */
void sd_coloured(sd_engine_t *e, const double *body)
{
  uint32_t k = 0U;
  for (uint32_t h = 0U; h < e->hubs; h++)
  {
    const uint32_t of = SD_HUB + (h * SD_OF_HUB);
    e->lane[h] = k;
    for (uint32_t b = 0U; b < (uint32_t)e->laid[h][SD_L_BLADES]; b++)
    {
      sd_lane(e, k, &e->laid[h][SD_L_COLOUR], of + SD_H_HUMP, of + SD_H_GUSTS);
      k++;
    }
  }
  e->body = k;
  for (uint32_t b = 0U; b < SD_BODY; b++)
  {
    const uint32_t of = SD_FRAME + (2U * b) + 1U;
    sd_lane(e, k, &body[b * SD_COLOUR], of, of);
    k++;
  }
  e->lanes = k;
  e->laid_row = SD_KEPT;
}

/** ... and through a gust's two alike. */
static float sd_slow_whole(double slow)
{
  const double a = 1.0 - slow;
  const double left = 1.0 - (a * a);
  return (float)(sqrt(((left * left) * left) / (1.0 + (a * a))) / (slow * slow));
}

/** How much higher a wind's lane `k` sounds now, a ratio: a gust that has it louder goes faster, and sheds as much oftener; a hollow's hum the less the narrower
    that is. A blade's goes by its own speed, and in a room no wind blows. */
static double sd_howls(const sd_engine_t *e, uint32_t k)
{
  const sd_unrest_t *u = &e->unrest;
  const bool         wind = e->field.there && (k >= e->body);
  const double       gust = (double)((u->swings[0][k] + u->swings[1][k]) + u->swings[2][k]) * e->air[SD_A_BURSTS];
  return wind ? wbc_exp((SD_GUSTS_BY * fmin(1.0, e->colour[SD_C_DAMP][k])) * gust) : 1.0;
}

/** The lanes' filters laid by the state the craft is heard in and the gusts in its wind, the trees' each by its own tone. */
static void sd_filtered(sd_engine_t *e)
{
  const double   rate = e->air[SD_A_RATE];
  const double  *state = e->states[e->heard_row];
  const uint32_t trees = e->field.there ? SD_LEAVES : 0U;
  double         humps[SD_LANES] = {0.0};
  for (uint32_t k = 0U; k < e->lanes; k++)
  {
    humps[k] = state[e->hump[k]] * sd_howls(e, k);
  }
  for (uint32_t n = 0U; n < trees; n++)
  {
    humps[e->field.lane + n] = e->field.tones[n];
  }
  for (uint32_t k = 0U; k < e->lanes; k++)
  {
    const double      hump = fmin(fmax(humps[k], SD_HUMP_LEAST), SD_HUMP_MOST * rate);
    const double      own[SD_COLOUR] = {e->colour[0][k], e->colour[1][k], e->colour[2][k], e->colour[3][k]};
    const double      at = (SD_AN_OCTAVE / SD_LN_2) * wbc_log(hump / SD_HUMP_LEAST);
    const uint32_t    h = (uint32_t)fmin(at, (double)SD_HUMPS - 2.0);
    const sd_filter_t f = sd_filter(own, hump, rate);
    const float       slow = sd_pole(fmax(state[e->slow[k]], 1.0), rate);
    e->coef[SD_F_OVER][k] = (float)f.over;
    e->coef[SD_F_UNDER][k] = (float)f.under;
    e->coef[SD_F_TURN][k] = (float)f.turn;
    e->coef[SD_F_PART][k] = (float)f.part;
    e->coef[SD_F_PEAK][k] = (float)f.peak;
    e->coef[SD_F_WHOLE][k] = e->whole[h][k] + ((e->whole[h + 1U][k] - e->whole[h][k]) * (float)(at - (double)h));
    e->coef[SD_F_SLOW][k] = slow;
    e->coef[SD_F_FULL][k] = sd_slow_whole((double)slow);
  }
  e->laid_row = e->heard_row;
}

/** A stretch of every lane: white noise in its source's colour about its hump, beside it the blade's gusts, two slow poles. Each brought to
    an rms of one as it goes in: scaled as it came out, a new state's hump stepped a blade's load and cracked. */
static void sd_shaped(sd_engine_t *e, size_t lanes)
{
  const float *restrict over = e->coef[SD_F_OVER];
  const float *restrict under = e->coef[SD_F_UNDER];
  const float *restrict turn = e->coef[SD_F_TURN];
  const float *restrict part = e->coef[SD_F_PART];
  const float *restrict peak = e->coef[SD_F_PEAK];
  const float *restrict whole = e->coef[SD_F_WHOLE];
  const float *restrict slow = e->coef[SD_F_SLOW];
  const float *restrict full = e->coef[SD_F_FULL];
  float *restrict       low = e->held[0];
  float *restrict       lower = e->held[1];
  float *restrict       band1 = e->held[2];
  float *restrict       band2 = e->held[3];
  float *restrict       gust1 = e->held[4];
  float *restrict       gust2 = e->held[5];
  uint32_t *restrict    dice = e->dice;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    float *restrict noise = e->noise[i];
    float *restrict gust = e->gusts[i];
    for (size_t k = 0U; k < lanes; k++)
    {
      uint32_t x = dice[k];
      x ^= x << 13U;
      x ^= x >> 17U;
      x ^= x << 5U;
      dice[k] = x;
      const float w = (float)(int32_t)x * SD_WHITE;
      const float up = over[k] * ((whole[k] * w) - low[k]);
      const float above = low[k] + up;
      const float down = under[k] * (above - lower[k]);
      const float below = lower[k] + down;
      const float y = above - below;
      const float band = (band1[k] + (turn[k] * (y - band2[k]))) * part[k];
      const float held = band2[k] + (turn[k] * band);
      low[k] = above + up;
      lower[k] = below + down;
      band1[k] = (2.0f * band) - band1[k];
      band2[k] = (2.0f * held) - band2[k];
      noise[k] = y + (peak[k] * band);
      gust1[k] += slow[k] * ((full[k] * w) - gust1[k]);
      gust2[k] += slow[k] * (gust1[k] - gust2[k]);
      gust[k] = gust2[k];
    }
  }
}

/** The noise of hub `hub`'s wings where they beat crackled as dry film is, that buckles crease by crease: its own cube in it, no louder. */
static void sd_crackled(sd_engine_t *e, uint32_t hub)
{
  const double  *laid = e->laid[hub];
  const uint32_t wings = (laid[SD_L_BEAT] > 0.0) ? (uint32_t)laid[SD_L_BLADES] : 0U;
  for (uint32_t b = 0U; b < wings; b++)
  {
    const uint32_t  lane = e->lane[hub] + b;
    float *restrict ring = e->ring[lane];
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      const float n = e->noise[i][lane];
      ring[(e->at + (uint32_t)i) % SD_RING] *= SD_PAPER * (1.0f + (n * n));
    }
  }
}

/** Every lane a stretch on by the craft's state now heard, its blade's hiss or the airframe's shedding, in its bursts into its ring. */
void sd_hissed(sd_engine_t *e)
{
  if (e->laid_row != e->heard_row)
  {
    sd_filtered(e);
  }
  sd_shaped(e, ((size_t)e->lanes + 3U) & ~(size_t)3U);
  for (uint32_t k = 0U; k < e->lanes; k++)
  {
    float *restrict ring = e->ring[k];
    const float     from = e->unrest.burst[0][k];
    const float     on = e->unrest.burst[1][k] - from;
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      ring[(e->at + (uint32_t)i) % SD_RING] = e->noise[i][k] * (from + (on * e->into[i]));
    }
  }
  for (uint32_t h = 0U; h < e->hubs; h++)
  {
    sd_crackled(e, h);
  }
}

/** Where in the rings a noise heard at each sample left, off how `far` its source is then, and how far between two there. */
void sd_behind(sd_engine_t *e, const float *restrict far)
{
  const double          each = e->air[SD_A_RATE] / e->air[SD_A_C];
  const float           metre = (float)each;
  const int32_t         at = (int32_t)(e->at % SD_RING) + (int32_t)SD_RING;
  int32_t *restrict     back = e->back;
  float *restrict       part = e->part;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float   lag = far[i] * metre;
    const int32_t whole = (int32_t)lag;
    part[i] = lag - (float)whole;
    back[i] = (at + (int32_t)i) - whole;
  }
}

/** A `ring` as the lanes' heard from there this stretch (`sd_behind`), by `env`, into `out`. */
void sd_lagged(const sd_engine_t *e, const float *restrict ring, const float *restrict env, float *restrict out)
{
  const int32_t *restrict back = e->back;
  const float *restrict   part = e->part;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const uint32_t at = (uint32_t)back[i];
    const float    a = ring[at % SD_RING];
    const float    b = ring[(at - 1U) % SD_RING];
    out[i] += env[i] * (a + ((b - a) * part[i]));
  }
}
