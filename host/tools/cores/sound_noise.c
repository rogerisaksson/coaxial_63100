/** sound_noise.c - a craft's noise lanes and its tones: white noise coloured a lane, heard as late as its way is long; sines on a hub's turn. */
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
/* The most a pole stands at, of the samples a second. */
#define SD_POLE_MOST 0.45
/* What a lane remembers of its noise: its two poles and its resonance's two; its loudness's sum doubled so often: 2^20 samples, past
   the slowest pole's. */
#define SD_KEEPS   4U
#define SD_DOUBLED 20U
/* What a gear's teeth are loaded by at the least as their load turns over, a share of what swings it. */
#define SD_BACKLASH 0.1f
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
  const double turn = tan(0.5 * TWO_PI * fmin(hz / rate, SD_POLE_MOST));
  return turn / (1.0 + turn);
}

static sd_filter_t sd_filter(const double *colour, double hump, double rate)
{
  const double turn = tan((0.5 * TWO_PI * hump) / rate);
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

/** The lanes' colours laid - a blade's its hub's, the airframe's noises' as `body` has them, SD_COLOUR each -, and how loud each is by
    its hump. */
void sd_coloured(sd_engine_t *e, const double *body)
{
  for (uint32_t k = 0U; k < SD_LANES; k++)
  {
    const uint32_t hub = k / SD_BLADES;
    const double  *of = (hub < SD_HUBS) ? &e->laid[hub][SD_L_COLOUR] : &body[(k - (SD_HUBS * SD_BLADES)) * SD_COLOUR];
    for (uint32_t c = 0U; c < SD_COLOUR; c++)
    {
      e->colour[c][k] = of[c];
    }
    for (uint32_t h = 0U; h < SD_HUMPS; h++)
    {
      const sd_filter_t f = sd_filter(of, SD_HUMP_LEAST * exp2((double)h / SD_AN_OCTAVE), e->air[SD_A_RATE]);
      e->whole[h][k] = sd_whole(&f);
    }
  }
}

/** ... and through a gust's two alike. */
static float sd_slow_whole(double slow)
{
  const double a = 1.0 - slow;
  const double left = 1.0 - (a * a);
  return (float)(sqrt(((left * left) * left) / (1.0 + (a * a))) / (slow * slow));
}

/** Every lane a stretch on by the craft's state now heard: into the ring its blade's hiss or the airframe's shedding, white
    noise in its source's colour about its hump; beside it the blade's gusts, two slow poles. Each brought to an rms of one as it
    goes in: scaled as it came out, a new state's hump stepped a blade's load and cracked. */
void sd_hissed(sd_engine_t *e)
{
  const double  rate = e->air[SD_A_RATE];
  const double *state = e->states[e->heard_row];
  float        over[SD_LANES];
  float        under[SD_LANES];
  float        turn[SD_LANES];
  float        part[SD_LANES];
  float        peak[SD_LANES];
  float        whole[SD_LANES];
  float        slow[SD_LANES];
  float        full[SD_LANES];
  for (uint32_t k = 0U; k < SD_LANES; k++)
  {
    const uint32_t hub = k / SD_BLADES;
    const uint32_t body = k - (SD_HUBS * SD_BLADES);
    const double  *of = (hub < SD_HUBS) ? &state[SD_HUB + (hub * SD_OF_HUB)] : &state[SD_FRAME + (2U * body)];
    const double   hump = fmin(fmax((hub < SD_HUBS) ? of[SD_H_HUMP] : of[1], SD_HUMP_LEAST), SD_HUMP_MOST * rate);
    const double   own[SD_COLOUR] = {e->colour[0][k], e->colour[1][k], e->colour[2][k], e->colour[3][k]};
    const double   at = SD_AN_OCTAVE * log2(hump / SD_HUMP_LEAST);
    const uint32_t h = (uint32_t)fmin(at, (double)SD_HUMPS - 2.0);
    const sd_filter_t f = sd_filter(own, hump, rate);
    over[k] = (float)f.over;
    under[k] = (float)f.under;
    turn[k] = (float)f.turn;
    part[k] = (float)f.part;
    peak[k] = (float)f.peak;
    whole[k] = e->whole[h][k] + ((e->whole[h + 1U][k] - e->whole[h][k]) * (float)(at - (double)h));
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
      const float up = over[k] * ((whole[k] * w) - e->low[k]);
      const float low = e->low[k] + up;
      const float down = under[k] * (low - e->lower[k]);
      const float lower = e->lower[k] + down;
      const float y = low - lower;
      e->low[k] = low + up;
      e->lower[k] = lower + down;
      const float band = (e->band1[k] + (turn[k] * (y - e->band2[k]))) * part[k];
      const float held = e->band2[k] + (turn[k] * band);
      e->band1[k] = (2.0f * band) - e->band1[k];
      e->band2[k] = (2.0f * held) - e->band2[k];
      ring[k] = y + (peak[k] * band);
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

/** What of hub `hub`'s tones is heard at each sample: its motor's by how fast it goes in the beat then; its gear's by the root of the
    load on its teeth - the mean, and what swings the wings' mass, over and back twice a beat -, and by how its wheel runs out. */
void sd_swung(sd_engine_t *e, uint32_t hub)
{
  const float           slows = (float)e->laid[hub][SD_L_SLOWS];
  const float           heaves = 2.0f * (float)e->laid[hub][SD_L_HEAVES];
  const float           slack = SD_BACKLASH * heaves;
  const float           runout = (float)e->laid[hub][SD_L_RUNOUT];
  const float *restrict c = e->rows[SD_R_COS];
  const float *restrict s = e->rows[SD_R_SIN];
  float *restrict       motor = e->swung[0];
  float *restrict       gear = e->swung[1];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float load = 1.0f - (heaves * (s[i] * c[i]));
    motor[i] = 1.0f - (slows * ((2.0f * (c[i] * c[i])) - 1.0f));
    gear[i] = sqrtf(sqrtf((load * load) + (slack * slack))) * (1.0f + (runout * c[i]));
  }
}

/** A hub's tones on its turn past its `whole` ones, each its order's: its Pa at 1 m over how far it is, by what is heard of it then
    (`sd_swung`). A motor geared 10.1 to 1 has no order that is whole: what its tone has gone in the whole turns is told with it. */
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
    const float *restrict swung = e->swung[(m < SD_MOTOR) ? 0U : 1U];
    if (order > 0.0f)
    {
      for (size_t i = 0U; i < SD_STRETCH; i++)
      {
        out[i] += ((loud[i] * swung[i]) * sd_sin_turn((order * turn[i]) + past)) / far[i];
      }
    }
  }
}
