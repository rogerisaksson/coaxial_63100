/** sound_tone.c - a hub's tones on its turn: its motor's four and its gear's two, each a sine and a cosine and what follows of them. */
#include "sound.h"

#include <math.h>

#include "sound_libm.h"

/* What a gear's teeth are loaded by at the least as their load turns over, a share of what swings it. */
#define SD_BACKLASH 0.1f

/** The sine and the cosine of tones of `order` a turn on a hub's `turn` past its `whole` ones. A motor geared 10.1 to 1 has no order that
    is whole: what its tone has gone in the whole turns is told with it. */
static void sd_sung(const float *restrict turn, double order, double whole, float *restrict s, float *restrict c)
{
  const float  each = (float)order;
  const double gone = order * whole;
  const float  past = (float)(gone - floor(gone));
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float u = (each * turn[i]) + past;
    c[i] = u - floorf(u + 0.5f);
  }
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float u = c[i];
    const float back = u - 0.25f;
    c[i] = sd_quarter(0.25f - fabsf(u));
    s[i] = sd_quarter(0.25f - fabsf(back + ((back < -0.5f) ? 1.0f : 0.0f)));
  }
}

/** What of a hub's tones is heard at each sample where nothing beats: its motor's as they are, its gear's by how its wheel runs out. */
static void sd_even(sd_engine_t *e, const double *laid)
{
  const float           runout = (float)laid[SD_L_RUNOUT];
  const float *restrict turn = e->turn;
  float *restrict       motor = e->swung[0];
  float *restrict       gear = e->swung[1];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    motor[i] = 1.0f;
    gear[i] = 1.0f + (runout * sd_cos_turn(turn[i] - floorf(turn[i] + 0.5f)));
  }
}

/** ... and where wings do: its motor's by how fast it goes in the beat then; its gear's by the root of the load on its teeth too - the mean,
    and what swings the wings' mass, over and back twice a beat. */
static void sd_swung(sd_engine_t *e, const double *laid)
{
  const float           slows = (float)laid[SD_L_SLOWS];
  const float           heaves = 2.0f * (float)laid[SD_L_HEAVES];
  const float           slack = SD_BACKLASH * heaves;
  const float           runout = (float)laid[SD_L_RUNOUT];
  const float *restrict turn = e->turn;
  float *restrict       motor = e->swung[0];
  float *restrict       gear = e->swung[1];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float u = turn[i] - floorf(turn[i] + 0.5f);
    const float c = sd_cos_turn(u);
    const float load = 1.0f - (heaves * (sd_sin_turn(u) * c));
    motor[i] = 1.0f - (slows * ((2.0f * (c * c)) - 1.0f));
    gear[i] = sqrtf(sqrtf((load * load) + (slack * slack))) * (1.0f + (runout * c));
  }
}

/** The motor's tones at once, twice, three and six times its first's, their Pa at 1 m from `a` to `b` over the stretch, into `out`. */
static void sd_motor(const sd_engine_t *e, const float *restrict s, const float *restrict c, const double *a, const double *b, float *restrict out)
{
  const float           from[SD_MOTOR] = {(float)a[0], (float)a[1], (float)a[2], (float)a[3]};
  const float           on[SD_MOTOR] = {(float)(b[0] - a[0]), (float)(b[1] - a[1]), (float)(b[2] - a[2]), (float)(b[3] - a[3])};
  const float *restrict into = e->into;
  const float *restrict far = e->far;
  const float *restrict swung = e->swung[0];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float x = into[i];
    const float s2 = (2.0f * s[i]) * c[i];
    const float c2 = 1.0f - ((2.0f * s[i]) * s[i]);
    const float s3 = (s2 * c[i]) + (c2 * s[i]);
    const float s6 = (2.0f * s3) * ((c2 * c[i]) - (s2 * s[i]));
    const float low = ((from[0] + (on[0] * x)) * s[i]) + ((from[1] + (on[1] * x)) * s2);
    const float high = ((from[2] + (on[2] * x)) * s3) + ((from[3] + (on[3] * x)) * s6);
    out[i] += ((low + high) * swung[i]) / far[i];
  }
}

/** The gear's, its teeth's and twice that. */
static void sd_geared(const sd_engine_t *e, const float *restrict s, const float *restrict c, const double *a, const double *b, float *restrict out)
{
  const float           first = (float)a[SD_MOTOR];
  const float           second = (float)a[SD_MOTOR + 1U];
  const float           first_on = (float)(b[SD_MOTOR] - a[SD_MOTOR]);
  const float           second_on = (float)(b[SD_MOTOR + 1U] - a[SD_MOTOR + 1U]);
  const float *restrict into = e->into;
  const float *restrict far = e->far;
  const float *restrict swung = e->swung[1];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float once = first + (first_on * into[i]);
    const float twice = second + (second_on * into[i]);
    out[i] += (((once * s[i]) + (twice * ((2.0f * s[i]) * c[i]))) * swung[i]) / far[i];
  }
}

/* A hub's motor heard, and its gear where it has one. */
static void sd_toned_orders(const double *laid, sd_engine_t *e, double whole, float s[SD_STRETCH], float c[SD_STRETCH],
                            const double *from, const double *to, float *out)
{
  if (laid[SD_L_SLOWS] > 0.0)
  {
    sd_swung(e, laid);
  }
  else
  {
    sd_even(e, laid);
  }
  sd_sung(e->turn, laid[SD_L_ORDERS], whole, s, c);
  sd_motor(e, s, c, from, to, out);
  if (laid[SD_L_ORDERS + 1U] > 0.0)
  {
    sd_sung(e->turn, laid[SD_L_ORDERS + 1U], whole, s, c);
    sd_geared(e, s, c, from, to, out);
  }
}

/** Hub `hub`'s tones a stretch from end `a` along way `way`, its turn past its `whole` ones: each its Pa at 1 m over how far it is. */
void sd_toned(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub, double whole)
{
  const double *laid = e->laid[hub];
  const double *from = &e->told[a][way][hub][SD_T_TONES];
  const double *to = &e->told[a + 1U][way][hub][SD_T_TONES];
  float        *out = &e->pressed[way][e->from];
  float         s[SD_STRETCH];
  float         c[SD_STRETCH];
  if (laid[SD_L_ORDERS] > 0.0)
  {
    sd_toned_orders(laid, e, whole, s, c, from, to, out);
  }
}
