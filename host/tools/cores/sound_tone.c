/** sound_tone.c - a hub's tones on its turn. */
#include "sound.h"

#include <math.h>

#include "sound_libm.h"

/* What a gear's teeth are loaded by at the least as their load turns over, a share of what swings it. */
#define SD_BACKLASH 0.1f

/** The sine and the cosine of tones of `order` a turn on a hub's `turn` past its `whole` ones. */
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

/** What of a hub's tones is heard at each sample where nothing beats. */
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

/** ... and where wings do: its motor's by how fast it goes in the beat then. */
static void sd_swung(sd_engine_t *e, const double *laid)
{
  const float           slows = e->slows[0];
  const float           slows_on = e->slows[1] - slows;
  const float           heaves = 2.0f * (float)laid[SD_L_HEAVES];
  const float           slack = SD_BACKLASH * heaves;
  const float           runout = (float)laid[SD_L_RUNOUT];
  const float *restrict turn = e->turn;
  const float *restrict into = e->into;
  float *restrict       motor = e->swung[0];
  float *restrict       gear = e->swung[1];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float u = turn[i] - floorf(turn[i] + 0.5f);
    const float c = sd_cos_turn(u);
    const float load = 1.0f - (heaves * (sd_sin_turn(u) * c));
    motor[i] = 1.0f - ((slows + (slows_on * into[i])) * ((2.0f * (c * c)) - 1.0f));
    gear[i] = sqrtf(sqrtf((load * load) + (slack * slack))) * (1.0f + (runout * c));
  }
}

/** The motor's tones, one, two, three and six times its first's, from `a` to `b`, into `out`. */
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

/** How loud its motor's force waves are together, of their `tones`. */
static double sd_pulls(const double *tones)
{
  return sqrt(((tones[0] * tones[0]) + (tones[1] * tones[1])) + (tones[2] * tones[2]));
}

/** What of a drive's `tones` rushes, whatever it turns by, Pa at 1 m. */
static float sd_rushing(const float *restrict rough, const double *tones)
{
  const double pulls = (double)rough[SD_Y_PULLS] * sd_pulls(tones);
  const double cogs = (double)rough[SD_Y_COGS] * tones[SD_MOTOR - 1U];
  const double teeth = (double)rough[SD_Y_TEETH] * tones[SD_MOTOR];
  const double runs = (double)rough[SD_Y_RUNS] * tones[SD_MOTOR + 1U];
  return (float)sqrt(((pulls * pulls) + (cogs * cogs)) + ((teeth * teeth) + (runs * runs)));
}

/** A drive as it is laid round its turns: its motor's pull and cogs, its teeth and what runs with it. */
static void sd_driven(sd_engine_t *e, uint32_t way, const double *a, const double *b)
{
  const float           pulls = (float)sd_pulls(a);
  const float           cogs = (float)a[SD_MOTOR - 1U];
  const float           carries = (float)a[SD_MOTOR];
  const float           runs = (float)a[SD_MOTOR + 1U];
  const float           pulls_on = (float)sd_pulls(b) - pulls;
  const float           cogs_on = (float)b[SD_MOTOR - 1U] - cogs;
  const float           carries_on = (float)b[SD_MOTOR] - carries;
  const float           runs_on = (float)b[SD_MOTOR + 1U] - runs;
  const float *restrict into = e->into;
  const float *restrict far = e->far;
  const float *restrict slowed = e->swung[0];
  const float *restrict swung = e->swung[1];
  const float *restrict pull = e->worn.heard[SD_Y_PULLS];
  const float *restrict cog = e->worn.heard[SD_Y_COGS];
  const float *restrict teeth = e->worn.heard[SD_Y_TEETH];
  const float *restrict wheels = e->worn.heard[SD_Y_RUNS];
  float *restrict       motors = e->worn.driven[SD_X_MOTOR][way];
  float *restrict       gears = e->worn.driven[SD_X_GEAR][way];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float x = into[i];
    motors[i] += ((((pulls + (pulls_on * x)) * pull[i]) + ((cogs + (cogs_on * x)) * cog[i])) * slowed[i]) / far[i];
    gears[i] += ((((carries + (carries_on * x)) * teeth[i]) * swung[i]) + ((runs + (runs_on * x)) * wheels[i])) / far[i];
  }
}

/* A hub's motor heard, and its gear where it has one. */
static void sd_toned_orders(uint32_t hub, uint32_t way, sd_engine_t *e, double whole, double omega, float s[SD_STRETCH], float c[SD_STRETCH],
                            const double *from, const double *to, float *out)
{
  const double *laid = e->laid[hub];
  const bool    worn = e->worn.there && (e->worn.of[hub] < SD_TRAINS);
  if (laid[SD_L_SLOWS] > 0.0)
  {
    sd_swung(e, laid);
  }
  else
  {
    sd_even(e, laid);
  }
  if (worn)
  {
    sd_worn(e, hub, omega, whole);
    sd_driven(e, way, from, to);
    sd_rushes(e, way, hub, omega, sd_rushing(e->worn.trains[e->worn.of[hub]].rough, from), sd_rushing(e->worn.trains[e->worn.of[hub]].rough, to));
  }
  else
  {
    sd_sung(e->turn, laid[SD_L_ORDERS], whole, s, c);
    sd_motor(e, s, c, from, to, out);
  }
  if (!worn && (laid[SD_L_ORDERS + 1U] > 0.0))
  {
    sd_sung(e->turn, laid[SD_L_ORDERS + 1U], whole, s, c);
    sd_geared(e, s, c, from, to, out);
  }
  else
  {
    /* a motor on its own shaft */
  }
}

/** Hub `hub`'s tones a stretch from end `a` along way `way`, its turn past its `whole` ones. */
void sd_toned(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub, double whole)
{
  const double *from = &e->told[a][way][hub][SD_T_TONES];
  const double *to = &e->told[a + 1U][way][hub][SD_T_TONES];
  float        *out = &e->pressed[way][e->from];
  float         s[SD_STRETCH];
  float         c[SD_STRETCH];
  if (e->laid[hub][SD_L_ORDERS] > 0.0)
  {
    sd_toned_orders(hub, way, e, whole, fabs(e->told[a][way][hub][SD_T_OMEGA]), s, c, from, to, out);
  }
}
