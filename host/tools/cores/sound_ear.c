/** sound_ear.c - what reaches a head's two ears of a sound's ways, and how loud an ear has it: too low let go, weighed, used to. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define ONE_PI 3.141592653589793
#define TWO_PI 6.283185307179586
/* What is under this many Hz is let go, a steady load's own pressure with it: a desk's loudspeaker gives little there and an ear has
   75 dB of it as 39, yet a wing's beat of it pressed all the rest down under the soft bound 34 times a second. */
#define SD_LEAST_HZ 60.0
/* One over the two pairs' Q, Butterworth's of four poles. */
#define SD_DAMPED_1 1.847759065022573f
#define SD_DAMPED_2 0.7653668647301796f
/* The A curve (IEC 61672-1): its poles, Hz, four that take what is under them and two what is over; its gain, one at 1 kHz. */
#define SD_UNDER_POLES 4U
#define SD_WEIGHT      1.2589
/* How much the air on a way swings the pole its treble goes by, the logarithm for a metre it strays it. */
#define SD_FLUTTERS 40.0
/* What is heard side by side: an ear a way, a pair of poles an ear, a pole of the weight an ear. */
#define SD_EARS   2U
#define SD_HEARD  (SD_EARS * SD_WAYS)
#define SD_WEIGHS (SD_EARS * SD_POLES)

/** The ears' poles laid by the engine's samples a second. */
void sd_eared(sd_engine_t *e)
{
  static const double hz[SD_POLES] = {20.598997, 20.598997, 107.65265, 737.86223, 12194.217, 12194.217};
  sd_ear_t           *ear = &e->ear;
  const double        rate = e->air[SD_A_RATE];
  const float         turn = (float)lm_tan_near((ONE_PI * SD_LEAST_HZ) / rate);
  ear->turn = turn;
  ear->corner = (float)((2.0 * e->air[SD_A_C]) / (e->air[SD_A_HEAD] * rate));
  for (uint32_t k = 0U; k < SD_HEARD; k++)
  {
    ear->damp[k] = (k < SD_EARS) ? SD_DAMPED_1 : SD_DAMPED_2;
    ear->part[k] = 1.0f / (1.0f + (turn * (turn + ear->damp[k])));
  }
  for (uint32_t k = 0U; k < SD_WEIGHS; k++)
  {
    const double g = lm_tan_near((ONE_PI * hz[k / SD_EARS]) / rate);
    ear->share[k] = (float)(g / (1.0 + g));
    ear->over[k] = ((k / SD_EARS) < SD_UNDER_POLES) ? 1.0f : 0.0f;
  }
}

/** The head as if it had stood in a flight's first sample before: what a flight before it left there would step. */
void sd_settled(sd_engine_t *e)
{
  sd_ear_t *ear = &e->ear;
  float     whole = 0.0f;
  for (uint32_t w = 0U; w < SD_WAYS; w++)
  {
    double      gives;
    double      hz = e->air[SD_A_FAR];
    sd_floored(e, 1U, w, &gives, &hz);
    const float p = e->pressed[w][0];
    const float given = p * (float)gives;
    whole += given;
    ear->dull[w] = p;
    for (uint32_t i = 0U; i < SD_EAR; i++)
    {
      ear->ways[w][i] = given;
    }
    for (uint32_t k = 0U; k < SD_EARS; k++)
    {
      ear->shade_in[(SD_EARS * w) + k] = given;
      ear->shade_out[(SD_EARS * w) + k] = given;
    }
  }
  (void)memset(ear->low1, 0, sizeof(ear->low1));
  (void)memset(ear->low2, 0, sizeof(ear->low2));
  (void)memset(ear->passed, 0, sizeof(ear->passed));
  (void)memset(ear->weight, 0, sizeof(ear->weight));
  (void)memset(ear->weighed, 0, sizeof(ear->weighed));
  ear->low2[0] = whole;
  ear->low2[1] = whole;
}

/** Each way's stretch at the head, dulled by the air it has come through and the floor's by the floor, after what was there before. */
static void sd_dulled(sd_engine_t *e, uint32_t a)
{
  sd_ear_t *ear = &e->ear;
  for (uint32_t w = 0U; w < SD_WAYS; w++)
  {
    const double far = sqrt(e->frame[a + 1U][w][SD_F_FAR]);
    double       gives[2];
    double       before = e->air[SD_A_FAR];
    double       hz = (e->air[SD_A_FAR] / far) * wbc_exp(((SD_FLUTTERS * e->air[SD_A_STRAYS]) * far) * (double)e->unrest.treble[a + 1U][w]);
    sd_floored(e, a, w, &gives[0], &before);
    sd_floored(e, a + 1U, w, &gives[1], &hz);
    const double x = (TWO_PI * hz) / e->air[SD_A_RATE];
    const float  pole = (float)(x / (1.0 + x));
    const float  given = (float)gives[0];
    const float  given_on = (float)(gives[1] - gives[0]);
    const float *in = &e->pressed[w][e->from];
    float       *out = &ear->ways[w][SD_EAR];
    float        y = ear->dull[w];
    (void)memmove(ear->ways[w], &ear->ways[w][SD_STRETCH], SD_EAR * sizeof(float));
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      y += pole * (in[i] - y);
      out[i] = (given + (given_on * e->into[i])) * y;
    }
    ear->dull[w] = y;
  }
}

/** What the lane `k` of an ear and a way hears of it a stretch from end `a`, as late as the head has it, under the shelf of the head's
    shadow - twice the sound's speed over the head's radius its corner - as far as that goes by the samples alone. */
static void sd_shaded(const sd_engine_t *e, uint32_t a, uint32_t k, float *before, float (*restrict out)[SD_HEARD])
{
  const uint32_t        w = k / SD_EARS;
  const uint32_t        side = k % SD_EARS;
  const double         *from = e->frame[a][w];
  const double         *to = e->frame[a + 1U][w];
  const float           lag = (float)(SD_LATE + from[SD_F_LAG + side]);
  const float           lag_on = (float)(to[SD_F_LAG + side] - from[SD_F_LAG + side]);
  const float           treble = 2.0f * (float)from[SD_F_SHADE + side];
  const float           treble_on = 2.0f * (float)(to[SD_F_SHADE + side] - from[SD_F_SHADE + side]);
  const float           corner = e->ear.corner;
  const float           whole = 1.0f / (corner + 2.0f);
  const float *restrict into = e->into;
  const float *restrict way = e->ear.ways[w];
  float                 x[SD_STRETCH + 1U];
  x[0] = *before;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float   back = lag + (lag_on * into[i]);
    const int32_t late = (int32_t)back;
    const size_t  j = (SD_EAR + i) - (size_t)late;
    x[i + 1U] = way[j] + ((way[j - 1U] - way[j]) * (back - (float)late));
  }
  *before = x[SD_STRETCH];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float t = treble + (treble_on * into[i]);
    out[i][k] = (((corner + t) * x[i + 1U]) + ((corner - t) * x[i])) * whole;
  }
}

/** A stretch at both ears: each lane's shadow's own pole, the ways summed and what else is `around`, what is too low let go by two pairs of
    poles, the second a sample after the first. */
static void sd_reached(sd_ear_t *ear, const float (*restrict in)[SD_HEARD], const float (*restrict around)[SD_EARS], float (*restrict out)[SD_EARS])
{
  const float back = (ear->corner - 2.0f) / (ear->corner + 2.0f);
  const float g = ear->turn;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    float x[SD_HEARD];
    float over[SD_HEARD];
    for (size_t k = 0U; k < SD_HEARD; k++)
    {
      ear->shade_out[k] = in[i][k] - (back * ear->shade_out[k]);
    }
    for (size_t k = 0U; k < SD_EARS; k++)
    {
      x[k] = (ear->shade_out[k] + ear->shade_out[SD_EARS + k]) + around[i][k];
      x[SD_EARS + k] = ear->passed[k];
    }
    for (size_t k = 0U; k < SD_HEARD; k++)
    {
      const float v1 = (ear->low1[k] + (g * (x[k] - ear->low2[k]))) * ear->part[k];
      const float v2 = ear->low2[k] + (g * v1);
      ear->low1[k] = (2.0f * v1) - ear->low1[k];
      ear->low2[k] = (2.0f * v2) - ear->low2[k];
      over[k] = (x[k] - (ear->damp[k] * v1)) - v2;
    }
    for (size_t k = 0U; k < SD_EARS; k++)
    {
      ear->passed[k] = over[k];
      out[i][k] = over[SD_EARS + k];
    }
  }
}

/** The mean square of a stretch at both ears as an ear weighs it, Pa2: the A curve's six poles, each a sample after the one before. */
static double sd_weighed(sd_ear_t *ear, const float (*restrict in)[SD_EARS])
{
  float square = 0.0f;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    float x[SD_WEIGHS];
    for (size_t k = 0U; k < SD_EARS; k++)
    {
      x[k] = in[i][k];
    }
    for (size_t k = SD_EARS; k < SD_WEIGHS; k++)
    {
      x[k] = ear->weighed[k - SD_EARS];
    }
    for (size_t k = 0U; k < SD_WEIGHS; k++)
    {
      const float v = (x[k] - ear->weight[k]) * ear->share[k];
      const float under = v + ear->weight[k];
      ear->weight[k] = under + v;
      ear->weighed[k] = under + (ear->over[k] * (x[k] - (2.0f * under)));
    }
    square += (ear->weighed[SD_WEIGHS - 2U] * ear->weighed[SD_WEIGHS - 2U]) + (ear->weighed[SD_WEIGHS - 1U] * ear->weighed[SD_WEIGHS - 1U]);
  }
  return ((0.5 * SD_WEIGHT) * SD_WEIGHT) * ((double)square / (double)SD_STRETCH);
}

/** Both ways' stretch from end `a` at the head's two ears, `gain` to `next` over the stretch, held under one softly, into `out`; the weighed
    pressure's mean square given back, Pa2. */
double sd_headphones(sd_engine_t *e, uint32_t a, double gain, double next, float *out)
{
  sd_ear_t    *ear = &e->ear;
  const double past = next - gain;
  const float  from = (float)gain;
  const float  on = (float)past;
  float        come[SD_STRETCH][SD_HEARD];
  float        felt[SD_STRETCH][SD_EARS];
  sd_dulled(e, a);
  for (uint32_t k = 0U; k < SD_HEARD; k++)
  {
    sd_shaded(e, a, k, &ear->shade_in[k], come);
  }
  sd_reached(ear, (const float (*)[SD_HEARD])come, (const float (*)[SD_EARS])e->around, felt);
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    for (size_t k = 0U; k < SD_EARS; k++)
    {
      const float loud = felt[i][k] * (from + (on * e->into[i]));
      out[(SD_EARS * i) + k] = loud / sqrtf(1.0f + (loud * loud));
    }
  }
  return sd_weighed(ear, (const float (*)[SD_EARS])felt);
}
