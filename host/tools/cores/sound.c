/** sound.c - a craft heard a block at a time. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

/* What an ear is used to before it has heard any, a quiet field: 45 dB's mean square, Pa2; 0 dB's. */
#define SD_USED   1.26e-5
#define SD_SILENT 4e-10
/* In the quiet an ear opens up more than by half of what it misses: under 60 dB's mean square, by so much of it to a power. */
#define SD_QUIET  4e-4
#define SD_OPENS  0.15
/* ... and at once for what has sunk past 12 dB under what it is used to. */
#define SD_NOW   0.01
#define SD_SINKS 16.0

size_t sd_bytes(void)
{
  return sizeof(sd_engine_t);
}

/** What comes out of a pascal by an ear used to what this one is. */
static double sd_opened(const sd_engine_t *e)
{
  const double used = fmax(e->ear.level, e->air[SD_A_LEAST] * e->air[SD_A_LEAST]);
  return (e->air[SD_A_LEVEL] / sqrt(sqrt(used))) * wbc_power(1.0 + (SD_QUIET / used), SD_OPENS);
}

/** An engine begun, silent. */
void sd_begin(sd_engine_t *e, uint32_t hubs, const double *laid, const double *body, const double *air, uint32_t seed)
{
  (void)memset(e, 0, sizeof(*e));
  e->hubs = hubs;
  (void)memcpy(e->laid, laid, (size_t)hubs * SD_LAID * sizeof(double));
  (void)memcpy(e->air, air, sizeof(e->air));
  for (uint32_t k = 0U; k < SD_LANES; k++)
  {
    e->dice[k] = ((seed + k) * 2654435761U) | 1U;
  }
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    e->into[i] = (float)(i + 1U) / (float)SD_STRETCH;
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    e->half[j] = (float)(j + 1U) / (float)SD_HALF;
  }
  for (uint32_t end = 0U; end < SD_ENDS; end++)
  {
    e->field.open[end][0] = 1.0f; /* a room there is all about, till a field tells how far in it is */
    e->field.open[end][1] = 1.0f;
  }
  e->ear.level = SD_USED;
  e->ear.now = SD_USED;
  e->ear.opens[1] = sd_opened(e);
  sd_unrested(e, seed);
  sd_coloured(e, body);
  sd_eared(e);
  sd_cut(e);
}

/** The craft's states let go: what comes next is another flight, its first block on its own ends. */
void sd_cut(sd_engine_t *e)
{
  e->said = 0U;
  e->begun = 0U;
  e->field.fell_in = 0U;
  if (e->room.there)
  {
    sd_emptied_room(e);
  }
  for (uint32_t w = 0U; w < SD_WAYS; w++)
  {
    for (uint32_t h = 0U; h <= SD_HUBS; h++)
    {
      e->lags[w][h] = 0.0;
      e->heard[w][h] = 1.0;
    }
  }
}

/** The airframe's noises a stretch from end `a`, heard along way `way`, as loud whatever craft sheds them. */
static void sd_shed(sd_engine_t *e, uint32_t a, uint32_t way)
{
  const double *at[4] = {e->frame[a - 1U][way], e->frame[a][way], e->frame[a + 1U][way], e->frame[a + 2U][way]};
  const double  ways[4] = {at[0][SD_F_FAR], at[1][SD_F_FAR], at[2][SD_F_FAR], at[3][SD_F_FAR]};
  const double  goes[2] = {sd_own_way(e, 0U), sd_own_way(e, 1U)};
  sd_smooth(e->into, ways, e->far, SD_STRETCH);
  sd_behind(e, e->far);
  for (uint32_t k = 0U; k < SD_BODY; k++)
  {
    const float first = (float)(goes[0] * at[1][SD_F_NOISE + k]);
    const float on = (float)(goes[1] * at[2][SD_F_NOISE + k]) - first;
    if ((first + on) > 0.0f)
    {
      for (size_t i = 0U; i < SD_STRETCH; i++)
      {
        e->env[i] = (first + (on * e->into[i])) / e->far[i];
      }
      sd_lagged(e, e->ring[e->body + k], e->env, &e->pressed[way][e->from]);
    }
  }
  if (e->strikes[way])
  {
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      e->env[i] = 1.0f / e->far[i];
    }
    sd_lagged(e, e->struck, e->env, &e->pressed[way][e->from]);
  }
}

/** What is heard along way `way` this stretch, emptied. */
static void sd_emptied(sd_engine_t *e, uint32_t way)
{
  sd_sums_t *sums = &e->sums[way];
  (void)memset(&sums->load[SD_SLOPE], 0, SD_HALF * sizeof(float));
  (void)memset(&sums->near[SD_SLOPE], 0, SD_HALF * sizeof(float));
  (void)memset(&sums->volume[SD_SLOPE], 0, SD_HALF * sizeof(float));
  (void)memset(&e->pressed[way][e->from], 0, SD_STRETCH * sizeof(float));
  e->worn.brisk[way] = 0.0;
  e->worn.near[way] = 0.0f;
  for (uint32_t k = 0U; k < SD_X_ALL; k++)
  {
    (void)memset(e->worn.driven[k][way], 0, sizeof(e->worn.driven[k][way]));
  }
}

/** Whether hub `h` makes any sound over the stretch from end `a` along way `w`. */
static bool sd_sounds(const sd_engine_t *e, uint32_t a, uint32_t w, uint32_t h)
{
  double loud = e->laid[h][SD_L_BLADES];
  for (uint32_t k = SD_T_TONES; k < (SD_T_TONES + SD_TONES); k++)
  {
    loud += fabs(e->told[a][w][h][k]) + fabs(e->told[a + 1U][w][h][k]);
  }
  return loud > 0.0;
}

/** Hub `h` over the stretch of `seconds` from end `a` along way `w`. */
static void sd_hub_heard(sd_engine_t *e, uint32_t a, uint32_t w, uint32_t h, double seconds)
{
  const double whole = sd_rowed(e, a, w, h, seconds);
  if (e->laid[h][SD_L_BLADES] > 0.0)
  {
    sd_behind(e, e->far);
    sd_blades(e, h, w);
  }
  sd_toned(e, a, w, h, whole);
}

/** A stretch of `seconds` heard along both ways from end `a`, a flight's `first` or not. */
static void sd_stretch(sd_engine_t *e, uint32_t a, double seconds, bool first)
{
  for (uint32_t w = 0U; w < SD_WAYS; w++)
  {
    sd_emptied(e, w);
    for (uint32_t h = 0U; h < e->hubs; h++)
    {
      if (sd_sounds(e, a, w, h))
      {
        sd_hub_heard(e, a, w, h, seconds);
      }
    }
    if (e->worn.there)
    {
      sd_resounds(e, w);
    }
    sd_shed(e, a, w);
    sd_radiated(e, a, w, (double)SD_STRETCH / seconds, first);
  }
}

/** The block's ends told. */
static void sd_ended(sd_engine_t *e, double t0, double t1, const double *ears)
{
  if (e->begun != 0U)
  {
    (void)memcpy(e->told[0], e->told[SD_STRETCHES], SD_CARRIED * sizeof(e->told[0]));
    (void)memcpy(e->frame[0], e->frame[SD_STRETCHES], SD_CARRIED * sizeof(e->frame[0]));
    (void)memcpy(e->field.rows[0], e->field.rows[SD_STRETCHES], SD_CARRIED * sizeof(e->field.rows[0]));
    (void)memcpy(e->field.open[0], e->field.open[SD_STRETCHES], SD_CARRIED * sizeof(e->field.open[0]));
    (void)memcpy(&e->field.hard[0], &e->field.hard[SD_STRETCHES], SD_CARRIED * sizeof(e->field.hard[0]));
    (void)memcpy(&e->field.shut[0], &e->field.shut[SD_STRETCHES], SD_CARRIED * sizeof(e->field.shut[0]));
  }
  for (uint32_t end = (e->begun != 0U) ? SD_CARRIED : 0U; end < SD_ENDS; end++)
  {
    const double into = ((double)end - 1.0) / (double)SD_STRETCHES;
    double       ear[9];
    for (uint32_t k = 0U; k < 9U; k++)
    {
      ear[k] = ears[k] + ((ears[9U + k] - ears[k]) * into);
    }
    sd_ways(e, end, t0 + ((t1 - t0) * into), (end == 0U) ? 0.0 : ((t1 - t0) / (double)SD_STRETCHES), ear);
    if (e->field.there)
    {
      sd_field_told(e, end, t0 + ((t1 - t0) * into), ear);
    }
  }
}

/** What comes to both ears by neither way this stretch from end `a`. */
static void sd_surrounded(sd_engine_t *e, uint32_t a)
{
  const float  far = (float)e->frame[a][0][SD_F_FAR];
  const double dfar = e->frame[a + 1U][0][SD_F_FAR] - e->frame[a][0][SD_F_FAR];
  const float  on = (float)dfar;
  (void)memset(e->around, 0, sizeof(e->around));
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    e->dry[(e->at + (uint32_t)i) % SD_RING] = e->pressed[0][e->from + i] * (far + (on * e->into[i]));
  }
  if (e->room.there)
  {
    sd_echoed(e, a);
  }
  if (e->field.there)
  {
    sd_field_heard(e, a);
  }
  for (size_t i = 0U; e->plays && (i < SD_STRETCH); i++)
  {
    e->around[i][0] += e->beside[e->from + i][0];
    e->around[i][1] += e->beside[e->from + i][1];
  }
}

/* Stretch `a` of the block heard into `out`, the ear used to it as it goes: how loud the block is with it. */
static double sd_block_stretch(sd_engine_t *e, uint32_t a, double fade, double seconds, float *out, double heard)
{
  const bool   first = (e->begun == 0U) && (a == 0U);
  const double part = (double)(a + 1U) / (double)SD_STRETCHES;
  const double least = e->air[SD_A_LEAST] * e->air[SD_A_LEAST];
  const double faded = first ? 0.0 : (e->ear.fade + ((fade - e->ear.fade) * part)); /* running before it is heard */
  e->ear.opens[0] = e->ear.opens[1];
  e->ear.opens[1] = sd_opened(e);
  e->from = SD_STRETCH * a;
  sd_stirred(e);
  sd_hissed(e);
  if (e->worn.there)
  {
    sd_strayed(e);
  }
  if (e->ground.there)
  {
    sd_struck(e);
  }
  if (e->field.there)
  {
    sd_gritted(e, a + 1U);
  }
  sd_stretch(e, a + 1U, seconds, first);
  if (e->field.there)
  {
    sd_trapped(e, a + 1U);
    sd_dragged(e, a + 1U);
  }
  sd_surrounded(e, a + 1U);
  e->at += SD_STRETCH;
  if (first)
  {
    sd_settled(e);
  }
  const double square = sd_headphones(e, a + 1U, faded, &out[2U * SD_STRETCH * a]);
  e->ear.now += SD_NOW * (square - e->ear.now);
  e->ear.level += ((square > e->ear.level) ? e->air[SD_A_RISE] : e->air[SD_A_FALL]) * (square - e->ear.level);
  e->ear.level = fmin(e->ear.level, SD_SINKS * fmax(e->ear.now, least));
  return heard + (square / (double)SD_STRETCHES);
}

/** A block heard from `t0` to `t1`, faded to `fade`, into `out`: how loud it ends, dB(A). */
double sd_block(sd_engine_t *e, double t0, double t1, const double *ears, double fade, float *out)
{
  const double seconds = (t1 - t0) / (double)SD_STRETCHES;
  double       heard = 0.0;
  if (e->said >= 3U)
  {
    sd_ended(e, t0, t1, ears);
    for (uint32_t a = 0U; a < SD_STRETCHES; a++)
    {
      heard = sd_block_stretch(e, a, fade, seconds, out, heard);
    }
    e->begun = 1U;
    e->ear.fade = fade;
  }
  else
  {
    (void)memset(out, 0, 2U * SD_BLOCK * sizeof(float));
    e->ear.gain = 0.0;
    e->ear.fade = 0.0;
  }
  e->plays = false;
  return (10.0 / SD_LN_10) * wbc_log(fmax(heard, SD_SILENT) / SD_SILENT);
}

/** What else plays where the craft is heard over the next block, Pa: a sample at the left ear, one at the right. */
void sd_beside(sd_engine_t *e, const float *heard)
{
  (void)memcpy(e->beside, heard, sizeof(e->beside));
  e->plays = true;
}

/** The last block's pressure at the head's middle, Pa: the straight way's samples, then the floor's. */
void sd_pressed(const sd_engine_t *e, float *out)
{
  (void)memcpy(out, e->pressed, sizeof(e->pressed));
}
