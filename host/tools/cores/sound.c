/** sound.c - a craft heard a block at a time: its blades, tones and noise along two ways, the head they reach, the ear used to it. */
#include "sound.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "sound_libm.h"

/* A source's pressure a metre off by its strength: one over four pi of it. */
#define INV_FOUR_PI 0.07957747154594767
#define TWO_PI 6.283185307179586
/* What an ear is used to before it has heard any: 65 dB's mean square, Pa2; 0 dB's. */
#define SD_USED   1.26e-3
#define SD_SILENT 4e-10

size_t sd_bytes(void)
{
  return sizeof(sd_engine_t);
}

/** An engine begun, silent: its craft's `hubs` as `laid`, its airframe's noises' colours `body`, the `air`, its noise by `seed`. */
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
  e->level = SD_USED;
  sd_coloured(e, body);
  sd_eared(e);
  sd_cut(e);
}

/** The craft's states let go: what comes next is another flight, its first block on its own ends. */
void sd_cut(sd_engine_t *e)
{
  e->said = 0U;
  e->begun = 0U;
  for (uint32_t w = 0U; w < SD_WAYS; w++)
  {
    for (uint32_t h = 0U; h <= SD_HUBS; h++)
    {
      e->lags[w][h] = 0.0;
    }
  }
}

/** Farassat's formulation 1 on the ear's own clock of `rate` samples a second, a sample late: the loads' sum's change over the
    sound's speed, the near sum itself, the volumes' second change; the sums' last kept - a flight's `first` stretch as if it
    had stood at its first sample before: from none to a load in a sample was a crack of 130 dB. */
static void sd_radiated(sd_engine_t *e, uint32_t way, double rate, bool first)
{
  const float *load = e->sums.load;
  const float *near = e->sums.near;
  const float *volume = e->sums.volume;
  const float  kl = (float)(((INV_FOUR_PI / e->air[SD_A_C]) * 0.5) * rate);
  const float  kn = (float)INV_FOUR_PI;
  const float  kv = (float)((INV_FOUR_PI * rate) * rate);
  float       *out = &e->heard[way][e->from];
  float        l2 = first ? load[0] : e->load[way][0];
  float        l1 = first ? load[0] : e->load[way][1];
  float        n1 = first ? near[0] : e->near[way];
  float        v2 = first ? volume[0] : e->volume[way][0];
  float        v1 = first ? volume[0] : e->volume[way][1];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    out[i] += ((kl * (load[i] - l2)) + (kn * n1)) + (kv * ((volume[i] - v1) - (v1 - v2)));
    l2 = l1;
    l1 = load[i];
    n1 = near[i];
    v2 = v1;
    v1 = volume[i];
  }
  e->load[way][0] = l2;
  e->load[way][1] = l1;
  e->near[way] = n1;
  e->volume[way][0] = v2;
  e->volume[way][1] = v1;
}

/** The airframe's place `k` (SD_FRAMED's) through a stretch from end `a` along way `way`, a sample a place. */
static void sd_framed(const sd_engine_t *e, uint32_t a, uint32_t way, uint32_t k, float *restrict out)
{
  const double ends[4] = {e->frame[a - 1U][way][k], e->frame[a][way][k], e->frame[a + 1U][way][k], e->frame[a + 2U][way][k]};
  sd_smooth(e->into, ends, out);
}

/** The airframe's noises a stretch from end `a`, heard along way `way`. */
static void sd_shed(sd_engine_t *e, uint32_t a, uint32_t way)
{
  const double a_metre = e->air[SD_A_RATE] / e->air[SD_A_C];
  const float  late = (float)a_metre;
  sd_framed(e, a, way, SD_F_FAR, e->far);
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    e->lag[i] = e->far[i] * late;
  }
  for (uint32_t k = 0U; k < SD_BODY; k++)
  {
    sd_framed(e, a, way, SD_F_NOISE + k, e->env);
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      e->env[i] /= e->far[i];
    }
    sd_lagged(e, (SD_HUBS * SD_BLADES) + k, e->lag, e->env, &e->heard[way][e->from]);
  }
}

/** A stretch of `seconds` heard along both ways from end `a`, a flight's `first` or not. */
static void sd_stretch(sd_engine_t *e, uint32_t a, double seconds, bool first)
{
  for (uint32_t w = 0U; w < SD_WAYS; w++)
  {
    (void)memset(&e->sums, 0, sizeof(e->sums));
    (void)memset(&e->heard[w][e->from], 0, SD_STRETCH * sizeof(float));
    for (uint32_t h = 0U; h < e->hubs; h++)
    {
      const double whole = sd_rowed(e, a, w, h, seconds);
      sd_blades(e, h, w);
      sd_swung(e, h);
      sd_toned(e, &e->laid[h][SD_L_ORDERS], whole, &e->heard[w][e->from]);
    }
    sd_shed(e, a, w);
    sd_radiated(e, w, (double)SD_STRETCH / seconds, first);
  }
}

/** The block's ends told: those the one before told carried over, the rest between `t0` and `t1` and one past it. */
static void sd_ended(sd_engine_t *e, double t0, double t1, const double *ears)
{
  if (e->begun != 0U)
  {
    (void)memcpy(e->told[0], e->told[SD_STRETCHES], SD_CARRIED * sizeof(e->told[0]));
    (void)memcpy(e->frame[0], e->frame[SD_STRETCHES], SD_CARRIED * sizeof(e->frame[0]));
  }
  for (uint32_t end = (e->begun != 0U) ? SD_CARRIED : 0U; end < SD_ENDS; end++)
  {
    const double into = ((double)end - 1.0) / (double)SD_STRETCHES;
    double       ear[9];
    for (uint32_t k = 0U; k < 9U; k++)
    {
      ear[k] = ears[k] + ((ears[9U + k] - ears[k]) * into);
    }
    sd_ways(e, end, t0 + ((t1 - t0) * into), ear);
  }
}

/** A block heard between the craft's times `t0` and `t1` by an ear that goes from `ears` to `ears + 9` (its place, its right
    hand's way, its speed), faded to `fade` by its end, into `out` (left and right a sample): how loud it was there, dB(A).
    The ear gets used to a louder sound soon and to a quieter one slowly, by half of either in dB. */
double sd_block(sd_engine_t *e, double t0, double t1, const double *ears, double fade, float *out)
{
  const double seconds = (t1 - t0) / (double)SD_STRETCHES;
  double       heard = 0.0;
  if (e->said >= 3U)
  {
    sd_ended(e, t0, t1, ears);
    for (uint32_t a = 0U; a < SD_STRETCHES; a++)
    {
      const bool   first = (e->begun == 0U) && (a == 0U);
      const double part = (double)(a + 1U) / (double)SD_STRETCHES;
      const double least = e->air[SD_A_LEAST] * e->air[SD_A_LEAST];
      const double faded = first ? 0.0 : (e->fade + ((fade - e->fade) * part)); /* running before it is heard */
      const double next = (faded * e->air[SD_A_LEVEL]) / sqrt(sqrt(fmax(e->level, least)));
      e->from = SD_STRETCH * a;
      sd_hissed(e);
      sd_stretch(e, a + 1U, seconds, first);
      e->at += SD_STRETCH;
      if (first)
      {
        sd_settled(e);
      }
      const double square = sd_headphones(e, a + 1U, e->gain, next, &out[2U * SD_STRETCH * a]);
      heard += square / (double)SD_STRETCHES;
      e->level += ((square > e->level) ? e->air[SD_A_RISE] : e->air[SD_A_FALL]) * (square - e->level);
      e->gain = next;
    }
    e->begun = 1U;
    e->fade = fade;
  }
  else
  {
    (void)memset(out, 0, 2U * SD_BLOCK * sizeof(float));
    e->gain = 0.0;
    e->fade = 0.0;
  }
  return 10.0 * log10(fmax(heard, SD_SILENT) / SD_SILENT);
}

/** The last block's pressure at the head's middle, Pa: the straight way's samples, then the floor's. */
void sd_pressed(const sd_engine_t *e, float *out)
{
  (void)memcpy(out, e->heard, sizeof(e->heard));
}
