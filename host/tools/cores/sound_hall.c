/** sound_hall.c - the room a far radio stands in: its hall, pads, beeps, a hull's rumble, rain. */
#include "sound_radio.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

/* A beep's second harmonic, the samples it comes in, and what of it is none; how much of it each side has. */
#define SR_SECOND 0.20f
#define SR_COMES  144.0
#define SR_NONE   1e-4
#define SR_SILENT 1e-7f
#define SR_ASIDE  0.3f
/* A pad's other side heard on a side; the overtones die as 1 / n and over its brightness as 1 / (1 + (f / f0)^2). */
#define SR_CROSS 0.55f
/* The rumble and the rain of a word of the dice; how much of the one side's rumble the other has. */
#define SR_RUMBLES 28.0f
#define SR_SHARED  0.5f
#define SR_RAINS   2.26f
/* A drop: how hard it falls, and how much of the rain it is. */
#define SR_DROP    2.2f
#define SR_PLINKS  0.07f

/** A beep in the place of the oldest, the first five of an sr_beep_t. */
void sr_beep(sr_radio_t *r, const double *beep)
{
  sr_beep_t *b = &r->beeps[r->beep_at];
  (void)memset(b, 0, sizeof *b);
  b->after = beep[0];
  b->turns = beep[1];
  b->slides = beep[2];
  b->rings = beep[3];
  b->loud = beep[4];
  b->left = 1.0;
  r->beep_at = (r->beep_at + 1U) % SR_BEEPS;
}

/** The pad `k` on its way: `told` its turns a sample, how loud, how bright, turns a sample, in so many blocks; its turns taken while it is silent alone. */
void sr_pad(sr_radio_t *r, uint32_t k, const double *told)
{
  sr_pad_t *p = &r->pads[k % SR_PADS];
  const float blocks = fmaxf(1.0f, (float)told[3]);
  const bool  still = p->loud <= 0.0f;
  p->turns = still ? told[0] : p->turns;
  p->bright = still ? (float)told[2] : p->bright;
  p->louder = ((float)told[1] - p->loud) / blocks;
  p->brighter = ((float)told[2] - p->bright) / blocks;
  p->left = blocks;
}

/** What `which` goes `to`, in so many `blocks`. */
void sr_goes(sr_radio_t *r, uint32_t which, double to, double blocks)
{
  float      *g = r->goes[which % SR_GOES];
  const float many = fmaxf(1.0f, (float)blocks);
  g[1] = ((float)to - g[0]) / many;
  g[2] = many;
}

/** A pad's block onto both sides and into the hall, none of a silent one. */
static void sr_padded(sr_radio_t *r, sr_pad_t *p)
{
  if ((p->loud > 0.0f) || (p->left > 0.0f))
  {
    const bool  goes = p->left > 0.0f;
    const float was = p->loud;
    const float dim = p->bright;
    const float now = goes ? (was + p->louder) : was;
    p->loud = (now > SR_SILENT) ? now : 0.0f;
    p->bright += goes ? p->brighter : 0.0f;
    p->left -= goes ? 1.0f : 0.0f;
    const float in = 1.0f / (float)SR_MID;
    const float send = (float)r->laid.sends[2];
    for (uint32_t w = 0U; w < SR_SIDES; w++)
    {
      const double turns = p->turns * (1.0 + (((w == 0U) ? -1.0 : 1.0) * r->laid.apart));
      const float  from = (float)p->turn[w];
      float *restrict own = &r->side[w][SR_WIDER];
      float *restrict other = &r->side[1U - w][SR_WIDER];
      for (uint32_t n = 1U; n <= SR_OVERS; n++)
      {
        const float f = (float)n * (float)turns;
        const float a = was / ((float)n * (1.0f + ((f / dim) * (f / dim))));
        const float b = p->loud / ((float)n * (1.0f + ((f / p->bright) * (f / p->bright))));
        const float on = (b - a) * in;
        for (uint32_t i = 0U; i < SR_MID; i++)
        {
          const float t = (float)i;
          const float y = (a + (on * t)) * sd_sin_turn((float)n * (from + ((float)turns * t)));
          own[i] += y;
          other[i] += SR_CROSS * y;
          r->sent[i] += send * y;
        }
      }
      const double turn = p->turn[w] + (turns * (double)SR_MID);
      p->turn[w] = turn - floor(turn);
    }
  }
}

/** The beep `b`'s block, as much of it `left` and `right`, and into the hall. */
static void sr_beeped(sr_radio_t *r, sr_beep_t *b, float left, float right)
{
  const float    send = (float)r->laid.sends[1];
  const uint32_t from = (uint32_t)fmin((double)SR_MID, (b->left > 0.0) ? fmax(0.0, ceil(b->after)) : (double)SR_MID);
  for (uint32_t i = from; i < SR_MID; i++)
  {
    b->at += 1.0;
    b->turns = b->slides + ((b->turns - b->slides) * b->rings);
    b->turn += b->turns;
    b->turn -= floor(b->turn);
    const float u = (float)b->turn;
    const float y = (float)(b->loud * (b->left * fmin(1.0, b->at / SR_COMES))) * (sd_sin_turn(u) + (SR_SECOND * sd_sin_turn(2.0f * u)));
    r->side[0][SR_WIDER + i] += left * y;
    r->side[1][SR_WIDER + i] += right * y;
    r->sent[i] += send * y;
    b->left *= b->rings;
  }
  b->left = (b->left > SR_NONE) ? b->left : 0.0;
  b->after = fmax(0.0, b->after - (double)SR_MID);
}

/** The hull's rumble, a side its own half. */
static void sr_rumbled(sr_radio_t *r, float was, float now)
{
  const float a = (float)r->laid.rumbles;
  const float on = (now - was) / (float)SR_MID;
  for (uint32_t i = 0U; i < SR_MID; i++)
  {
    const float loud = SR_RUMBLES * (was + (on * (float)i));
    const float both = SR_SHARED * sr_even(r);
    for (uint32_t w = 0U; w < SR_SIDES; w++)
    {
      r->low[w][0] += a * ((both + ((1.0f - SR_SHARED) * sr_even(r))) - r->low[w][0]);
      r->low[w][1] += a * (r->low[w][0] - r->low[w][1]);
      r->side[w][SR_WIDER + i] += loud * r->low[w][1];
    }
  }
}

/** The hall: what is sent into it round its four lines, each giving to the others, out on either side. */
static void sr_echoed(sr_radio_t *r)
{
  const float dulls = (float)r->laid.dulls;
  for (uint32_t i = 0U; i < SR_MID; i++)
  {
    float y[SR_LINES];
    float sum = 0.0f;
    for (uint32_t k = 0U; k < SR_LINES; k++)
    {
      const uint32_t back = (r->hall_at + SR_HALL) - (uint32_t)r->laid.lines[k][0];
      r->dull[k] += dulls * (r->hall[k][back % SR_HALL] - r->dull[k]);
      y[k] = (float)r->laid.lines[k][1] * r->dull[k];
      sum += y[k];
    }
    for (uint32_t k = 0U; k < SR_LINES; k++)
    {
      r->hall[k][r->hall_at] = r->sent[i] + (y[k] - (0.5f * sum));
    }
    r->hall_at = (r->hall_at + 1U) % SR_HALL;
    r->side[0][SR_WIDER + i] += y[0] + y[2];
    r->side[1][SR_WIDER + i] += y[1] + y[3];
  }
}

/** Rain on the hull over a block at the card's rate, drops in it, onto `out`. */
static void sr_rained(sr_radio_t *r, float was, float now, float *restrict out)
{
  const float over = (float)r->laid.rains[0];
  const float under = (float)r->laid.rains[1];
  const float plinks = (float)r->laid.drops[0];
  const float higher = (float)r->laid.drops[1];
  const float leaves = (float)r->laid.drops[2];
  const float often = 1.0f - (float)r->laid.drops[3];
  const float on = (now - was) / (float)SR_BLOCK;
  for (uint32_t i = 0U; i < SR_BLOCK; i++)
  {
    const float loud = was + (on * (float)i);
    for (uint32_t w = 0U; w < SR_SIDES; w++)
    {
      const float word = sr_even(r);
      r->wet[w][0] += over * (word - r->wet[w][0]);
      r->wet[w][1] += under * ((word - r->wet[w][0]) - r->wet[w][1]);
      float      *d = r->drop[w];
      const bool  falls = fabsf(word) > often;
      const float hit = falls ? (SR_DROP * sr_even(r)) : 0.0f;
      d[2] = falls ? (plinks + (higher * fabsf(hit))) : d[2];
      const float y = (hit + ((2.0f * leaves) * (sd_cos_turn(d[2]) * d[0]))) - ((leaves * leaves) * d[1]);
      d[1] = d[0];
      d[0] = y;
      out[(SR_SIDES * i) + w] += loud * ((SR_RAINS * r->wet[w][1]) + (y * SR_PLINKS));
    }
  }
}

/** How loud `which` is a block on. */
static float sr_gone(sr_radio_t *r, uint32_t which)
{
  float *g = r->goes[which];
  g[0] = fmaxf(0.0f, (g[2] > 0.0f) ? (g[0] + g[1]) : g[0]);
  g[2] -= (g[2] > 0.0f) ? 1.0f : 0.0f;
  return g[0];
}

/** The set's block at the room's rate, in the middle of both sides and into the hall. */
static void sr_stood(sr_radio_t *r)
{
  const float send = (float)r->laid.sends[0];
  for (uint32_t n = 0U; n < SR_SLOW; n++)
  {
    const float *x = &r->set[n + 1U];
    for (uint32_t p = 0U; p < SR_FINER; p++)
    {
      const uint32_t i = (n * SR_FINER) + p;
      float          sum = 0.0f;
      for (uint32_t k = 0U; k < SR_TAPS; k++)
      {
        sum += (float)r->laid.taps[p][k] * x[(SR_TAPS - 1U) - k];
      }
      r->side[0][SR_WIDER + i] = sum;
      r->side[1][SR_WIDER + i] = sum;
      r->sent[i] = send * sum;
    }
  }
}

/** The side `w` of the room at the card's rate into `out`. */
static void sr_heard(const sr_radio_t *r, uint32_t w, float *restrict out)
{
  for (uint32_t n = 0U; n < SR_MID; n++)
  {
    const float *x = &r->side[w][n + 1U];
    for (uint32_t p = 0U; p < SR_TWICE; p++)
    {
      float sum = 0.0f;
      for (uint32_t k = 0U; k < SR_WIDER; k++)
      {
        sum += (float)r->laid.wider[p][k] * x[(SR_WIDER - 1U) - k];
      }
      out[(SR_SIDES * ((n * SR_TWICE) + p)) + w] = sum;
    }
  }
}

/** The next SR_BLOCK samples, left and right each, from as loud as it `was` to `gain`, shares. */
void sr_block(sr_radio_t *r, double was, double gain, float *out)
{
  const float rumble = r->goes[SR_RUMBLE][0];
  const float rain = r->goes[SR_RAIN][0];
  for (uint32_t w = 0U; w < SR_SIDES; w++)
  {
    (void)memmove(r->side[w], &r->side[w][SR_MID], SR_WIDER * sizeof(float));
  }
  sr_received(r);
  sr_stood(r);
  for (uint32_t k = 0U; k < SR_PADS; k++)
  {
    sr_padded(r, &r->pads[k]);
  }
  for (uint32_t k = 0U; k < SR_BEEPS; k += SR_SIDES)
  {
    sr_beeped(r, &r->beeps[k], 1.0f, SR_ASIDE);
    sr_beeped(r, &r->beeps[k + 1U], SR_ASIDE, 1.0f);
  }
  sr_echoed(r);
  sr_rumbled(r, rumble, sr_gone(r, SR_RUMBLE));
  sr_heard(r, 0U, out);
  sr_heard(r, 1U, out);
  const float raining = sr_gone(r, SR_RAIN);
  if ((rain > 0.0f) || (raining > 0.0f))
  {
    sr_rained(r, rain, raining, out);
  }
  sl_let(&r->ends, out, SR_BLOCK);
  const float from = (float)was;
  const float on = (float)((gain - was) / (double)SR_BLOCK);
  for (uint32_t i = 0U; i < SR_BLOCK; i++)
  {
    const uint32_t step = i + 1U;
    const float    much = from + (on * (float)step);
    out[SR_SIDES * i] *= much;
    out[(SR_SIDES * i) + 1U] *= much;
  }
}
