/** sound_radio.c - a far radio: a throat through a mouth, a breath, a tone, static, all through a narrow set. */
#include "sound_radio.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

/* A word of the dice within one either way. */
#define SR_A_WORD 4.6566129e-10f
#define SR_SEED   0x9E3779B9U
/* How unevenly a throat beats, in time and in strength; a pulse as strong as a voice of one is loud. */
#define SR_JITTER  0.012f
#define SR_SHIMMER 0.06f
#define SR_PULSE   26.0f
/* The most turns a sample a resonance is laid at. */
#define SR_MOST 0.48f
/* A breath's hiss's share of a whole word, and a static's. */
#define SR_HISSES 3.0f
#define SR_STATIC 0.55f
/* How fast a set follows what grows louder and what falls silent, a sample; the least it takes a station for. */
#define SR_RISES 0.03f
#define SR_FALLS 0.0004f
#define SR_LEAST 0.22f
#define SR_BENDS 0.35f
/* The second way: its least samples late and how many more, its share, how slowly it and the fading go, turns a step; how deep that is. */
#define SR_LATE    5.0f
#define SR_LATER   10.0f
#define SR_OTHER   0.55f
#define SR_WANDERS 0.00065f
#define SR_FADES   0.0016f
#define SR_DEEP    0.35f

/** An even draw within one either way. */
float sr_even(sr_radio_t *r)
{
  uint32_t x = r->dice;
  x ^= x << 13U;
  x ^= x >> 17U;
  x ^= x << 5U;
  r->dice = x;
  return ((float)x * SR_A_WORD) - 1.0f;
}

size_t sr_bytes(void)
{
  return sizeof(sr_radio_t);
}

/* Total packed doubles in sr_laid_t. */
#define SR_LAID_DOUBLES 112U

static void sr_copy_laid(sr_laid_t *dst, const double *src)
{
  _Static_assert(sizeof(sr_laid_t) == (SR_LAID_DOUBLES * sizeof(double)), "sr_laid_t flat double layout");
  (void)memcpy(dst->rings, &src[0], sizeof dst->rings);
  dst->fourth = src[4];
  dst->tilt = src[5];
  dst->lifts = src[6];
  (void)memcpy(&dst->bands[0][0], &src[7], sizeof dst->bands);
  (void)memcpy(&dst->taps[0][0], &src[27], sizeof dst->taps);
  (void)memcpy(&dst->wider[0][0], &src[59], sizeof dst->wider);
  (void)memcpy(&dst->lines[0][0], &src[91], sizeof dst->lines);
  dst->dulls = src[99];
  (void)memcpy(dst->sends, &src[100], sizeof dst->sends);
  dst->apart = src[103];
  dst->rumbles = src[104];
  (void)memcpy(dst->rains, &src[105], sizeof dst->rains);
  (void)memcpy(dst->drops, &src[107], sizeof dst->drops);
  dst->rate = src[111];
}

/** A set laid by `laid`, an sr_laid_t's doubles, with nothing told yet. */
void sr_begin(sr_radio_t *r, const double *laid, uint32_t seed)
{
  (void)memset(r, 0, sizeof *r);
  sr_copy_laid(&r->laid, laid);
  r->dice = (seed ^ SR_SEED) | 1U;
  r->level = 1.0f;
  sl_begin(&r->ends, r->laid.rate * (double)(SR_FINER * SR_TWICE));
}

uint32_t sr_free(const sr_radio_t *r)
{
  return SR_ROWS - r->count;
}

/** How long what is told still takes, s. */
double sr_waits(const sr_radio_t *r)
{
  double sum = -(double)r->gone;
  for (uint32_t k = 0U; k < r->count; k++)
  {
    sum += (double)r->rows[(r->first + k) % SR_ROWS][SR_R_LONG];
  }
  return fmax(0.0, sum) / r->laid.rate;
}

/** `count` more rows after those that wait, as many as there is room for. */
void sr_rows(sr_radio_t *r, const float *rows, uint32_t count)
{
  const uint32_t most = (count < sr_free(r)) ? count : sr_free(r);
  for (uint32_t k = 0U; k < most; k++)
  {
    (void)memcpy(r->rows[(r->first + r->count) % SR_ROWS], &rows[k * SR_ROW], sizeof r->rows[0]);
    r->count++;
  }
}

static bool sr_row_done(const sr_radio_t *r, float left)
{
  return (r->count > 0U) && ((r->gone + left) >= r->rows[r->first][SR_R_LONG]);
}

/** What is asked a step on, each place on its straight way from the row before to its own. */
static void sr_asked(sr_radio_t *r, float *restrict ends)
{
  float left = (float)SR_STEP;
  while (sr_row_done(r, left))
  {
    left -= r->rows[r->first][SR_R_LONG] - r->gone;
    (void)memcpy(r->was, r->rows[r->first], sizeof r->was);
    r->first = (r->first + 1U) % SR_ROWS;
    r->count--;
    r->gone = 0.0f;
  }
  const bool   more = r->count > 0U;
  const float *to = more ? r->rows[r->first] : r->was;
  r->gone = more ? (r->gone + left) : 0.0f;
  const float share = more ? (r->gone / to[SR_R_LONG]) : 0.0f;
  for (uint32_t k = 0U; k < SR_ROW; k++)
  {
    ends[k] = r->was[k] + (share * (to[k] - r->was[k]));
  }
}

/** A throat's pulses over a step into `x`, each laid between the two samples it falls between. */
static void sr_beaten(sr_radio_t *r, const float *restrict to, float *restrict x)
{
  const float a = 1.0f / ((float)SR_STEP * (float)r->laid.rate);
  const float from = r->now[SR_R_PITCH] / (float)r->laid.rate;
  const float on = (to[SR_R_PITCH] - r->now[SR_R_PITCH]) * a;
  const float loud = r->now[SR_R_VOICE];
  const float louder = (to[SR_R_VOICE] - loud) / (float)SR_STEP;
  float       next = r->carried;
  for (uint32_t i = 0U; i < SR_STEP; i++)
  {
    const float goes = (from + (on * (float)i)) * (1.0f + r->uneven);
    const float beat = r->beat + goes;
    const float beats = (beat >= 1.0f) ? 1.0f : 0.0f;
    const float one = sr_even(r);
    const float hard = (beats * SR_PULSE) * ((loud + (louder * (float)i)) * (1.0f + (SR_SHIMMER * one)));
    r->beat = beat - beats;
    const float ago = fminf(1.0f, r->beat / fmaxf(goes, 1e-6f));
    x[i] = next + (hard * ago);
    next = hard * (1.0f - ago);
    r->uneven = (beats > 0.0f) ? (SR_JITTER * sr_even(r)) : r->uneven;
  }
  r->carried = next;
}

/** What a throat beats into `x` through its tilt and its mouth, each resonance on its way to where the step ends. */
static void sr_mouthed(sr_radio_t *r, const float *restrict to, float *restrict x)
{
  const float tilt = (float)r->laid.tilt;
  const float turns = 1.0f / (float)r->laid.rate;
  float       throat = r->throat;
  for (uint32_t i = 0U; i < SR_STEP; i++)
  {
    throat += tilt * (x[i] - throat);
    x[i] = throat;
  }
  r->throat = throat;
  for (uint32_t k = 0U; k < SR_RINGS; k++)
  {
    const float left = (float)r->laid.rings[k];
    const float turn = ((k + 1U) < SR_RINGS) ? fminf(SR_MOST, to[SR_R_RINGS + k] * turns) : (float)r->laid.fourth;
    const float ends = (2.0f * left) * sd_cos_turn(turn);
    const float back = -(left * left);
    const float on = (ends - r->coef[k]) / (float)SR_STEP;
    float       b = r->coef[k];
    float       one = r->held[k][0];
    float       two = r->held[k][1];
    for (uint32_t i = 0U; i < SR_STEP; i++)
    {
      b += on;
      const float y = (((1.0f - b) - back) * x[i]) + ((b * one) + (back * two));
      two = one;
      one = y;
      x[i] = y;
    }
    r->coef[k] = ends;
    r->held[k][0] = one;
    r->held[k][1] = two;
  }
}

/** A breath's hiss and a tone over a step, onto `x`. */
static void sr_breathed(sr_radio_t *r, const float *restrict to, float *restrict x)
{
  const float per = 1.0f / (float)SR_STEP;
  const float turns = 1.0f / (float)r->laid.rate;
  const float hiss = r->now[SR_R_HISS];
  const float louder = (to[SR_R_HISS] - hiss) * per;
  const float left = 1.0f / (1.0f + ((0.5f * SD_TURN_RAD) * (to[SR_R_BROAD] * turns)));
  const float b = (2.0f * left) * sd_cos_turn(fminf(SR_MOST, to[SR_R_HISS_HZ] * turns));
  const float back = -(left * left);
  const float peak = 1.0f + back;
  const float tone = r->now[SR_R_TONE];
  const float tones = (to[SR_R_TONE] - tone) * per;
  const float goes = r->now[SR_R_TONE_HZ] * turns;
  const float faster = ((to[SR_R_TONE_HZ] * turns) - goes) * per;
  for (uint32_t i = 0U; i < SR_STEP; i++)
  {
    const float in = (float)i;
    const float w = (SR_HISSES * (hiss + (louder * in))) * sr_even(r);
    const float y = (peak * w) + ((b * r->breath[0]) + (back * r->breath[1]));
    r->breath[1] = r->breath[0];
    r->breath[0] = y;
    r->tone += goes + (faster * in);
    r->tone -= floorf(r->tone);
    x[i] += y + ((tone + (tones * in)) * sd_sin_turn(r->tone));
  }
}

/** What is sent, `x`, as the set gives it: lifted, in its band, static with it, as loud as the set holds all it hears. */
static void sr_banded(sr_radio_t *r, const float *restrict to, float *restrict x)
{
  const float lifts = (float)r->laid.lifts;
  const float still = r->now[SR_R_STATIC];
  const float stiller = (to[SR_R_STATIC] - still) / (float)SR_STEP;
  for (uint32_t i = 0U; i < SR_STEP; i++)
  {
    const float sent = x[i] + (lifts * (x[i] - r->last));
    r->last = x[i];
    x[i] = sent + (SR_STATIC * ((still + (stiller * (float)i)) * sr_even(r)));
  }
  for (uint32_t k = 0U; k < SR_BANDS; k++)
  {
    const double *c = r->laid.bands[k];
    float         one = r->band[k][0];
    float         two = r->band[k][1];
    for (uint32_t i = 0U; i < SR_STEP; i++)
    {
      const float y = ((float)c[0] * x[i]) + one;
      one = (((float)c[1] * x[i]) - ((float)c[3] * y)) + two;
      two = ((float)c[2] * x[i]) - ((float)c[4] * y);
      x[i] = y;
    }
    r->band[k][0] = one;
    r->band[k][1] = two;
  }
  for (uint32_t i = 0U; i < SR_STEP; i++)
  {
    const float now = fabsf(x[i]);
    r->level += ((now > r->level) ? SR_RISES : SR_FALLS) * (now - r->level);
    const float y = x[i] / fmaxf(SR_LEAST, r->level);
    x[i] = y / (1.0f + (SR_BENDS * fabsf(y)));
  }
}

/** ... and come by two ways that drift, fading, as loud as the row has it. */
static void sr_drifted(sr_radio_t *r, const float *restrict to, float *restrict x)
{
  r->wander[0] = (r->wander[0] + SR_WANDERS) - floorf(r->wander[0] + SR_WANDERS);
  r->wander[1] = (r->wander[1] + SR_FADES) - floorf(r->wander[1] + SR_FADES);
  const float late = SR_LATE + (SR_LATER * (0.5f + (0.5f * sd_sin_turn(r->wander[0]))));
  const float whole = floorf(late);
  const float part = late - whole;
  const float fades = 1.0f - (SR_DEEP * (0.5f + (0.5f * sd_sin_turn(r->wander[1]))));
  const float loud = r->now[SR_R_LOUD] * fades;
  const float louder = ((to[SR_R_LOUD] * fades) - loud) / (float)SR_STEP;
  for (uint32_t i = 0U; i < SR_STEP; i++)
  {
    const uint32_t at = r->again_at;
    const uint32_t back = (at + SR_AGAIN) - (uint32_t)whole;
    r->again[at] = x[i];
    const float other = r->again[back % SR_AGAIN] + (part * (r->again[(back - 1U) % SR_AGAIN] - r->again[back % SR_AGAIN]));
    r->again_at = (at + 1U) % SR_AGAIN;
    x[i] = (loud + (louder * (float)i)) * (x[i] + (SR_OTHER * other));
  }
}

/** The set's next block into `set`, after its last samples before. */
void sr_received(sr_radio_t *r)
{
  (void)memmove(r->set, &r->set[SR_SLOW], SR_TAPS * sizeof(float));
  for (uint32_t s = 0U; s < (SR_SLOW / SR_STEP); s++)
  {
    float *x = &r->set[SR_TAPS + (s * SR_STEP)];
    float  ends[SR_ROW];
    sr_asked(r, ends);
    sr_beaten(r, ends, x);
    sr_mouthed(r, ends, x);
    sr_breathed(r, ends, x);
    sr_banded(r, ends, x);
    sr_drifted(r, ends, x);
    (void)memcpy(r->now, ends, sizeof r->now);
  }
}
