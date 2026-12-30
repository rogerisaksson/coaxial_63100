/** sound_room.c - the room a craft is heard in: what comes back of its sound from the walls, from every side at once. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* A sound's level gone down by 60 dB is a thousandth of its pressure. */
#define SD_GONE_LN 6.907755278982137
/* So little is always put in: lines gone still count in numbers a processor takes a hundred times as long over. */
#define SD_BREATH 1e-18f
/* One over the root of the lines: what goes round loses nothing by being turned into the others. */
#define SD_EACH 0.125f
/* As many echoes have come in by a way as the room goes into a ball so broad: a room's share of that ball's radius's cube, an echo. The
   first line's is the second: the floor's own is heard as a way of its own. */
#define SD_BALL  0.238732414637843
#define SD_FIRST 1.5
/* A way from wall to wall, a share of the side of a cube as large: four of its volume over its walls. */
#define SD_ACROSS 0.6666666666666667
#define SD_THIRD  0.3333333333333333
/* The most of a line's sound that a sample on either side of it has: over it the shortest waves would come back. */
#define SD_DULLEST 0.25
/* Two ears have half of a room's sound in common where the head's radius is so many radians of its waves (Lindevald and Benade, JASA 80,
   661): under that they hear the room as one ear does. The root of a half. */
#define SD_ALIKE 0.775
/* So little of a craft in it is none, a share. */
#define SD_SHUT 0.02f
#define SD_BOTH  0.70710678f

/* What eight's field is counted by, x^3 + x + 1: three doublings of one come round to it. */
#define SD_FIELD 11U
/* Which bits of a line's number turn its three ways besides: of 600 such three, the one by which no octave of what a click is heard as in the
   lodge is half a dB over another, and what either ear has is least alike. */
static const uint32_t sd_crossed[3] = {17U, 59U, 21U};

/** Which way line `k` takes a sound in - `turned` none - or gives it to the left ear, once, or to the right, twice: its number's two halves put
    together, the lower turned so often in the field of eight. No two of the three have a part in one another, and none is gathered in one
    line when the lines are turned. */
static float sd_which_way(uint32_t k, uint32_t turned)
{
  uint32_t low = k % 8U;
  for (uint32_t n = 0U; n < turned; n++)
  {
    low = ((low << 1U) ^ ((low >> 2U) * SD_FIELD)) % 8U;
  }
  uint32_t odd = (low & (7U - (k / 8U))) ^ (k & sd_crossed[turned]);
  odd ^= odd >> 4U;
  odd ^= odd >> 2U;
  odd ^= odd >> 1U;
  return 1.0f - (2.0f * (float)(odd & 1U));
}

/** Two lines' stretches made their sum and their difference. */
static inline void sd_paired(float *restrict one, float *restrict other)
{
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float was = one[i];
    one[i] = was + other[i];
    other[i] = was - other[i];
  }
}

/** The lines turned into one another, `x`: each pair's sum and difference, then each pair of pairs', till every one has some of all. */
static void sd_turned_round(float (*restrict x)[SD_STRETCH])
{
  for (size_t apart = 1U; apart < SD_LINES; apart *= 2U)
  {
    for (size_t j = 0U; j < (SD_LINES / 2U); j++)
    {
      const size_t k = ((j / apart) * (2U * apart)) + (j % apart);
      sd_paired(x[k], x[k + apart]);
    }
  }
}

/** Line `k`'s stretch as it comes out: what the walls leave of it, `dulled` as they dull it or not at all, and that at both ears. */
static void sd_come_out(sd_room_t *r, size_t k, float dulled)
{
  const float *restrict was = &r->line[k][((r->at + SD_LINE) - (r->back[k] + 1U)) % SD_LINE];
  float *restrict       y = r->out[k];
  float *restrict       left = r->ears[0];
  float *restrict       right = r->ears[1];
  const float           beside = dulled * r->beside[k];
  const float           own = r->keeps[k] - (2.0f * beside);
  const float           to_left = r->gives[0][k];
  const float           to_right = r->gives[1][k];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    y[i] = (own * was[i + 1U]) + (beside * (was[i] + was[i + 2U]));
    left[i] += to_left * y[i];
    right[i] += to_right * y[i];
  }
}

/** Line `k` given a stretch: its part of the sound `x`, and of what the lines had. */
static void sd_put_in(sd_room_t *r, size_t k, const float *restrict x)
{
  const float           takes = r->takes[k];
  const float *restrict y = r->out[k];
  float *restrict       to = &r->line[k][r->at];
  float *restrict       again = &r->line[k][r->at + SD_LINE];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float in = (takes * x[i]) + (SD_EACH * y[i]);
    to[i] = in;
    again[i] = in;
  }
}

/** The room a stretch on under `x`, `dulled` or not: what of it comes to either ear. */
static void sd_round(sd_room_t *r, const float *restrict x, float dulled)
{
  (void)memset(r->ears, 0, sizeof(r->ears));
  for (size_t k = 0U; k < SD_LINES; k++)
  {
    sd_come_out(r, k, dulled);
  }
  sd_turned_round(r->out);
  for (size_t k = 0U; k < SD_LINES; k++)
  {
    sd_put_in(r, k, x);
  }
  r->at = (r->at + SD_STRETCH) % SD_LINE;
}

/** The room silent. */
void sd_emptied_room(sd_engine_t *e)
{
  (void)memset(e->room.line, 0, sizeof(e->room.line));
  (void)memset(e->room.low, 0, sizeof(e->room.low));
}

/** How much of one sample is heard in the room in all at an ear, squared, none of it dulled: its lines asked for so many `samples`. */
static double sd_rung(sd_engine_t *e, uint32_t samples)
{
  float  click[SD_STRETCH] = {1.0f};
  double square = 0.0;
  sd_emptied_room(e);
  for (uint32_t n = 0U; n < samples; n += SD_STRETCH)
  {
    sd_round(&e->room, click, 0.0f);
    click[0] = 0.0f;
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      const double left = (double)e->room.ears[0][i];
      const double right = (double)e->room.ears[1][i];
      square += 0.5 * ((left * left) + (right * right));
    }
  }
  sd_emptied_room(e);
  return square;
}

/** The room laid by its numbers `room` (SD_ROOM), none where it is not to be heard: a line an echo, that comes in after what comes straight - a
    way from wall to wall - as the room's size has it, as much softer as its way is longer. */
void sd_roomed(sd_engine_t *e, const double *room)
{
  sd_room_t   *r = &e->room;
  const double rate = e->air[SD_A_RATE];
  r->there = room[SD_O_LOUD] > 0.0;
  if (r->there)
  {
    const double large = room[SD_O_LARGE];
    const double across = SD_ACROSS * wbc_power(large, SD_THIRD);
    const double a_way = (SD_GONE_LN / room[SD_O_LASTS]) / rate; /* what a sample's way takes of a pressure, its logarithm */
    /* over SD_O_DULL a sound lasts half as long: a line's two neighbours take as much of it there as the walls do */
    const double wave = (double)sd_sin_turn((float)(0.5 * fmin(0.5, room[SD_O_DULL] / rate)));
    for (uint32_t k = 0U; k < SD_LINES; k++)
    {
      const double way = wbc_power(((across * across) * across) + ((SD_BALL * large) * ((double)k + SD_FIRST)), SD_THIRD);
      const double samples = fmin(fmax(floor(((way - across) / e->air[SD_A_C]) * rate), (double)SD_STRETCH + 1.0), (double)SD_LINE - 1.0);
      const double keeps = wbc_exp(-a_way * samples);
      r->back[k] = (uint32_t)samples;
      r->keeps[k] = (float)keeps;
      r->beside[k] = (float)(keeps * fmin(SD_DULLEST, (1.0 - keeps) / ((4.0 * wave) * wave)));
      r->takes[k] = sd_which_way(k, 0U);
      r->gives[0][k] = sd_which_way(k, 1U) * (float)(across / way);
      r->gives[1][k] = sd_which_way(k, 2U) * (float)(across / way);
    }
    const double x = (SD_ALIKE * e->air[SD_A_C]) / (e->air[SD_A_HEAD] * rate);
    r->alike = (float)(x / (1.0 + x));
    r->lasts = (uint32_t)((room[SD_O_LASTS] * rate) / (double)SD_STRETCH);
    r->loud = (float)(room[SD_O_LOUD] / sqrt(sd_rung(e, (uint32_t)(room[SD_O_LASTS] * rate))));
  }
}

/** What came out of the lines laid at both ears, their low tones the same at either. */
static void sd_at_ears(sd_room_t *r)
{
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    r->low[0] += r->alike * (r->ears[0][i] - r->low[0]);
    r->low[1] += r->alike * (r->ears[1][i] - r->low[1]);
    const float both = SD_BOTH * (r->low[0] + r->low[1]);
    r->heard[i][0] = r->loud * ((r->ears[0][i] - r->low[0]) + both);
    r->heard[i][1] = r->loud * ((r->ears[1][i] - r->low[1]) + both);
  }
}

/** What a click is heard as in the room, so many `stretches` of it at both ears, into `out`; the room silent again after it. */
void sd_clicked(sd_engine_t *e, uint32_t stretches, float *out)
{
  float click[SD_STRETCH] = {1.0f};
  sd_emptied_room(e);
  for (uint32_t n = 0U; n < stretches; n++)
  {
    sd_round(&e->room, click, 1.0f);
    click[0] = 0.0f;
    sd_at_ears(&e->room);
    (void)memcpy(&out[((size_t)n * SD_STRETCH) * 2U], e->room.heard, sizeof(e->room.heard));
  }
  sd_emptied_room(e);
}

/** A stretch of the room from end `a`: what comes straight, as loud as it is a metre off, put into it as far as the craft is in there, and what is
    heard of it laid at both ears as far as they are; emptied where neither has been for as long as it rings. */
void sd_echoed(sd_engine_t *e, uint32_t a)
{
  sd_room_t   *r = &e->room;
  const float *from = e->field.open[a];
  const float *to = e->field.open[a + 1U];
  const bool   open = (from[0] + to[0]) > SD_SHUT;
  float        in[SD_STRETCH];
  if (open)
  {
    r->rings = r->lasts;
  }
  else if (r->rings == 1U)
  {
    sd_emptied_room(e);
  }
  else
  {
    /* it rings on, or stands still. */
  }
  if (open || (r->rings > 1U))
  {
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      in[i] = (e->dry[(e->at + (uint32_t)i) % SD_RING] * (from[0] + ((to[0] - from[0]) * e->into[i]))) + SD_BREATH;
    }
    sd_round(r, in, 1.0f);
    sd_at_ears(r);
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      const float heard = from[1] + ((to[1] - from[1]) * e->into[i]);
      e->around[i][0] += heard * r->heard[i][0];
      e->around[i][1] += heard * r->heard[i][1];
    }
  }
  r->rings -= (r->rings > 0U) ? 1U : 0U;
}
