/** sound_loose.c - what is loose on a craft: clicks in its blades' grips, servos that tremble, a small screw in its shell, a lead and a belt's slack strand
    that swing till they strike. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* How loose what is loose on a craft is, a share of what that is told: at the least and at the most, by its luck; how much more or less taut a strand is, a
   share. A blade's load turns over within this much of what that bears as the craft hangs, either way; the servos work half as hard as they can where it changes
   by so many times that a second, and tremble so often then. All assumed. */
#define SD_TIGHT      0.3f
#define SD_SLACK      1.2f
#define SD_TAUT       0.1f
#define SD_TURNS_OVER 0.1
#define SD_STEERS     20.0
#define SD_SHAKES     90.0
/* How often a turn of the head the screw is shaken loose. */
#define SD_SHAKEN 0.12
/* A strand sinks out by what it is thrown at over so many times its swing's square: a string's. So little of its pull is always left. As far out as this over its
   room it strikes as hard as it can. */
#define SD_STRING   32.0
#define SD_SLACKEST 0.03
#define SD_FARTHEST 3.0
/* No strand's swing's square and its wheel's turn's are so alike as this, Hz4. */
#define SD_NO_SWING 1e-6
/* Twice a swing a strand is as far out as it goes, no two alike: this much of a half at the least, so much more at the most. */
#define SD_EVEN 0.85f
#define SD_ODD  0.3f
/* ... nor as far: it meets what it hangs beside at this much of its room at the least, so much more at the most. */
#define SD_GRAZES    0.8
#define SD_SWINGS_BY 0.4
/* How much of a strand's blow the higher of its two beats has; how long it runs along the other strand, s, and what of that blow a tooth's tick there has. */
#define SD_HIGHER  0.5f
#define SD_MEETS_S 0.012f
#define SD_TICKS   0.35f
/* A belt skips its small wheel once so little of its slack strand's pull is left, a share, so many teeth a second where none is: 17 in a printer's, filmed
   (youtu.be/OldC8ceAzIU), two and three at a time. What each beat has of such a crack: from 250 Hz to 8 kHz they lie within 12 dB there. */
#define SD_SKIPS_AT 0.1
#define SD_SKIPS_HZ 17.0
static const float sd_cracks[SD_KNOCKS] = {0.35f, 0.5f, 0.35f, 0.25f, 0.0f, 0.0f, 0.6f, 0.6f};

/** How a thing bounces: how much of the one before a bounce is, as hard and as far apart; how far the first two are apart, s, at the least and how much more at
    the most; still, when they are nearer than this, s. A small screw as one filmed in a keyboard (youtu.be/eX99GNYcyKU); a strand as a cable filmed in a carbon
    frame (youtu.be/e7KM_scFRKQ): ticks 4 to 7 ms apart, 20 dB down in 40. */
typedef struct
{
  float hard;
  float nearer;
  float first;
  float further;
  float lies;
} sd_bounds_t;

static const sd_bounds_t sd_screwed = {0.83f, 0.83f, 0.007f, 0.008f, 0.0043f};
static const sd_bounds_t sd_strung = {0.73f, 0.95f, 0.005f, 0.002f, 0.0033f};

/** A share no one foresees: `dice` thrown on. */
static float sd_shared_out(uint32_t *dice)
{
  uint32_t x = *dice;
  x ^= x << 13U;
  x ^= x >> 17U;
  x ^= x << 5U;
  *dice = x;
  return (float)x * SD_A_WORD;
}

/** How loose all is on this craft this time, each strand by itself, by the field's dice. */
void sd_loosened(sd_field_t *f)
{
  sd_loose_t *l = &f->loose;
  (void)memset(l, 0, sizeof(*l));
  l->luck = SD_TIGHT + ((SD_SLACK - SD_TIGHT) * sd_shared_out(&f->dice));
  for (uint32_t k = 0U; k <= SD_STRUNG; k++)
  {
    l->taut[k] = 1.0f + (SD_TAUT * ((2.0f * sd_shared_out(&f->dice)) - 1.0f));
  }
}

/** What clicks and trembles on the craft in the state it is heard in, put to so `many` knocks a second and all of them, each by how hard it is, `loud`: each
    blade once in its grip as its load turns over; the servos as they steer it. */
void sd_rattled(const sd_engine_t *e, double *many, double *loud)
{
  for (uint32_t h = 0U; h < e->hubs; h++)
  {
    const double *laid = e->laid[h];
    const double  bears = e->states[e->heard_row][(SD_HUB + (h * SD_OF_HUB)) + SD_H_THRUST];
    const double  least = SD_TURNS_OVER * laid[SD_L_HANGS];
    const double  goes = fabs(e->slopes[e->heard_row][h][0]);
    const double  steers = goes / (goes + (SD_STEERS * laid[SD_L_HANGS]));
    const double  clicks = ((laid[SD_L_CLICKS] > 0.0) ? laid[SD_L_BLADES] : 0.0) * ((goes * least) / ((0.5 * TWO_PI) * ((least * least) + (bears * bears))));
    const double  shakes = ((laid[SD_L_SHAKES] > 0.0) ? SD_SHAKES : 0.0) * steers;
    *many += clicks + shakes;
    *loud += (clicks * laid[SD_L_CLICKS]) + ((shakes * laid[SD_L_SHAKES]) * steers);
  }
}

/** Hub `h` in the state heard. */
static const double *sd_hub_of(const sd_engine_t *e, uint32_t h)
{
  return &e->states[e->heard_row][SD_HUB + (h * SD_OF_HUB)];
}

/** What of its pull the strand at hub `h`, so `taut`, has left on its slack side as its hub is loaded, a share: none, and less than none. */
static double sd_left_taut(const sd_engine_t *e, uint32_t h, double taut)
{
  return taut - (e->laid[h][SD_L_STRAND + SD_N_SLACKS] * fabs(sd_hub_of(e, h)[SD_H_TORQUE]));
}

/** How often the strand at hub `h`, so `taut`, swings in the state heard, Hz, and how far out that takes it to either side, `outs`, over its room there: by the
    pull its hub's load leaves it, how fast what it hangs in is thrown about, and its wheel's runout, the more the nearer that turns to its own swing. */
static double sd_hangs(const sd_engine_t *e, uint32_t h, double taut, double *outs)
{
  const double *laid = &e->laid[h][SD_L_STRAND];
  const double *hub = sd_hub_of(e, h);
  const double  square = (laid[SD_N_HZ] * laid[SD_N_HZ]) * fmax(SD_SLACKEST, sd_left_taut(e, h, taut));
  const double  thrown = ((laid[SD_N_THROWN] * hub[SD_H_THRUST]) - laid[SD_N_HELD]) - (laid[SD_N_TURNED] * sd_hub_of(e, 0U)[SD_H_TORQUE]);
  const double  sinks = fabs(thrown) / (SD_STRING * square);
  const double  turns = hub[SD_H_OMEGA] / TWO_PI;
  const double  driven = turns * turns;
  const double  apart = square - driven;
  const double  damped = (laid[SD_N_DAMPS] * laid[SD_N_DAMPS]) * (square * driven);
  const double  runs = (laid[SD_N_RUNS] * driven) / sqrt((apart * apart) + (damped + SD_NO_SWING));
  outs[0] = (((thrown > 0.0) ? sinks : 0.0) + runs) / laid[SD_N_ROOM];
  outs[1] = (((thrown > 0.0) ? 0.0 : sinks) + runs) / laid[SD_N_ROOM + 1U];
  return sqrt(square) * fmin(1.0, driven); /* in a craft that stands still nothing swings */
}

/** The strand at hub `h` a stretch on: as far out as it goes twice a swing, to one side and to the other; it strikes there where that is further than the room it
    has, as fast as it still goes then: it grazes oftener than it knocks. */
static void sd_swung(sd_engine_t *e, uint32_t h)
{
  sd_field_t    *f = &e->field;
  sd_loose_t    *l = &f->loose;
  const uint32_t k = 1U + h;
  const double  *laid = &e->laid[h][SD_L_STRAND];
  const float    rate = (float)e->air[SD_A_RATE];
  double         outs[2];
  const double   hz = sd_hangs(e, h, (double)l->taut[k], outs);
  const float    chance = sd_shared_out(&f->dice);
  const float    odd = sd_shared_out(&f->dice);
  const bool     there = l->swings[k] < (float)SD_STRETCH;
  const double   room = laid[SD_N_ROOM + l->side[k]];
  const double   far = fmin(outs[l->side[k]], SD_FARTHEST);
  const double   grazes = SD_GRAZES + (SD_SWINGS_BY * (double)chance);
  const bool     strikes = there && (hz > 0.0) && (far > grazes);
  const double   goes = ((TWO_PI * hz) * room) * sqrt(fmax(0.0, (far * far) - (grazes * grazes)));
  l->hard[k] = strikes ? ((float)(laid[SD_N_LOUD] * goes) * l->luck) : l->hard[k];
  l->apart[k] = strikes ? ((sd_strung.first + (sd_strung.further * odd)) * rate) : l->apart[k];
  l->till[k] = strikes ? fmaxf(l->swings[k], 0.0f) : l->till[k];
  l->meets[k] = (strikes && (l->side[k] == 1U) && (laid[SD_N_TEETH] > 0.0)) ? (SD_MEETS_S * rate) : l->meets[k];
  l->side[k] ^= there ? 1U : 0U;
  l->swings[k] += (there ? ((rate * (SD_EVEN + (SD_ODD * odd))) / (float)(2.0 * fmax(hz, 1.0))) : 0.0f) - (float)SD_STRETCH;
}

/** The small screw a stretch on: shaken loose by the turns of the head it is under. */
static void sd_shaken(sd_engine_t *e)
{
  sd_field_t  *f = &e->field;
  sd_loose_t  *l = &f->loose;
  const float  rate = (float)e->air[SD_A_RATE];
  const double turns = fabs(sd_hub_of(e, 0U)[SD_H_OMEGA]) / TWO_PI;
  const double screw = e->laid[0][SD_L_SCREW];
  const float  shaken = (float)(((screw > 0.0) ? SD_SHAKEN : 0.0) * ((turns * (double)SD_STRETCH) / e->air[SD_A_RATE]));
  const bool   loose = (sd_shared_out(&f->dice) < shaken) && (l->hard[0] <= 0.0f);
  const float  size = sd_shared_out(&f->dice);
  const float  wide = sd_shared_out(&f->dice);
  l->hard[0] = loose ? (((float)screw * (size * size)) * l->luck) : l->hard[0];
  l->apart[0] = loose ? ((sd_screwed.first + (sd_screwed.further * wide)) * rate) : l->apart[0];
  l->till[0] = loose ? (wide * (float)SD_STRETCH) : l->till[0];
}

/** What bounces as `how` a stretch on, thing `k` into the beat `of` of what it strikes and the next, by their `shares`: the less and the sooner each time till it
    lies. Whether it does now. */
static bool sd_bounced(sd_loose_t *l, uint32_t k, const sd_bounds_t *how, float rate, uint32_t of, const float *shares)
{
  const bool     now = (l->hard[k] > 0.0f) && (l->till[k] < (float)SD_STRETCH);
  const uint32_t at = now ? (uint32_t)l->till[k] : 0U;
  const float    hard = now ? l->hard[k] : 0.0f;
  l->blows[at][of] += shares[0] * hard;
  l->blows[at][of + 1U] += shares[1] * hard;
  l->till[k] += (now ? l->apart[k] : 0.0f) - ((l->hard[k] > 0.0f) ? (float)SD_STRETCH : 0.0f);
  l->apart[k] *= now ? how->nearer : 1.0f;
  l->hard[k] = (l->apart[k] < (how->lies * rate)) ? 0.0f : (l->hard[k] * (now ? how->hard : 1.0f));
  return now;
}

/** Where the strand at hub `h` runs along the other one their teeth tick by, into the beat `of` of what they are in and the next. Whether they do. */
static bool sd_ticked(sd_engine_t *e, uint32_t h, uint32_t of)
{
  sd_loose_t    *l = &e->field.loose;
  const uint32_t k = 1U + h;
  const double   turns = fabs(sd_hub_of(e, h)[SD_H_OMEGA]) / TWO_PI;
  const float    many = fmaxf((float)((e->laid[h][SD_L_STRAND + SD_N_TEETH] * turns) / e->air[SD_A_RATE]), SD_A_WORD);
  const float    loud = SD_TICKS * l->hard[k];
  const float    meets = fminf(fmaxf(l->meets[k], 0.0f), (float)SD_STRETCH);
  for (size_t i = 0U; i < (size_t)meets; i++)
  {
    const float word = sd_shared_out(&e->field.dice) / many;
    const float tick = loud * ((word < 1.0f) ? (word - 0.5f) : 0.0f);
    l->blows[i][of] += tick;
    l->blows[i][of + 1U] += tick;
  }
  l->meets[k] = fmaxf(0.0f, l->meets[k] - (float)SD_STRETCH);
  return meets > 0.0f;
}

/** A tooth of the belt at hub `h` skips its wheel this stretch, or none does: likelier the less its slack strand has left. A crack in every beat. Whether one does. */
static bool sd_skipped(sd_engine_t *e, uint32_t h)
{
  sd_field_t  *f = &e->field;
  const double left = sd_left_taut(e, h, (double)f->loose.taut[1U + h]);
  const double skips = SD_SKIPS_HZ * fmin(1.0, fmax(0.0, (SD_SKIPS_AT - left) / SD_SKIPS_AT));
  const double loud = e->laid[h][SD_L_STRAND + SD_N_SKIPS];
  const bool   now = (loud > 0.0) && ((double)sd_shared_out(&f->dice) < ((skips * (double)SD_STRETCH) / e->air[SD_A_RATE]));
  const float  odd = sd_shared_out(&f->dice);
  const float  hard = now ? (((float)loud * f->loose.luck) * (0.5f + (0.5f * odd))) : 0.0f;
  float       *blow = f->loose.blows[(size_t)(odd * (float)(SD_STRETCH - 1U))];
  for (uint32_t k = 0U; k < SD_KNOCKS; k++)
  {
    blow[k] += hard * sd_cracks[k];
  }
  return now;
}

/** The strand at hub `h` a stretch on, into what it strikes. Whether it does. */
static bool sd_strand(sd_engine_t *e, uint32_t h)
{
  static const float shares[2] = {1.0f, SD_HIGHER};
  const uint32_t     of = SD_GRAINED + (2U * h);
  sd_swung(e, h);
  const bool ticks = sd_ticked(e, h, of);
  const bool skips = sd_skipped(e, h);
  return sd_bounced(&e->field.loose, 1U + h, &sd_strung, (float)e->air[SD_A_RATE], of, shares) || ticks || skips;
}

/** What is loose a stretch on, what it strikes into its blows: the screw the first hub's higher beat, each strand its own hub's two. Whether it strikes. */
bool sd_shook(sd_engine_t *e)
{
  static const float shares[2] = {0.0f, 1.0f};
  const uint32_t     strung = (e->hubs < SD_STRUNG) ? e->hubs : SD_STRUNG;
  sd_loose_t        *l = &e->field.loose;
  (void)memset(l->blows, 0, sizeof(l->blows));
  sd_shaken(e);
  bool any = sd_bounced(l, 0U, &sd_screwed, (float)e->air[SD_A_RATE], SD_GRAINED, shares);
  for (uint32_t h = 0U; h < strung; h++)
  {
    any = ((e->laid[h][SD_L_STRAND + SD_N_HZ] > 0.0) && sd_strand(e, h)) || any;
  }
  return any;
}
