/** sound_field.c - what stands about a craft heard: its sound come back off walls, a hall it flies into, the wind in the trees and at the ear. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

/* A wave's length at 1 kHz, m: by it and its two legs a way back off a wall takes so much of that (Fresnel's), and this more, m. */
#define SD_WAVE_M 0.34
#define SD_BRIM_M 0.3
/* A hall's window, three metres square, lets a sound through as it fills the ball round what is before it, either way: half as loud so far off, m. Let in
   within half a metre of the wall, the hall's ring struck in as an ear flew through one. */
#define SD_WINDOW_M 0.7
/* A sound bends round a house, over it or beside it (Maekawa's screens): half shut off by so much of a way round, m, half a wave at 1.7 kHz. By how long
   its way through the house was, a craft was cut off as it came behind one. */
#define SD_BENDS_M 0.1
/* A wind at an ear falls off by a second pole over so many times its Hz: 32 dB down four octaves over that it was measured. One's own way's flutters at so
   much of its Hz more slowly, a share: assumed, as in a film's microphone's basket. */
#define SD_SOFT   2.5
#define SD_SLOWER 0.5
/* A man turns his back on a gust and leans out of a lull: the wind he has follows the weather's this late, s, and swings by a root of it about so much,
   m/s. */
#define SD_BREEZE_S   2.5
#define SD_BREEZE_M_S 3.0
/* What stands about is heard as loud whatever flies there, at so much of the engine's level: as an ear used to 52 dB has it. Let out as the ear opened up
   for a craft, a wind that blew no harder rose by 13 dB while a rotor ran down. */
#define SD_GROUND_GAIN 16.0
/* A gust comes to each tree as the wind carries it there (Taylor's): so long after it is told where the field has its middle, s, in a wind of so much
   at the least, m/s. */
#define SD_CARRIED_S   8.0
#define SD_CARRIED_M_S 1.0
/* A cut moves the picture and nobody: what stands about in the one place gives way to what does in the other over so long, s. */
#define SD_COMES_S 1.5
/* What an ear has of a sound by the side it comes from, its head's shadow's treble's share of it: of a craft's, of a leaf's; of a wind over a head
   how much more an ear in its lee has than one that faces it: 8 dB. */
#define SD_SHADED_CRAFT 0.5
#define SD_SHADED_LEAF  0.9
#define SD_LEE          1.4
/* A tree's leaves are one of the lanes', each tree so many samples behind the next, and more by the square of how many. */
#define SD_BEHIND_TREE  1777.0
#define SD_BEHIND_TREES 211.0
/* The least one is told near a tree, m. */
#define SD_UNDER_M 1.0
/* So little is not heard, Pa. */
#define SD_UNHEARD 1e-6f

/** The fields laid: what a wall gives back and what is paved, the wind at an ear, the leaves' colour and that one's, then what stands on each: its
    boxes, its hall, what is paved, its trees; a lane of noise more for each of the leaves' and of the ears'. */
void sd_fielded(sd_engine_t *e, const double *field)
{
  sd_field_t   *f = &e->field;
  const double *of = &field[SD_FIELD_OWN];
  const double  x = (2.0 * 3.141592653589793 * field[1]) / e->air[SD_A_RATE];
  f->gives = field[0];
  f->paved[0] = field[2];
  f->paved[1] = field[3];
  (void)memcpy(f->wind, &field[SD_FIELD_WIND], sizeof(f->wind));
  (void)memcpy(f->belly, &field[SD_FIELD_BELLY], sizeof(f->belly));
  f->dull = (float)(x / (1.0 + x));
  for (uint32_t n = 0U; n < SD_FIELDS; n++)
  {
    (void)memcpy(f->boxes[n], &of[n * SD_FIELD_LAID], sizeof(f->boxes[n]));
    (void)memcpy(f->trees[n], &of[(n * SD_FIELD_LAID) + (SD_STANDS * SD_OF_BOX)], sizeof(f->trees[n]));
  }
  f->lane = e->lanes;
  for (uint32_t k = 0U; k < (SD_LEAVES + 2U); k++)
  {
    const bool leaf = k < SD_LEAVES;
    sd_lane(e, e->lanes, &field[SD_FIELD_LEAVES + (leaf ? 0U : SD_COLOUR)], SD_ABOUT + (leaf ? SD_B_RUSTLE : SD_B_HOWLS), SD_ABOUT + SD_B_HOWLS);
    e->lanes++;
  }
  f->dice = e->unrest.dice ^ 1U;
  sd_loosened(f);
  e->strikes[0] = true;
  e->strikes[1] = true;
  f->there = true;
}

/** A share that goes from none to all as `x` goes from well under nought to well over it. */
static double sd_in(double x)
{
  return 0.5 + ((0.5 * x) / sqrt(1.0 + (x * x)));
}

/** How much of a hall `box` a `place` has through its windows, a share: all of it inside; none where there is no hall. */
static double sd_inside(const double *box, const double *place)
{
  const double x = fmax(0.0, fabs(place[0] - box[0]) - box[SD_HALVES]);
  const double y = fmax(0.0, place[1] - box[1]);
  const double z = fmax(0.0, fabs(place[2] - box[2]) - box[SD_HALVES + 2U]);
  return fmin(1.0, box[1]) / (1.0 + (wbc_hypot(wbc_hypot(x, z), y) / SD_WINDOW_M));
}

/** How much longer a way from `from` to `to` is round the box `box` than straight, m: over it or past the nearer of its sides. */
static double sd_round(const double *box, const double *from, const double *to)
{
  const double x = to[0] - from[0];
  const double z = to[2] - from[2];
  const double far = fmax(wbc_hypot(x, z), SD_BRIM_M);
  const double at = (((box[0] - from[0]) * x) + ((box[2] - from[2]) * z)) / (far * far);
  double       left = 0.0;
  double       right = 0.0;
  for (uint32_t c = 0U; c < 4U; c++)
  {
    const double off[2] = {(box[0] + (((c % 2U) == 0U) ? box[SD_HALVES] : -box[SD_HALVES])) - from[0],
                           (box[2] + ((c < 2U) ? box[SD_HALVES + 2U] : -box[SD_HALVES + 2U])) - from[2]};
    const double aside = ((off[0] * z) - (off[1] * x)) / far;
    left = fmax(left, aside);
    right = fmax(right, -aside);
  }
  const double under = fmax(0.0, box[1] - (from[1] + ((to[1] - from[1]) * at)));
  const double deep = ((at > 0.0) && (at < 1.0)) ? fmin(fmin(left, right), under) : 0.0;
  return ((0.5 * deep) * deep) * ((1.0 / fmax(at * far, SD_UNDER_M)) + (1.0 / fmax((1.0 - at) * far, SD_UNDER_M)));
}

/** How far the boxes of the field that are shut stand between `from` and `to`, a share. */
static double sd_shut_off(const sd_field_t *f, const double *from, const double *to)
{
  double round = 0.0;
  for (uint32_t k = 0U; k < SD_BOXES; k++)
  {
    const double *box = f->boxes[f->which][k];
    round += box[SD_CLOSED] * sd_round(box, from, to);
  }
  return round / (round + SD_BENDS_M);
}

/** How many ends before `now` what the ear had straight by then had left the craft at its time `left`, sought from `back` on. */
static double sd_since(const sd_engine_t *e, uint32_t now, double left, double back)
{
  const double   each = (double)SD_STRETCH / e->air[SD_A_RATE];
  const uint32_t steps = (e->begun == 0U) ? SD_AFRESH : SD_STEPS;
  double         at = back;
  for (uint32_t n = 0U; n < steps; n++)
  {
    const double   whole = floor(at);
    const uint32_t from = now - (uint32_t)whole;
    const double   one = e->field.left[from % SD_LEFT];
    const double   before = e->field.left[(from - 1U) % SD_LEFT];
    at = fmin(fmax(at + (((one + ((before - one) * (at - whole))) - left) / each), 0.0), (double)SD_LEFT - 2.0);
  }
  return at;
}

/** What comes by `row`: `late` samples behind and `loud`, at either ear by its lag and its `shaded` share of the head's shadow, that `head` tells. */
static void sd_come(const double *head, double late, double loud, double shaded, float *row)
{
  for (uint32_t k = 0U; k < 2U; k++)
  {
    row[k] = (float)((SD_LATE + late) + head[SD_F_LAG + k]);
    row[2U + k] = (float)(loud * ((1.0 - shaded) + (shaded * head[SD_F_SHADE + k])));
  }
}

/** What comes back off wall `k` to the ear `ear` at `t`, end `end` of a block: a way to that ear's image behind the wall, as much of it as the wall is
    wide and high enough for where it meets it. */
static void sd_walled(sd_engine_t *e, uint32_t end, uint32_t k, double t, const double *ear)
{
  static const double middle[3] = {0.0, 0.0, 0.0};
  sd_field_t         *f = &e->field;
  const double       *box = f->boxes[f->which][k / 2U];
  const uint32_t      a = 2U * (k % 2U); /* the wall is square to x, or to z */
  const uint32_t      b = 2U - a;
  const double        side = copysign(1.0, ear[a] - box[a]);
  const double        face = box[a] + (side * box[SD_HALVES + a]);
  double              image[3] = {ear[0], ear[1], ear[2]};
  double              n[3];
  double              head[SD_FRAMED];
  sd_pose_t           pose;
  image[a] = (2.0 * face) - ear[a];
  const double far = sd_left(e, t, image, middle, &f->lags[k], &pose, n);
  const double before = side * (pose.at[a] - face);
  const double own = side * (ear[a] - face);
  const double part = fmin(fmax(before / fmax(before + own, SD_BRIM_M), 0.0), 1.0);
  const double leg = far * part;
  const double wide = sqrt((SD_WAVE_M * leg) * (1.0 - part)) + SD_BRIM_M;
  const double along = sd_in((box[SD_HALVES + b] - fabs((pose.at[b] + (n[b] * leg)) - box[b])) / wide);
  const double under = sd_in((box[1] - (pose.at[1] + (n[1] * leg))) / wide);
  const double faces = sd_in(before / SD_BRIM_M) * sd_in(own / SD_BRIM_M);
  n[a] = -n[a];
  sd_headed(e, n, &ear[3], head);
  f->backs[k] = sd_since(e, (e->at / SD_STRETCH) + end, t - f->lags[k], f->backs[k]);
  sd_come(head, f->backs[k] * (double)SD_STRETCH, ((f->gives * along) * (under * faces)) / far, SD_SHADED_CRAFT, f->rows[end][k]);
}

/** The wind in the crowns told on, `loud` what it has of a tree a metre off; the trees heard before a cut kept as they were. */
static void sd_blew(sd_engine_t *e, bool cut, double loud)
{
  sd_field_t    *f = &e->field;
  const uint32_t first = (f->ends == 0U) ? SD_BLEW : 1U;
  for (uint32_t n = 0U; n < first; n++)
  {
    f->blew[((f->ends / SD_BLEW_ENDS) - n) % SD_BLEW] = loud;
  }
  for (uint32_t k = 0U; cut && (k < SD_TREES); k++)
  {
    (void)memcpy(f->before[k], &f->rows[SD_STRETCHES + 1U][SD_ECHOES + k][2], sizeof(f->before[k]));
  }
  f->comes = cut ? 0.0 : (f->comes + ((double)SD_STRETCH / e->air[SD_A_RATE]));
  f->ends++;
}

/** How loud the wind has a tree at `at`: as it had one there where the wind told now comes from. */
static double sd_carried(const sd_engine_t *e, const double *at)
{
  const sd_field_t *f = &e->field;
  const double      often = e->air[SD_A_RATE] / (double)(SD_STRETCH * SD_BLEW_ENDS);
  const double      wind2 = fmax((f->breeze[0] * f->breeze[0]) + (f->breeze[1] * f->breeze[1]), SD_CARRIED_M_S * SD_CARRIED_M_S);
  const double      after = SD_CARRIED_S + (((at[0] * f->breeze[0]) + (at[2] * f->breeze[1])) / wind2);
  const double      ago = fmin(fmax(after * often, 1.0), (double)SD_BLEW - 2.0) - ((double)(f->ends % SD_BLEW_ENDS) / (double)SD_BLEW_ENDS);
  const double      whole = floor(ago);
  const uint32_t    from = (f->ends / SD_BLEW_ENDS) - (uint32_t)whole;
  const double      one = f->blew[from % SD_BLEW];
  return one + ((f->blew[(from - 1U) % SD_BLEW] - one) * (ago - whole));
}

/** What the wind makes of tree `k`, `has` a metre off, at the ear `ear`, end `end` of a block: how loud it is there. */
static double sd_rustled(sd_engine_t *e, uint32_t end, uint32_t k, const double *ear, double has)
{
  sd_field_t       *f = &e->field;
  const double     *tree = f->trees[f->which][k];
  const double      come = fmin(1.0, f->comes / SD_COMES_S);
  float            *row = f->rows[end][SD_ECHOES + k];
  const double      of = (double)(k / SD_LEAVES);
  double            n[3] = {ear[0] - tree[0], ear[1] - tree[1], ear[2] - tree[2]};
  double            head[SD_FRAMED];
  const double      far = fmax(sqrt(((n[0] * n[0]) + (n[1] * n[1])) + (n[2] * n[2])), SD_UNDER_M);
  for (uint32_t i = 0U; i < 3U; i++)
  {
    n[i] /= far;
  }
  sd_headed(e, n, &ear[3], head);
  const double loud = (has * tree[3]) / far;
  sd_come(head, (SD_BEHIND_TREE + (SD_BEHIND_TREES * of)) * of, loud, SD_SHADED_LEAF, row);
  for (uint32_t i = 0U; i < 2U; i++)
  {
    row[2U + i] = f->before[k][i] + ((float)come * (row[2U + i] - f->before[k][i]));
  }
  return loud;
}

/** The trees at the ear `ear`, end `end` of a block, and each of their lanes' tone: its needles shed the faster the harder it blows where that is loudest,
    so by a root of how loud the wind has it. */
static void sd_wooded(sd_engine_t *e, uint32_t end, const double *ear, const double *state)
{
  sd_field_t *f = &e->field;
  double      loud[SD_LEAVES] = {0.0};
  double      own[SD_LEAVES] = {0.0};
  for (uint32_t k = 0U; k < SD_TREES; k++)
  {
    const double has = sd_carried(e, f->trees[f->which][k]);
    const double heard = sd_rustled(e, end, k, ear, has);
    loud[k % SD_LEAVES] += heard * has;
    own[k % SD_LEAVES] += heard;
  }
  for (uint32_t n = 0U; n < SD_LEAVES; n++)
  {
    const double over = (loud[n] / fmax(own[n], (double)SD_UNHEARD * SD_UNHEARD)) / fmax(state[SD_B_LEAVES], SD_UNHEARD);
    f->tones[n] = state[SD_B_RUSTLE] * sqrt(over);
  }
}

/** A wind told a `row`, how loud at either ear: its speed's square `goes2`, `x` of that to the right; by it to a power, `less` of that, more in the head's
    lee. */
static void sd_at_ears(const sd_field_t *f, double x, double goes2, double less, float *row)
{
  const double goes = sqrt(goes2);
  const double loud = (f->wind[0] * wbc_power(goes, f->wind[1])) * less;
  const double lee = x / fmax(goes, SD_BRIM_M);
  row[0] = (float)SD_LATE;
  row[1] = (float)SD_LATE;
  row[2] = (float)(loud * (1.0 + (SD_LEE * fmax(0.0, -lee))));
  row[3] = (float)(loud * (1.0 + (SD_LEE * fmax(0.0, lee))));
}

/** The air past the ear `ear`, end `end` of a block, each a row: the weather's, whatever that ear does, and its own way's, as much more as it is let
    have (`wind`'s last). Both come over it slowly: a view that swung back seven metres a second for one had the wind gone and come again. How fast that
    flutters is told in the `state` heard. */
static void sd_blown_past(sd_engine_t *e, uint32_t end, const double *ear, double *state)
{
  sd_field_t   *f = &e->field;
  const double  eased = (f->ends <= 1U) ? 1.0 : (((double)SD_STRETCH / e->air[SD_A_RATE]) / SD_BREEZE_S);
  double        own = 0.0;
  for (uint32_t i = 0U; i < 2U; i++)
  {
    f->breeze[i] += eased * (state[SD_B_WIND + i] - f->breeze[i]);
  }
  for (uint32_t i = 0U; i < 3U; i++)
  {
    f->rode[i] += eased * (ear[6U + i] - f->rode[i]);
    own += f->rode[i] * f->rode[i];
  }
  const double steady = sqrt(SD_BREEZE_M_S / fmax(wbc_hypot(f->breeze[0], f->breeze[1]), SD_BRIM_M));
  const double air[2] = {steady * f->breeze[0], steady * f->breeze[1]};
  const double blows = (air[0] * air[0]) + (air[1] * air[1]);
  const double rides = own / fmax(own + blows, SD_BRIM_M);
  const double past = ((f->rode[0] * ear[3]) + (f->rode[1] * ear[4])) + (f->rode[2] * ear[5]);
  state[SD_B_HOWLS] = (f->wind[2] * sqrt(own + blows)) * (1.0 - (SD_SLOWER * rides));
  sd_at_ears(f, (air[0] * ear[3]) + (air[1] * ear[5]), blows, 1.0, f->rows[end][SD_BLOWS]);
  sd_at_ears(f, -past, own, wbc_exp(-f->wind[3]), f->rows[end][SD_BLOWS + 1U]);
}

/** The field told at time `t` to an ear at `ear` (its place, its right hand's way, its speed), as end `end` of a block, the craft told there: when what
    it hears straight had left that, what comes back off each wall, the trees, the wind at both its sides, how far in a hall the craft is and it. */
void sd_field_told(sd_engine_t *e, uint32_t end, double t, const double *ear)
{
  sd_field_t    *f = &e->field;
  double        *state = &e->states[e->heard_row][SD_ABOUT];
  const double  *craft = &e->frame[end][0][SD_F_AT];
  const uint32_t now = (e->at / SD_STRETCH) + end;
  const double   left = t - e->lags[0][SD_HUBS];
  const uint32_t anew = ((e->begun == 0U) && (end == 0U)) ? SD_LEFT : 1U;
  f->which = (uint32_t)state[SD_B_FIELD] % SD_FIELDS;
  for (uint32_t n = 0U; n < anew; n++)
  {
    f->left[(now - n) % SD_LEFT] = left - ((double)n * ((double)SD_STRETCH / e->air[SD_A_RATE]));
  }
  for (uint32_t k = 0U; k < SD_ECHOES; k++)
  {
    sd_walled(e, end, k, t, ear);
  }
  sd_blew(e, (e->begun == 0U) && (end == 0U), state[SD_B_LEAVES]);
  sd_blown_past(e, end, ear, state);
  sd_wooded(e, end, ear, state);
  const double *hall = f->boxes[f->which][SD_HALL];
  f->open[end][0] = (float)sd_inside(hall, craft);
  f->open[end][1] = (float)sd_inside(hall, ear);
  f->shut[end] = sd_shut_off(f, craft, ear);
  const double under = craft[1] / fmax(craft[1] + ear[1], SD_BRIM_M); /* where on its way it is off the floor */
  f->hard[end] = sd_hard(f, f->which, craft[0] + ((ear[0] - craft[0]) * under), craft[2] + ((ear[2] - craft[2]) * under));
}

/** A `ring` as an ear has it by what `from` tells at a stretch's one end and `to` at its other, its `side`'s, put to `out`. */
static void sd_drawn(const sd_engine_t *e, const float *restrict ring, const float *from, const float *to, uint32_t side, float *restrict out)
{
  const int32_t         at = (int32_t)(e->at % SD_RING) + (int32_t)SD_RING;
  const float           back = from[side];
  const float           back_on = to[side] - back;
  const float           loud = from[2U + side];
  const float           loud_on = to[2U + side] - loud;
  const float *restrict into = e->into;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float    lag = back + (back_on * into[i]);
    const int32_t  whole = (int32_t)lag;
    const uint32_t j = (uint32_t)((at + (int32_t)i) - whole);
    const float    a = ring[j % SD_RING];
    const float    b = ring[(j - 1U) % SD_RING];
    out[i] += (loud + (loud_on * into[i])) * (a + ((b - a) * (lag - (float)whole)));
  }
}

/** What row `k` tells an ear, its `side`'s, over the stretch from end `a`, off `ring`, put to `out` where it is heard at all. */
static void sd_row_heard(const sd_engine_t *e, uint32_t a, uint32_t k, const float *ring, uint32_t side, float *out)
{
  const float *from = e->field.rows[a][k];
  const float *to = e->field.rows[a + 1U][k];
  if ((from[2U + side] + to[2U + side]) > SD_UNHEARD)
  {
    sd_drawn(e, ring, from, to, side, out);
  }
}

/** A stretch of the field from end `a` at both ears: what comes back off its walls, duller; its trees and the weather's wind, that one softer, as loud out
    whatever the ear is used to; the wind of one's own way as the craft is, and no louder than that. */
void sd_field_heard(sd_engine_t *e, uint32_t a)
{
  sd_field_t  *f = &e->field;
  const double x = ((2.0 * 3.141592653589793 * SD_SOFT) * e->states[e->heard_row][SD_ABOUT + SD_B_HOWLS]) / e->air[SD_A_RATE];
  const float  soft = (float)(x / (1.0 + x));
  const double level = SD_GROUND_GAIN * e->air[SD_A_LEVEL];
  const float  still = (float)(level / e->ear.opens[0]);
  const float  still_on = (float)(level / e->ear.opens[1]) - still;
  const float  goes = fminf(1.0f, still);
  const float  goes_on = fminf(1.0f, still + still_on) - goes;
  float        back[SD_STRETCH];
  float        own[SD_STRETCH];
  float        blows[2][SD_STRETCH];
  for (uint32_t side = 0U; side < 2U; side++)
  {
    (void)memset(back, 0, sizeof(back));
    (void)memset(own, 0, sizeof(own));
    (void)memset(blows, 0, sizeof(blows));
    for (uint32_t k = 0U; k < SD_ECHOES; k++)
    {
      sd_row_heard(e, a, k, e->dry, side, back);
    }
    for (uint32_t k = 0U; k < SD_TREES; k++)
    {
      sd_row_heard(e, a, SD_ECHOES + k, e->ring[f->lane + (k % SD_LEAVES)], side, own);
    }
    sd_row_heard(e, a, SD_BLOWS, e->ring[(f->lane + SD_LEAVES) + side], side, blows[0]);
    sd_row_heard(e, a, SD_BLOWS + 1U, e->ring[(f->lane + SD_LEAVES) + side], side, blows[1]);
    float y = f->low[side];
    float z = f->breath[side][0];
    float v = f->breath[side][1];
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      y += f->dull * (back[i] - y);
      z += soft * (blows[0][i] - z);
      v += soft * (blows[1][i] - v);
      e->around[i][side] += (y + ((goes + (goes_on * e->into[i])) * v)) + ((still + (still_on * e->into[i])) * (z + own[i]));
    }
    f->low[side] = y;
    f->breath[side][0] = z;
    f->breath[side][1] = v;
  }
}
