/** sound_field.c - what stands about a craft heard: its sound come back off walls, a hall it flies into, the wind in the leaves and at the ear. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

/* A wave's length at 1 kHz, m: by it and its two legs a way back off a wall takes so much of that (Fresnel's), and this more, m. */
#define SD_WAVE_M 0.34
#define SD_BRIM_M 0.3
/* How near a hall's wall its inside begins, m. */
#define SD_DOOR_M 0.5
/* So much of what a hall sounds inside is heard outside it, by how far off its middle is, m: its windows' area's root - two of 2.6 m - over one of eight
   pi. */
#define SD_LETS_OUT 0.73
/* So long a way through a house is a house in the way, m. */
#define SD_THROUGH_M 0.7
/* A wind at an ear falls off by a second pole over so many times its Hz: 32 dB down four octaves over that it was measured. In a basket it flutters at so
   much of its Hz more slowly, a share: what is small in the air stays outside. */
#define SD_SOFT   2.5
#define SD_SLOWER 0.5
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
  e->strikes[0] = true;
  e->strikes[1] = true;
  f->there = true;
}

/** A share that goes from none to all as `x` goes from well under nought to well over it. */
static double sd_in(double x)
{
  return 0.5 + ((0.5 * x) / sqrt(1.0 + (x * x)));
}

/** How far inside the box `box` a `place` is, a share. */
static double sd_inside(const double *box, const double *place)
{
  const double x = sd_in((box[SD_HALVES] - fabs(place[0] - box[0])) / SD_DOOR_M);
  const double z = sd_in((box[SD_HALVES + 2U] - fabs(place[2] - box[2])) / SD_DOOR_M);
  return (x * z) * sd_in((box[1] - place[1]) / SD_DOOR_M);
}

/** How far the boxes of the field stand between `from` and `to`, a share: the longer the straight way goes through one. */
static double sd_shut_off(const sd_field_t *f, const double *from, const double *to)
{
  double through = 0.0;
  double far2 = 0.0;
  for (uint32_t i = 0U; i < 3U; i++)
  {
    far2 += (to[i] - from[i]) * (to[i] - from[i]);
  }
  for (uint32_t k = 0U; k < SD_BOXES; k++)
  {
    const double *box = f->boxes[f->which][k];
    const double  middle[3] = {box[0], 0.0, box[2]};
    const double  half[3] = {box[SD_HALVES], box[1], box[SD_HALVES + 2U]};
    double        in = 0.0;
    double        out = 1.0;
    for (uint32_t i = 0U; i < 3U; i++)
    {
      const double goes = to[i] - from[i];
      const double each = copysign(fmax(fabs(goes), 1e-6), goes);
      const double one = ((middle[i] - half[i]) - from[i]) / each;
      const double other = ((middle[i] + half[i]) - from[i]) / each;
      in = fmax(in, fmin(one, other));
      out = fmin(out, fmax(one, other));
    }
    through += fmax(0.0, out - in);
  }
  const double part = (through * sqrt(far2)) / SD_THROUGH_M;
  return part / (1.0 + part);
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

/** What the wind makes of tree `k` at the ear `ear`, end `end` of a block: `loud` a metre off. */
static void sd_rustled(sd_engine_t *e, uint32_t end, uint32_t k, const double *ear, double loud)
{
  const sd_field_t *f = &e->field;
  const double     *tree = f->trees[f->which][k];
  const double      of = (double)(k / SD_LEAVES);
  double            n[3] = {ear[0] - tree[0], ear[1] - tree[1], ear[2] - tree[2]};
  double            head[SD_FRAMED];
  const double      far = fmax(sqrt(((n[0] * n[0]) + (n[1] * n[1])) + (n[2] * n[2])), SD_UNDER_M);
  for (uint32_t i = 0U; i < 3U; i++)
  {
    n[i] /= far;
  }
  sd_headed(e, n, &ear[3], head);
  sd_come(head, (SD_BEHIND_TREE + (SD_BEHIND_TREES * of)) * of, (loud * tree[3]) / far, SD_SHADED_LEAF, e->field.rows[end][SD_ECHOES + k]);
}

/** The air past the ear `ear`, end `end` of a block: the wind there and its own way's, that one's by as much less as a basket about it takes; more at
    the ear in the head's lee. How fast that flutters is told in the `state` heard. */
static void sd_blown_past(sd_engine_t *e, uint32_t end, const double *ear, double *state)
{
  const double *wind = e->field.wind;
  float        *row = e->field.rows[end][SD_ECHOES + SD_TREES];
  const double  air[3] = {state[SD_B_WIND] - ear[6], -ear[7], state[SD_B_WIND + 1U] - ear[8]};
  const double  goes = sqrt(((air[0] * air[0]) + (air[1] * air[1])) + (air[2] * air[2]));
  const double  own = ((ear[6] * ear[6]) + (ear[7] * ear[7])) + (ear[8] * ear[8]);
  const double  blows = (state[SD_B_WIND] * state[SD_B_WIND]) + (state[SD_B_WIND + 1U] * state[SD_B_WIND + 1U]);
  const double  rides = own / fmax(own + blows, SD_BRIM_M);
  const double  loud = (wind[0] * wbc_power(goes, wind[1])) * wbc_exp(-(wind[3] * rides));
  const double  lee = (((air[0] * ear[3]) + (air[1] * ear[4])) + (air[2] * ear[5])) / fmax(goes, SD_BRIM_M);
  state[SD_B_HOWLS] = (wind[2] * goes) * (1.0 - (SD_SLOWER * rides));
  row[0] = (float)SD_LATE;
  row[1] = (float)SD_LATE;
  row[2] = (float)(loud * (1.0 + (SD_LEE * fmax(0.0, -lee))));
  row[3] = (float)(loud * (1.0 + (SD_LEE * fmax(0.0, lee))));
}

/** The field told at time `t` to an ear at `ear` (its place, its right hand's way, its speed), as end `end` of a block, the craft told there: when what
    it hears straight had left that, what comes back off each wall, the leaves, the wind at both its sides, how far in a hall the craft is and it. */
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
  for (uint32_t k = 0U; k < SD_TREES; k++)
  {
    sd_rustled(e, end, k, ear, state[SD_B_LEAVES]);
  }
  sd_blown_past(e, end, ear, state);
  const double *hall = f->boxes[f->which][SD_HALL];
  const double  off = fmax(wbc_hypot(wbc_hypot(ear[0] - hall[0], ear[2] - hall[2]), ear[1] - (0.5 * hall[1])), fmax(hall[SD_HALVES + 2U], SD_UNDER_M));
  const double  inside = sd_inside(hall, ear);
  f->open[end][0] = (float)sd_inside(hall, craft);
  f->open[end][1] = (float)(inside + ((1.0 - inside) * (SD_LETS_OUT / off)));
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

/** A stretch of the field from end `a` at both ears: what comes back off its walls, duller, its leaves, the wind, softer. */
void sd_field_heard(sd_engine_t *e, uint32_t a)
{
  sd_field_t  *f = &e->field;
  const double x = ((2.0 * 3.141592653589793 * SD_SOFT) * e->states[e->heard_row][SD_ABOUT + SD_B_HOWLS]) / e->air[SD_A_RATE];
  const float  soft = (float)(x / (1.0 + x));
  float        back[SD_STRETCH];
  float        own[SD_STRETCH];
  float        blows[SD_STRETCH];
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
    sd_row_heard(e, a, SD_ECHOES + SD_TREES, e->ring[(f->lane + SD_LEAVES) + side], side, blows);
    float y = f->low[side];
    float z = f->breath[side];
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      y += f->dull * (back[i] - y);
      z += soft * (blows[i] - z);
      e->around[i][side] += (y + z) + own[i];
    }
    f->low[side] = y;
    f->breath[side] = z;
  }
}
