/** way_narrow.c - The cells of a cost map whose gap is too narrow for a chest turned any way, barred all at once. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "way.h"

/* The most boxes the high band meets at once; a line that goes along a box's side by less than this crosses it nowhere. */
#define WY_NARROW_BOXES 256
#define WY_FLAT 1e-12
/* What `wy_barred` is told besides its map and its boxes, in order: the floor, the high band over it from and to, the farthest a side is looked, the width that bars. */
#define WY_FLOOR 0
#define WY_LOW 1
#define WY_HIGH 2
#define WY_MOST 3
#define WY_NARROW 4

/* The boxes the band meets, in columns: their turns' nine, their halves, their middles - the height each is looked at less its own -, and a place in each one's own frame. */
typedef struct
{
  double  turn[9][WY_NARROW_BOXES];
  double  half[3][WY_NARROW_BOXES];
  double  at[3][WY_NARROW_BOXES];
  double  from[3][WY_NARROW_BOXES];
  int32_t count;
} wy_narrow_t;

/* Where the line `d` from `from` enters a slab `half` either way, and where it leaves that. */
static inline double wy_enters(double from, double d, double half)
{
  const double a = (-half - from) / d;
  const double b = (half - from) / d;
  const double flat = (fabs(from) <= half) ? -INFINITY : INFINITY;
  const double t = (b < a) ? b : a;
  return (fabs(d) < WY_FLAT) ? flat : t;
}

static inline double wy_leaves(double from, double d, double half)
{
  const double a = (-half - from) / d;
  const double b = (half - from) / d;
  const double flat = (fabs(from) <= half) ? INFINITY : -INFINITY;
  const double t = (b > a) ? b : a;
  return (fabs(d) < WY_FLAT) ? flat : t;
}

/* The free width across a way at the place the boxes are told from, along the line (x, z): to the nearest box either side, `most` at the farthest; 0 within one (`wayfinder.gap`). */
static double wy_across(const wy_narrow_t *b, double x, double z, double most)
{
  double   ahead = most;
  double   behind = most;
  uint32_t within = 0U;
  for (int32_t j = 0; j < b->count; j++)
  {
    const double   d0 = ((0.0 + (b->turn[0][j] * x)) + (b->turn[3][j] * 0.0)) + (b->turn[6][j] * z);
    const double   d1 = ((0.0 + (b->turn[1][j] * x)) + (b->turn[4][j] * 0.0)) + (b->turn[7][j] * z);
    const double   d2 = ((0.0 + (b->turn[2][j] * x)) + (b->turn[5][j] * 0.0)) + (b->turn[8][j] * z);
    const double   e0 = wy_enters(b->from[0][j], d0, b->half[0][j]);
    const double   e1 = wy_enters(b->from[1][j], d1, b->half[1][j]);
    const double   e2 = wy_enters(b->from[2][j], d2, b->half[2][j]);
    const double   l0 = wy_leaves(b->from[0][j], d0, b->half[0][j]);
    const double   l1 = wy_leaves(b->from[1][j], d1, b->half[1][j]);
    const double   l2 = wy_leaves(b->from[2][j], d2, b->half[2][j]);
    const double   e01 = (e1 > e0) ? e1 : e0;
    const double   l01 = (l1 < l0) ? l1 : l0;
    const double   enters = (e2 > e01) ? e2 : e01;
    const double   leaves = (l2 < l01) ? l2 : l01;
    const double   before = (enters >= 0.0) ? enters : most;
    const double   after = (leaves <= 0.0) ? -leaves : most;
    const double   near_ahead = (enters <= leaves) ? before : most;
    const double   near_behind = (enters <= leaves) ? after : most;
    const uint32_t hit = (enters <= leaves) ? 1U : 0U;
    const uint32_t begun = (enters < 0.0) ? 1U : 0U;
    const uint32_t yet = (leaves > 0.0) ? 1U : 0U;
    ahead = (near_ahead < ahead) ? near_ahead : ahead;
    behind = (near_behind < behind) ? near_behind : behind;
    within |= (hit & begun) & yet;
  }
  return (within != 0U) ? 0.0 : (ahead + behind);
}

/* The box `j` of those told, kept where the band meets it: whether there was room. */
static bool wy_met(wy_narrow_t *b, const double *centre, const double *half, const double *turn, const double *told)
{
  const double reach = ((fabs(turn[3]) * half[0]) + (fabs(turn[4]) * half[1])) + (fabs(turn[5]) * half[2]);
  const bool   met = (((centre[1] - reach) - told[WY_FLOOR]) <= told[WY_HIGH]) && (((centre[1] + reach) - told[WY_FLOOR]) >= told[WY_LOW]);
  const bool   room = b->count < WY_NARROW_BOXES;
  if (met && room)
  {
    const double low = told[WY_FLOOR] + told[WY_LOW];
    const double high = told[WY_FLOOR] + told[WY_HIGH];
    const double up = (centre[1] < low) ? low : centre[1];
    for (int32_t i = 0; i < 9; i++)
    {
      b->turn[i][b->count] = turn[i];
    }
    for (int32_t i = 0; i < 3; i++)
    {
      b->half[i][b->count] = half[i];
    }
    b->at[0][b->count] = centre[0];
    b->at[1][b->count] = ((up > high) ? high : up) - centre[1];
    b->at[2][b->count] = centre[2];
    b->count++;
  }
  return room || !met;
}

/* A place (x, z) told in each box's own frame. */
static void wy_placed(wy_narrow_t *b, double x, double z)
{
  for (int32_t i = 0; i < 3; i++)
  {
    const int32_t up = i + 3;
    const int32_t on = i + 6;
    for (int32_t j = 0; j < b->count; j++)
    {
      b->from[i][j] = ((0.0 + (b->turn[i][j] * (x - b->at[0][j]))) + (b->turn[up][j] * b->at[1][j])) + (b->turn[on][j] * (z - b->at[2][j]));
    }
  }
}

int32_t wy_barred(int32_t cells, double *restrict cost, const double *restrict base, const double *restrict pts, int32_t count,
                  const double *restrict centre, const double *restrict half, const double *restrict turn,
                  const double *restrict told, int32_t ways, const double *restrict along)
{
  wy_narrow_t boxes;
  bool        takes = true;
  boxes.count = 0;
  for (int32_t j = 0; j < count; j++)
  {
    takes = wy_met(&boxes, &centre[(size_t)j * 3U], &half[(size_t)j * 3U], &turn[(size_t)j * 9U], told) && takes;
  }
  for (int32_t p = 0; takes && (p < cells); p++)
  {
    if (isfinite(cost[p]) && ((base == NULL) || isinf(base[p])))
    {
      double least = INFINITY;
      wy_placed(&boxes, pts[(size_t)p * 2U], pts[((size_t)p * 2U) + 1U]);
      for (int32_t w = 0; w < ways; w++)
      {
        const double wide = wy_across(&boxes, along[((size_t)w * 2U) + 1U], -along[(size_t)w * 2U], told[WY_MOST]);
        least = (wide < least) ? wide : least;
      }
      cost[p] = (least < told[WY_NARROW]) ? INFINITY : cost[p];
    }
  }
  return takes ? 0 : -1;
}
