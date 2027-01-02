/** vision_relief.c - C11 of the floor's relief (machine.eyes.relief's twins, bit for bit): a look's points' heights
    into each cell's ring, and the heights kept across a lane's bins told by the share of them they lie over. */
#include "vision.h"

#include <math.h>
#include <stddef.h>

/* The most heights a bin's lane holds: its cells across times a ring's. */
#define VS_RELIEF_MOST 512

/* The cell a point (x, y, z) at `p` is taken into, -1 none: `told` the grid's least x and z, a cell's edge, the heights
 * taken between, and the squares of the ranges from `eye` taken between; `shape` its cells along x and z. */
static int64_t vs_relief_cell(const double *p, const double *eye, const int32_t *shape, const double *told)
{
  const double dx = p[0] - eye[0];
  const double dy = p[1] - eye[1];
  const double dz = p[2] - eye[2];
  const double away = ((dx * dx) + (dy * dy)) + (dz * dz);
  const double fi = floor((p[0] - told[0]) / told[2]);
  const double fk = floor((p[2] - told[1]) / told[2]);
  int64_t      cell = -1;

  if ((p[1] > told[3]) && (p[1] < told[4]) && (away > told[5]) && (away < told[6]) && (fi >= 0.0) &&
      (fi < (double)shape[0]) && (fk >= 0.0) && (fk < (double)shape[1]))
  {
    cell = ((int64_t)fi * (int64_t)shape[1]) + (int64_t)fk;
  }
  return cell;
}

void vs_relief_add(const double *restrict xyz, int64_t count, const double *restrict eye, const int32_t *restrict shape,
                   const double *restrict told, float *restrict heights, int64_t *restrict to, uint8_t *restrict taken)
{
  const int64_t kept = (int64_t)shape[2];
  float         sunk = 0.0F;
  int64_t       nowhere = 0;
  uint8_t       none = 0U;

  if ((shape[0] > 0) && (shape[1] > 0) && (kept > 0) && (kept <= 255))
  {
    /* a point no cell takes, or one past its cell's ring this look, is written to a place of its own: no branch */
    for (int64_t n = 0; n < count; n++)
    {
      const int64_t cell = vs_relief_cell(&xyz[3 * n], eye, shape, told);
      const int64_t at = (cell >= 0) ? cell : 0;
      const int32_t room = ((cell >= 0) ? 1 : 0) * (((int64_t)taken[at] < kept) ? 1 : 0);
      const int64_t base = (to[at] >= 0) ? to[at] : 0;
      float        *slot = (room != 0) ? &heights[(at * kept) + ((base + (int64_t)taken[at]) % kept)] : &sunk;
      uint8_t      *seen = (room != 0) ? &taken[at] : &none;
      *slot = (float)xyz[(3 * n) + 1];
      *seen = (uint8_t)(*seen + 1U);
    }
    for (int64_t n = 0; n < count; n++)
    {
      const int64_t cell = vs_relief_cell(&xyz[3 * n], eye, shape, told);
      int64_t      *next = (cell >= 0) ? &to[cell] : &nowhere;
      uint8_t      *seen = (cell >= 0) ? &taken[cell] : &none;
      const int64_t base = (*next >= 0) ? *next : 0;
      *next = (base + (int64_t)*seen) % kept;
      *seen = 0U;
    }
  }
}

/* The heights kept in the cell under (x, z) appended to `held` (`count` of them so far); the count after. */
static int32_t vs_relief_held(const float *heights, const int32_t *shape, const double *told, double x, double z,
                              float *held, int32_t count)
{
  const double fi = floor((x - told[4]) / told[6]);
  const double fk = floor((z - told[5]) / told[6]);
  int32_t      n = count;

  if ((fi >= 0.0) && (fi < (double)shape[0]) && (fk >= 0.0) && (fk < (double)shape[1]))
  {
    const float *ring = &heights[(((int64_t)fi * (int64_t)shape[1]) + (int64_t)fk) * (int64_t)shape[2]];
    for (int32_t r = 0; r < shape[2]; r++)
    {
      held[n] = ring[r];
      n += isnan(ring[r]) ? 0 : 1;
    }
  }
  return n;
}

/* `held` (`count` of them) in rising order: by insertion, a bin's are few. */
static void vs_relief_sorted(float *held, int32_t count)
{
  for (int32_t i = 1; i < count; i++)
  {
    const float v = held[i];
    int32_t     j = i - 1;
    while ((j >= 0) && (held[j] > v))
    {
      held[j + 1] = held[j];
      j--;
    }
    held[j + 1] = v;
  }
}

int32_t vs_relief_along(const float *restrict heights, const int32_t *restrict shape, const double *restrict told,
                        double *restrict out)
{
  const int32_t half = shape[5];
  int32_t       ok = 0;

  if ((shape[0] > 0) && (shape[1] > 0) && (shape[2] > 0) && (half >= 0) && (shape[4] >= 0) && (shape[6] > 0)
      && (isfinite(told[7]) != 0) && (told[7] >= 0.0) && (told[7] <= 1.0)
      && ((((2 * (int64_t)half) + 1) * (int64_t)shape[2]) <= VS_RELIEF_MOST))
  {
    ok = 1;
    for (int32_t b = 0; b < shape[4]; b++)
    {
      float        held[VS_RELIEF_MOST] = {0.0F};
      const double s = (((double)shape[3] + (double)b) + 0.5) * told[6];
      int32_t      count = 0;

      for (int32_t j = -half; j <= half; j++)
      {
        const double c = (double)j * told[6];
        const double x = (told[0] + (s * told[2])) + (c * told[3]);
        const double z = (told[1] + (s * told[3])) - (c * told[2]);
        count = vs_relief_held(heights, shape, told, x, z, held, count);
      }
      vs_relief_sorted(held, count);
      out[b] = (count >= shape[6]) ? (double)held[(int32_t)floor(told[7] * (double)(count - 1))] : (double)NAN;
    }
  }
  return ok;
}
