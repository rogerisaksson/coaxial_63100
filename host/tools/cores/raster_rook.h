/** raster_rook.h - the 16x rook sample pattern and the positive modulo the instrument kernels share. */
#ifndef RASTER_ROOK_H
#define RASTER_ROOK_H

#include <math.h>

/* Sample `s`'s offset across a dot, of the 16x rook pattern. */
static inline double ri_rook_x(int s)
{
  static const double ROOK_X[16] = {
    -15.0 / 32.0, -13.0 / 32.0, -11.0 / 32.0, -9.0 / 32.0,
    -7.0 / 32.0,  -5.0 / 32.0,  -3.0 / 32.0,  -1.0 / 32.0,
    1.0 / 32.0,   3.0 / 32.0,   5.0 / 32.0,   7.0 / 32.0,
    9.0 / 32.0,   11.0 / 32.0,  13.0 / 32.0,  15.0 / 32.0,
  };
  return ROOK_X[s];
}

/* Sample `s`'s offset down a dot, of the 16x rook pattern. */
static inline double ri_rook_y(int s)
{
  static const double ROOK_Y[16] = {
    -9.0 / 32.0,  -1.0 / 32.0,  7.0 / 32.0,   15.0 / 32.0,
    -11.0 / 32.0, -3.0 / 32.0,  5.0 / 32.0,   13.0 / 32.0,
    -13.0 / 32.0, -5.0 / 32.0,  3.0 / 32.0,   11.0 / 32.0,
    -15.0 / 32.0, -7.0 / 32.0,  1.0 / 32.0,   9.0 / 32.0,
  };
  return ROOK_Y[s];
}

/* `x` modulo `y` as Python takes it: in [0, y) for a positive `y`, 0 where `x` is a multiple. */
static inline double ri_mod_pos(double x, double y)
{
  double r = fmod(x, y);
  if (r == 0.0)
  {
    r = 0.0;
  }
  else if (r < 0.0)
  {
    r += y;
  }
  else
  {
    /* Already in [0, y). */
  }
  return r;
}

#endif
