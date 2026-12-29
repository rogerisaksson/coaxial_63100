/** sound_libm.h - the sound's own elementary functions: sines a compiler lays in float lanes, as near as an ear hears. What is
    reckoned once a state or once an engine is the robot's (wbc_libm.h): the same bits on every machine, so that a craft sounds
    the same on each, to the bit. */
#ifndef SOUND_LIBM_H
#define SOUND_LIBM_H

#include <math.h>

#include "wbc_libm_arc.h"

#define SD_LN_2  0.693147180559945309417
#define SD_LN_10 2.302585092994045684018

#define SD_TURN_RAD 6.28318530717958647692f

/** sin(2 pi t) of a quarter turn at the most either way, 4e-7 off there at the most. */
static inline float sd_quarter(float t)
{
  const float x = SD_TURN_RAD * t;
  const float y = x * x;
  return x * (1.0f + (y * (-1.6666667e-1f + (y * (8.3333310e-3f + (y * (-1.9840874e-4f + (y * 2.7525562e-6f))))))));
}

/** The cosine of `u` turns, half a turn at the most either way. */
static inline float sd_cos_turn(float u)
{
  return sd_quarter(0.25f - fabsf(u));
}

/** The sine of `u` turns, any. */
static inline float sd_sin_turn(float u)
{
  const float back = u - 0.25f;
  return sd_quarter(0.25f - fabsf(back - floorf(back + 0.5f)));
}

/** The sine and the cosine of `x` rad, under 0.7 either way. */
static inline float sd_small_sin(float x)
{
  const float y = x * x;
  return x * (1.0f + (y * (-1.6666667e-1f + (y * (8.3333333e-3f - (y * 1.9841270e-4f))))));
}

static inline float sd_small_cos(float x)
{
  const float y = x * x;
  return 1.0f + (y * (-0.5f + (y * (4.1666667e-2f + (y * (-1.3888889e-3f + (y * 2.4801587e-5f)))))));
}

#endif
