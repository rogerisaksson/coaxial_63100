/** raster_blend.h - the blends the rasterizers inline: one fused sum, and the glow ramp's of one heat. */
#ifndef RASTER_BLEND_H
#define RASTER_BLEND_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

/* `a * b + c`, rounded once where the target has a fused multiply-add. */
static inline double rs_fma(double a, double b, double c)
{
#if defined(__FMA__) || defined(__ARM_FEATURE_FMA)
  return fma(a, b, c);
#else
  return (a * b) + c;
#endif
}

/* The glow ramp `rgb` (each colour's three channels) at heat `heat`, between its rungs `lo` and `lo + 1`: the colour
 * packed 0xRRGGBB. With no rung below the last (`max_lo` < 0), the ramp's first colour. */
static inline int64_t rs_blend_glow(double heat, const int64_t *restrict rgb, int max_lo)
{
  const uint64_t first = ((uint64_t)rgb[0] << 16) | ((uint64_t)rgb[1] << 8) | (uint64_t)rgb[2];
  int64_t        packed = (int64_t)first;
  if (max_lo >= 0)
  {
    const int    hi = max_lo + 1;
    const double hi_lim = (double)hi;
    const double clamped = ((!isfinite(heat)) || (heat < 0.0)) ? 0.0 : ((heat > hi_lim) ? hi_lim : heat);
    int          lo = (int)clamped;
    if (lo < 0)
    {
      lo = 0;
    }
    else if (lo > max_lo)
    {
      lo = max_lo;
    }
    else
    {
      /* Within the ramp's rungs already. */
    }
    const double   f = clamped - (double)lo;
    const int64_t *a = &rgb[(size_t)lo * 3u];
    const int64_t *b = &a[3];
    const int64_t  dr = b[0] - a[0];
    const int64_t  dg = b[1] - a[1];
    const int64_t  db = b[2] - a[2];
    const double   r_f = ((double)a[0] + ((double)dr * f)) + 0.5;
    const double   g_f = ((double)a[1] + ((double)dg * f)) + 0.5;
    const double   b_f = ((double)a[2] + ((double)db * f)) + 0.5;
    const int64_t  r = (int64_t)r_f;
    const int64_t  g = (int64_t)g_f;
    const int64_t  bl = (int64_t)b_f;
    const uint64_t bits = ((uint64_t)r << 16) | ((uint64_t)g << 8) | (uint64_t)bl;
    packed = (int64_t)bits;
  }
  return packed;
}

#endif
