/** raster_board.c - C11 board 3D shadow map, and the fine raster and its fold into cells fused; raster_shade.c shades them. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_blend.h"

/* The shadow map's depth where nothing stands in the light: behind every part's, as shadow.cast lays it. */
#define RB_UNLIT (-9.0)

extern void rs_triangles(int nverts, const double *pos, int ntris, const int32_t *idx,
                         const double *nrm, const double *m9, double distance, double scale,
                         double cx, double cy, double aspect, double lx, double ly, double lz,
                         double sun_min, int width, int first, int last, double *sx, double *sy,
                         double *ooz, double *depth, uint8_t *top, uint8_t *sun);
extern void rs_fold(const double *depth, const uint8_t *top, const uint8_t *sun, int width,
                    int height, double *out_depth, uint8_t *out_top, uint8_t *out_sun,
                    double *out_cov, uint8_t *out_reach);

/* The library's entries, as tools.cores.raster_board calls them. */
void rs_shadow_cast(int nverts, const double *restrict pos, int ntris, const int32_t *restrict idx,
                    const double *restrict m9, const double *restrict right3, const double *restrict up3,
                    const double *restrict light3, int size, double extent, double *restrict la,
                    double *restrict lb, double *restrict lc, double *restrict sbuf);
void rs_raster_folded(int nverts, const double *pos, int ntris, const int32_t *idx, const double *nrm,
                      const double *m9, double distance, double f_scale, double f_cx, double f_cy, double f_aspect,
                      double lx, double ly, double lz, double sun_min, int width, int height, double *sx,
                      double *sy, double *ooz, double *f_depth, uint8_t *f_top, uint8_t *f_sun, double *out_depth,
                      uint8_t *out_top, uint8_t *out_sun, double *out_cov, uint8_t *out_reach);

/* The map's texels a triangle covers along one axis, from `lo` to `hi`. */
typedef struct
{
  int lo;
  int hi;
} rb_cover_t;

/* rs_shadow_cast's steps, laid after it: its span stays the file's first (depends_round7_c_kit). */
static inline void       rb_swap(double *restrict p, double *restrict q);
static inline rb_cover_t rb_cover(double a, double b, double c, double s_lim, int size);
static void              rb_shadow_tris(int nverts, int ntris, const int32_t *restrict idx, const double *restrict la,
                                        const double *restrict lb, const double *restrict lc, int size,
                                        double *restrict sbuf);

/** Orthographic shadow depth map matching `shadow.cast` and `test_paint._cast` texel-for-texel. */
void rs_shadow_cast(int nverts, const double *restrict pos, int ntris, const int32_t *restrict idx,
                    const double *restrict m9, const double *restrict right3,
                    const double *restrict up3, const double *restrict light3, int size,
                    double extent, double *restrict la, double *restrict lb, double *restrict lc,
                    double *restrict sbuf)
{
  const size_t npix = (size > 0) ? ((size_t)size * (size_t)size) : 0u;

  for (size_t i = 0u; i < npix; i++)
  {
    sbuf[i] = RB_UNLIT;
  }
  if ((size > 0) && (nverts > 0) && (ntris > 0) && (extent > 0.0))
  {
    const double half = ((double)size - 1.0) * 0.5;
    for (int i = 0; i < nverts; i++)
    {
      const size_t o = (size_t)i * 3u;
      const double x = pos[o];
      const double y = pos[o + 1u];
      const double z = pos[o + 2u];
      const double tx = ((m9[0] * x) + (m9[1] * y)) + (m9[2] * z);
      const double ty = ((m9[3] * x) + (m9[4] * y)) + (m9[5] * z);
      const double tz = ((m9[6] * x) + (m9[7] * y)) + (m9[8] * z);
      la[i] = (((((tx * right3[0]) + (ty * right3[1])) + (tz * right3[2])) / extent) + 1.0) * half;
      lb[i] = (((((tx * up3[0]) + (ty * up3[1])) + (tz * up3[2])) / extent) + 1.0) * half;
      lc[i] = ((tx * light3[0]) + (ty * light3[1])) + (tz * light3[2]);
    }
    rb_shadow_tris(nverts, ntris, idx, la, lb, lc, size, sbuf);
  }
}

static void rb_shadow_tri(double x0, double y0, double x1, double y1, double x2, double y2,
                          double da, double db, double dc, double area, int size, double *restrict sbuf)
{
  const rb_cover_t ax = rb_cover(x0, x1, x2, (double)size, size);
  const rb_cover_t ay = rb_cover(y0, y1, y2, (double)size, size);
  const double     inv = 1.0 / area;
  const double     e0x = x2 - x1;
  const double     e0y = y2 - y1;
  const double     e1x = x0 - x2;
  const double     e1y = y0 - y2;
  for (int py = ay.lo; py <= ay.hi; py++)
  {
    const size_t row = (size_t)py * (size_t)size;
    const double r_0 = e0x * ((double)py - y1);
    const double r_1 = e1x * ((double)py - y2);
    for (int px = ax.lo; px <= ax.hi; px++)
    {
      const double w0 = (r_0 - (e0y * ((double)px - x1))) * inv;
      const double w1 = (r_1 - (e1y * ((double)px - x2))) * inv;
      const double w2 = (1.0 - w0) - w1;
      if ((w0 >= 0.0) && (w1 >= 0.0) && (w2 >= 0.0))
      {
        const double here = ((w0 * da) + (w1 * db)) + (w2 * dc);

        sbuf[row + (size_t)px] = (here > sbuf[row + (size_t)px]) ? here : sbuf[row + (size_t)px];
      }
    }
  }
}

static void rb_shadow_tris(int nverts, int ntris, const int32_t *restrict idx, const double *restrict la,
                           const double *restrict lb, const double *restrict lc, int size, double *restrict sbuf)
{
  for (int t = 0; t < ntris; t++)
  {
    const size_t o = (size_t)t * 3u;
    const int    a = (int)idx[o];
    const int    b = (int)idx[o + 1u];
    const int    c = (int)idx[o + 2u];
    if ((a < 0) || (a >= nverts) || (b < 0) || (b >= nverts) || (c < 0) || (c >= nverts))
    {
      continue;
    }
    const double x0 = la[a];
    const double y0 = lb[a];
    double       x1 = la[b];
    double       y1 = lb[b];
    double       x2 = la[c];
    double       y2 = lb[c];
    const double da = lc[a];
    double       db = lc[b];
    double       dc = lc[c];
    double       area = ((x1 - x0) * (y2 - y0)) - ((y1 - y0) * (x2 - x0));
    if ((area == 0.0) || (isfinite(x0 + y0 + x1 + y1 + x2 + y2 + area) == 0))
    {
      continue;
    }
    if (area < 0.0)
    {
      rb_swap(&x1, &x2);
      rb_swap(&y1, &y2);
      rb_swap(&db, &dc);
      area = -area;
    }
    rb_shadow_tri(x0, y0, x1, y1, x2, y2, da, db, dc, area, size, sbuf);
  }
}

/* `*p` and `*q` traded: a triangle's corners wound the other way. */
static inline void rb_swap(double *restrict p, double *restrict q)
{
  const double held = *p;
  *p = *q;
  *q = held;
}

/* The map's texels a triangle's three coordinates `a`, `b`, `c` cover along one axis, held to the map's `size`
 * texels (`s_lim` its edge). */
static inline rb_cover_t rb_cover(double a, double b, double c, double s_lim, int size)
{
  const double min_v = (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c);
  const double max_v = (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
  const double c_hi = (max_v < -2.0) ? -2.0 : ((max_v > s_lim) ? s_lim : max_v);
  const int    past = (int)c_hi + 1;
  rb_cover_t   cover;
  cover.lo = (min_v <= 0.0) ? 0 : ((min_v >= s_lim) ? size : (int)min_v);
  cover.hi = (past < size) ? past : (size - 1);
  return cover;
}

/** Fused fine triangle raster + 2x4 cell fold without Python list boxing of fine buffers. */
void rs_raster_folded(int nverts, const double *pos, int ntris, const int32_t *idx,
                      const double *nrm, const double *m9, double distance, double f_scale,
                      double f_cx, double f_cy, double f_aspect, double lx, double ly, double lz,
                      double sun_min, int width, int height, double *sx, double *sy, double *ooz,
                      double *f_depth, uint8_t *f_top, uint8_t *f_sun, double *out_depth,
                      uint8_t *out_top, uint8_t *out_sun, double *out_cov, uint8_t *out_reach)
{
  rs_triangles(nverts, pos, ntris, idx, nrm, m9, distance, f_scale, f_cx, f_cy, f_aspect, lx, ly,
               lz, sun_min, width * 2, 0, height * 4, sx, sy, ooz, f_depth, f_top, f_sun);
  rs_fold(f_depth, f_top, f_sun, width, height, out_depth, out_top, out_sun, out_cov, out_reach);
}
