/** raster_air.c - C11 air marks: a craft's speed's lines and the wind's gusts laid as segments, stamped by ink. */
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/* A segment's kind (coaxial.graphics.air_marks): its ink's plane in the low bits, then its style's. */
#define RS_AIR_PLANE 3
#define RS_AIR_DASHED 4
#define RS_AIR_DOTTED 8
#define RS_AIR_BOLD 16
/* The law's places (air_marks.LAW): the box, the lines, the gusts. */
#define RS_LAW_BOX 0
#define RS_LAW_BOX_UP 1
#define RS_LAW_LOW 2
#define RS_LAW_LINE_LONG 3
#define RS_LAW_CLEAR 4
#define RS_LAW_HEAD 5
#define RS_LAW_LAYERS 6u
#define RS_LAW_GUST_LONG 9
#define RS_LAW_GUST_S 10
#define RS_LAW_GUST_ON 11
#define RS_LAW_GUST_IN 12
#define RS_LAW_GUST_OUT 13
#define RS_LAW_GUST_LEAST 14
/* A frame's places (air_marks, its `air`): the box's centre and reach, the craft's way and step, the wind's. */
#define RS_AIR_ABOUT 0
#define RS_AIR_REACH 3
#define RS_AIR_WAY 4
#define RS_AIR_STEP 7
#define RS_AIR_WIND 8
#define RS_AIR_LEAN 11
#define RS_AIR_GONE 14
#define RS_AIR_BLOWS 17
#define RS_AIR_CLOCK 18
/* The lines' layers, and a stroke's doubles as rs_strokes_prep lays them. */
#define RS_AIR_LAYERS 3u
#define RS_AIR_STROKE 10u

/* The library's entries, as tools.cores.raster_air calls them. */
int  rs_air_lines(const double *law, const double *air, const double *sown, int nlines,
                  const int32_t *kinds6, double *ends, int32_t *kinds);
int  rs_air_gusts(const double *law, const double *air, const double *sown, int ngusts,
                  const double *packet, int nchords, int32_t kind, double *ends, int32_t *kinds);
void rs_air_stamp(int64_t kept, const double *scratch, const int32_t *kinds, int dash, int width,
                  int height, uint8_t *planes, int64_t *counts);

/** `out3`: the sown point `seed3` in the box about the frame's centre, gone `gone3` with the air. */
static void rs_air_boxed(const double *law, const double *air, const double *seed3,
                         const double *gone3, double *out3)
{
  const double *about = &air[RS_AIR_ABOUT];
  const double  across = law[RS_LAW_BOX] * air[RS_AIR_REACH];
  const double  up = law[RS_LAW_BOX_UP] * air[RS_AIR_REACH];
  const double  span[3] = {across, up, across};
  const double  floor_y = about[1] - (0.5 * up);
  const double  low[3] = {about[0] - (0.5 * across), fmax(law[RS_LAW_LOW], floor_y),
                          about[2] - (0.5 * across)};
  for (size_t a = 0u; a < 3u; a++)
  {
    const double v = ((seed3[a] * span[a]) + gone3[a]) - low[a];
    out3[a] = low[a] + (v - (floor(v / span[a]) * span[a]));
  }
}

/** `u` held to 0..1 and eased: no slope at either end. */
static double rs_air_eased(double u)
{
  const double c = fmin(fmax(u, 0.0), 1.0);
  return (c * c) * (3.0 - (2.0 * c));
}

/** Lay the speed's lines of `nlines` sown points as head and tail segments; the segments laid. */
int rs_air_lines(const double *law, const double *air, const double *sown, int nlines,
                 const int32_t *kinds6, double *ends, int32_t *kinds)
{
  static const double still[3] = {0.0, 0.0, 0.0};
  const double       *way = &air[RS_AIR_WAY];
  const double       *about = &air[RS_AIR_ABOUT];
  const double        clear = law[RS_LAW_CLEAR] * air[RS_AIR_REACH];
  const double        base = (air[RS_AIR_STEP] * law[RS_LAW_LINE_LONG]) * air[RS_AIR_REACH];
  int                 n = 0;
  for (int k = 0; k < nlines; k++)
  {
    const size_t layer = (size_t)k % RS_AIR_LAYERS;
    const double long_ = base * law[RS_LAW_LAYERS + layer];
    double       at[3];
    double       off[3];
    double       far2 = 0.0;
    double       along;
    double      *seg = &ends[(size_t)n * 6u];
    rs_air_boxed(law, air, &sown[(size_t)k * 3u], still, at);
    for (size_t a = 0u; a < 3u; a++)
    {
      off[a] = at[a] - about[a];
    }
    along = ((off[0] * way[0]) + (off[1] * way[1])) + (off[2] * way[2]);
    for (size_t a = 0u; a < 3u; a++)
    {
      const double beside = off[a] - (along * way[a]);
      const double mid = at[a] + (way[a] * (law[RS_LAW_HEAD] * long_));
      far2 += beside * beside;
      seg[a] = at[a];
      seg[3u + a] = mid;
      seg[6u + a] = mid;
      seg[9u + a] = at[a] + (way[a] * long_);
    }
    kinds[n] = kinds6[layer * 2u];
    kinds[n + 1] = kinds6[(layer * 2u) + 1u];
    n += (far2 >= (clear * clear)) ? 2 : 0;
  }
  return n;
}

/** Lay the gusts' packets of `ngusts` sown points, each `nchords` segments of `packet`; the segments laid. */
int rs_air_gusts(const double *law, const double *air, const double *sown, int ngusts,
                 const double *packet, int nchords, int32_t kind, double *ends, int32_t *kinds)
{
  const double *way = &air[RS_AIR_WIND];
  const double *lean = &air[RS_AIR_LEAN];
  const double  base = (air[RS_AIR_BLOWS] * law[RS_LAW_GUST_LONG]) * air[RS_AIR_REACH];
  int           n = 0;
  for (int p = 0; p < ngusts; p++)
  {
    const double *seed3 = &sown[(size_t)p * 3u];
    const double  turn = (air[RS_AIR_CLOCK] / law[RS_LAW_GUST_S]) + seed3[1];
    const double  life = (turn - floor(turn)) / law[RS_LAW_GUST_ON];
    const double  swell = (rs_air_eased(life / law[RS_LAW_GUST_IN])
                          * rs_air_eased((1.0 - life) / law[RS_LAW_GUST_OUT]))
                         * ((life < 1.0) ? 1.0 : 0.0);
    const double  long_ = base * swell;
    double        at[3];
    rs_air_boxed(law, air, seed3, &air[RS_AIR_GONE], at);
    for (int e = 0; e < (2 * nchords); e++)
    {
      const double *ab = &packet[(size_t)e * 2u];
      double       *end = &ends[(((size_t)n * 2u) + (size_t)e) * 3u];
      for (size_t a = 0u; a < 3u; a++)
      {
        end[a] = at[a] + (long_ * ((ab[0] * way[a]) + (ab[1] * lean[a])));
      }
      kinds[n + (e / 2)] = kind;
    }
    n += (swell > law[RS_LAW_GUST_LEAST]) ? nchords : 0;
  }
  return n;
}

/** Stamp `kept` clipped strokes (`rs_strokes_prep`) into their kinds' `planes`, `counts` the dots of each. */
void rs_air_stamp(int64_t kept, const double *scratch, const int32_t *kinds, int dash, int width,
                  int height, uint8_t *planes, int64_t *counts)
{
  if ((width > 0) && (height > 0))
  {
    const size_t wide = (size_t)width;
    const size_t page = wide * (size_t)height;
    const int    step_dash = (dash > 0) ? dash : 1;
    for (int64_t s = 0; s < kept; s++)
    {
      const double  *g = &scratch[(size_t)s * RS_AIR_STROKE];
      const double   dx = g[3] - g[0];
      const double   dy = g[4] - g[1];
      const double   lo = g[6];
      const double   span = g[7] - lo;
      const int32_t  count = (int32_t)g[8];
      const int32_t  kind = kinds[(size_t)g[9]];
      const double   denom = (count > 1) ? ((double)count - 1.0) : 1.0;
      const int      dashed = (((kind & RS_AIR_DASHED) != 0) && (dash > 0)) ? 1 : 0;
      const int      dotted = ((kind & RS_AIR_DOTTED) != 0) ? 1 : 0;
      const int      bold = ((kind & RS_AIR_BOLD) != 0) ? 1 : 0;
      const int32_t  inked = kind & RS_AIR_PLANE;
      const size_t   plane = (size_t)inked;
      uint8_t *const dots = &planes[plane * page];
      for (int32_t step = 0; step < count; step++)
      {
        const double t = lo + ((span * (double)step) / denom);
        const int    ix = (int)fmin(fmax(rint(g[0] + (dx * t)), 0.0), (double)width - 1.0);
        const int    iy = (int)fmin(fmax(rint(g[1] + (dy * t)), 0.0), (double)height - 1.0);
        const int    off = (dashed & ((ix + iy) / step_dash)) | (dotted & (ix + iy));
        const int    on = 1 - (off & 1);
        const int    heavy = on & bold;
        const int    right = (ix + 1) - ((ix + 1) / width);
        const int    below = (iy + 1) - ((iy + 1) / height);
        dots[((size_t)iy * wide) + (size_t)ix] |= (uint8_t)on;
        dots[((size_t)iy * wide) + (size_t)right] |= (uint8_t)heavy;
        dots[((size_t)below * wide) + (size_t)ix] |= (uint8_t)heavy;
        counts[plane] += (int64_t)on;
      }
    }
  }
}
