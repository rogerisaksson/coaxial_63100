/** raster_shade.c - C11 board cell shader and silhouette edge: a folded picture's cells each a class and a level. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_blend.h"

/* The art's radius on the board's face of radius one (engine.ART_DISC). */
#define RB_ART_DISC 0.96
/* The least a face leans off the view's plane, either way, where its rise is divided by its lean (engine.art_hit). */
#define RB_LEAN_LEAST 0.05
/* The classes an art face loses leaning 90 degrees from the viewer (engine.LEAN). */
#define RB_LEAN 3.4
/* A cell's region: one the board has not, told yet by none; outside the board, or a hole of it; a pinhole, no edge. */
#define RB_EMPTY   1
#define RB_OUTSIDE 2
#define RB_PINHOLE 3

/* The library's entries, as tools.cores.raster_board calls them. */
void rs_shade(int width, int height, const double *restrict depth, const uint8_t *restrict top,
              const uint8_t *restrict sun, const double *restrict m9, const double *restrict cam5,
              const double *restrict pars7, const int32_t *restrict art_dense, int art_w, int art_h,
              const double *restrict sbuf, int s_n, double s_ext, const double *restrict s_vecs9,
              uint8_t *restrict out_cls, double *restrict levels, double *restrict bare, double *restrict seed);
void rs_edge(int width, int height, const uint8_t *restrict reached_in, const double *restrict heat, int colour,
             const int64_t *restrict edge_tbl8, const int64_t *restrict glow_rgb, int n_glow,
             int32_t *restrict region, int32_t *restrict queue, int64_t *restrict glyph, int64_t *restrict tone);

/* `sh_step` where the map's texel at (`si_f`, `sj_f`) holds an occluder nearer than the point by `bias`, else 0. */
static inline double rb_occluded(double si_f, double sj_f, int s_n, const double *restrict sbuf, double tx,
                                 const double *restrict s_vecs9, double ty, double tz, double bias, double sh_step)
{
  double shaded = 0.0;
  const int si = (int)si_f;
  const int sj = (int)sj_f;
  if ((si >= 0) && (si < s_n) && (sj >= 0) && (sj < s_n))
  {
    const double occ = sbuf[(sj * s_n) + si];
    shaded = (occ > ((((tx * s_vecs9[6]) + (ty * s_vecs9[7])) + (tz * s_vecs9[8])) + bias)) ? sh_step : shaded;
  }
  return shaded;
}

/* Board point (`tx`, `ty`, `tz`) against the shadow map `sbuf`, `s_n` texels a side and `s_ext` half wide along the
 * light's axes `s_vecs9`: `sh_step` where the map holds an occluder nearer than the point by `bias`, else 0. */
static inline double rb_shadowed(const double *restrict sbuf, int s_n, double s_ext, const double *restrict s_vecs9,
                                 double bias, double sh_step, double tx, double ty, double tz)
{
  const int    last = s_n - 1;
  const double si_f =
    ((((((tx * s_vecs9[0]) + (ty * s_vecs9[1])) + (tz * s_vecs9[2])) / s_ext) * 0.5) + 0.5) * (double)last;
  const double sj_f =
    ((((((tx * s_vecs9[3]) + (ty * s_vecs9[4])) + (tz * s_vecs9[5])) / s_ext) * 0.5) + 0.5) * (double)last;
  double       shaded = 0.0;
  if ((si_f > -1.0) && (si_f < (double)s_n) && (sj_f > -1.0) && (sj_f < (double)s_n))
  {
    shaded = rb_occluded(si_f, sj_f, s_n, sbuf, tx, s_vecs9, ty, tz, bias, sh_step);
  }
  return shaded;
}

/* The art's ink under board point (`u`, `v`, `tz`) as the face `m9` lays it (mirrored where `back`, `lean_art` its
 * lean off the plane at `plane`): -1 where the point falls off the art, else its ink, with its texel into `ix` and
 * `iy` and its rise off the plane into `rise`. */
static inline int rb_art(const int32_t *restrict art_dense, int art_w, int art_h, const double *restrict m9,
                         bool back, double lean_art, double plane, double distance, double u, double v, double tz,
                         int *restrict ix, int *restrict iy, double *restrict rise)
{
  const double d = distance - tz;
  const double atx = u * d;
  const double aty = v * d;
  const double hx = ((m9[0] * atx) + (m9[3] * aty)) + (m9[6] * tz);
  const double hy = ((m9[1] * atx) + (m9[4] * aty)) + (m9[7] * tz);
  const double hz = ((m9[2] * atx) + (m9[5] * aty)) + (m9[8] * tz);
  int          ink = -1;
  if ((isfinite(hx + hy + hz) != 0) && !(((hx * hx) + (hy * hy)) > (RB_ART_DISC * RB_ART_DISC)))
  {
    *rise = (hz - plane) / lean_art;
    const double hxf = back ? -hx : hx;
    const double fy = (1.0 - ((hy + 1.0) * 0.5)) * (double)art_h;
    const double fx = ((hxf + 1.0) * 0.5) * (double)art_w;
    int          aiy = (int)fy;
    int          aix = (int)fx;
    aiy = (aiy < 0) ? 0 : ((aiy >= art_h) ? (art_h - 1) : aiy);
    aix = (aix < 0) ? 0 : ((aix >= art_w) ? (art_w - 1) : aix);
    ink = (int)art_dense[(aiy * art_w) + aix];
    *ix = aix;
    *iy = aiy;
  }
  return ink;
}

/* A cell's level: off its ink where it has one (`ink` >= 0, held over the floor past the first ink), else off its
 * depth's level `lv0` held over the floor; less its shade; the floor where it is no number. */
static inline double rb_level(int ink, double lv0, double pivot, double lean_abs, double slope, double rise,
                              double reach, double shaded, double floor_v)
{
  double level = 0.0;
  if (ink >= 0)
  {
    double inked = (((pivot + (double)ink - 2.0) - (RB_LEAN * (1.0 - lean_abs))) + ((slope * rise) / reach)) - shaded;
    inked = ((ink > 0) && (inked < floor_v)) ? floor_v : inked;
    level = inked;
  }
  else
  {
    level = ((lv0 - shaded) > floor_v) ? (lv0 - shaded) : floor_v;
  }
  if (isfinite(level) == 0)
  {
    level = floor_v;
  }
  return level;
}

/* The class of level `level` (0 to 2, rounded), its level within the class toned by `tone_depth` into `levels` at
 * `at` where they are kept. */
static inline uint8_t rb_class(double level, double tone_depth, double *restrict levels, size_t at)
{
  if (levels != NULL)
  {
    const double cl_i = (level < 0.0) ? 0.0 : ((level > 2.0) ? 2.0 : level);
    int          cls_l = (int)(cl_i + 0.5);
    cls_l = (cls_l < 0) ? 0 : ((cls_l > 2) ? 2 : cls_l);
    levels[at] = (double)cls_l + (tone_depth * (level - (double)cls_l));
  }
  const double cl_lv = (level < 0.0) ? 0.0 : ((level > 2.0) ? 2.0 : level);
  return (uint8_t)((int)(cl_lv + 0.5));
}

/* The dither seed of art texel (`ix`, `iy`): its hash's low byte over 255. */
static inline double rb_seed(int ix, int iy)
{
  const int64_t hash = (((int64_t)ix * 73856093LL) ^ ((int64_t)iy * 19349663LL)) & 255LL;
  return (double)hash / 255.0;
}

/** Per-cell depth/shadow/art class and level shader matching `engine.shade` bit-for-bit. */
void rs_shade(int width, int height, const double *restrict depth, const uint8_t *restrict top,
              const uint8_t *restrict sun, const double *restrict m9, const double *restrict cam5,
              const double *restrict pars7, const int32_t *restrict art_dense, int art_w, int art_h,
              const double *restrict sbuf, int s_n, double s_ext, const double *restrict s_vecs9,
              uint8_t *restrict out_cls, double *restrict levels, double *restrict bare,
              double *restrict seed)
{
  const double distance = cam5[0];
  const double scale = cam5[1];
  const double cx = cam5[2];
  const double cy = cam5[3];
  const double reach = cam5[4];
  const double pivot = pars7[0];
  const double slope = pars7[1];
  const double floor_v = pars7[2];
  const double sh_step = pars7[3];
  const double bias = pars7[4];
  const double plane = pars7[5];
  const double tone_depth = pars7[6];
  const bool   back = (m9[8] < 0.0);
  const bool   use_art = (art_dense != NULL) && (art_w > 0) && (art_h > 0) && (!back);
  const double lean_art = (m9[8] >= RB_LEAN_LEAST)
                            ? m9[8] : ((m9[8] <= -RB_LEAN_LEAST) ? m9[8] : (!back ? RB_LEAN_LEAST : -RB_LEAN_LEAST));
  const double lean_abs = (m9[8] >= 0.0) ? m9[8] : -m9[8];
  const size_t ncells = (size_t)width * (size_t)height;
  (void)memset(out_cls, 0, ncells);
  for (int py = 0; py < height; py++)
  {
    const double v = (cy - ((double)py + 0.5)) / (scale * 0.5);
    for (int px = 0; px < width; px++)
    {
      const size_t at = (size_t)py * (size_t)width + (size_t)px;
      const double w = depth[at];
      if (w == 0.0)
      {
        continue;
      }
      const bool   lid = (top[at] != 0u);
      const double u = (((double)px + 0.5) - cx) / scale;
      const double tz = distance - (1.0 / w);
      const double tx = u / w;
      const double ty = v / w;
      const double shaded = ((sbuf != NULL) && (s_n > 0) && lid && (sun[at] != 0u))
                              ? rb_shadowed(sbuf, s_n, s_ext, s_vecs9, bias, sh_step, tx, ty, tz) : 0.0;
      int          ink = -1;
      int          ix = px;
      int          iy = py;
      double       rise = 0.0;
      if (use_art && lid)
      {
        ink = rb_art(art_dense, art_w, art_h, m9, back, lean_art, plane, distance, u, v, tz, &ix, &iy, &rise);
      }
      const double lv0 = pivot + (slope * tz) / reach;
      if (bare != NULL)
      {
        bare[at] = lv0;
      }
      const double level = rb_level(ink, lv0, pivot, lean_abs, slope, rise, reach, shaded, floor_v);
      if (seed != NULL)
      {
        seed[at] = rb_seed(ix, iy);
      }
      out_cls[at] = rb_class(level, tone_depth, levels, at);
    }
  }
}

/* Whether a cell of the 3x3 around cell `i` is of the outside (RB_OUTSIDE). */
static inline bool rb_near_outside(const int32_t *restrict region, int i, int width, int height)
{
  const int r = i / width;
  const int c = i - (r * width);
  bool      near_ext = false;
  for (int rr = r - 1; (rr <= (r + 1)) && !near_ext; rr++)
  {
    const bool on = (rr >= 0) && (rr < height);

    for (int cc = c - 1; on && (cc <= (c + 1)) && !near_ext; cc++)
    {
      near_ext = (cc >= 0) && (cc < width) && (region[(rr * width) + cc] == RB_OUTSIDE);
    }
  }
  return near_ext;
}

/* The tone of an edge cell `i` of bits `mask`, lifted toward the glow's top (`top_heat`): a lone bit's least. */
static inline int64_t rb_edge_tone(const double *restrict heat, const int64_t *restrict glow_rgb, int n_glow,
                                   double top_heat, int i, int64_t mask)
{
  const bool   has = (heat != NULL) && (heat[i] != 0.0);
  const double base = has ? heat[i] : 3.0;
  const double lift = (has && ((mask & (mask - 1LL)) == 0LL)) ? 1.5 : 3.0;
  const int    last = n_glow - 1;
  double       eh = base + (lift * (0.5 + (0.5 * base / top_heat)));
  if (eh > (double)last)
  {
    eh = (double)last;
  }
  return rs_blend_glow(eh, glow_rgb, n_glow - 2);
}

/* The cells of 1 that touch cell `i` one through another marked 2, queued in the order met: how many. */
static int rb_flood_from(int width, int height, int i, int32_t *restrict region, int32_t *restrict queue)
{
  int head = 0;
  int tail = 0;
  region[i] = RB_OUTSIDE;
  queue[tail] = i;
  tail++;
  while (head < tail)
  {
    const int cur = queue[head];
    head++;
    const int cr = cur / width;
    const int cc = cur - (cr * width);
    const int nb[4] = {(cc > 0) ? (cur - 1) : -1, (cc < (width - 1)) ? (cur + 1) : -1,
                       (cr > 0) ? (cur - width) : -1, (cr < (height - 1)) ? (cur + width) : -1};
    for (int d = 0; d < 4; d++)
    {
      if ((nb[d] >= 0) && (region[nb[d]] == RB_EMPTY))
      {
        region[nb[d]] = RB_OUTSIDE;
        queue[tail] = nb[d];
        tail++;
      }
    }
  }
  return tail;
}

static void rb_edge_flood(int width, int height, int32_t *restrict region, int32_t *restrict queue)
{
  const int n = width * height;
  for (int pass = 0; pass < 2; pass++)
  {
    for (int i = 0; i < n; i++)
    {
      if (region[i] != RB_EMPTY)
      {
        continue;
      }
      const int r0 = i / width;
      const int c0 = i - (r0 * width);
      if ((pass == 0) && (r0 != 0) && (r0 != (height - 1)) && (c0 != 0) && (c0 != (width - 1)))
      {
        continue;
      }
      const int tail = rb_flood_from(width, height, i, region, queue);
      for (int k = 0; (pass == 1) && (tail < 3) && (k < tail); k++)
      {
        region[queue[k]] = RB_PINHOLE;
      }
    }
  }
}

static void rb_edge_mark(int width, int height, const uint8_t *restrict reached_in, const double *restrict heat,
                         int colour, const int64_t *restrict edge_tbl8, const int64_t *restrict glow_rgb, int n_glow,
                         const int32_t *restrict region, int64_t *restrict glyph, int64_t *restrict tone)
{
  const int    n = width * height;
  const double top_heat = (double)n_glow - 2.0;
  for (int i = 0; i < n; i++)
  {
    const uint8_t bits_u = ((heat != NULL) && (heat[i] == 0.0)) ? 0u : reached_in[i];
    if ((bits_u == 0u) || !rb_near_outside(region, i, width, height))
    {
      continue;
    }
    const int r = i / width;
    const int c = i - (r * width);
    const int nb_ok[4] = {c > 0, c < (width - 1), r > 0, r < (height - 1)};
    const int nb_j[4] = {i - 1, i + 1, i - width, i + width};
    int       beside[4] = {255, 255, 255, 255};
    for (int k = 0; k < 4; k++)
    {
      if (nb_ok[k] && (region[nb_j[k]] != RB_PINHOLE))
      {
        const int j = nb_j[k];
        beside[k] = (int)(((heat != NULL) && (heat[j] == 0.0)) ? 0u : reached_in[j]);
      }
    }
    const int     b = (int)bits_u;
    const int64_t mask = (int64_t)b & (edge_tbl8[b] | edge_tbl8[256 + b] | edge_tbl8[512 + b] |
                                       edge_tbl8[768 + b] | edge_tbl8[1024 + beside[0]] |
                                       edge_tbl8[1280 + beside[1]] | edge_tbl8[1536 + beside[2]] |
                                       edge_tbl8[1792 + beside[3]]);
    if (mask != 0)
    {
      const int64_t was = glyph[i];
      const int64_t m_or = ((was >= 0x2800LL) && (was < 0x2900LL)) ? (mask | (was - 0x2800LL)) : mask;
      glyph[i] = 0x2800LL + m_or;
    }
    if ((mask != 0) && (colour != 0))
    {
      tone[i] = rb_edge_tone(heat, glow_rgb, n_glow, top_heat, i, mask);
    }
  }
}

/** O(N) flood-fill + 8-way silhouette edge matching `strokes.edge` and `lines._edge`. */
void rs_edge(int width, int height, const uint8_t *restrict reached_in, const double *restrict heat,
             int colour, const int64_t *restrict edge_tbl8, const int64_t *restrict glow_rgb,
             int n_glow, int32_t *restrict region, int32_t *restrict queue,
             int64_t *restrict glyph, int64_t *restrict tone)
{
  /* The cells are counted, and queued, in an `int`: a frame of more is refused. */
  if ((width > 0) && (height > 0) && ((int64_t)width * (int64_t)height <= INT32_MAX))
  {
    const int n = width * height;
    for (int i = 0; i < n; i++)
    {
      const uint8_t r = ((heat != NULL) && (heat[i] == 0.0)) ? 0u : reached_in[i];
      region[i] = (r != 0u) ? 0 : RB_EMPTY;
    }
    rb_edge_flood(width, height, region, queue);
    rb_edge_mark(width, height, reached_in, heat, colour, edge_tbl8, glow_rgb, n_glow, region, glyph, tone);
  }
}
