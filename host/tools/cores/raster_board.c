/** raster_board.c - C11 board 3D shadow map, fused fine raster and cell fold, cell shader, and silhouette edge. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_blend.h"

/* The shadow map's depth where nothing stands in the light: behind every part's, as shadow.cast lays it. */
#define RB_UNLIT (-9.0)
/* The art's radius on the board's face of radius one (engine.ART_DISC). */
#define RB_ART_DISC 0.96
/* The least a face leans off the view's plane, either way, where its rise is divided by its lean (engine.art_hit). */
#define RB_LEAN_LEAST 0.05
/* The classes an art face loses leaning 90 degrees from the viewer (engine.LEAN). */
#define RB_LEAN 3.4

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
void rs_shade(int width, int height, const double *restrict depth, const uint8_t *restrict top,
              const uint8_t *restrict sun, const double *restrict m9, const double *restrict cam5,
              const double *restrict pars7, const int32_t *restrict art_dense, int art_w, int art_h,
              const double *restrict sbuf, int s_n, double s_ext, const double *restrict s_vecs9,
              uint8_t *restrict out_cls, double *restrict levels, double *restrict bare, double *restrict seed);
void rs_edge(int width, int height, const uint8_t *restrict reached_in, const double *restrict heat, int colour,
             const int64_t *restrict edge_tbl8, const int64_t *restrict glow_rgb, int n_glow,
             int32_t *restrict region, int32_t *restrict queue, int64_t *restrict glyph, int64_t *restrict tone);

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
  if (size > 0)
  {
    const size_t npix = (size_t)size * (size_t)size;
    for (size_t i = 0u; i < npix; i++)
    {
      sbuf[i] = RB_UNLIT;
    }
    if ((nverts > 0) && (ntris > 0) && (extent > 0.0))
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
        if (here > sbuf[row + (size_t)px])
        {
          sbuf[row + (size_t)px] = here;
        }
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
    const int si = (int)si_f;
    const int sj = (int)sj_f;
    if ((si >= 0) && (si < s_n) && (sj >= 0) && (sj < s_n))
    {
      const double occ = sbuf[(sj * s_n) + si];
      if (occ > ((((tx * s_vecs9[6]) + (ty * s_vecs9[7])) + (tz * s_vecs9[8])) + bias))
      {
        shaded = sh_step;
      }
    }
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
    if ((ink > 0) && (inked < floor_v))
    {
      inked = floor_v;
    }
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

/* Whether a cell of the 3x3 around cell `i` is of the outside (region 2). */
static inline bool rb_near_outside(const int32_t *restrict region, int i, int width, int height)
{
  const int r = i / width;
  const int c = i - (r * width);
  bool      near_ext = false;
  for (int rr = r - 1; (rr <= (r + 1)) && !near_ext; rr++)
  {
    if ((rr >= 0) && (rr < height))
    {
      for (int cc = c - 1; cc <= (c + 1); cc++)
      {
        if ((cc >= 0) && (cc < width) && (region[(rr * width) + cc] == 2))
        {
          near_ext = true;
          break;
        }
      }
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
  region[i] = 2;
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
      if ((nb[d] >= 0) && (region[nb[d]] == 1))
      {
        region[nb[d]] = 2;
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
      if (region[i] != 1)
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
        region[queue[k]] = 3;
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
    if ((bits_u != 0u) && rb_near_outside(region, i, width, height))
    {
      const int r = i / width;
      const int c = i - (r * width);
      const int nb_ok[4] = {c > 0, c < (width - 1), r > 0, r < (height - 1)};
      const int nb_j[4] = {i - 1, i + 1, i - width, i + width};
      int       beside[4] = {255, 255, 255, 255};
      for (int k = 0; k < 4; k++)
      {
        if (nb_ok[k] && (region[nb_j[k]] != 3))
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
        if (colour != 0)
        {
          tone[i] = rb_edge_tone(heat, glow_rgb, n_glow, top_heat, i, mask);
        }
      }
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
      region[i] = (r != 0u) ? 0 : 1;
    }
    rb_edge_flood(width, height, region, queue);
    rb_edge_mark(width, height, reached_in, heat, colour, edge_tbl8, glow_rgb, n_glow, region, glyph, tone);
  }
}
