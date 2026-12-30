/** raster_prop.c - a prop's dots over the drawn cells: its colour laid, mixed or tinted into their ink. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "raster_blend.h"

/* A prop's weight over the mesh's ink in a cell they share (raster_braille.py OVER_LEAST..., TINT_GAIN): the least,
 * what its share of the dots adds, the most; and how much over its share a tint weighs. */
#define RS_OVER_LEAST 0.35
#define RS_OVER_SHARE 0.55
#define RS_OVER_MOST  0.88
#define RS_TINT_GAIN  1.6
/* How a prop goes over the drawn cells (`rs_braille_prop`'s mode): over them, alone, blended; none of these, plain. */
#define RS_MODE_OVER  1
#define RS_MODE_ALONE 2
#define RS_MODE_BLEND 4

/* The library's entry, as tools.cores.raster_braille calls it. */
void rs_braille_prop(const uint8_t *restrict dots, const double *restrict prop_rgb, int is_3d,
                     int mode, const uint8_t *restrict cells, const uint8_t *restrict hits,
                     double *restrict ink, int width, int height);

/* Whether a dot of `span` columns is lit, four rows `fine_w` apart from `r0`: 0 none. */
static inline uint8_t rs_prop_blk(const uint8_t *restrict r0, size_t fine_w, int span)
{
  const uint8_t *r1 = &r0[fine_w];
  const uint8_t *r2 = &r1[fine_w];
  const uint8_t *r3 = &r2[fine_w];
  uint8_t        blk = 0u;
  for (int k = 0; k < span; k++)
  {
    blk = (uint8_t)(blk | r0[k] | r1[k] | r2[k] | r3[k]);
  }
  return blk;
}

/* How many of a cell's dots, two by four from `r0`, `fine_w` to a row, a prop lights. */
static inline int rs_prop_lit(const uint8_t *restrict r0, size_t fine_w)
{
  const uint8_t *r1 = &r0[fine_w];
  const uint8_t *r2 = &r1[fine_w];
  const uint8_t *r3 = &r2[fine_w];
  return ((r0[0] != 0u) ? 1 : 0) + ((r0[1] != 0u) ? 1 : 0) + ((r1[0] != 0u) ? 1 : 0) + ((r1[1] != 0u) ? 1 : 0)
         + ((r2[0] != 0u) ? 1 : 0) + ((r2[1] != 0u) ? 1 : 0) + ((r3[0] != 0u) ? 1 : 0) + ((r3[1] != 0u) ? 1 : 0);
}

/* What share of a cell's dots, the bits of `cb`, a prop's `pn` are. */
static inline double rs_prop_share(uint8_t cb, int pn)
{
  static const uint8_t RS_POP4[16] = {0u, 1u, 1u, 2u, 1u, 2u, 2u, 3u, 1u, 2u, 2u, 3u, 2u, 3u, 3u, 4u};
  const int            pop = (int)RS_POP4[(uint32_t)cb & 15u] + (int)RS_POP4[(uint32_t)cb >> 4u];
  return (double)pn / (double)((pop > 0) ? pop : 1);
}

/* `w` of the colour `src` in `dst`. */
static inline void rs_prop_mix(double w, const double *restrict src, double *restrict dst)
{
  dst[0] = rs_fma(w, src[0] - dst[0], dst[0]);
  dst[1] = rs_fma(w, src[1] - dst[1], dst[1]);
  dst[2] = rs_fma(w, src[2] - dst[2], dst[2]);
}

static inline void rs_prop_cell(int mode, uint8_t cb, uint8_t hit_i, int pn,
                                const double *restrict src, double *restrict dst)
{
  if (pn == 0)
  {
    /* None of the prop's dots here: the cell stands. */
  }
  else if (mode == RS_MODE_OVER)
  {
    const double sh = rs_prop_share(cb, pn) * RS_TINT_GAIN;
    const double s16 = (sh < 1.0) ? sh : 1.0;
    rs_prop_mix((hit_i == 0u) ? 1.0 : s16, src, dst);
  }
  else if (mode != RS_MODE_BLEND)
  {
    /* The other modes mix nothing: `rs_prop_lay` lays them. */
  }
  else if (hit_i == 0u)
  {
    double mx = (dst[0] > dst[1]) ? dst[0] : dst[1];
    mx = (dst[2] > mx) ? dst[2] : mx;
    const double blend_sh = RS_OVER_LEAST + (RS_OVER_SHARE * rs_prop_share(cb, pn));
    const double wb = (blend_sh < RS_OVER_MOST) ? blend_sh : RS_OVER_MOST;
    rs_prop_mix((mx > 1.0) ? wb : 1.0, src, dst);
  }
  else
  {
    /* Hit already. */
  }
}

/* A row's cells from `cx0` to before `end` given the prop's colour where the prop lights a dot of them and `under`, of the
 * bits `asked`, holds none - each cell's own else: picked by an index, no branch a cell, its time the same whatever it
 * holds (a dense noise of dots 32 us a page where a branch each took 65 to 79). */
static inline void rs_prop_lay(const uint8_t *restrict r0, size_t fine_w, int cx0, int end,
                               const uint8_t *restrict under, uint8_t asked, const double *restrict prop_rgb,
                               size_t stride3, double *restrict ink)
{
  const uint8_t *r1 = &r0[fine_w];
  const uint8_t *r2 = &r1[fine_w];
  const uint8_t *r3 = &r2[fine_w];
  for (int cx = cx0; cx < end; cx++)
  {
    const size_t  at = (size_t)cx;
    const size_t  x0 = at * 2u;
    const size_t  x1 = x0 + 1u;
    const uint8_t dots = (uint8_t)(r0[x0] | r0[x1] | r1[x0] | r1[x1] | r2[x0] | r2[x1] | r3[x0] | r3[x1]);
    const int     laid = ((dots != 0u) ? 1 : 0) & (((under[at] & asked) == 0u) ? 1 : 0);
    const double *pick[2] = {&ink[at * 3u], &prop_rgb[at * stride3]};
    const double *src = pick[laid];
    const double  c0 = src[0];
    const double  c1 = src[1];
    const double  c2 = src[2];
    ink[at * 3u] = c0;
    ink[(at * 3u) + 1u] = c1;
    ink[(at * 3u) + 2u] = c2;
  }
}

/** Composite one bool Braille prop layer (`mode`: 0 normal, 1 over, 2 ALONE, 4 BLEND) into `ink`. */
void rs_braille_prop(const uint8_t *restrict dots, const double *restrict prop_rgb, int is_3d,
                     int mode, const uint8_t *restrict cells, const uint8_t *restrict hits,
                     double *restrict ink, int width, int height)
{
  const size_t fine_w = (size_t)width * 2u;
  const size_t stride3 = (is_3d != 0) ? 3u : 0u;
  const bool   mixed = (mode == RS_MODE_OVER) || (mode == RS_MODE_BLEND);
  for (int cy = 0; cy < height; cy++)
  {
    const uint8_t *restrict r0 = &dots[((size_t)cy * 4u) * fine_w];
    const size_t            row_off = (size_t)cy * (size_t)width;
    for (int cx0 = 0; cx0 < width; cx0 += 16)
    {
      const int end = ((cx0 + 16) < width) ? (cx0 + 16) : width;
      if (rs_prop_blk(&r0[(size_t)cx0 * 2u], fine_w, (end - cx0) * 2) == 0u)
      {
        continue;
      }
      if (!mixed)
      {
        rs_prop_lay(r0, fine_w, cx0, end, &hits[row_off], (mode == RS_MODE_ALONE) ? 0u : 255u, &prop_rgb[row_off * stride3],
                    stride3, &ink[row_off * 3u]);
        continue;
      }
      for (int cx = cx0; cx < end; cx++)
      {
        const size_t idx = row_off + (size_t)cx;
        const int    pn = rs_prop_lit(&r0[(size_t)cx * 2u], fine_w);
        rs_prop_cell(mode, cells[idx], hits[idx], pn, &prop_rgb[idx * stride3], &ink[idx * 3u]);
      }
    }
  }
}
