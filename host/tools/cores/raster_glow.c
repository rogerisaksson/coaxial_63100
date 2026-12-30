/** raster_glow.c - C11 board glow, 8-dot blue-noise halftone and silhouette rim passes. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "raster_blend.h"

/* A cell the board covers whole, each of its eight dots: no rim of it. */
#define RG_WHOLE 0xFFLL

/* The board's rig, coaxial.graphics.shading's numbers by their names there (paint._glow, its twin). First the relief's
 * gain into tanh and its most, a share of the ramp (RELIEF, RELIEF_CAP). */
#define RG_RELIEF 9.0
#define RG_RELIEF_CAP 0.11
/* The light over the viewer's shoulder in view space (LIGHT), n.L at the frame's centre for a face-on board (KEY_REST,
 * its z) and the tone rungs a unit of n.L lays (KEY). */
#define RG_LIGHT_X 0.60
#define RG_LIGHT_Y 0.20
#define RG_KEY_REST 0.77
#define RG_KEY 3.5
/* The spot: its place in frame fractions (SPOT_AT), its radius (SPOT_R) and its strength in tone (SPOT). */
#define RG_SPOT_X 1.05
#define RG_SPOT_Y (-0.08)
#define RG_SPOT_R 3.45
#define RG_SPOT 0.30
/* The tone on the class scale: the class it begins at (TONE_LO), the dusk the whole scene sits down it (DUSK), the
 * sigmoid's exponent (EDGE). */
#define RG_TONE_LO (-0.47)
#define RG_DUSK 0.24
#define RG_EDGE 0.87
/* The rungs a '.' cell's tone varies by its seed (GRAIN_DOT); the ramp's floor (DIMMEST) and, KNEE over it, where the
 * tone begins to roll off toward it. */
#define RG_GRAIN_DOT 1.45
#define RG_DIMMEST 0.4
#define RG_KNEE_AT 1.4
/* The most and the least of a cell's dots the light lays (DENSITY_CEIL, DENSITY_FLOOR). */
#define RG_DENSITY_CEIL 0.65
#define RG_DENSITY_FLOOR 0.25

/* The library's entries, as tools.cores.raster_board calls them. */
void rs_paint_glow(int width, int height, const uint8_t *restrict cls, const double *restrict levels,
                   const double *restrict bare, const double *restrict seed, const double *restrict coverage,
                   const double *restrict buf, int colour, int has_key, const double *restrict rig6,
                   const double *restrict colf, const double *restrict rowf, const int64_t *restrict rung_codes,
                   const int64_t *restrict glow_rgb, int n_glow, int64_t *restrict glyph, int64_t *restrict tone,
                   double *restrict heat_out);
void rs_paint_dots_rim(int width, int height, const uint8_t *restrict cls, const uint8_t *restrict reached,
                       const double *restrict heat, int colour, double lo, double hi,
                       const int64_t *restrict noise64, const int64_t *restrict rim_glyph,
                       const int64_t *restrict glow_rgb, int n_glow, int64_t *restrict glyph,
                       int64_t *restrict tone);

/* The glyph's rung of level `lv`, of eight: held to the rungs ahead of its cast, so no level (NaN) reads 1. */
static inline int rg_rung(double lv)
{
  const int    low = (lv < 1.0) ? 0 : 1;
  double       st = lv - (double)low;
  st = (st < 0.0) ? 0.0 : ((st > 1.0) ? 1.0 : st);
  const int    low2 = low * 2;
  const double rung = (double)low2 + (st * 2.0);
  const double near_r = rung + 0.5;
  int          ir = (int)((near_r > 1.0) ? ((near_r < 8.0) ? near_r : 8.0) : 1.0);
  ir = (ir < 1) ? 1 : ((ir > 8) ? 8 : ir);
  return ir;
}

/* The ridge across cell `at` and the cells up and right of it: `bare`'s second difference along that diagonal,
 * shaped by tanh; 0 where one of them is not drawn. `w` the row's cells. */
static inline double rg_ridge(const uint8_t *restrict cls, const double *restrict bare, size_t at, size_t w, int px,
                              int py, int width)
{
  double rel = 0.0;
  if ((bare != NULL) && (py > 1) && (px < (width - 2)) && (cls[at - w + 1u] != 0u) &&
      (cls[at - (2u * w) + 2u] != 0u))
  {
    rel = tanh(RG_RELIEF * ((bare[at] + bare[at - (2u * w) + 2u]) - (2.0 * bare[at - w + 1u])));
  }
  return rel;
}

/* The light's way at a cell of some depth, a unit long. */
static inline void rg_light_way(const double *restrict buf, size_t at, const double *restrict rig6,
                                const double *restrict colf, int px, const double *restrict rowf, int py, double *dx,
                                double *dy, double *dz)
{
  const double inv = 1.0 / buf[at];
  *dx = rig6[2] - (colf[px] * inv);
  *dy = rig6[3] - (rowf[py] * inv);
  *dz = (rig6[4] - rig6[5]) + inv;
  double dn = sqrt(((*dx * *dx) + (*dy * *dy)) + (*dz * *dz));
  dn = (dn == 0.0) ? 1.0 : dn;
  *dx /= dn;
  *dy /= dn;
  *dz /= dn;
}

/* The key light's share on a cell drawn on all sides: its slope there against the light's way, RG_LIGHT_X... at no
   depth. */
static inline double rg_key_faced(const double *restrict bare, size_t at, const double *restrict rig6, size_t w,
                                  const double *restrict buf, const double *restrict colf, int px,
                                  const double *restrict rowf, int py)
{
  const double gx = (bare[at + 1u] - bare[at - 1u]) * rig6[0];
  const double gy = (bare[at - w] - bare[at + w]) * rig6[1];
  double       dx = RG_LIGHT_X;
  double       dy = RG_LIGHT_Y;
  double       dz = RG_KEY_REST;
  if (buf[at] != 0.0)
  {
    rg_light_way(buf, at, rig6, colf, px, rowf, py, &dx, &dy, &dz);
  }
  double klit = ((dz - (gx * dx)) - (gy * dy)) / sqrt(((gx * gx) + (gy * gy)) + 1.0);

  klit = (klit < 0.0) ? 0.0 : klit;
  return klit;
}

/* The key light's share on cell `at`, RG_KEY_REST where a side of it is not drawn: the light's way off the cell's depth
 * `buf` and the rig `rig6`, against the slope of `bare` across the cell. */
static inline double rg_key(const uint8_t *restrict cls, const double *restrict bare, const double *restrict buf,
                            const double *restrict rig6, const double *restrict colf, const double *restrict rowf,
                            size_t at, size_t w, int px, int py, int width, int height)
{
  double klit = RG_KEY_REST;
  if ((bare != NULL) && (px > 0) && (px < (width - 1)) && (py > 0) && (py < (height - 1)) &&
      (cls[at - 1u] != 0u) && (cls[at + 1u] != 0u) && (cls[at - w] != 0u) && (cls[at + w] != 0u))
  {
    klit = rg_key_faced(bare, at, rig6, w, buf, colf, px, rowf, py);
  }
  return klit;
}

/** Glow pass matching `paint._glow` with C `libm` `tanh`, `pow`, and `exp` (0-ULP to Python). */
void rs_paint_glow(int width, int height, const uint8_t *restrict cls, const double *restrict levels,
                   const double *restrict bare, const double *restrict seed, const double *restrict coverage,
                   const double *restrict buf, int colour, int has_key, const double *restrict rig6,
                   const double *restrict colf, const double *restrict rowf, const int64_t *restrict rung_codes,
                   const int64_t *restrict glow_rgb, int n_glow, int64_t *restrict glyph, int64_t *restrict tone,
                   double *restrict heat_out)
{
  const int    steps = n_glow - 1;
  const int    top = steps - 1;
  const double top_heat = (double)top;
  for (int py = 0; py < height; py++)
  {
    const double ny = ((double)py + 0.5) / (double)height - RG_SPOT_Y;
    for (int px = 0; px < width; px++)
    {
      const size_t  at = (size_t)py * (size_t)width + (size_t)px;
      const uint8_t c = cls[at];
      if (c == 0u)
      {
        continue;
      }
      const double lv = (levels != NULL) ? levels[at] : (double)c;
      const double hs = (seed != NULL) ? seed[at] : 0.0;
      glyph[at] = rung_codes[rg_rung(lv)];
      if (colour == 0)
      {
        continue;
      }
      const double nx = ((double)px + 0.5) / (double)width - RG_SPOT_X;
      const double pool = 1.0 - ((nx * nx) + (ny * ny)) / (RG_SPOT_R * RG_SPOT_R);
      double       t = ((lv - RG_TONE_LO) / 7.0) - RG_DUSK;
      if (pool > 0.0)
      {
        t += RG_SPOT * pool * pool;
      }
      const double rel = rg_ridge(cls, bare, at, (size_t)width, px, py, width);
      t = (t < 0.0) ? 0.0 : ((t > 1.0) ? 1.0 : t);
      const double hot0 = pow(t, RG_EDGE);
      const double hot = hot0 / (hot0 + pow(1.0 - t, RG_EDGE));
      const double grain = (c == 1u) ? RG_GRAIN_DOT : 0.0;
      double       heat = (hot * (double)steps + (RG_RELIEF_CAP * (double)steps) * rel) + (grain * (hs - 0.5));
      if (has_key != 0)
      {
        heat += RG_KEY
                * (rg_key(cls, bare, buf, rig6, colf, rowf, at, (size_t)width, px, py, width, height) - RG_KEY_REST);
      }
      heat -= 1.5 * (1.0 - coverage[at]);
      if (heat > top_heat)
      {
        heat = top_heat;
      }
      else if (heat < RG_KNEE_AT)
      {
        heat = RG_DIMMEST + (1.0 * exp(((heat - RG_DIMMEST) - 1.0) / 1.0));
      }
      else
      {
        /* Between the knee and the top: the heat as it stands. */
      }
      heat_out[at] = heat;
      tone[at] = rs_blend_glow(heat, glow_rgb, n_glow - 2);
    }
  }
}

/* The heat's slope across cell `at` along one axis, `step` cells apart: central where both neighbours `before` and
 * `after` are drawn, one-sided where one is, 0 where neither. */
static inline double rg_slope(const double *restrict heat, size_t at, size_t step, bool before, bool after)
{
  const double h0 = heat[at];
  return (before && after) ? (0.5 * (heat[at + step] - heat[at - step]))
                           : (after ? (heat[at + step] - h0) : (before ? (h0 - heat[at - step]) : 0.0));
}

/* The silhouette's rim on cell `at`, whose dots `reach` short of all eight: the dots drawn kept where reached, the
 * rim's own bits over them, the tone lifted toward the glow's top where `colour`. */
static inline void rg_rim(const double *restrict heat, int colour, const int64_t *restrict rim_glyph,
                          const int64_t *restrict glow_rgb, int n_glow, double top_heat, size_t at, int64_t reach,
                          int64_t *restrict glyph, int64_t *restrict tone)
{
  int64_t was = glyph[at] - 0x2800LL;
  if ((was < 0) || (was > 0xFFLL))
  {
    was = 0;
  }
  const int64_t ebits = rim_glyph[reach];
  glyph[at] = 0x2800LL + ((was & reach) | ebits);
  if (colour != 0)
  {
    const bool   has = (heat != NULL) && (heat[at] != 0.0);
    const double base = has ? heat[at] : 3.0;
    const double lift = (has && ((ebits & (ebits - 1LL)) == 0LL)) ? 1.5 : 3.0;
    const int    last = n_glow - 1;
    double       eh = base + (lift * (0.5 + (0.5 * base / top_heat)));
    eh = (eh > (double)last) ? (double)last : eh;
    tone[at] = rs_blend_glow(eh, glow_rgb, n_glow - 2);
  }
}

/* A cell's dots of `reach` set where their share of the heat - its own `base`, sloped (`gx`, `gy`) over the cell - passes
 * the blue noise at (`px`, `py`)'s dots: their bits. */
static inline int64_t rg_dots(int px, int py, int64_t reach, double base, double gx, double gy, double gain,
                              const int64_t *restrict noise64)
{
  static const double  OX[8] = {-0.25, -0.25, -0.25, -0.25, 0.25, 0.25, 0.25, 0.25};
  static const double  OY[8] = {-0.375, -0.125, 0.125, 0.375, -0.375, -0.125, 0.125, 0.375};
  static const int64_t BIT[8] = {0x01, 0x02, 0x04, 0x40, 0x08, 0x10, 0x20, 0x80};
  static const int     LANE[8] = {0, 0, 0, 0, 1, 1, 1, 1};
  static const int     ROW[8] = {0, 1, 2, 3, 0, 1, 2, 3};
  const double         span = RG_DENSITY_CEIL - RG_DENSITY_FLOOR;
  int64_t              mask = 0;
  for (int k = 0; k < 8; k++)
  {
    if ((reach & BIT[k]) == 0)
    {
      continue;
    }
    double sh = base + ((gx * OX[k]) + (gy * OY[k])) * gain;
    sh = (sh < 0.0) ? 0.0 : ((sh > 1.0) ? 1.0 : sh);
    sh = RG_DENSITY_FLOOR + (span * sh);
    sh = (sh > 1.0) ? 1.0 : sh;
    const int    row = ((py * 4) + ROW[k]) & 63;
    const int    lane = ((px * 2) + LANE[k]) & 63;
    const size_t ny = (size_t)row;
    const size_t nx = (size_t)lane;
    if ((sh * 4096.0) > ((double)noise64[(ny * 64u) + nx] + 0.5))
    {
      mask |= BIT[k];
    }
  }
  return mask;
}

/** Full 8-dot blue-noise halftone and silhouette rim matching `paint._dots` and `paint._rim`. */
void rs_paint_dots_rim(int width, int height, const uint8_t *restrict cls, const uint8_t *restrict reached,
                       const double *restrict heat, int colour, double lo, double hi,
                       const int64_t *restrict noise64, const int64_t *restrict rim_glyph,
                       const int64_t *restrict glow_rgb, int n_glow, int64_t *restrict glyph,
                       int64_t *restrict tone)
{
  const double gain = (hi > lo) ? (1.0 / (hi - lo)) : 0.0;
  const int    top = n_glow - 2;
  const double top_heat = (double)top;
  for (int py = 0; py < height; py++)
  {
    for (int px = 0; px < width; px++)
    {
      const size_t at = (size_t)py * (size_t)width + (size_t)px;
      if (cls[at] == 0u)
      {
        continue;
      }
      const int64_t reach = (reached[at] != 0u) ? (int64_t)reached[at] : RG_WHOLE;
      if (colour != 0)
      {
        const double h0 = heat[at];
        const bool   lok = (px > 0) && (cls[at - 1u] != 0u);
        const bool   rok = (px < (width - 1)) && (cls[at + 1u] != 0u);
        const bool   uok = (py > 0) && (cls[at - (size_t)width] != 0u);
        const bool   dok = (py < (height - 1)) && (cls[at + (size_t)width] != 0u);
        const double gx = rg_slope(heat, at, 1u, lok, rok);
        const double gy = rg_slope(heat, at, (size_t)width, uok, dok);
        const double base = (h0 - lo) * gain;
        const int64_t mask = rg_dots(px, py, reach, base, gx, gy, gain, noise64);
        glyph[at] = 0x2800LL + ((mask != 0) ? mask : 0x01LL);
      }
      if (reach != RG_WHOLE)
      {
        rg_rim(heat, colour, rim_glyph, glow_rgb, n_glow, top_heat, at, reach, glyph, tone);
      }
    }
  }
}
