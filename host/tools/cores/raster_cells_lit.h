/** raster_cells_lit.h - a lit Braille dot's screen, cavity and edge, as raster_cells.c folds a cell of them. */
#ifndef RASTER_CELLS_LIT_H
#define RASTER_CELLS_LIT_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The fold's numbers, as their numpy twins state them (host/coaxial/graphics/lit_cells.py).
 * Where a dot's hand passes from one screen to the next - a right twill's two, a left one's two, never screened, the
 * blue noise's (SCREENS) -, and how many of its sub-dots cover it half and near a third. */
#define RS_HAND_RIGHT   32u
#define RS_HAND_LEFT    96u
#define RS_HAND_LEFT_IN 160u
#define RS_HAND_TWILL   208u
#define RS_HAND_PLAIN   240u
#define RS_SUB_HALF     8
#define RS_SUB_THIRD    5
/* A step to the next dot and to the one past it, shares of the depth, and the light below which a dot is black. */
#define RS_STEP  0.04
#define RS_STEP2 0.07
#define RS_BLACK 0.004
/* A hollow's shade: its two rings' weights, the most it takes and its gain, a ridge's. */
#define RS_RING_NEAR  0.6
#define RS_RING_FAR   0.4
#define RS_SHADE_MOST 0.36
#define RS_SHADE_GAIN 14.0
#define RS_RIDGE_MOST 0.14
#define RS_RIDGE_GAIN 7.0
/* A dot's share to be lit: the least, the light's, the detail's. */
#define RS_KEEP        0.26
#define RS_KEEP_LIGHT  0.74
#define RS_KEEP_DETAIL 0.40

static inline double rs_screen_thresh(int x, int y, uint8_t hand, const double *restrict noise64)
{
  double thresh = 0.0;
  if (hand >= RS_HAND_PLAIN)
  {
    thresh = noise64[(((size_t)y & 63u) << 6u) + ((size_t)x & 63u)];
  }
  else if (hand < RS_HAND_LEFT)
  {
    const double r0 = (double)(((x + y) & 3) + 0.5) * 0.25;
    thresh = (hand < RS_HAND_RIGHT) ? r0 : ((r0 > 0.75) ? r0 : 0.0);
  }
  else if (hand < RS_HAND_TWILL)
  {
    const double r1 = (double)(((x - y) & 3) + 0.5) * 0.25;
    thresh = (hand < RS_HAND_LEFT_IN) ? r1 : ((r1 > 0.75) ? r1 : 0.0);
  }
  else
  {
    /* 208 to 239: a hand that is never screened. */
  }
  return thresh;
}

static inline double rs_lum_at(const uint8_t *restrict rgb, size_t p, size_t ch)
{
  const size_t co = p * ch;
  return ((double)rgb[co] * (0.2126 / 255.0) + (double)rgb[co + 1u] * (0.7152 / 255.0)) +
         (double)rgb[co + 2u] * (0.0722 / 255.0);
}

static inline int rs_sub_hits(uint8_t hand, double d)
{
  int hits = 16;
  if (d > 0.0)
  {
    const uint32_t raw_u = (hand >= RS_HAND_PLAIN) ? (255u - (uint32_t)hand) : ((uint32_t)hand & 15u);
    const int      raw_m = (int)raw_u;
    const int      miss = (raw_m > 15) ? 15 : raw_m;
    hits = 16 - miss;
  }
  return hits;
}

/* The depths, summed, of a dot's ring of eight two dots off that lie on its surface (within 7 % of its depth `d`),
 * their count into `count`. */
static inline double rs_ring_depth(int x, int y, int W, int H, double d, const double *restrict depth, int *count)
{
  static const int BDX[8] = {-2, 2, 0, 0, -1, 1, -1, 1};
  static const int BDY[8] = {0, 0, -2, 2, -1, -1, 1, 1};
  const size_t     stride = (size_t)W;
  const double     th2 = RS_STEP2 * d;
  double           bsum = 0.0;
  int              bcnt = 0;
  for (int bi = 0; bi < 8; bi++)
  {
    const int    bx = x + BDX[bi];
    const int    by = y + BDY[bi];
    const bool   in_b = (bx >= 0) & (bx < W) & (by >= 0) & (by < H);
    const int    sx = in_b ? bx : 0;
    const int    sy = in_b ? by : 0;
    const double db = in_b ? depth[((size_t)sy * stride) + (size_t)sx] : 0.0;
    const bool   okb = in_b & (db > 0.0) & (fabs(db - d) <= th2);
    bsum += okb ? db : 0.0;
    bcnt += okb ? 1 : 0;
  }
  *count = bcnt;
  return bsum;
}

/* A dot's cavity: how far its near four (`nsum` of `ncnt`) and its ring (`bsum` of `bcnt`) lie behind its depth
 * `d`, as a share of it - the two blended where both are told, the one told else. */
static inline double rs_cavity(double nsum, int ncnt, double bsum, int bcnt, double d)
{
  const double cav_f = (ncnt >= 2) ? ((nsum / (double)ncnt - d) / d) : 0.0;
  const double cav_b = (bcnt >= 3) ? ((bsum / (double)bcnt - d) / d) : 0.0;
  return ((ncnt >= 2) && (bcnt >= 3)) ? ((RS_RING_NEAR * cav_f) + (RS_RING_FAR * cav_b))
                                      : ((ncnt >= 2) ? cav_f : cav_b);
}

static inline double rs_cell_ao_detail(int x, int y, int W, int H, size_t p, double d, double lum,
                                       const double *restrict depth, const uint8_t *restrict rgb, size_t ch,
                                       const double *d4, const size_t *q4, double *detail_out)
{
  const double     th = RS_STEP * d;
  const bool       ok0 = (d4[0] > 0.0) & (fabs(d4[0] - d) <= th);
  const bool       ok1 = (d4[1] > 0.0) & (fabs(d4[1] - d) <= th);
  const bool       ok2 = (d4[2] > 0.0) & (fabs(d4[2] - d) <= th);
  const bool       ok3 = (d4[3] > 0.0) & (fabs(d4[3] - d) <= th);
  const double     nsum = (((ok0 ? d4[0] : 0.0) + (ok1 ? d4[1] : 0.0)) + (ok2 ? d4[2] : 0.0)) + (ok3 ? d4[3] : 0.0);
  const double     lsum = (((ok0 ? rs_lum_at(rgb, q4[0], ch) : 0.0) + (ok1 ? rs_lum_at(rgb, q4[1], ch) : 0.0)) +
                           (ok2 ? rs_lum_at(rgb, q4[2], ch) : 0.0)) + (ok3 ? rs_lum_at(rgb, q4[3], ch) : 0.0);
  const int        ncnt = (ok0 ? 1 : 0) + (ok1 ? 1 : 0) + (ok2 ? 1 : 0) + (ok3 ? 1 : 0);
  int              bcnt = 0;
  const double     bsum = rs_ring_depth(x, y, W, H, d, depth, &bcnt);
  const double     cav = rs_cavity(nsum, ncnt, bsum, bcnt, d);
  const double     att = ((cav * RS_SHADE_GAIN) > RS_SHADE_MOST) ? RS_SHADE_MOST : (cav * RS_SHADE_GAIN);
  const double     bst = (((-cav) * RS_RIDGE_GAIN) > RS_RIDGE_MOST) ? RS_RIDGE_MOST : ((-cav) * RS_RIDGE_GAIN);
  *detail_out = (ncnt >= 2) ? (lum - (lsum / (double)ncnt)) : 0.0;
  (void)p;
  return (cav > 0.0) ? (1.0 - att) : (1.0 + bst);
}

static inline void rs_cell_solid_nbr(int x, int y, int W, int H, const size_t *q4, const double *d4,
                                     const uint8_t *restrict rgb, size_t ch, double *s4)
{
  s4[0] = d4[0];
  s4[1] = d4[1];
  s4[2] = d4[2];
  s4[3] = d4[3];
  if (ch > 3u)
  {
    const uint8_t h0 = (x > 0) ? rgb[(q4[0] * ch) + 3u] : 255u;
    const uint8_t h1 = ((x + 1) < W) ? rgb[(q4[1] * ch) + 3u] : 255u;
    const uint8_t h2 = (y > 0) ? rgb[(q4[2] * ch) + 3u] : 255u;
    const uint8_t h3 = ((y + 1) < H) ? rgb[(q4[3] * ch) + 3u] : 255u;
    s4[0] = ((d4[0] > 0.0) && (rs_sub_hits(h0, d4[0]) >= RS_SUB_HALF)) ? d4[0] : 0.0;
    s4[1] = ((d4[1] > 0.0) && (rs_sub_hits(h1, d4[1]) >= RS_SUB_HALF)) ? d4[1] : 0.0;
    s4[2] = ((d4[2] > 0.0) && (rs_sub_hits(h2, d4[2]) >= RS_SUB_HALF)) ? d4[2] : 0.0;
    s4[3] = ((d4[3] > 0.0) && (rs_sub_hits(h3, d4[3]) >= RS_SUB_HALF)) ? d4[3] : 0.0;
  }
}

/* A dot fully covered: lit where its shaded luminance passes its screen's threshold, an edge where a solid
 * neighbour is missing or lies before it. */
static inline bool rs_edge_whole(int x, int y, int sub_h, double d, double lum, double ao, double detail, uint8_t hand,
                                 bool cell_alone, const double *s4, const double *restrict noise64, bool *lit_out)
{
  const double th = RS_STEP * d;
  const double la = (lum * ao) + (RS_KEEP_DETAIL * detail);
  const double lum_c = (la < 0.0) ? 0.0 : ((la > 1.0) ? 1.0 : la);
  const double keep = ((lum > RS_BLACK) ? (RS_KEEP + (RS_KEEP_LIGHT * lum_c)) : 0.0) * ((double)sub_h * (1.0 / 16.0));
  const bool   e0 = (s4[0] == 0.0) || ((d - s4[0]) > th);
  const bool   e1 = (s4[1] == 0.0) || ((d - s4[1]) > th);
  const bool   e2 = (s4[2] == 0.0) || ((d - s4[2]) > th);
  const bool   e3 = (s4[3] == 0.0) || ((d - s4[3]) > th);
  *lit_out = (!cell_alone) && (keep > rs_screen_thresh(x, y, hand, noise64));
  return (lum > RS_BLACK) && (e0 || e1 || e2 || e3);
}

/* Whether a solid neighbour of `s4` lies on a dot's surface, within `th` of its depth `d`. */
static inline bool rs_solid_near(const double *s4, double d, double th)
{
  return ((s4[0] > 0.0) && ((d - s4[0]) <= th) && ((s4[0] - d) <= th)) ||
         ((s4[1] > 0.0) && ((d - s4[1]) <= th) && ((s4[1] - d) <= th)) ||
         ((s4[2] > 0.0) && ((d - s4[2]) <= th) && ((s4[2] - d) <= th)) ||
         ((s4[3] > 0.0) && ((d - s4[3]) <= th) && ((s4[3] - d) <= th));
}

/* A lit dot partly covered: lit past the cell's gate, an edge where a pair of opposite neighbours is missing or
 * before it and no solid one lies on its surface. */
static inline bool rs_edge_part(int sub_h, double d, int geo_gate, bool cell_alone, const double *d4,
                                const double *s4, bool *lit_out)
{
  const double th = RS_STEP * d;
  const bool   re0 = (d4[0] == 0.0) || ((d - d4[0]) > th);
  const bool   re1 = (d4[1] == 0.0) || ((d - d4[1]) > th);
  const bool   re2 = (d4[2] == 0.0) || ((d - d4[2]) > th);
  const bool   re3 = (d4[3] == 0.0) || ((d - d4[3]) > th);
  const bool   near_s = rs_solid_near(s4, d, th);
  *lit_out = (sub_h >= geo_gate) && (!cell_alone);
  return ((re0 && re1) || (re2 && re3)) && ((sub_h >= RS_SUB_THIRD) || (!near_s));
}

static inline bool rs_cell_edge_lit(int x, int y, int sub_h, double d, double lum, double ao, double detail,
                                    uint8_t hand, int geo_gate, bool cell_alone, const double *d4,
                                    const double *s4, const double *restrict noise64, bool *lit_out)
{
  bool edge = false;
  bool lit_d = false;
  if (sub_h >= RS_SUB_HALF)
  {
    edge = rs_edge_whole(x, y, sub_h, d, lum, ao, detail, hand, cell_alone, s4, noise64, &lit_d);
  }
  else if (lum > RS_BLACK)
  {
    edge = rs_edge_part(sub_h, d, geo_gate, cell_alone, d4, s4, &lit_d);
  }
  else
  {
    /* A dark dot under half covered: neither lit nor an edge. */
  }
  *lit_out = lit_d;
  return edge;
}

#endif
