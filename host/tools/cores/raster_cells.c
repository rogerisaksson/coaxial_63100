/** raster_cells.c - C11 2x4 lit Braille screen cell fold kernel. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "raster_cells_lit.h"

/* The colours of one ink, summed over its channels, and a cell's ink's gain and lift, bytes (lit_cells.py INK_APART,
 * INK_GAIN, INK_LIFT). */
#define RS_INK_APART 96
#define RS_INK_GAIN  1.2
#define RS_INK_LIFT  18.0
/* A highlight's roll-off: from where, over how much light, into how many bytes, and its curve (KNEE...). */
#define RS_KNEE      140.0
#define RS_KNEE_IN   184.0
#define RS_KNEE_OUT  115.0
#define RS_KNEE_GAIN 1.6
#define RS_KNEE_BEND 0.6
/* A groove's dot: the least light of its cell's brightest, its own share of that, how near in depth (GROOVE_LIT...);
 * how near the front is the front (FRONT_OF); and a weft's share darker (WEFT). */
#define RS_GROOVE_LIT  0.35
#define RS_GROOVE_OF   0.32
#define RS_GROOVE_NEAR 1.04
#define RS_FRONT_OF    0.96
#define RS_WEFT        0.6

/* A cell's colour cluster: its dots' weighted RGB sums, their cover and their count. */
typedef struct
{
  double r;
  double g;
  double b;
  int    w;
  int    n;
} rs_tint_t;

/* The library's entry, as tools.cores.raster calls them. */
void rs_braille(const double *restrict depth, const uint8_t *restrict rgb, int channels,
                const double *restrict floor_b, const double *restrict noise64,
                const uint8_t *restrict over, const uint8_t *restrict alone,
                const uint8_t *restrict leaders, const double *restrict inks6, int width,
                int height, uint8_t *restrict out_cells, uint8_t *restrict out_hits,
                double *restrict out_ink);

/* A cell's eight dots' mask off a plane of marks: a dot set where its mark is, the dots in the cell's bit order. */
static inline uint8_t rs_dots_marked(const uint8_t *restrict at, size_t r0, size_t r1, size_t r2, size_t r3)
{
  return (uint8_t)(((at[r0] != 0u) ? 0x01u : 0u) | ((at[r0 + 1u] != 0u) ? 0x08u : 0u) |
                   ((at[r1] != 0u) ? 0x02u : 0u) | ((at[r1 + 1u] != 0u) ? 0x10u : 0u) |
                   ((at[r2] != 0u) ? 0x04u : 0u) | ((at[r2 + 1u] != 0u) ? 0x20u : 0u) |
                   ((at[r3] != 0u) ? 0x40u : 0u) | ((at[r3 + 1u] != 0u) ? 0x80u : 0u));
}

/* A cell's eight dots' mask off its floor's brightnesses, row by row: a dot set where its floor is lit. */
static inline uint8_t rs_dots_lit(double f0, double f1, double f2, double f3, double f4, double f5, double f6,
                                  double f7)
{
  return (uint8_t)(((f0 > 0.0) ? 0x01u : 0u) | ((f1 > 0.0) ? 0x08u : 0u) |
                   ((f2 > 0.0) ? 0x02u : 0u) | ((f3 > 0.0) ? 0x10u : 0u) |
                   ((f4 > 0.0) ? 0x04u : 0u) | ((f5 > 0.0) ? 0x20u : 0u) |
                   ((f6 > 0.0) ? 0x40u : 0u) | ((f7 > 0.0) ? 0x80u : 0u));
}

/* The brightest of a cell's eight floor dots, taken in their order. */
static inline double rs_dots_shine(double f0, double f1, double f2, double f3, double f4, double f5, double f6,
                                   double f7)
{
  double shine = f0;
  shine = (f1 > shine) ? f1 : shine;
  shine = (f2 > shine) ? f2 : shine;
  shine = (f3 > shine) ? f3 : shine;
  shine = (f4 > shine) ? f4 : shine;
  shine = (f5 > shine) ? f5 : shine;
  shine = (f6 > shine) ? f6 : shine;
  shine = (f7 > shine) ? f7 : shine;
  return shine;
}

/* A cell no mesh dot reaches (~85-90% of cells): its floor's dots lit by their brightest, or its leaders' and
 * overlays' dots in their own inks - zero RGB fetches, zero luminance or ambient math. */
static inline void rs_cell_empty(const double *restrict floor_b, const uint8_t *restrict over,
                                 const uint8_t *restrict leaders, const double *restrict inks6, size_t r0,
                                 size_t r1, size_t r2, size_t r3, uint8_t *restrict out_mask,
                                 uint8_t *restrict out_hits, double *restrict out_rgb)
{
  const double f0 = floor_b[r0];
  const double f1 = floor_b[r0 + 1u];
  const double f2 = floor_b[r1];
  const double f3 = floor_b[r1 + 1u];
  const double f4 = floor_b[r2];
  const double f5 = floor_b[r2 + 1u];
  const double f6 = floor_b[r3];
  const double f7 = floor_b[r3 + 1u];
  const double shine = rs_dots_shine(f0, f1, f2, f3, f4, f5, f6, f7);
  uint8_t      ov_m = 0u;
  uint8_t      ld_m = 0u;
  if (over != NULL)
  {
    ov_m = rs_dots_marked(over, r0, r1, r2, r3);
  }
  if (leaders != NULL)
  {
    ld_m = rs_dots_marked(leaders, r0, r1, r2, r3);
  }
  const uint8_t fg_m = (uint8_t)(ov_m | ld_m);
  const uint8_t fl_m = rs_dots_lit(f0, f1, f2, f3, f4, f5, f6, f7);
  *out_mask = (fg_m != 0u) ? fg_m : fl_m;
  *out_hits = 0u;
  const bool any_lead = (ld_m != 0u);
  out_rgb[0] = any_lead ? inks6[3] : (inks6[0] * shine);
  out_rgb[1] = any_lead ? inks6[4] : (inks6[1] * shine);
  out_rgb[2] = any_lead ? inks6[5] : (inks6[2] * shine);
}

/* What a cell's dots of cover `t` or more weigh: their sum squared, scaled to their count by LCM8. */
static inline int rs_cut_weight(const int *restrict cov_sub, int t)
{
  static const int LCM8[8] = {840, 420, 280, 210, 168, 140, 120, 105};
  int              s = 0;
  int              c = 0;

  for (int j = 0; j < 8; j++)
  {
    s += (cov_sub[j] >= t) ? cov_sub[j] : 0;
    c += (cov_sub[j] >= t) ? 1 : 0;
  }
  return s * s * LCM8[c - 1];
}

/* The cover a cell's lit dots are cut at: the sub-hit level whose dots at or past it weigh the most (their sum
 * squared, scaled to the dots' count by LCM8), the higher level on a tie; `max_s` where the cover is even. */
static inline int rs_cell_cut(const int *restrict cov_sub, int min_s, int max_s)
{
  const int levels = ((min_s < max_s) && (min_s < 8)) ? 8 : 0;
  int       cut = max_s;
  int       best = 0;

  for (int i = 0; i < levels; i++)
  {
    const int t = cov_sub[i];
    if (t <= 0)
    {
      continue;
    }
    const int sc = rs_cut_weight(cov_sub, t);
    if ((sc > best) || ((sc == best) && (t > cut)))
    {
      best = sc;
      cut = t;
    }
  }
  return cut;
}

/* The colour of a cell's chosen dots (`sel_k`) about the most covered one's (`ref_k`): those within 96 of its RGB
 * and those past it, each summed by cover and shade; the heavier side kept. */
static inline rs_tint_t rs_cell_cluster(const int *restrict sel_k, int ref_k, const uint8_t *restrict cr_k,
                                        const uint8_t *restrict cg_k, const uint8_t *restrict cb_k,
                                        const int *restrict sub_k, const double *restrict ao_k)
{
  const int rr = (int)cr_k[ref_k];
  const int rg = (int)cg_k[ref_k];
  const int rb = (int)cb_k[ref_k];
  double    sr1 = 0.0;
  double    sg1 = 0.0;
  double    sb1 = 0.0;
  double    sr2 = 0.0;
  double    sg2 = 0.0;
  double    sb2 = 0.0;
  int       w1 = 0;
  int       n1 = 0;
  int       w2 = 0;
  int       n2 = 0;
  for (int k = 0; k < 8; k++)
  {
    const int    dr = (int)cr_k[k] - rr;
    const int    dg = (int)cg_k[k] - rg;
    const int    db = (int)cb_k[k] - rb;
    const int    dist = ((dr < 0) ? -dr : dr) + ((dg < 0) ? -dg : dg) + ((db < 0) ? -db : db);
    const int    w = sub_k[k];
    const double wa = (double)w * ao_k[k];
    const int    c1 = sel_k[k] & (dist <= RS_INK_APART);
    const int    c2 = sel_k[k] & (dist > RS_INK_APART);
    const double m1 = (double)c1;
    const double m2 = (double)c2;
    sr1 += m1 * (wa * (double)cr_k[k]);
    sg1 += m1 * (wa * (double)cg_k[k]);
    sb1 += m1 * (wa * (double)cb_k[k]);
    w1 += c1 * w;
    n1 += c1;
    sr2 += m2 * (wa * (double)cr_k[k]);
    sg2 += m2 * (wa * (double)cg_k[k]);
    sb2 += m2 * (wa * (double)cb_k[k]);
    w2 += c2 * w;
    n2 += c2;
  }
  const bool      pick1 = (w1 >= w2);
  const rs_tint_t tint = {pick1 ? sr1 : sr2, pick1 ? sg1 : sg2, pick1 ? sb1 : sb2, pick1 ? w1 : w2, pick1 ? n1 : n2};
  return tint;
}

/* A cluster of some cover toned. */
static inline void rs_tint_toned(const rs_tint_t *tint, double *restrict br, double *restrict bg, double *restrict bb)
{
  const double inv_w = 1.0 / (double)tint->w;
  double       sr = ((tint->r * inv_w) * RS_INK_GAIN) + RS_INK_LIFT;
  double       sg = ((tint->g * inv_w) * RS_INK_GAIN) + RS_INK_LIFT;
  double       sb = ((tint->b * inv_w) * RS_INK_GAIN) + RS_INK_LIFT;
  double       peak = (sr > sg) ? sr : sg;
  peak = (sb > peak) ? sb : peak;
  if (peak > RS_KNEE)
  {
    const double t = (peak - RS_KNEE) / RS_KNEE_IN;
    double       mapped = RS_KNEE + RS_KNEE_OUT * (RS_KNEE_GAIN * t) / (1.0 + (RS_KNEE_BEND * t));
    mapped = (mapped > 255.0) ? 255.0 : mapped;
    const double ks = mapped / peak;
    sr *= ks;
    sg *= ks;
    sb *= ks;
  }
  const int    dots16 = 16 * tint->n;
  const double cov_frac = (double)tint->w / (double)dots16;
  *br = sr * cov_frac;
  *bg = sg * cov_frac;
  *bb = sb * cov_frac;
}

/* A cluster's RGB toned: its mean lifted, a peak past 140 mapped softly under 255, and scaled by its dots'
 * cover. */
static inline void rs_cell_tone(rs_tint_t tint, double *restrict br, double *restrict bg, double *restrict bb)
{
  if (tint.w > 0)
  {
    rs_tint_toned(&tint, br, bg, bb);
  }
}

typedef struct
{
  double  d_k[8];
  double  lum_k[8];
  double  ao_k[8];
  uint8_t cr_k[8];
  uint8_t cg_k[8];
  uint8_t cb_k[8];
  uint8_t hand_k[8];
  int     sub_k[8];
  int     cov_sub[8];
  int     blit_k[8];
  int     min_s;
  int     max_s;
  double  max_lum;
  double  bright_d;
  double  max_lit_d;
  int     right_n;
  int     left_n;
  int     geo_gate;
  bool    cell_alone;
  uint8_t mask;
  uint8_t hits;
} rs_cell_state_t;

/* The nearest depth among a cell's solid dots of its own brightest. */
static void rs_cell_bright(rs_cell_state_t *st)
{
  for (int k = 0; k < 8; k++)
  {
    if ((st->d_k[k] > 0.0) && (st->sub_k[k] >= 8) && (st->lum_k[k] >= (st->max_lum - 1e-15)) &&
        (st->d_k[k] > st->bright_d))
    {
      st->bright_d = st->d_k[k];
    }
  }
}

static void rs_cell_prep(int x0, int y0, int W, size_t ch, const uint8_t *restrict rgb,
                         const uint8_t *restrict alone, size_t r0, size_t r1, size_t r2, size_t r3,
                         rs_cell_state_t *st)
{
  const size_t stride = (size_t)W;
  st->cell_alone = (alone != NULL) && ((alone[r0] | alone[r0 + 1u] | alone[r1] | alone[r1 + 1u] |
                                        alone[r2] | alone[r2 + 1u] | alone[r3] | alone[r3 + 1u]) != 0u);
  st->min_s = 16;
  st->max_s = 0;
  st->max_lum = -1.0;
  st->bright_d = 0.0;
  st->max_lit_d = 0.0;
  st->right_n = 0;
  st->left_n = 0;
  st->mask = 0u;
  st->hits = 0u;
  for (int k = 0; k < 8; k++)
  {
    const size_t ry = (size_t)y0 + ((size_t)k / 2u);
    const size_t rx = (size_t)x0 + ((size_t)k % 2u);
    const size_t co = ((ry * stride) + rx) * ch;
    const double d = st->d_k[k];
    st->ao_k[k] = 1.0;
    st->cr_k[k] = rgb[co];
    st->cg_k[k] = rgb[co + 1u];
    st->cb_k[k] = rgb[co + 2u];
    st->hand_k[k] = (ch > 3u) ? rgb[co + 3u] : 255u;
    st->sub_k[k] = rs_sub_hits(st->hand_k[k], d);
    const int cs = (d > 0.0) ? st->sub_k[k] : 0;
    st->cov_sub[k] = cs;
    st->min_s = (cs < st->min_s) ? cs : st->min_s;
    st->max_s = (cs > st->max_s) ? cs : st->max_s;
    st->lum_k[k] = ((double)st->cr_k[k] * (0.2126 / 255.0) + (double)st->cg_k[k] * (0.7152 / 255.0)) +
                   (double)st->cb_k[k] * (0.0722 / 255.0);
    st->blit_k[k] = 0;
    const bool is_solid = (d > 0.0) & (st->sub_k[k] >= 8);
    st->max_lum = (is_solid && (st->lum_k[k] > st->max_lum)) ? st->lum_k[k] : st->max_lum;
  }
  const int cut = rs_cell_cut(st->cov_sub, st->min_s, st->max_s);
  st->geo_gate = (cut > 3) ? cut : 3;
  if (st->max_lum > RS_GROOVE_LIT)
  {
    rs_cell_bright(st);
  }
}

/* A dot's four neighbours - left, right, up, down - in the picture: their places `q4` (the dot's own off the
 * picture) and their depths `d4` (0 off it). */
static inline void rs_dot_nbrs(int x, int y, int W, int H, size_t p, const double *restrict depth, size_t q4[4],
                               double d4[4])
{
  const size_t stride = (size_t)W;
  q4[0] = (x > 0) ? (p - 1u) : p;
  q4[1] = ((x + 1) < W) ? (p + 1u) : p;
  q4[2] = (y > 0) ? (p - stride) : p;
  q4[3] = ((y + 1) < H) ? (p + stride) : p;
  d4[0] = (x > 0) ? depth[q4[0]] : 0.0;
  d4[1] = ((x + 1) < W) ? depth[q4[1]] : 0.0;
  d4[2] = (y > 0) ? depth[q4[2]] : 0.0;
  d4[3] = ((y + 1) < H) ? depth[q4[3]] : 0.0;
}

/* A dot of some depth lit or not, by its shade, its neighbours and its edge: whether it is drawn. */
static bool rs_cell_dot(rs_cell_state_t *st, size_t ch, int k, int x, int y, int W, int H, size_t p,
                        const double *restrict depth, double d, const uint8_t *restrict rgb,
                        const double *restrict noise64, const uint8_t *restrict over)
{
  st->hits++;
  const bool is_tw = (ch > 3u) & (st->hand_k[k] < RS_HAND_TWILL);
  st->right_n += (is_tw & (st->hand_k[k] < RS_HAND_LEFT)) ? 1 : 0;
  st->left_n += (is_tw & (st->hand_k[k] >= RS_HAND_LEFT)) ? 1 : 0;
  size_t q4[4];
  double d4[4];
  rs_dot_nbrs(x, y, W, H, p, depth, q4, d4);
  double       detail = 0.0;
  const double ao = rs_cell_ao_detail(x, y, W, H, p, d, st->lum_k[k], depth, rgb, ch, d4, q4, &detail);
  st->ao_k[k] = ao;
  bool edge = false;
  bool lit_d = false;
  if (!((st->max_lum > RS_GROOVE_LIT) && (st->lum_k[k] < (RS_GROOVE_OF * st->max_lum)) &&
        (d <= (st->bright_d * RS_GROOVE_NEAR))))
  {
    double s4[4];
    rs_cell_solid_nbr(x, y, W, H, q4, d4, rgb, ch, s4);
    edge = rs_cell_edge_lit(x, y, st->sub_k[k], d, st->lum_k[k], ao, detail, st->hand_k[k], st->geo_gate,
                            st->cell_alone, d4, s4, noise64, &lit_d);
  }
  if ((lit_d || edge) && (st->lum_k[k] > RS_BLACK))
  {
    st->blit_k[k] = 1;
    st->max_lit_d = (d > st->max_lit_d) ? d : st->max_lit_d;
  }
  return lit_d || edge || ((over != NULL) && (over[p] != 0u));
}

static void rs_cell_lit_dots(int x0, int y0, int W, int H, size_t ch, const double *restrict depth,
                             const uint8_t *restrict rgb, const double *restrict noise64,
                             const uint8_t *restrict over, const uint8_t *restrict leaders,
                             rs_cell_state_t *st)
{
  static const uint8_t RS_DOT_BITS[8] = {0x01u, 0x08u, 0x02u, 0x10u, 0x04u, 0x20u, 0x40u, 0x80u};
  const size_t         stride = (size_t)W;
  for (int k = 0; k < 8; k++)
  {
    const int    y = y0 + (k / 2);
    const int    x = x0 + (k % 2);
    const size_t p = ((size_t)y * stride) + (size_t)x;
    const double d = st->d_k[k];
    bool         on_dot = false;
    if (d > 0.0)
    {
      on_dot = rs_cell_dot(st, ch, k, x, y, W, H, p, depth, d, rgb, noise64, over);
    }
    else
    {
      on_dot = ((leaders != NULL) && (leaders[p] != 0u)) || ((over != NULL) && (over[p] != 0u));
    }
    st->mask = on_dot ? (uint8_t)(st->mask | RS_DOT_BITS[k]) : st->mask;
  }
}

static void rs_cell_finish(int cx, int cy, bool has_lit, bool pick_fg, double fg_cut, const rs_cell_state_t *st,
                           double *restrict out_rgb)
{
  int sel_k[8];
  int ref_k = -1;
  int best_sub = -1;
  for (int k = 0; k < 8; k++)
  {
    const bool sel = has_lit ? ((st->blit_k[k] != 0) && (pick_fg ? (st->d_k[k] >= fg_cut) : (st->d_k[k] < fg_cut)))
                             : ((st->d_k[k] > 0.0) && (st->lum_k[k] > RS_BLACK));
    sel_k[k] = sel ? 1 : 0;
    if (sel && (st->sub_k[k] > best_sub))
    {
      best_sub = st->sub_k[k];
      ref_k = k;
    }
  }
  rs_tint_t tint = {0.0, 0.0, 0.0, 0, 0};
  if (ref_k >= 0)
  {
    tint = rs_cell_cluster(sel_k, ref_k, st->cr_k, st->cg_k, st->cb_k, st->sub_k, st->ao_k);
  }
  double br = 0.0;
  double bg = 0.0;
  double bb = 0.0;
  rs_cell_tone(tint, &br, &bg, &bb);
  const int twill = st->right_n + st->left_n;
  if (twill > 0)
  {
    const int    way = (st->right_n >= st->left_n) ? 1 : -1;
    const double tow = (((cx + (way * cy)) & 3) < 2) ? 1.0 : 0.0;
    const double k_tow = 1.0 - (((RS_WEFT * tow) * (double)twill) / (double)st->hits);
    br *= k_tow;
    bg *= k_tow;
    bb *= k_tow;
  }
  out_rgb[0] = br;
  out_rgb[1] = bg;
  out_rgb[2] = bb;
}

static void rs_braille_cell(int cx, int cy, int W, int H, const double *restrict depth,
                            const uint8_t *restrict rgb, int channels,
                            const double *restrict floor_b, const double *restrict noise64,
                            const uint8_t *restrict over, const uint8_t *restrict alone,
                            const uint8_t *restrict leaders, const double *restrict inks6,
                            uint8_t *restrict out_mask, uint8_t *restrict out_hits,
                            double *restrict out_rgb)
{
  const size_t stride = (size_t)W;
  const size_t r0 = (((size_t)cy * 4u) * stride) + ((size_t)cx * 2u);
  const size_t r1 = r0 + stride;
  const size_t r2 = r1 + stride;
  const size_t r3 = r2 + stride;
  rs_cell_state_t st = {0};
  st.d_k[0] = depth[r0];
  st.d_k[1] = depth[r0 + 1u];
  st.d_k[2] = depth[r1];
  st.d_k[3] = depth[r1 + 1u];
  st.d_k[4] = depth[r2];
  st.d_k[5] = depth[r2 + 1u];
  st.d_k[6] = depth[r3];
  st.d_k[7] = depth[r3 + 1u];
  const bool   any_d = (st.d_k[0] > 0.0) | (st.d_k[1] > 0.0) | (st.d_k[2] > 0.0) | (st.d_k[3] > 0.0) |
                       (st.d_k[4] > 0.0) | (st.d_k[5] > 0.0) | (st.d_k[6] > 0.0) | (st.d_k[7] > 0.0);
  if (!any_d)
  {
    rs_cell_empty(floor_b, over, leaders, inks6, r0, r1, r2, r3, out_mask, out_hits, out_rgb);
  }
  else
  {
    rs_cell_prep(cx * 2, cy * 4, W, (size_t)channels, rgb, alone, r0, r1, r2, r3, &st);
    rs_cell_lit_dots(cx * 2, cy * 4, W, H, (size_t)channels, depth, rgb, noise64, over, leaders, &st);
    *out_mask = st.mask;
    *out_hits = st.hits;
    int          fg_w = 0;
    int          fg_n = 0;
    int          bg_w = 0;
    int          bg_n = 0;
    const double fg_cut = st.max_lit_d * RS_FRONT_OF;
    for (int k = 0; k < 8; k++)
    {
      const int is_fg = st.blit_k[k] & (st.d_k[k] >= fg_cut);
      const int is_bg = st.blit_k[k] & (st.d_k[k] < fg_cut);
      fg_w += is_fg ? st.sub_k[k] : 0;
      fg_n += is_fg;
      bg_w += is_bg ? st.sub_k[k] : 0;
      bg_n += is_bg;
    }
    const bool has_lit = (fg_n + bg_n) > 0;
    const bool pick_fg = (bg_n == 0) || (fg_n >= 2) || (fg_w >= bg_w);
    rs_cell_finish(cx, cy, has_lit, pick_fg, fg_cut, &st, out_rgb);
  }
}

/** Fold `(4*height, 2*width)` lit dot rasters into Braille bitmasks, hit counts, and cell RGB. */
void rs_braille(const double *restrict depth, const uint8_t *restrict rgb, int channels,
                const double *restrict floor_b, const double *restrict noise64,
                const uint8_t *restrict over, const uint8_t *restrict alone,
                const uint8_t *restrict leaders, const double *restrict inks6, int width,
                int height, uint8_t *restrict out_cells, uint8_t *restrict out_hits,
                double *restrict out_ink)
{
  if ((width > 0) && (height > 0) && (channels >= 3))
  {
    const int W = width * 2;
    const int H = height * 4;
    for (int cy = 0; cy < height; cy++)
    {
      for (int cx = 0; cx < width; cx++)
      {
        const size_t cell = (size_t)cy * (size_t)width + (size_t)cx;
        rs_braille_cell(cx, cy, W, H, depth, rgb, channels, floor_b, noise64, over, alone, leaders,
                        inks6, &out_cells[cell], &out_hits[cell], &out_ink[cell * 3u]);
      }
    }
  }
}
