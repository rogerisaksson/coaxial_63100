/** raster_cells.c - C11 2x4 Braille dot-to-cell fold, lit Braille screen, and cloth drape kernels. */
#include <math.h>
#include <stddef.h>
#include <stdint.h>

static const uint8_t RS_DOT_BITS[8] = {0x01u, 0x08u, 0x02u, 0x10u, 0x04u, 0x20u, 0x40u, 0x80u};

/** Fold 2x4 fine dot rasters `(4*height, 2*width)` down to cells matching `engine.fold`. */
void rs_fold(const double *restrict depth, const uint8_t *restrict top, const uint8_t *restrict sun,
             int width, int height, double *restrict out_depth, uint8_t *restrict out_top,
             uint8_t *restrict out_sun, double *restrict out_cov, uint8_t *restrict out_reach)
{
  if (width <= 0 || height <= 0)
  {
    return;
  }
  const size_t fine_w = (size_t)width * 2u;
  for (int cy = 0; cy < height; cy++)
  {
    const size_t base_y = (size_t)cy * 4u;
    const size_t cell_row = (size_t)cy * (size_t)width;
    for (int cx = 0; cx < width; cx++)
    {
      const size_t base_x = (size_t)cx * 2u;
      const size_t cell = cell_row + (size_t)cx;
      uint8_t      mask = 0u;
      int          hits = 0;
      int          best_k = 0;
      double       best_d = depth[base_y * fine_w + base_x];
      for (int k = 0; k < 8; k++)
      {
        const size_t dy = (size_t)(k >> 1);
        const size_t dx = (size_t)(k & 1);
        const double d = depth[(base_y + dy) * fine_w + (base_x + dx)];
        if (d != 0.0)
        {
          hits++;
          mask = (uint8_t)(mask | RS_DOT_BITS[k]);
        }
        if (k > 0 && d > best_d)
        {
          best_d = d;
          best_k = k;
        }
      }
      if (hits > 0)
      {
        const size_t near_idx =
          (base_y + (size_t)(best_k >> 1)) * fine_w + (base_x + (size_t)(best_k & 1));
        out_depth[cell] = best_d;
        out_top[cell] = top[near_idx];
        out_sun[cell] = sun[near_idx];
        out_cov[cell] = (double)hits * 0.125;
        out_reach[cell] = mask;
      }
      else
      {
        out_depth[cell] = 0.0;
        out_top[cell] = 0u;
        out_sun[cell] = 0u;
        out_cov[cell] = 0.0;
        out_reach[cell] = 0u;
      }
    }
  }
}

static inline double rs_screen_thresh(int x, int y, uint8_t hand, const double *restrict noise64)
{
  if (hand >= 240u)
  {
    return noise64[(((size_t)y & 63u) << 6u) + ((size_t)x & 63u)];
  }
  if (hand >= 208u)
  {
    return 0.0;
  }
  if (hand < 96u)
  {
    const double r0 = (double)(((x + y) & 3) + 0.5) * 0.25;
    return (hand < 32u) ? r0 : ((r0 > 0.75) ? r0 : 0.0);
  }
  const double r1 = (double)(((x - y) & 3) + 0.5) * 0.25;
  return (hand < 160u) ? r1 : ((r1 > 0.75) ? r1 : 0.0);
}

static inline double rs_lum_at(const uint8_t *restrict rgb, size_t p, size_t ch)
{
  const size_t co = p * ch;
  return ((double)rgb[co] * (0.2126 / 255.0) + (double)rgb[co + 1u] * (0.7152 / 255.0)) +
         (double)rgb[co + 2u] * (0.0722 / 255.0);
}

static inline int rs_sub_hits(uint8_t hand, double d)
{
  if (!(d > 0.0))
  {
    return 16;
  }
  const int raw_m = (hand >= 240u) ? (int)(255u - hand) : (int)(hand & 15u);
  const int miss = (raw_m > 15) ? 15 : raw_m;
  return 16 - miss;
}

static void rs_braille_cell(int cx, int cy, int W, int H, const double *restrict depth,
                            const uint8_t *restrict rgb, int channels,
                            const double *restrict floor_b, const double *restrict noise64,
                            const uint8_t *restrict over, const uint8_t *restrict alone,
                            const uint8_t *restrict leaders, const double *restrict inks6,
                            uint8_t *restrict out_mask, uint8_t *restrict out_hits,
                            double *restrict out_rgb)
{
  const int    x0 = cx * 2, y0 = cy * 4;
  const size_t stride = (size_t)W, ch = (size_t)channels;
  const size_t r0 = (size_t)y0 * stride + (size_t)x0;
  const size_t r1 = r0 + stride, r2 = r1 + stride, r3 = r2 + stride;
  const double d_k[8] = {depth[r0], depth[r0 + 1u], depth[r1], depth[r1 + 1u],
                         depth[r2], depth[r2 + 1u], depth[r3], depth[r3 + 1u]};
  const int    any_d = (d_k[0] > 0.0) | (d_k[1] > 0.0) | (d_k[2] > 0.0) | (d_k[3] > 0.0) |
                       (d_k[4] > 0.0) | (d_k[5] > 0.0) | (d_k[6] > 0.0) | (d_k[7] > 0.0);
  if (!any_d)
  {
    /* DOD empty-mesh fast path (~85-90% of cells): zero RGB fetches, zero luminance/AO math. */
    const double f0 = floor_b[r0], f1 = floor_b[r0 + 1u], f2 = floor_b[r1], f3 = floor_b[r1 + 1u];
    const double f4 = floor_b[r2], f5 = floor_b[r2 + 1u], f6 = floor_b[r3], f7 = floor_b[r3 + 1u];
    double       shine = f0;
    shine = (f1 > shine) ? f1 : shine;
    shine = (f2 > shine) ? f2 : shine;
    shine = (f3 > shine) ? f3 : shine;
    shine = (f4 > shine) ? f4 : shine;
    shine = (f5 > shine) ? f5 : shine;
    shine = (f6 > shine) ? f6 : shine;
    shine = (f7 > shine) ? f7 : shine;
    uint8_t ov_m = 0u, ld_m = 0u;
    if (over != NULL)
    {
      ov_m = (uint8_t)(((over[r0] != 0u) ? 0x01u : 0u) | ((over[r0 + 1u] != 0u) ? 0x08u : 0u) |
                       ((over[r1] != 0u) ? 0x02u : 0u) | ((over[r1 + 1u] != 0u) ? 0x10u : 0u) |
                       ((over[r2] != 0u) ? 0x04u : 0u) | ((over[r2 + 1u] != 0u) ? 0x20u : 0u) |
                       ((over[r3] != 0u) ? 0x40u : 0u) | ((over[r3 + 1u] != 0u) ? 0x80u : 0u));
    }
    if (leaders != NULL)
    {
      ld_m = (uint8_t)(((leaders[r0] != 0u) ? 0x01u : 0u) | ((leaders[r0 + 1u] != 0u) ? 0x08u : 0u) |
                       ((leaders[r1] != 0u) ? 0x02u : 0u) | ((leaders[r1 + 1u] != 0u) ? 0x10u : 0u) |
                       ((leaders[r2] != 0u) ? 0x04u : 0u) | ((leaders[r2 + 1u] != 0u) ? 0x20u : 0u) |
                       ((leaders[r3] != 0u) ? 0x40u : 0u) | ((leaders[r3 + 1u] != 0u) ? 0x80u : 0u));
    }
    const uint8_t fg_m = (uint8_t)(ov_m | ld_m);
    const uint8_t fl_m = (uint8_t)(((f0 > 0.0) ? 0x01u : 0u) | ((f1 > 0.0) ? 0x08u : 0u) |
                                   ((f2 > 0.0) ? 0x02u : 0u) | ((f3 > 0.0) ? 0x10u : 0u) |
                                   ((f4 > 0.0) ? 0x04u : 0u) | ((f5 > 0.0) ? 0x20u : 0u) |
                                   ((f6 > 0.0) ? 0x40u : 0u) | ((f7 > 0.0) ? 0x80u : 0u));
    *out_mask = (fg_m != 0u) ? fg_m : fl_m;
    *out_hits = 0u;
    const int any_lead = (ld_m != 0u);
    out_rgb[0] = any_lead ? inks6[3] : (inks6[0] * shine);
    out_rgb[1] = any_lead ? inks6[4] : (inks6[1] * shine);
    out_rgb[2] = any_lead ? inks6[5] : (inks6[2] * shine);
    return;
  }
  int cell_alone = 0;
  if (alone != NULL)
  {
    cell_alone = (alone[r0] | alone[r0 + 1u] | alone[r1] | alone[r1 + 1u] |
                  alone[r2] | alone[r2 + 1u] | alone[r3] | alone[r3 + 1u]) != 0u;
  }
  double  lum_k[8], ao_k[8];
  uint8_t cr_k[8], cg_k[8], cb_k[8], hand_k[8];
  int     sub_k[8], cov_sub[8], blit_k[8];
  int     min_s = 16, max_s = 0;
  double  max_lum = -1.0;

  for (int k = 0; k < 8; k++)
  {
    const int    y = y0 + (k >> 1), x = x0 + (k & 1);
    const size_t p = (size_t)y * stride + (size_t)x, co = p * ch;
    const double d = d_k[k];
    ao_k[k] = 1.0;
    cr_k[k] = rgb[co];
    cg_k[k] = rgb[co + 1u];
    cb_k[k] = rgb[co + 2u];
    hand_k[k] = (channels > 3) ? rgb[co + 3u] : 255u;
    sub_k[k] = rs_sub_hits(hand_k[k], d);
    const int cs = (d > 0.0) ? sub_k[k] : 0;
    cov_sub[k] = cs;
    min_s = (cs < min_s) ? cs : min_s;
    max_s = (cs > max_s) ? cs : max_s;
    lum_k[k] = ((double)cr_k[k] * (0.2126 / 255.0) + (double)cg_k[k] * (0.7152 / 255.0)) +
               (double)cb_k[k] * (0.0722 / 255.0);
    blit_k[k] = 0;
    const int is_solid = (d > 0.0) & (sub_k[k] >= 8);
    max_lum = (is_solid && lum_k[k] > max_lum) ? lum_k[k] : max_lum;
  }
  int cut = max_s;
  if (min_s < max_s && min_s < 8)
  {
    static const int LCM8[8] = {840, 420, 280, 210, 168, 140, 120, 105};
    int              best = 0;
    for (int i = 0; i < 8; i++)
    {
      const int t = cov_sub[i];
      if (t <= 0)
      {
        continue;
      }
      int s = 0, c = 0;
      for (int j = 0; j < 8; j++)
      {
        if (cov_sub[j] >= t)
        {
          s += cov_sub[j];
          c++;
        }
      }
      const int sc = s * s * LCM8[c - 1];
      if (sc > best || (sc == best && t > cut))
      {
        best = sc;
        cut = t;
      }
    }
  }
  const int geo_gate = (cut > 3) ? cut : 3;
  double bright_d = 0.0;
  if (max_lum > 0.35)
  {
    for (int k = 0; k < 8; k++)
    {
      if (d_k[k] > 0.0 && sub_k[k] >= 8 && lum_k[k] >= max_lum - 1e-15 && d_k[k] > bright_d)
      {
        bright_d = d_k[k];
      }
    }
  }

  uint8_t mask = 0u, hits = 0u;
  int     right_n = 0, left_n = 0;
  double  max_lit_d = 0.0;

  for (int k = 0; k < 8; k++)
  {
    const int     y = y0 + (k >> 1), x = x0 + (k & 1);
    const size_t  p = (size_t)y * stride + (size_t)x;
    const double  d = d_k[k], lum = lum_k[k];
    const uint8_t hand = hand_k[k];
    const int     sub_h = sub_k[k];
    int           on_dot = 0;
    if (d > 0.0)
    {
      hits++;
      const int is_tw = (channels > 3) & (hand < 208u);
      right_n += is_tw & (hand < 96u);
      left_n += is_tw & (hand >= 96u);
      const int    carved = (max_lum > 0.35) && (lum < 0.32 * max_lum) && (d <= bright_d * 1.04);
      const double th = 0.04 * d;
      const double th2 = 0.07 * d;
      const size_t q0 = (x > 0) ? (p - 1u) : p, q1 = (x + 1 < W) ? (p + 1u) : p;
      const size_t q2 = (y > 0) ? (p - stride) : p, q3 = (y + 1 < H) ? (p + stride) : p;
      const double d0 = (x > 0) ? depth[q0] : 0.0;
      const double d1 = (x + 1 < W) ? depth[q1] : 0.0;
      const double d2 = (y > 0) ? depth[q2] : 0.0;
      const double d3 = (y + 1 < H) ? depth[q3] : 0.0;
      const int    ok0 = (d0 > 0.0) & (fabs(d0 - d) <= th);
      const int    ok1 = (d1 > 0.0) & (fabs(d1 - d) <= th);
      const int    ok2 = (d2 > 0.0) & (fabs(d2 - d) <= th);
      const int    ok3 = (d3 > 0.0) & (fabs(d3 - d) <= th);
      const double nsum = (((ok0 ? d0 : 0.0) + (ok1 ? d1 : 0.0)) + (ok2 ? d2 : 0.0)) + (ok3 ? d3 : 0.0);
      const double lsum = (((ok0 ? rs_lum_at(rgb, q0, ch) : 0.0) + (ok1 ? rs_lum_at(rgb, q1, ch) : 0.0)) +
                           (ok2 ? rs_lum_at(rgb, q2, ch) : 0.0)) +
                          (ok3 ? rs_lum_at(rgb, q3, ch) : 0.0);
      const int ncnt = ok0 + ok1 + ok2 + ok3;
      static const int BDX[8] = {-2, 2, 0, 0, -1, 1, -1, 1};
      static const int BDY[8] = {0, 0, -2, 2, -1, -1, 1, 1};
      double           bsum = 0.0;
      int              bcnt = 0;
      for (int bi = 0; bi < 8; bi++)
      {
        const int    bx = x + BDX[bi], by = y + BDY[bi];
        const int    in_b = (bx >= 0) & (bx < W) & (by >= 0) & (by < H);
        const int    sx = in_b ? bx : 0, sy = in_b ? by : 0;
        const double db = in_b ? depth[(size_t)sy * stride + (size_t)sx] : 0.0;
        const int    okb = in_b & (db > 0.0) & (fabs(db - d) <= th2);
        bsum += okb ? db : 0.0;
        bcnt += okb;
      }
      const double cav_f = (ncnt >= 2) ? ((nsum / (double)ncnt - d) / d) : 0.0;
      const double cav_b = (bcnt >= 3) ? ((bsum / (double)bcnt - d) / d) : 0.0;
      const double cav =
        (ncnt >= 2 && bcnt >= 3) ? (0.6 * cav_f + 0.4 * cav_b) : ((ncnt >= 2) ? cav_f : cav_b);
      const double att = (cav * 14.0 > 0.36) ? 0.36 : (cav * 14.0);
      const double bst = ((-cav) * 7.0 > 0.14) ? 0.14 : ((-cav) * 7.0);
      const double ao = (cav > 0.0) ? (1.0 - att) : (1.0 + bst);
      ao_k[k] = ao;
      const double detail = (ncnt >= 2) ? (lum - lsum / (double)ncnt) : 0.0;
      double       s0 = d0, s1 = d1, s2 = d2, s3 = d3;
      if (channels > 3)
      {
        const uint8_t h0 = (x > 0) ? rgb[q0 * ch + 3u] : 255u;
        const uint8_t h1 = (x + 1 < W) ? rgb[q1 * ch + 3u] : 255u;
        const uint8_t h2 = (y > 0) ? rgb[q2 * ch + 3u] : 255u;
        const uint8_t h3 = (y + 1 < H) ? rgb[q3 * ch + 3u] : 255u;
        s0 = (d0 > 0.0 && rs_sub_hits(h0, d0) >= 8) ? d0 : 0.0;
        s1 = (d1 > 0.0 && rs_sub_hits(h1, d1) >= 8) ? d1 : 0.0;
        s2 = (d2 > 0.0 && rs_sub_hits(h2, d2) >= 8) ? d2 : 0.0;
        s3 = (d3 > 0.0 && rs_sub_hits(h3, d3) >= 8) ? d3 : 0.0;
      }
      int edge = 0, lit_d = 0;
      if (!carved)
      {
        const double la = lum * ao + 0.40 * detail;
        const double lum_c = (la < 0.0) ? 0.0 : ((la > 1.0) ? 1.0 : la);
        const double keep = ((lum > 0.004) ? (0.26 + 0.74 * lum_c) : 0.0) *
                            ((double)sub_h * (1.0 / 16.0));
        if (sub_h >= 8)
        {
          const int e0 = (s0 == 0.0 || (d - s0) > th), e1 = (s1 == 0.0 || (d - s1) > th);
          const int e2 = (s2 == 0.0 || (d - s2) > th), e3 = (s3 == 0.0 || (d - s3) > th);
          edge = (lum > 0.004) && (e0 || e1 || e2 || e3);
          lit_d = (!cell_alone) && (keep > rs_screen_thresh(x, y, hand, noise64));
        }
        else if (lum > 0.004)
        {
          const int re0 = (d0 == 0.0 || (d - d0) > th), re1 = (d1 == 0.0 || (d - d1) > th);
          const int re2 = (d2 == 0.0 || (d - d2) > th), re3 = (d3 == 0.0 || (d - d3) > th);
          const int pinched = (re0 && re1) || (re2 && re3);
          const int near_s = (s0 > 0.0 && (d - s0) <= th && (s0 - d) <= th) ||
                             (s1 > 0.0 && (d - s1) <= th && (s1 - d) <= th) ||
                             (s2 > 0.0 && (d - s2) <= th && (s2 - d) <= th) ||
                             (s3 > 0.0 && (d - s3) <= th && (s3 - d) <= th);
          edge = pinched && ((sub_h >= 5) || (!near_s));
          if (sub_h >= geo_gate && !cell_alone)
          {
            lit_d = 1;
          }
        }
      }
      if ((lit_d || edge) && lum > 0.004)
      {
        blit_k[k] = 1;
        if (d > max_lit_d)
        {
          max_lit_d = d;
        }
      }
      on_dot = lit_d || edge || (over != NULL && over[p] != 0u);
    }
    else
    {
      const int ld = (leaders != NULL && leaders[p] != 0u);
      const int ov = (over != NULL && over[p] != 0u);
      on_dot = ld || ov;
    }
    mask = on_dot ? (uint8_t)(mask | RS_DOT_BITS[k]) : mask;
  }
  *out_mask = mask;
  *out_hits = hits;
  int          fg_w = 0, fg_n = 0, bg_w = 0, bg_n = 0;
  const double fg_cut = max_lit_d * 0.96;
  for (int k = 0; k < 8; k++)
  {
    const int is_fg = blit_k[k] & (d_k[k] >= fg_cut);
    const int is_bg = blit_k[k] & (d_k[k] < fg_cut);
    fg_w += is_fg ? sub_k[k] : 0;
    fg_n += is_fg;
    bg_w += is_bg ? sub_k[k] : 0;
    bg_n += is_bg;
  }
  const int has_lit = (fg_n + bg_n > 0);
  const int pick_fg = (bg_n == 0 || fg_n >= 2 || fg_w >= bg_w);
  int       sel_k[8];
  int       ref_k = -1, best_sub = -1;
  for (int k = 0; k < 8; k++)
  {
    int sel = 0;
    if (has_lit)
    {
      sel = blit_k[k] && (pick_fg ? (d_k[k] >= fg_cut) : (d_k[k] < fg_cut));
    }
    else
    {
      sel = (d_k[k] > 0.0 && lum_k[k] > 0.004);
    }
    sel_k[k] = sel;
    if (sel && sub_k[k] > best_sub)
    {
      best_sub = sub_k[k];
      ref_k = k;
    }
  }
  double ch_r = 0.0, ch_g = 0.0, ch_b = 0.0;
  int    ch_w = 0, ch_n = 0;
  if (ref_k >= 0)
  {
    const int rr = (int)cr_k[ref_k], rg = (int)cg_k[ref_k], rb = (int)cb_k[ref_k];
    double    sr1 = 0.0, sg1 = 0.0, sb1 = 0.0, sr2 = 0.0, sg2 = 0.0, sb2 = 0.0;
    int       w1 = 0, n1 = 0, w2 = 0, n2 = 0;
    for (int k = 0; k < 8; k++)
    {
      const int    dr = (int)cr_k[k] - rr, dg = (int)cg_k[k] - rg, db = (int)cb_k[k] - rb;
      const int    dist = ((dr < 0) ? -dr : dr) + ((dg < 0) ? -dg : dg) + ((db < 0) ? -db : db);
      const int    w = sub_k[k];
      const double wa = (double)w * ao_k[k];
      const int    c1 = sel_k[k] & (dist <= 96);
      const int    c2 = sel_k[k] & (dist > 96);
      const double m1 = (double)c1, m2 = (double)c2;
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
    const int pick1 = (w1 >= w2);
    ch_r = pick1 ? sr1 : sr2;
    ch_g = pick1 ? sg1 : sg2;
    ch_b = pick1 ? sb1 : sb2;
    ch_w = pick1 ? w1 : w2;
    ch_n = pick1 ? n1 : n2;
  }
  double br = 0.0, bg = 0.0, bb = 0.0;
  if (ch_w > 0)
  {
    const double inv_w = 1.0 / (double)ch_w;
    double       sr = (ch_r * inv_w) * 1.2 + 18.0;
    double       sg = (ch_g * inv_w) * 1.2 + 18.0;
    double       sb = (ch_b * inv_w) * 1.2 + 18.0;
    double       peak = (sr > sg) ? sr : sg;
    peak = (sb > peak) ? sb : peak;
    if (peak > 140.0)
    {
      const double t = (peak - 140.0) / 184.0;
      double       mapped = 140.0 + 115.0 * (1.6 * t) / (1.0 + 0.6 * t);
      mapped = (mapped > 255.0) ? 255.0 : mapped;
      const double ks = mapped / peak;
      sr *= ks;
      sg *= ks;
      sb *= ks;
    }
    const double cov_frac = (double)ch_w / (double)(16 * ch_n);
    br = sr * cov_frac;
    bg = sg * cov_frac;
    bb = sb * cov_frac;
  }
  if (right_n + left_n > 0)
  {
    const int    way = (right_n >= left_n) ? 1 : -1;
    const double tow = (((cx + way * cy) & 3) < 2) ? 1.0 : 0.0;
    const double k_tow = 1.0 - 0.6 * tow * (double)(right_n + left_n) / (double)hits;
    br *= k_tow;
    bg *= k_tow;
    bb *= k_tow;
  }
  out_rgb[0] = br;
  out_rgb[1] = bg;
  out_rgb[2] = bb;
}

/** Fold `(4*height, 2*width)` lit dot rasters into Braille bitmasks, hit counts, and cell RGB. */
void rs_braille(const double *restrict depth, const uint8_t *restrict rgb, int channels,
                const double *restrict floor_b, const double *restrict noise64,
                const uint8_t *restrict over, const uint8_t *restrict alone,
                const uint8_t *restrict leaders, const double *restrict inks6, int width,
                int height, uint8_t *restrict out_cells, uint8_t *restrict out_hits,
                double *restrict out_ink)
{
  if (width <= 0 || height <= 0 || channels < 3)
  {
    return;
  }
  const int W = width * 2, H = height * 4;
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

static inline void rs_drape_store(int64_t dst_i, int64_t slot_i, double w, double qx, double qy,
                                  double qz, double fx, double fy, double fz,
                                  const double *restrict hinge3, double *restrict pos,
                                  double *restrict norm, double *restrict sums)
{
  if (sums == NULL)
  {
    const size_t dst = (size_t)dst_i * 3u;
    pos[dst] = qx;
    pos[dst + 1u] = qy;
    pos[dst + 2u] = qz;
    norm[dst] = fx;
    norm[dst + 1u] = fy;
    norm[dst + 2u] = fz;
  }
  else
  {
    const size_t so = (size_t)slot_i * 10u;
    sums[so] += qx * w;
    sums[so + 1u] += qy * w;
    sums[so + 2u] += qz * w;
    sums[so + 3u] += fx * w;
    sums[so + 4u] += fy * w;
    sums[so + 5u] += fz * w;
    sums[so + 6u] += hinge3[0] * w;
    sums[so + 7u] += hinge3[1] * w;
    sums[so + 8u] += hinge3[2] * w;
    sums[so + 9u] += w;
  }
}

/** Skin one garment row's `full` and `mid` vertices directly into `(pos, norm)` or `sums`. */
void rs_drape_row(int nfull, const int64_t *restrict full_idx, const double *restrict there,
                  const double *restrict facing, const double *restrict turn9,
                  const double *restrict spot3, int nmid, const int64_t *restrict mid_idx,
                  const double *restrict share, const double *restrict at_pts,
                  const double *restrict out_nrm, const double *restrict about3, int nrot,
                  const int32_t *restrict rot_axes, const double *restrict rot_rads,
                  const double *restrict base9, const double *restrict hinge3,
                  const int64_t *restrict slot_full, const double *restrict w_full,
                  const int64_t *restrict slot_mid, const double *restrict w_mid,
                  double *restrict pos, double *restrict norm, double *restrict sums)
{
  const double t0 = turn9[0], t1 = turn9[1], t2 = turn9[2];
  const double t3 = turn9[3], t4 = turn9[4], t5 = turn9[5];
  const double t6 = turn9[6], t7 = turn9[7], t8 = turn9[8];
  const double sx = spot3[0], sy = spot3[1], sz = spot3[2];

  for (int k = 0; k < nfull; k++)
  {
    const size_t o = (size_t)k * 3u;
    const double px = there[o], py = there[o + 1u], pz = there[o + 2u];
    const double nx = facing[o], ny = facing[o + 1u], nz = facing[o + 2u];
    rs_drape_store(full_idx[k], (sums != NULL) ? slot_full[k] : 0, (sums != NULL) ? w_full[k] : 0.0,
                   ((px * t0 + py * t1) + pz * t2) + sx, ((px * t3 + py * t4) + pz * t5) + sy,
                   ((px * t6 + py * t7) + pz * t8) + sz, (nx * t0 + ny * t1) + nz * t2,
                   (nx * t3 + ny * t4) + nz * t5, (nx * t6 + ny * t7) + nz * t8, hinge3, pos, norm,
                   sums);
  }

  const double b0 = base9[0], b1 = base9[1], b2 = base9[2];
  const double b3 = base9[3], b4 = base9[4], b5 = base9[5];
  const double b6 = base9[6], b7 = base9[7], b8 = base9[8];
  const double hx = hinge3[0], hy = hinge3[1], hz = hinge3[2];
  const double ax = (about3 != NULL) ? about3[0] : 0.0;
  const double ay = (about3 != NULL) ? about3[1] : 0.0;
  const double az = (about3 != NULL) ? about3[2] : 0.0;

  for (int k = 0; k < nmid; k++)
  {
    const size_t o = (size_t)k * 3u;
    double       p[3] = {at_pts[o] - ax, at_pts[o + 1u] - ay, at_pts[o + 2u] - az};
    double       n[3] = {out_nrm[o], out_nrm[o + 1u], out_nrm[o + 2u]};
    const double sh = share[k];
    for (int r = 0; r < nrot; r++)
    {
      const int    ia = (int)rot_axes[2 * r], ib = (int)rot_axes[2 * r + 1];
      const double ang = rot_rads[r] * sh;
      const double c = cos(ang), s = sin(ang);
      const double pi = p[ia], pj = p[ib], ni = n[ia], nj = n[ib];
      p[ia] = c * pi - s * pj;
      p[ib] = s * pi + c * pj;
      n[ia] = c * ni - s * nj;
      n[ib] = s * ni + c * nj;
    }
    p[0] += ax;
    p[1] += ay;
    p[2] += az;
    rs_drape_store(mid_idx[k], (sums != NULL) ? slot_mid[k] : 0, (sums != NULL) ? w_mid[k] : 0.0,
                   ((p[0] * b0 + p[1] * b1) + p[2] * b2) + hx,
                   ((p[0] * b3 + p[1] * b4) + p[2] * b5) + hy,
                   ((p[0] * b6 + p[1] * b7) + p[2] * b8) + hz, (n[0] * b0 + n[1] * b1) + n[2] * b2,
                   (n[0] * b3 + n[1] * b4) + n[2] * b5, (n[0] * b6 + n[1] * b7) + n[2] * b8, hinge3,
                   pos, norm, sums);
  }
}

/** Finalize two-sided weighted garment `sums` into `(pos, norm)` at `held_idx` preserving reach. */
void rs_drape_finish(int nheld, const int64_t *restrict held_idx, const double *restrict sums,
                     double *restrict pos, double *restrict norm)
{
  for (int k = 0; k < nheld; k++)
  {
    const size_t so = (size_t)k * 10u;
    const size_t dst = (size_t)held_idx[k] * 3u;
    const double inv_w = 1.0 / sums[so + 9u];
    const double px = sums[so] * inv_w, py = sums[so + 1u] * inv_w, pz = sums[so + 2u] * inv_w;
    const double fx = sums[so + 3u] * inv_w, fy = sums[so + 4u] * inv_w, fz = sums[so + 5u] * inv_w;
    const double jx = sums[so + 6u] * inv_w, jy = sums[so + 7u] * inv_w, jz = sums[so + 8u] * inv_w;
    const double rx = pos[dst] - jx, ry = pos[dst + 1u] - jy, rz = pos[dst + 2u] - jz;
    const double reach = sqrt((rx * rx + ry * ry) + rz * rz);
    const double ax = px - jx, ay = py - jy, az = pz - jz;
    const double anrm = sqrt((ax * ax + ay * ay) + az * az);
    const double scale = reach / ((anrm > 1e-12) ? anrm : 1e-12);
    pos[dst] = jx + ax * scale;
    pos[dst + 1u] = jy + ay * scale;
    pos[dst + 2u] = jz + az * scale;
    norm[dst] = fx;
    norm[dst + 1u] = fy;
    norm[dst + 2u] = fz;
  }
}
