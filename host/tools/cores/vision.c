/** vision.c - C11 SIMD L2-wavefront stereo SGM disparity and 3D voxel raycast/scatter kernels. */
#include "vision.h"
#include "vision_sgm.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

/* `npix` colours' greys, rounded half up: known(BT.601's luma weights in thousandths, stereo.LUMA). */
void vs_grey_u8(const uint8_t *restrict rgb, int64_t *restrict out, int32_t npix)
{
  for (int32_t i = 0; i < npix; i++)
  {
    const size_t o = (size_t)i * 3U;
    out[i] = (((int64_t)299 * (int64_t)rgb[o]) + ((int64_t)587 * (int64_t)rgb[o + 1U]) +
              ((int64_t)114 * (int64_t)rgb[o + 2U]) + (int64_t)500) /
             (int64_t)1000;
  }
}

void vs_box_i64(const int64_t *restrict src, int64_t *restrict dst, int64_t *restrict hsum, int64_t *restrict vsum,
                int32_t height, int32_t width, int32_t rad)
{
  if ((height > 0) && (width > 0) && (rad >= 0) && (rad <= 4096))
  {
    for (int32_t y = 0; y < height; y++)
    {
      const int64_t *row = &src[(size_t)y * (size_t)width];
      int64_t       *hr = &hsum[(size_t)y * (size_t)width];
      int64_t        s = ((int64_t)rad + 1) * row[0];
      for (int32_t k = 1; k <= rad; k++)
      {
        s += row[(k < width) ? k : (width - 1)];
      }
      for (int32_t x = 0; x < width; x++)
      {
        hr[x] = s;
        const int32_t add_x = ((x + 1 + rad) < width) ? (x + 1 + rad) : (width - 1);
        const int32_t sub_x = ((x - rad) > 0) ? (x - rad) : 0;
        s += row[add_x] - row[sub_x];
      }
    }
    for (int32_t x = 0; x < width; x++)
    {
      int64_t s = ((int64_t)rad + 1) * hsum[x];
      for (int32_t k = 1; k <= rad; k++)
      {
        const int32_t ky = (k < height) ? k : (height - 1);
        s += hsum[((size_t)ky * (size_t)width) + (size_t)x];
      }
      vsum[x] = s;
    }
    for (int32_t y = 0; y < height; y++)
    {
      int64_t       *dr = &dst[(size_t)y * (size_t)width];
      const int32_t  add_y = ((y + 1 + rad) < height) ? (y + 1 + rad) : (height - 1);
      const int32_t  sub_y = ((y - rad) > 0) ? (y - rad) : 0;
      const int64_t *ha = &hsum[(size_t)add_y * (size_t)width];
      const int64_t *hs = &hsum[(size_t)sub_y * (size_t)width];
      for (int32_t x = 0; x < width; x++)
      {
        dr[x] = vsum[x];
        vsum[x] += ha[x] - hs[x];
      }
    }
  }
}

/* A disparity no pixel may take: its cost, no number. */
#define VS_NO_COST 255U
#define VS_CENSUS_TILE 256

static inline void vs_census_clamp(const int64_t *restrict rrow, int32_t width, int32_t xb, int32_t dx,
                                   int32_t ka, int32_t kb, const int64_t *restrict c_lo, const int64_t *restrict c_hi,
                                   uint64_t *restrict dk, uint64_t *restrict bt)
{
  for (int32_t k = ka; k < kb; k++)
  {
    const int64_t n = rrow[(size_t)vs_clamp_i32(xb + k + dx, 0, width - 1)];
    dk[k] = (dk[k] << 1U) | ((n < c_lo[k]) ? 1ULL : 0ULL);
    bt[k] = (bt[k] << 1U) | ((n > c_hi[k]) ? 1ULL : 0ULL);
  }
}

/* A tile's `nb` centres' band of `quantum` about each, its darker and brighter bits at rest. */
static inline void vs_census_centre(const int64_t *grow, int32_t nb, int64_t quantum, int64_t *c_lo, int64_t *c_hi,
                                    uint64_t *dk, uint64_t *bt)
{
  for (int32_t k = 0; k < nb; k++)
  {
    const int64_t c = grow[k];
    c_lo[k] = c - quantum;
    c_hi[k] = c + quantum;
    dk[k] = 0U;
    bt[k] = 0U;
  }
}

/* A tile's pixels, `nb` of them from column `xb`, each held to the one `dx` off in the row `rrow`: a bit more of its dark
 * and its bright signs - straight from `ia` to `ib`, where none falls off the row, at its ends by the nearest there. */
static inline void vs_census_shift(const int64_t *restrict rrow, int32_t width, int32_t xb, int32_t dx, int32_t ia,
                                   int32_t ib, int32_t nb, const int64_t *restrict c_lo, const int64_t *restrict c_hi,
                                   uint64_t *restrict dk, uint64_t *restrict bt)
{
  if (ia < ib)
  {
    vs_census_clamp(rrow, width, xb, dx, 0, ia, c_lo, c_hi, dk, bt);
    const int32_t           at = xb + dx;
    const int64_t *restrict nr = &rrow[(size_t)at];
    for (int32_t k = ia; k < ib; k++)
    {
      const int64_t n = nr[k];
      dk[k] = (dk[k] << 1U) | ((n < c_lo[k]) ? 1ULL : 0ULL);
      bt[k] = (bt[k] << 1U) | ((n > c_hi[k]) ? 1ULL : 0ULL);
    }
    vs_census_clamp(rrow, width, xb, dx, ib, nb, c_lo, c_hi, dk, bt);
  }
  else
  {
    vs_census_clamp(rrow, width, xb, dx, 0, nb, c_lo, c_hi, dk, bt);
  }
}

/* A tile's pixels, `nb` of them from (`xb`, `y`), each held to every one round it within `rx` and `ry`, row by row. */
static inline void vs_census_tile(const int64_t *restrict g, int32_t height, int32_t width, int32_t y, int32_t xb,
                                  int32_t nb, int32_t rx, int32_t ry, const int64_t *restrict c_lo,
                                  const int64_t *restrict c_hi, uint64_t *restrict dk, uint64_t *restrict bt)
{
  const int32_t ia = (xb < rx) ? (rx - xb) : 0;
  const int32_t ib = ((xb + nb) > (width - rx)) ? (width - rx - xb) : nb;
  for (int32_t dy = -ry; dy <= ry; dy++)
  {
    const int64_t *restrict rrow = &g[(size_t)vs_clamp_i32(y + dy, 0, height - 1) * (size_t)width];
    for (int32_t dx = -rx; dx <= rx; dx++)
    {
      if ((dx != 0) || (dy != 0))
      {
        vs_census_shift(rrow, width, xb, dx, ia, ib, nb, c_lo, c_hi, dk, bt);
      }
    }
  }
}

static void vs_census_rows(const int64_t *restrict g, uint64_t *restrict dark, uint64_t *restrict bright,
                           int32_t height, int32_t width, int32_t ya, int32_t yb, int32_t rx, int32_t ry,
                           int64_t quantum)
{
  int64_t  c_lo[VS_CENSUS_TILE];
  int64_t  c_hi[VS_CENSUS_TILE];
  uint64_t dk[VS_CENSUS_TILE];
  uint64_t bt[VS_CENSUS_TILE];

  for (int32_t y = ya; y < yb; y++)
  {
    const size_t ybase = (size_t)y * (size_t)width;
    for (int32_t xb = 0; xb < width; xb += VS_CENSUS_TILE)
    {
      const int32_t  nb = ((width - xb) < VS_CENSUS_TILE) ? (width - xb) : VS_CENSUS_TILE;
      vs_census_centre(&g[ybase + (size_t)xb], nb, quantum, c_lo, c_hi, dk, bt);
      vs_census_tile(g, height, width, y, xb, nb, rx, ry, c_lo, c_hi, dk, bt);
      uint64_t *restrict drow = &dark[ybase + (size_t)xb];
      uint64_t *restrict brow = &bright[ybase + (size_t)xb];
      for (int32_t k = 0; k < nb; k++)
      {
        drow[k] = dk[k];
        brow[k] = bt[k];
      }
    }
  }
}

static inline void vs_sgm_step_u8(const uint8_t *restrict c_row, const float *restrict p_pad, float *restrict dst_pad,
                                  float *restrict s_row, int32_t d_count, int32_t d_stride, float p1, float p2)
{
  float least = INFINITY;
  for (int32_t d = 1; d <= d_count; d++)
  {
    least = (p_pad[d] < least) ? p_pad[d] : least;
  }
  const float lp2 = least + p2;
  dst_pad[0] = INFINITY;
  for (int32_t d = 0; d < d_stride; d++)
  {
    const uint8_t cu = c_row[d];
    const float   c = (cu == VS_NO_COST) ? INFINITY : (float)cu;
    const float   p0 = p_pad[d + 1];
    const float   dn = p_pad[d] + p1;
    const float   up = p_pad[d + 2] + p1;
    const float   m0 = (p0 < dn) ? p0 : dn;
    const float   m1 = (m0 < up) ? m0 : up;
    const float   p = (m1 < lp2) ? m1 : lp2;
    const float   l = c + p - least;
    dst_pad[d + 1] = l;
    s_row[d] += l;
  }
  for (int32_t d = d_count + 1; d <= (d_stride + 1); d++)
  {
    dst_pad[d] = INFINITY;
  }
}

static void vs_diff_hsum_row(const int64_t *restrict gl_r, const int64_t *restrict gr_r, int64_t *restrict hrow,
                             int32_t wd, int32_t rad)
{
  const int64_t d0 = gl_r[0] - gr_r[0];
  int64_t       s = ((int64_t)rad + 1) * ((d0 < 0) ? -d0 : d0);
  for (int32_t k = 1; k <= rad; k++)
  {
    const int32_t ku = (k < wd) ? k : (wd - 1);
    const int64_t dk = gl_r[ku] - gr_r[ku];
    s += (dk < 0) ? -dk : dk;
  }
  for (int32_t u = 0; u < wd; u++)
  {
    hrow[u] = s;
    const int32_t au = ((u + 1 + rad) < wd) ? (u + 1 + rad) : (wd - 1);
    const int32_t su = ((u - rad) > 0) ? (u - rad) : 0;
    const int64_t da = gl_r[au] - gr_r[au];
    const int64_t ds = gl_r[su] - gr_r[su];
    s += ((da < 0) ? -da : da) - ((ds < 0) ? -ds : ds);
  }
}

void vs_census_task(void *raw, int32_t tid, int32_t nt)
{
  const vs_sgm_ctx_t *c = (const vs_sgm_ctx_t *)raw;
  const int32_t       ya = (tid * c->height) / nt;
  const int32_t       yb = ((tid + 1) * c->height) / nt;
  vs_census_rows(c->gl, c->dl, c->bl, c->height, c->width, ya, yb, c->rx, c->ry, c->quantum);
  vs_census_rows(c->gr, c->dr, c->br, c->height, c->width, ya, yb, c->rx, c->ry, c->quantum);
}

void vs_cost_task(void *raw, int32_t tid, int32_t nt)
{
  const vs_sgm_ctx_t *c = (const vs_sgm_ctx_t *)raw;
  const int32_t       ya = (tid * c->height) / nt;
  const int32_t       yb = ((tid + 1) * c->height) / nt;
  const int32_t       width = c->width;
  const int32_t       d_count = c->d_count;
  const int32_t       d_stride = c->d_stride;
  const uint64_t *restrict dl = c->dl;
  const uint64_t *restrict bl = c->bl;
  const uint64_t *restrict dr = c->dr;
  const uint64_t *restrict br = c->br;
  uint8_t *restrict cost_u8 = c->cost_u8;
  const size_t        row_elems = (size_t)width * (size_t)d_stride;
  if (ya < yb)
  {
    const int32_t rows = yb - ya;

    (void)memset(&c->total_hwd[(size_t)ya * row_elems], 0, (size_t)rows * row_elems * sizeof(float));
  }
  for (int32_t y = ya; y < yb; y++)
  {
    const size_t rbase = (size_t)y * (size_t)width;
    for (int32_t x = 0; x < width; x++)
    {
      const int32_t  d_lim = ((x + 1) < d_count) ? (x + 1) : d_count;
      const size_t   j = rbase + (size_t)x;
      uint8_t *restrict crow = &cost_u8[j * (size_t)d_stride];
      const uint64_t dlj = dl[j];
      const uint64_t blj = bl[j];
      for (int32_t d = 0; d < d_lim; d++)
      {
        const size_t k = j - (size_t)d;
        const int32_t bits = vs_popcount64(dlj ^ dr[k]) + vs_popcount64(blj ^ br[k]);
        crow[d] = (uint8_t)bits;
      }
      for (int32_t d = d_lim; d < d_stride; d++)
      {
        crow[d] = VS_NO_COST;
      }
    }
  }
}

void vs_horiz_task(void *raw, int32_t tid, int32_t nt)
{
  const vs_sgm_ctx_t *c = (const vs_sgm_ctx_t *)raw;
  const int32_t       ya = (tid * c->height) / nt;
  const int32_t       yb = ((tid + 1) * c->height) / nt;
  float               pad_a[VS_MAX_D_STRIDE + 2] = {0};
  float               pad_b[VS_MAX_D_STRIDE + 2] = {0};

  if ((c->d_count > 0) && (c->d_stride >= c->d_count) && (c->d_stride <= VS_MAX_D_STRIDE))
  {
    for (int32_t y = ya; y < yb; y++)
    {
      float       *prev = pad_a;
      float       *cur = pad_b;
      int32_t      x = (c->dx > 0) ? 0 : (c->width - 1);
      const size_t b0 = (((size_t)y * (size_t)c->width) + (size_t)x) * (size_t)c->d_stride;
      prev[0] = INFINITY;
      for (int32_t d = 0; d < c->d_stride; d++)
      {
        const uint8_t cu = c->cost_u8[b0 + (size_t)d];
        const float   cv = (cu == VS_NO_COST) ? INFINITY : (float)cu;
        prev[d + 1] = cv;
        c->total_hwd[b0 + (size_t)d] += cv;
      }
      for (int32_t d = c->d_count + 1; d <= (c->d_stride + 1); d++)
      {
        prev[d] = INFINITY;
      }
      for (int32_t step = 1; step < c->width; step++)
      {
        x += c->dx;
        const size_t base = (((size_t)y * (size_t)c->width) + (size_t)x) * (size_t)c->d_stride;
        vs_sgm_step_u8(&c->cost_u8[base], prev, cur, &c->total_hwd[base], c->d_count, c->d_stride, c->p1, c->p2);
        float *tmp = prev;
        prev = cur;
        cur = tmp;
      }
    }
  }
}

/* The column `at` of the chains' slice edge `chain` on row step `step`: a diagonal path's chains shift a column a
 * row, a vertical path's each keep their own. */
static inline int32_t vs_chain_edge(const vs_sgm_ctx_t *c, int32_t chain, int32_t step)
{
  int32_t at = chain;
  if (c->dx > 0)
  {
    at = vs_clamp_i32(chain + step - (c->height - 1), 0, c->width);
  }
  else if (c->dx < 0)
  {
    at = vs_clamp_i32(chain - step, 0, c->width);
  }
  else
  {
    /* a vertical path: each chain its own column, the slice as it stands */
  }
  return at;
}

/* A chain's first pixel on the slice, its costs from `base` on: its sums its own costs alone, added to the pixel's. */
static inline void vs_chain_opened(const vs_sgm_ctx_t *c, size_t base, float *slot)
{
  slot[0] = INFINITY;
  for (int32_t d = 0; d < c->d_stride; d++)
  {
    const uint8_t cu = c->cost_u8[base + (size_t)d];
    const float   cv = (cu == VS_NO_COST) ? INFINITY : (float)cu;
    slot[d + 1] = cv;
    c->total_hwd[base + (size_t)d] += cv;
  }
  for (int32_t d = c->d_count + 1; d <= (c->d_stride + 1); d++)
  {
    slot[d] = INFINITY;
  }
}

void vs_chain_task(void *raw, int32_t tid, int32_t nt)
{
  const vs_sgm_ctx_t *c = (const vs_sgm_ctx_t *)raw;
  const int32_t       n_chains = (c->dx == 0) ? c->width : (c->height + c->width - 1);
  const int32_t       ca = (tid * n_chains) / nt;
  const int32_t       cb = ((tid + 1) * n_chains) / nt;
  const size_t        pad_w = (size_t)c->d_stride + 2U;
  float              *chains = &c->wave_buf[(size_t)ca * pad_w];
  float               next_pad[VS_MAX_D_STRIDE + 2] = {0};

  /* no row where the task has no chain, or the volume is not as this pass strides it */
  const int32_t rows = ((ca < cb) && (c->d_count > 0) && (c->d_stride >= c->d_count) && (c->d_stride <= VS_MAX_D_STRIDE))
                       ? c->height : 0;

  for (int32_t step = 0; step < rows; step++)
  {
    const int32_t y = (c->dy > 0) ? step : (c->height - 1 - step);
    const size_t  rbase = (size_t)y * (size_t)c->width;
    const int32_t xa = vs_chain_edge(c, ca, step);
    const int32_t xb = vs_chain_edge(c, cb, step);
    for (int32_t x = xa; x < xb; x++)
    {
      const int32_t cid = (c->dx == 0) ? x : ((c->dx > 0) ? (x - step + (c->height - 1)) : (x + step));
      const int32_t chain = cid - ca;
      float        *slot = &chains[(size_t)chain * pad_w];
      const size_t  base = (rbase + (size_t)x) * (size_t)c->d_stride;
      const int32_t px = x - c->dx;
      if ((step == 0) || (px < 0) || (px >= c->width))
      {
        vs_chain_opened(c, base, slot);
      }
      else
      {
        vs_sgm_step_u8(&c->cost_u8[base], slot, next_pad, &c->total_hwd[base], c->d_count, c->d_stride, c->p1, c->p2);
        (void)memcpy(slot, next_pad, pad_w * sizeof(float));
      }
    }
  }
}

/* The disparity of the least of a pixel's `d_count` sums, the first NaN's where one is met. */
static inline int32_t vs_select_best(const float *trow, int32_t d_count)
{
  float   least = INFINITY;
  int32_t b = 0;
  for (int32_t d = 0; d < d_count; d++)
  {
    const float v = trow[d];
    if (v != v)
    {
      b = d;
      break;
    }
    if (v < least)
    {
      least = v;
      b = d;
    }
  }
  return b;
}

/* The least of a pixel's sums more than two disparities off its best `b`, the first NaN where one is met. */
static inline float vs_select_second(const float *trow, int32_t d_count, int32_t b)
{
  float sec = INFINITY;
  for (int32_t d = 0; d < d_count; d++)
  {
    const float v = (((d - b) > 2) || ((b - d) > 2)) ? trow[d] : INFINITY;   /* near the best: none */

    if (v != v)
    {
      sec = v;
      break;
    }
    sec = (v < sec) ? v : sec;
  }
  return sec;
}

/* The disparity the other picture's pixel at (row `rbase`, x) is best seen at: the least sum down its diagonal. */
static inline int64_t vs_select_seen(const vs_sgm_ctx_t *c, size_t rbase, int32_t x)
{
  float   s_least = INFINITY;
  int64_t at = 0;
  for (int32_t d = 0; d < c->d_count; d++)
  {
    const int32_t xd = x + d;
    const float   v = (xd < c->width) ? c->total_hwd[((rbase + (size_t)xd) * (size_t)c->d_stride) + (size_t)d]
                                      : INFINITY;
    if (v != v)
    {
      at = (int64_t)d;
      break;
    }
    if (v < s_least)
    {
      s_least = v;
      at = (int64_t)d;
    }
  }
  return at;
}

/* Disparity `d`'s window sums `vsum_buf` over rows ya +- rad, the rows' differences laid in the ring first. */
static void vs_window_open(const vs_sgm_ctx_t *c, int32_t d, int32_t wd, int32_t ya, int32_t ring_rows,
                           int64_t *ring_buf, int64_t *vsum_buf)
{
  const int32_t init_lo = vs_clamp_i32(ya - c->rad, 0, c->height - 1);
  const int32_t init_hi = vs_clamp_i32(ya + c->rad, 0, c->height - 1);

  for (int32_t row_y = init_lo; row_y <= init_hi; row_y++)
  {
    const int32_t row = row_y % ring_rows;

    vs_diff_hsum_row(&c->gl[((size_t)row_y * (size_t)c->width) + (size_t)d],
                     &c->gr[(size_t)row_y * (size_t)c->width],
                     &ring_buf[(size_t)row * (size_t)c->width], wd, c->rad);
  }
  for (int32_t u = 0; u < wd; u++)
  {
    vsum_buf[u] = 0;
  }
  for (int32_t k = -c->rad; k <= c->rad; k++)
  {
    const int32_t  ky = vs_clamp_i32(ya + k, 0, c->height - 1);
    const int32_t  row = ky % ring_rows;
    const int64_t *rk = &ring_buf[(size_t)row * (size_t)c->width];
    for (int32_t u = 0; u < wd; u++)
    {
      vsum_buf[u] += rk[u];
    }
  }
}

/* Row `rbase`'s window sums at disparity `d` taken by each pixel whose best is `d` or beside it. */
static void vs_window_take(const vs_sgm_ctx_t *c, int32_t d, int32_t wd, size_t rbase, const int64_t *vsum_buf)
{
  for (int32_t u = 0; u < wd; u++)
  {
    const int32_t ud = u + d;
    const size_t  idx = rbase + (size_t)ud;
    const int64_t b = c->best_out[idx];
    const int64_t off = ((int64_t)d - b) + 1;
    if ((uint64_t)off > 2ULL)
    {
      continue;
    }
    const int64_t b_lo = (b > 0) ? (b - 1) : 0;
    const int64_t b_hi = ((b + 1) < (int64_t)c->d_count) ? (b + 1) : (int64_t)(c->d_count - 1);
    const float   val = (float)vsum_buf[u];
    if ((int64_t)d == b)
    {
      c->c0_out[idx] = val;
    }
    if ((int64_t)d == b_lo)
    {
      c->lo_out[idx] = val;
    }
    if ((int64_t)d == b_hi)
    {
      c->hi_out[idx] = val;
    }
  }
}

/* The window sums slid from row `y` to the next: its entering row's differences laid in the ring, added, and its
 * leaving row's taken off. */
static void vs_window_slide(const vs_sgm_ctx_t *c, int32_t d, int32_t wd, int32_t y, int32_t ring_rows,
                            int64_t *ring_buf, int64_t *vsum_buf)
{
  const int32_t next_ry = y + 1 + c->rad;
  if (next_ry < c->height)
  {
    const int32_t row = next_ry % ring_rows;

    vs_diff_hsum_row(&c->gl[((size_t)next_ry * (size_t)c->width) + (size_t)d],
                     &c->gr[(size_t)next_ry * (size_t)c->width],
                     &ring_buf[(size_t)row * (size_t)c->width], wd, c->rad);
  }
  const int32_t  add_y = (next_ry < c->height) ? next_ry : (c->height - 1);
  const int32_t  sub_y = ((y - c->rad) > 0) ? (y - c->rad) : 0;
  const int32_t  add_row = add_y % ring_rows;
  const int32_t  sub_row = sub_y % ring_rows;
  const int64_t *ra = &ring_buf[(size_t)add_row * (size_t)c->width];
  const int64_t *rs = &ring_buf[(size_t)sub_row * (size_t)c->width];
  for (int32_t u = 0; u < wd; u++)
  {
    vsum_buf[u] += ra[u] - rs[u];
  }
}

/* The rows `ya` to `yb` selected, then their window's costs at the disparities any of them took. */
static void vs_select_window_rows(int32_t ya, int32_t yb, const vs_sgm_ctx_t *c, int32_t min_b_was, int32_t max_b_was,
                                  float inf, int32_t tid)
{
  int32_t min_b = min_b_was;
  int32_t max_b = max_b_was;

  for (int32_t y = ya; y < yb; y++)
  {
    const size_t rbase = (size_t)y * (size_t)c->width;
    for (int32_t x = 0; x < c->width; x++)
    {
      const size_t  i = rbase + (size_t)x;
      const float  *trow = &c->total_hwd[i * (size_t)c->d_stride];
      const int32_t b = vs_select_best(trow, c->d_count);
      min_b = (b < min_b) ? b : min_b;
      max_b = (b > max_b) ? b : max_b;
      c->best_out[i] = (int64_t)b;
      c->tbest_out[i] = trow[b];
      c->second_out[i] = vs_select_second(trow, c->d_count, b);
      c->c0_out[i] = inf;
      c->lo_out[i] = inf;
      c->hi_out[i] = inf;
      c->seen_out[i] = vs_select_seen(c, rbase, x);
    }
  }
  const int32_t ring_rows = (2 * c->rad) + 2;
  int64_t      *ring_buf = &c->ring_all[(size_t)tid * (size_t)ring_rows * (size_t)c->width];
  int64_t      *vsum_buf = &c->vsum_all[(size_t)tid * (size_t)c->width];
  const int32_t d_first = (min_b > 1) ? (min_b - 1) : 0;
  const int32_t d_last = ((max_b + 1) < c->d_count) ? (max_b + 1) : (c->d_count - 1);
  for (int32_t d = d_first; d <= d_last; d++)
  {
    const int32_t wd = c->width - d;
    if (wd <= 0)
    {
      continue;
    }
    vs_window_open(c, d, wd, ya, ring_rows, ring_buf, vsum_buf);
    for (int32_t y = ya; y < yb; y++)
    {
      vs_window_take(c, d, wd, (size_t)y * (size_t)c->width, vsum_buf);
      if ((y + 1) < yb)
      {
        vs_window_slide(c, d, wd, y, ring_rows, ring_buf, vsum_buf);
      }
    }
  }
}

void vs_select_window_task(void *raw, int32_t tid, int32_t nt)
{
  const vs_sgm_ctx_t *c = (const vs_sgm_ctx_t *)raw;
  const int32_t       ya = (tid * c->height) / nt;
  const int32_t       yb = ((tid + 1) * c->height) / nt;
  const float         inf = INFINITY;
  int32_t             min_b = c->d_count;
  int32_t             max_b = -1;
  if (ya < yb)
  {
    vs_select_window_rows(ya, yb, c, min_b, max_b, inf, tid);
  }
}
