/** way.c - Bit-exact C11 wayfinding distance, separating-axis footprint gap, and 8-way A* kernels. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "way.h"
#include "wbc_libm_arc.h"

#define WY_MAX_K 128
#define WY_TILE 64

void wy_apart(int32_t n_pts, const double *restrict pts, int32_t m_things, const double *restrict centres,
              const double *restrict axes, const double *restrict half, double *restrict out)
{
  double cx[WY_TILE];
  double cz[WY_TILE];
  double a00[WY_TILE];
  double a01[WY_TILE];
  double a10[WY_TILE];
  double a11[WY_TILE];
  double h0[WY_TILE];
  double h1[WY_TILE];

  for (int32_t jb = 0; jb < m_things; jb += WY_TILE)
  {
    const int32_t mb = ((m_things - jb) < WY_TILE) ? (m_things - jb) : WY_TILE;
    for (int32_t k = 0; k < mb; k++)
    {
      const int32_t at = jb + k;
      const size_t  j = (size_t)at;
      cx[k] = centres[(j * 2U) + 0U];
      cz[k] = centres[(j * 2U) + 1U];
      a00[k] = axes[(j * 4U) + 0U];
      a01[k] = axes[(j * 4U) + 1U];
      a10[k] = axes[(j * 4U) + 2U];
      a11[k] = axes[(j * 4U) + 3U];
      h0[k] = half[(j * 2U) + 0U];
      h1[k] = half[(j * 2U) + 1U];
    }
    for (int32_t i = 0; i < n_pts; i++)
    {
      const double  px = pts[((size_t)i * 2U) + 0U];
      const double  pz = pts[((size_t)i * 2U) + 1U];
      double *restrict row = &out[((size_t)i * (size_t)m_things) + (size_t)jb];
      for (int32_t k = 0; k < mb; k++)
      {
        const double off0 = px - cx[k];
        const double off1 = pz - cz[k];
        const double t0 = (0.0 + (a00[k] * off0)) + (a01[k] * off1);
        const double t1 = (0.0 + (a10[k] * off0)) + (a11[k] * off1);
        const double r0 = fabs(t0) - h0[k];
        const double r1 = fabs(t1) - h1[k];
        const double d0 = lm_sel(r0 <= 0.0, 0.0, r0);
        const double d1 = lm_sel(r1 <= 0.0, 0.0, r1);
        row[k] = wbc_hypot(d0, d1);
      }
    }
  }
}

static void wy_tile_box(int32_t nb, const double *restrict px, const double *restrict pz, double cx, double cz,
                        double a00, double a01, double a10, double a11, double h0, double h1, double mj,
                        double *restrict min_m, uint8_t *restrict blk)
{
  double  r0_a[WY_TILE];
  double  r1_a[WY_TILE];
  uint8_t need[WY_TILE];
  uint8_t any_need = 0U;

  for (int32_t b = 0; b < nb; b++)
  {
    const double off0 = px[b] - cx;
    const double off1 = pz[b] - cz;
    const double t0 = (0.0 + (a00 * off0)) + (a01 * off1);
    const double t1 = (0.0 + (a10 * off0)) + (a11 * off1);
    const double r0 = fabs(t0) - h0;
    const double r1 = fabs(t1) - h1;
    r0_a[b] = r0;
    r1_a[b] = r1;
    const double hi_r = lm_sel(r0 > r1, r0, r1);
    const double cur = min_m[b];
    const bool   nan_any = lm_nan(r0) | lm_nan(r1);
    const bool   both_pos = (r0 > 0.0) & (r1 > 0.0);
    const bool   fin_edge = (!nan_any) & (!both_pos) & (hi_r < INFINITY);
    const double edge_d = lm_sel(hi_r > 0.0, hi_r, 0.0);
    const bool   edge_blk = fin_edge & (edge_d <= mj);
    const double edge_diff = edge_d - mj;
    const bool   edge_take = fin_edge & (!edge_blk) & (!lm_nan(cur)) & ((edge_diff < cur) | lm_nan(edge_diff));
    blk[b] = (uint8_t)(blk[b] | (edge_blk ? 1U : 0U));
    min_m[b] = lm_sel(edge_take, edge_diff, cur);
    const bool    skip_corner = (!nan_any) & (hi_r > mj) & ((hi_r - mj) >= cur);
    const uint8_t n_b = ((!fin_edge) & (!skip_corner) & (blk[b] == 0U)) ? 1U : 0U;
    need[b] = n_b;
    any_need = (uint8_t)(any_need | n_b);
  }
  if (any_need != 0U)
  {
    for (int32_t b = 0; b < nb; b++)
    {
      if (need[b] == 0U)
      {
        continue;
      }
      const double r0 = r0_a[b];
      const double r1 = r1_a[b];
      const double d0 = lm_sel(r0 <= 0.0, 0.0, r0);
      const double d1 = lm_sel(r1 <= 0.0, 0.0, r1);
      const double dj = wbc_hypot(d0, d1);
      if (dj <= mj)
      {
        blk[b] = 1U;
      }
      else
      {
        const double diff = dj - mj;
        const double cur = min_m[b];
        const bool   take = (!lm_nan(cur)) & ((diff < cur) | lm_nan(diff));
        min_m[b] = lm_sel(take, diff, cur);
      }
    }
  }
}

static void wy_tile_box_ap(int32_t nb, const double *restrict px, const double *restrict pz, double cx, double cz,
                           double a00, double a01, double a10, double a11, double h0, double h1, double m0j,
                           double ahj, const double *restrict om_s, const double *restrict s_arr,
                           double *restrict min_m, uint8_t *restrict blk)
{
  double  r0_a[WY_TILE];
  double  r1_a[WY_TILE];
  double  mj_a[WY_TILE];
  uint8_t need[WY_TILE];
  uint8_t any_need = 0U;

  for (int32_t b = 0; b < nb; b++)
  {
    const double mj = (om_s[b] * m0j) + (s_arr[b] * ahj);
    const double off0 = px[b] - cx;
    const double off1 = pz[b] - cz;
    const double t0 = (0.0 + (a00 * off0)) + (a01 * off1);
    const double t1 = (0.0 + (a10 * off0)) + (a11 * off1);
    const double r0 = fabs(t0) - h0;
    const double r1 = fabs(t1) - h1;
    r0_a[b] = r0;
    r1_a[b] = r1;
    mj_a[b] = mj;
    const double hi_r = lm_sel(r0 > r1, r0, r1);
    const double cur = min_m[b];
    const bool   nan_any = lm_nan(r0) | lm_nan(r1);
    const bool   both_pos = (r0 > 0.0) & (r1 > 0.0);
    const bool   fin_edge = (!nan_any) & (!both_pos) & (hi_r < INFINITY);
    const double edge_d = lm_sel(hi_r > 0.0, hi_r, 0.0);
    const bool   edge_blk = fin_edge & (edge_d <= mj);
    const double edge_diff = edge_d - mj;
    const bool   edge_take = fin_edge & (!edge_blk) & (!lm_nan(cur)) & ((edge_diff < cur) | lm_nan(edge_diff));
    blk[b] = (uint8_t)(blk[b] | (edge_blk ? 1U : 0U));
    min_m[b] = lm_sel(edge_take, edge_diff, cur);
    const bool    skip_corner = (!nan_any) & (hi_r > mj) & ((hi_r - mj) >= cur);
    const uint8_t n_b = ((!fin_edge) & (!skip_corner) & (blk[b] == 0U)) ? 1U : 0U;
    need[b] = n_b;
    any_need = (uint8_t)(any_need | n_b);
  }
  if (any_need != 0U)
  {
    for (int32_t b = 0; b < nb; b++)
    {
      if (need[b] == 0U)
      {
        continue;
      }
      const double r0 = r0_a[b];
      const double r1 = r1_a[b];
      const double mj = mj_a[b];
      const double d0 = lm_sel(r0 <= 0.0, 0.0, r0);
      const double d1 = lm_sel(r1 <= 0.0, 0.0, r1);
      const double dj = wbc_hypot(d0, d1);
      if (dj <= mj)
      {
        blk[b] = 1U;
      }
      else
      {
        const double diff = dj - mj;
        const double cur = min_m[b];
        const bool   take = (!lm_nan(cur)) & ((diff < cur) | lm_nan(diff));
        min_m[b] = lm_sel(take, diff, cur);
      }
    }
  }
}

void wy_costed(int32_t n_pts, const double *restrict pts, int32_t m_things, const double *restrict centres,
               const double *restrict axes, const double *restrict half, const double *restrict margin0,
               int32_t aperture_on, double tx, double tz, double fx, double fz, double cone_exp,
               const uint8_t *restrict hit, const double *restrict ahead_h, int32_t has_clear, double w_clear,
               double decay_m, int32_t has_unk, double w_unk, const double *restrict seen, int32_t clear_first,
               double *restrict out_cost)
{
  double  px[WY_TILE];
  double  pz[WY_TILE];
  double  min_m[WY_TILE];
  double  s_arr[WY_TILE];
  double  om_s[WY_TILE];
  double  cl_arr[WY_TILE];
  double  uk_arr[WY_TILE];
  uint8_t blk[WY_TILE];

  for (int32_t base = 0; base < n_pts; base += WY_TILE)
  {
    const int32_t nb = ((n_pts - base) < WY_TILE) ? (n_pts - base) : WY_TILE;
    for (int32_t b = 0; b < nb; b++)
    {
      const int32_t at = base + b;
      const size_t  i = (size_t)at;
      px[b] = pts[(i * 2U) + 0U];
      pz[b] = pts[(i * 2U) + 1U];
      min_m[b] = INFINITY;
      blk[b] = 0U;
    }
    for (int32_t j = 0; j < m_things; j++)
    {
      if ((aperture_on != 0) && (hit[j] != 0U))
      {
        continue;
      }
      const size_t jj = (size_t)j;
      wy_tile_box(nb, px, pz, centres[(jj * 2U) + 0U], centres[(jj * 2U) + 1U],
                  axes[(jj * 4U) + 0U], axes[(jj * 4U) + 1U], axes[(jj * 4U) + 2U], axes[(jj * 4U) + 3U],
                  half[(jj * 2U) + 0U], half[(jj * 2U) + 1U], margin0[jj], min_m, blk);
    }
    if (aperture_on != 0)
    {
      uint8_t any_open = 0U;
      for (int32_t b = 0; b < nb; b++)
      {
        any_open = (uint8_t)(any_open | ((blk[b] == 0U) ? 1U : 0U));
      }
      if (any_open != 0U)
      {
        for (int32_t b = 0; b < nb; b++)
        {
          const double ox = px[b] - tx;
          const double oz = pz[b] - tz;
          const double oh = wbc_hypot(ox, oz);
          const double denom = lm_sel(oh >= 1e-9, oh, 1e-9);
          const double cos_t = ((0.0 + (ox * fx)) + (oz * fz)) / denom;
          const double sv = wbc_power(0.5 * (1.0 + cos_t), cone_exp);
          s_arr[b] = sv;
          om_s[b] = 1.0 - sv;
        }
        for (int32_t j = 0; j < m_things; j++)
        {
          if (hit[j] == 0U)
          {
            continue;
          }
          const size_t jj = (size_t)j;
          wy_tile_box_ap(nb, px, pz, centres[(jj * 2U) + 0U], centres[(jj * 2U) + 1U],
                         axes[(jj * 4U) + 0U], axes[(jj * 4U) + 1U], axes[(jj * 4U) + 2U], axes[(jj * 4U) + 3U],
                         half[(jj * 2U) + 0U], half[(jj * 2U) + 1U], margin0[jj], ahead_h[jj],
                         om_s, s_arr, min_m, blk);
        }
      }
    }
    if (has_clear != 0)
    {
      for (int32_t b = 0; b < nb; b++)
      {
        const double mm = min_m[b];
        const double pos_m = lm_sel(lm_nan(mm), mm, lm_sel(mm > 0.0, mm, 0.0));
        cl_arr[b] = w_clear * wbc_exp(-pos_m / decay_m);
      }
    }
    else
    {
      for (int32_t b = 0; b < nb; b++)
      {
        cl_arr[b] = 0.0;
      }
    }
    if (has_unk != 0)
    {
      const double *restrict sb = &seen[(size_t)base];
      for (int32_t b = 0; b < nb; b++)
      {
        uk_arr[b] = w_unk * (1.0 - sb[b]);
      }
    }
    else
    {
      for (int32_t b = 0; b < nb; b++)
      {
        uk_arr[b] = 0.0;
      }
    }
    double *restrict ob = &out_cost[(size_t)base];
    if (clear_first != 0)
    {
      for (int32_t b = 0; b < nb; b++)
      {
        ob[b] = lm_sel(blk[b] != 0U, INFINITY, (1.0 + cl_arr[b]) + uk_arr[b]);
      }
    }
    else
    {
      for (int32_t b = 0; b < nb; b++)
      {
        ob[b] = lm_sel(blk[b] != 0U, INFINITY, (1.0 + uk_arr[b]) + cl_arr[b]);
      }
    }
  }
}

int32_t wy_gaps(int32_t n_poses, const double *restrict poses, const double *restrict sy, const double *restrict cy,
                const double *restrict cos_phi, const double *restrict sin_phi, int32_t k_dirs, int32_t m_things,
                const uint8_t *restrict meets, const double *restrict toward, const double *restrict centres,
                const double *restrict axes, const double *restrict half, double two_pi, double step_rad,
                double cos_pi_k, double *restrict out)
{
  double nd0[WY_MAX_K];
  double nd1[WY_MAX_K];
  double at_dot_d[WY_MAX_K];

  int32_t done = -1;

  if ((k_dirs > 0) && (k_dirs <= WY_MAX_K))
  {
    for (int32_t n = 0; n < n_poses; n++)
    {
      const double  at0 = poses[((size_t)n * 3U) + 0U];
      const double  at1 = poses[((size_t)n * 3U) + 1U];
      const double  ah0 = sy[n];
      const double  ah1 = cy[n];
      const double  lf0 = cy[n];
      const double  lf1 = -sy[n];
      double       *orow = &out[(size_t)n * (size_t)m_things];

      for (int32_t k = 0; k < k_dirs; k++)
      {
        const double d0 = (cos_phi[k] * ah0) + (sin_phi[k] * lf0);
        const double d1 = (cos_phi[k] * ah1) + (sin_phi[k] * lf1);
        nd0[k] = d0;
        nd1[k] = d1;
        at_dot_d[k] = (0.0 + (at0 * d0)) + (at1 * d1);
      }
      for (int32_t m = 0; m < m_things; m++)
      {
        if (meets[m] == 0U)
        {
          orow[m] = INFINITY;
          continue;
        }
        const double  c0 = centres[((size_t)m * 2U) + 0U];
        const double  c1 = centres[((size_t)m * 2U) + 1U];
        const size_t  ao = (size_t)m * 4U;
        const double  a00 = axes[ao + 0U];
        const double  a01 = axes[ao + 1U];
        const double  a10 = axes[ao + 2U];
        const double  a11 = axes[ao + 3U];
        const double  h0 = half[((size_t)m * 2U) + 0U];
        const double  h1 = half[((size_t)m * 2U) + 1U];
        const double *restrict tw = &toward[(size_t)m * (size_t)k_dirs];
        double        vbuf[WY_MAX_K];

        for (int32_t k = 0; k < k_dirs; k++)
        {
          const double d0 = nd0[k];
          const double d1 = nd1[k];
          const double sp0 = fabs((0.0 + (a00 * d0)) + (a01 * d1));
          const double sp1 = fabs((0.0 + (a10 * d0)) + (a11 * d1));
          const double least = ((0.0 + (c0 * d0)) + (c1 * d1)) - ((0.0 + (sp0 * h0)) + (sp1 * h1));
          vbuf[k] = (least - at_dot_d[k]) - tw[k];
        }
        double mine = vbuf[0];
        for (int32_t k = 1; k < k_dirs; k++)
        {
          const double v = vbuf[k];
          const bool   take = (!lm_nan(mine)) & ((v > mine) | lm_nan(v));
          mine = lm_sel(take, v, mine);
        }
        const double ax0_4[4] = {a00, a10, -a00, -a10};
        const double ax1_4[4] = {a01, a11, -a01, -a11};
        const double hb_4[4] = {h0, h1, h0, h1};
        double       ang_4[4];
        for (int32_t a = 0; a < 4; a++)
        {
          const double y_val = (0.0 + (ax0_4[a] * lf0)) + (ax1_4[a] * lf1);
          const double x_val = (0.0 + (ax0_4[a] * ah0)) + (ax1_4[a] * ah1);
          ang_4[a] = wbc_arctan2(y_val, x_val);
        }
        double theirs = -INFINITY;
        for (int32_t a = 0; a < 4; a++)
        {
          const double raw = ang_4[a];
          double       ang = (fabs(raw) < two_pi) ? raw : fmod(raw, two_pi);
          if (lm_nan(ang))
          {
            theirs = ang;
            break;
          }
          if (ang != 0.0)
          {
            if (ang < 0.0)
            {
              ang += two_pi;
            }
          }
          else
          {
            ang = 0.0;
          }
          if (!(step_rad > 0.0) || (isfinite(ang / step_rad) == 0))
          {
            ang = 0.0;
          }
          const double  q_ang = (step_rad > 0.0) ? floor(ang / step_rad) : 0.0;
          int32_t       bin0 = ((isfinite(q_ang) != 0) && (q_ang >= -2147483648.0) && (q_ang <= 2147483647.0))
                                   ? (((int32_t)q_ang) % k_dirs)
                                   : 0;
          if (bin0 < 0)
          {
            bin0 += k_dirs;
          }
          const int32_t bin1 = (bin0 + 1) % k_dirs;
          const double  tw_max = (tw[bin0] >= tw[bin1]) ? tw[bin0] : tw[bin1];
          const double  bound = tw_max / cos_pi_k;
          const double  c_ax = (0.0 + (c0 * ax0_4[a])) + (c1 * ax1_4[a]);
          const double  at_ax = (0.0 + (at0 * ax0_4[a])) + (at1 * ax1_4[a]);
          const double  v = ((c_ax - hb_4[a]) - at_ax) - bound;
          if ((a == 0) || (v > theirs) || lm_nan(v))
          {
            theirs = lm_nan(theirs) ? theirs : v;
          }
        }
        orow[m] = lm_nan(mine) ? mine : (lm_nan(theirs) ? theirs : ((mine >= theirs) ? mine : theirs));
      }
    }
    done = 0;
  }
  return done;
}

static inline bool wy_heap_less(double fa, int32_t na, double fb, int32_t nb)
{
  return (fa < fb) || ((fa == fb) && (na < nb));
}

/* The heap's root taken off: its last entry, at `hlen`, sifted down from the root. */
static inline void wy_heap_down(double *restrict heap_f, int32_t *restrict heap_n, int32_t hlen)
{
  const double  lf = heap_f[hlen];
  const int32_t ln = heap_n[hlen];
  int32_t       idx = 0;
  bool          sifting = true;

  while (sifting)
  {
    const int32_t left_c = (2 * idx) + 1;
    sifting = false;
    if (left_c < hlen)
    {
      int32_t       best_c = left_c;
      const int32_t right_c = left_c + 1;
      if ((right_c < hlen) && wy_heap_less(heap_f[right_c], heap_n[right_c], heap_f[left_c], heap_n[left_c]))
      {
        best_c = right_c;
      }
      if (wy_heap_less(heap_f[best_c], heap_n[best_c], lf, ln))
      {
        heap_f[idx] = heap_f[best_c];
        heap_n[idx] = heap_n[best_c];
        idx = best_c;
        sifting = true;
      }
    }
  }
  heap_f[idx] = lf;
  heap_n[idx] = ln;
}

/* (`nf`, `nxt`) laid as the heap's new entry `at`, its last, and sifted up. */
static inline void wy_heap_up(double *restrict heap_f, int32_t *restrict heap_n, int32_t at, double nf, int32_t nxt)
{
  int32_t idx = at;

  while (idx > 0)
  {
    const int32_t par = (idx - 1) / 2;
    if (!wy_heap_less(nf, nxt, heap_f[par], heap_n[par]))
    {
      break;
    }
    heap_f[idx] = heap_f[par];
    heap_n[idx] = heap_n[par];
    idx = par;
  }
  heap_f[idx] = nf;
  heap_n[idx] = nxt;
}

/* The path to `goal_n` read back along `came` into `out_path`, each cell's i and j, the start's first: its cells, -1
 * where it runs past `ncells` (a loop). */
static int32_t wy_path(const int32_t *restrict came, int32_t goal_n, int32_t ncells, int32_t nz,
                       int32_t *restrict out_path)
{
  int32_t len = 0;
  int32_t found = -1;

  for (int32_t cur = goal_n; (cur >= 0) && (len <= ncells); cur = came[cur])
  {
    len++;
  }
  if (len <= ncells)
  {
    int32_t pos = len - 1;
    for (int32_t cur = goal_n; (cur >= 0) && (pos >= 0); cur = came[cur])
    {
      out_path[((size_t)pos * 2U) + 0U] = cur / nz;
      out_path[((size_t)pos * 2U) + 1U] = cur % nz;
      pos--;
    }
    found = len;
  }
  return found;
}

int32_t wy_astar(const double *restrict cost, int32_t nx, int32_t nz, int32_t si, int32_t sj, int32_t gi, int32_t gj,
                 double *restrict spent, int32_t *restrict came, double *restrict heap_f, int32_t *restrict heap_n,
                 int32_t heap_cap, int32_t *restrict out_path)
{
  static const int32_t di[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static const int32_t dj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  const double         root2 = sqrt(2.0);
  const double         step_w[8] = {1.0, 1.0, 1.0, 1.0, root2, root2, root2, root2};
  const bool           bad = (nx <= 0) || (nz <= 0) || (((int64_t)nx * (int64_t)nz) > INT32_MAX) || (heap_cap < 1);
  int32_t              found = bad ? -1 : 0;

  if ((!bad) && (si >= 0) && (si < nx) && (sj >= 0) && (sj < nz) && (gi >= 0) && (gi < nx) && (gj >= 0)
      && (gj < nz))
  {
    const int32_t ncells = nx * nz;
    for (int32_t k = 0; k < ncells; k++)
    {
      spent[k] = INFINITY;
      came[k] = -1;
    }
    const int32_t start_n = (si * nz) + sj;
    const int32_t goal_n = (gi * nz) + gj;
    const int32_t off_i = si - gi;
    const int32_t off_j = sj - gj;
    int32_t       hlen = 1;
    bool          searching = true;
    bool          reached = false;

    spent[start_n] = 0.0;
    heap_f[0] = wbc_hypot((double)off_i, (double)off_j);
    heap_n[0] = start_n;
    while (searching && (hlen > 0))
    {
      const int32_t here = heap_n[0];
      hlen--;
      if (hlen > 0)
      {
        wy_heap_down(heap_f, heap_n, hlen);
      }
      if (here == goal_n)
      {
        reached = true;
        break;
      }
      const int32_t hi = here / nz;
      const int32_t hj = here % nz;
      const double  chere = cost[here];
      if (!(chere >= 0.0) || (isinf(chere) != 0))
      {
        continue;
      }
      const double shere = spent[here];
      for (int32_t dir = 0; dir < 8; dir++)
      {
        const int32_t ni = hi + di[dir];
        const int32_t nj = hj + dj[dir];
        if ((ni < 0) || (ni >= nx) || (nj < 0) || (nj >= nz))
        {
          continue;
        }
        const int32_t nxt = (ni * nz) + nj;
        const double  cnxt = cost[nxt];
        if (!(cnxt >= 0.0) || (isinf(cnxt) != 0))
        {
          continue;
        }
        if ((dir >= 4)
            && ((isinf(cost[((hi + di[dir]) * nz) + hj]) != 0) || (isinf(cost[(hi * nz) + (hj + dj[dir])]) != 0)))
        {
          continue;
        }
        const double cand = shere + (step_w[dir] * 0.5 * (chere + cnxt));
        if (cand < spent[nxt])
        {
          if (hlen < heap_cap)
          {
            const int32_t to_i = ni - gi;
            const int32_t to_j = nj - gj;
            spent[nxt] = cand;
            came[nxt] = here;
            wy_heap_up(heap_f, heap_n, hlen, cand + wbc_hypot((double)to_i, (double)to_j), nxt);
            hlen++;
          }
          else
          {
            found = -1;
            searching = false;
            break;
          }
        }
      }
    }
    if (reached)
    {
      found = wy_path(came, goal_n, ncells, nz, out_path);
    }
  }
  return found;
}

void wy_nearest_free(const uint8_t *restrict blocked, int32_t nx, int32_t nz, int32_t ci, int32_t cj,
                     int32_t *restrict out_ij)
{
  int32_t best_i = ci;
  int32_t best_j = cj;
  int64_t best_d2 = INT64_MAX;

  for (int32_t i = 0; i < nx; i++)
  {
    const int64_t di = (int64_t)i - (int64_t)ci;
    const int64_t di2 = di * di;
    const size_t  row_o = (size_t)i * (size_t)nz;
    if (di2 >= best_d2)
    {
      continue;
    }
    for (int32_t j = 0; j < nz; j++)
    {
      if (blocked[row_o + (size_t)j] == 0U)
      {
        const int64_t dj = (int64_t)j - (int64_t)cj;
        const int64_t d2 = di2 + (dj * dj);
        if (d2 < best_d2)
        {
          best_d2 = d2;
          best_i = i;
          best_j = j;
        }
      }
    }
  }
  out_ij[0] = best_i;
  out_ij[1] = best_j;
}

int32_t wy_walked(const uint8_t *restrict blocked, int32_t nx, int32_t nz, int32_t si, int32_t sj, double d0,
                  double w_card, double w_diag, double *restrict out, double *restrict heap_f, int32_t *restrict heap_n,
                  int32_t heap_cap)
{
  static const int32_t di[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  static const int32_t dj[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  const double         step_w[8] = {w_diag, w_card, w_diag, w_card, w_card, w_diag, w_card, w_diag};
  int32_t              walked = -1;

  if ((nx > 0) && (nz > 0) && (((int64_t)nx * (int64_t)nz) <= INT32_MAX) && (si >= 0) && (si < nx) && (sj >= 0)
      && (sj < nz) && (heap_cap >= 1))
  {
    const int32_t ncells = nx * nz;
    for (int32_t k = 0; k < ncells; k++)
    {
      out[k] = INFINITY;
    }
    const int32_t start_n = (si * nz) + sj;
    int32_t       hlen = 1;
    bool          room = true;

    out[start_n] = d0;
    heap_f[0] = d0;
    heap_n[0] = start_n;
    while (room && (hlen > 0))
    {
      const double  shere = heap_f[0];
      const int32_t here = heap_n[0];
      hlen--;
      if (hlen > 0)
      {
        wy_heap_down(heap_f, heap_n, hlen);
      }
      if (shere > out[here])
      {
        continue;
      }
      const int32_t hi = here / nz;
      const int32_t hj = here % nz;
      for (int32_t dir = 0; (dir < 8) && room; dir++)
      {
        const int32_t ni = hi + di[dir];
        const int32_t nj = hj + dj[dir];
        if ((ni < 0) || (ni >= nx) || (nj < 0) || (nj >= nz))
        {
          continue;
        }
        const int32_t nxt = (ni * nz) + nj;
        if (blocked[nxt] != 0U)
        {
          continue;
        }
        const double cand = shere + step_w[dir];
        if (cand < out[nxt])
        {
          if (hlen < heap_cap)
          {
            out[nxt] = cand;
            wy_heap_up(heap_f, heap_n, hlen, cand, nxt);
            hlen++;
          }
          else
          {
            room = false;
          }
        }
      }
    }
    walked = room ? 0 : -1;
  }
  return walked;
}
