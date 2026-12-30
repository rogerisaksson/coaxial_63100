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

/* A tile point's corner distance to a box against its margin `mj`: blocked within, else the least margin kept. */
static inline void wy_corner(double r0, double r1, double mj, double *min_m, uint8_t *blk)
{
  const double d0 = lm_sel(r0 <= 0.0, 0.0, r0);
  const double d1 = lm_sel(r1 <= 0.0, 0.0, r1);
  const double dj = wbc_hypot(d0, d1);
  if (dj <= mj)
  {
    *blk = 1U;
  }
  else
  {
    const double diff = dj - mj;
    const double cur = *min_m;
    const bool   take = (!lm_nan(cur)) & ((diff < cur) | lm_nan(diff));
    *min_m = lm_sel(take, diff, cur);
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
  const int32_t corners = (any_need != 0U) ? nb : 0;

  for (int32_t b = 0; b < corners; b++)
  {
    if (need[b] != 0U)
    {
      wy_corner(r0_a[b], r1_a[b], mj, &min_m[b], &blk[b]);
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
  const int32_t corners = (any_need != 0U) ? nb : 0;

  for (int32_t b = 0; b < corners; b++)
  {
    if (need[b] != 0U)
    {
      wy_corner(r0_a[b], r1_a[b], mj_a[b], &min_m[b], &blk[b]);
    }
  }
}

/* A tile's `nb` points read from `pts`, their least margin and blocked flag at rest. */
static void wy_tile_load(int32_t nb, const double *pts, double *px, double *pz, double *min_m, uint8_t *blk)
{
  for (int32_t b = 0; b < nb; b++)
  {
    const size_t i = (size_t)b;
    px[b] = pts[(i * 2U) + 0U];
    pz[b] = pts[(i * 2U) + 1U];
    min_m[b] = INFINITY;
    blk[b] = 0U;
  }
}

/* Whether any of a tile's points is still open, and then each point's share `s_arr` of the cone ahead of (tx, tz)
 * along (fx, fz), `om_s` its rest. */
static bool wy_tile_cone(int32_t nb, const double *px, const double *pz, const uint8_t *blk, double tx, double tz,
                         double fx, double fz, double cone_exp, double *s_arr, double *om_s)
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
  }
  return any_open != 0U;
}

/* A tile's costs into `ob`: 1 with its clearance term of the least margins and its unknown term of the tile's
 * `seen` from `base`, summed clearance first where `clear_first`, infinite where blocked. */
static void wy_tile_out(int32_t nb, const double *min_m, const uint8_t *blk, int32_t has_clear, double w_clear,
                        double decay_m, int32_t has_unk, double w_unk, const double *seen, int32_t base,
                        int32_t clear_first, double *ob)
{
  double cl_arr[WY_TILE];
  double uk_arr[WY_TILE];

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
    const double *sb = &seen[(size_t)base];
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
  uint8_t blk[WY_TILE];

  for (int32_t base = 0; base < n_pts; base += WY_TILE)
  {
    const int32_t nb = ((n_pts - base) < WY_TILE) ? (n_pts - base) : WY_TILE;
    wy_tile_load(nb, &pts[(size_t)base * 2U], px, pz, min_m, blk);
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
    const bool    cone = (aperture_on != 0) && wy_tile_cone(nb, px, pz, blk, tx, tz, fx, fz, cone_exp, s_arr, om_s);
    const int32_t apertures = cone ? m_things : 0;

    for (int32_t j = 0; j < apertures; j++)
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
    wy_tile_out(nb, min_m, blk, has_clear, w_clear, decay_m, has_unk, w_unk, seen, base, clear_first,
                &out_cost[(size_t)base]);
  }
}

/* A footprint box: its centre, its two axes' rows and its half extents. */
typedef struct
{
  double c0;
  double c1;
  double a00;
  double a01;
  double a10;
  double a11;
  double h0;
  double h1;
} wy_box_t;

/* A pose: its place, its heading's unit vector and the one to its left. */
typedef struct
{
  double at0;
  double at1;
  double ah0;
  double ah1;
  double lf0;
  double lf1;
} wy_pose_t;

/* The gap along the footprint's own `k_dirs` directions: the greatest of the box's least support less the pose's
 * and the footprint's reach `tw`, a NaN kept. */
static double wy_gap_mine(const wy_box_t *box, const double *nd0, const double *nd1, const double *at_dot_d,
                          const double *tw, int32_t k_dirs)
{
  double vbuf[WY_MAX_K];

  for (int32_t k = 0; k < k_dirs; k++)
  {
    const double d0 = nd0[k];
    const double d1 = nd1[k];
    const double sp0 = fabs((0.0 + (box->a00 * d0)) + (box->a01 * d1));
    const double sp1 = fabs((0.0 + (box->a10 * d0)) + (box->a11 * d1));
    const double least = ((0.0 + (box->c0 * d0)) + (box->c1 * d1)) - ((0.0 + (sp0 * box->h0)) + (sp1 * box->h1));
    vbuf[k] = (least - at_dot_d[k]) - tw[k];
  }
  double mine = vbuf[0];
  for (int32_t k = 1; k < k_dirs; k++)
  {
    const double v = vbuf[k];
    const bool   take = (!lm_nan(mine)) & ((v > mine) | lm_nan(v));
    mine = lm_sel(take, v, mine);
  }
  return mine;
}

/* The footprint's direction bin an angle in 0 .. two pi falls in, `step_rad` a bin's width; 0 where none is told. */
static int32_t wy_bin(double ang, double step_rad, int32_t k_dirs)
{
  const bool    told = (step_rad > 0.0) && (isfinite(ang / step_rad) != 0);
  const double  q_ang = (step_rad > 0.0) ? floor((told ? ang : 0.0) / step_rad) : 0.0;
  int32_t       bin0 = ((isfinite(q_ang) != 0) && (q_ang >= -2147483648.0) && (q_ang <= 2147483647.0))
                           ? (((int32_t)q_ang) % k_dirs)
                           : 0;
  if (bin0 < 0)
  {
    bin0 += k_dirs;
  }
  return bin0;
}

/* The gap along the box's four face normals: the greatest of its face's distance less the footprint's reach
 * bounded over the two bins the normal falls between, a NaN angle kept. */
static double wy_gap_theirs(const wy_box_t *box, const wy_pose_t *pose, const double *tw, int32_t k_dirs,
                            double two_pi, double step_rad, double cos_pi_k)
{
  const double ax0_4[4] = {box->a00, box->a10, -box->a00, -box->a10};
  const double ax1_4[4] = {box->a01, box->a11, -box->a01, -box->a11};
  const double hb_4[4] = {box->h0, box->h1, box->h0, box->h1};
  double       ang_4[4];
  for (int32_t a = 0; a < 4; a++)
  {
    const double y_val = (0.0 + (ax0_4[a] * pose->lf0)) + (ax1_4[a] * pose->lf1);
    const double x_val = (0.0 + (ax0_4[a] * pose->ah0)) + (ax1_4[a] * pose->ah1);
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
    if (ang == 0.0)
    {
      ang = 0.0;
    }
    else if (ang < 0.0)
    {
      ang += two_pi;
    }
    else
    {
      /* Positive already. */
    }
    const int32_t bin0 = wy_bin(ang, step_rad, k_dirs);
    const int32_t bin1 = (bin0 + 1) % k_dirs;
    const double  tw_max = (tw[bin0] >= tw[bin1]) ? tw[bin0] : tw[bin1];
    const double  bound = tw_max / cos_pi_k;
    const double  c_ax = (0.0 + (box->c0 * ax0_4[a])) + (box->c1 * ax1_4[a]);
    const double  at_ax = (0.0 + (pose->at0 * ax0_4[a])) + (pose->at1 * ax1_4[a]);
    const double  v = ((c_ax - hb_4[a]) - at_ax) - bound;
    if ((a == 0) || (v > theirs) || lm_nan(v))
    {
      theirs = lm_nan(theirs) ? theirs : v;
    }
  }
  return theirs;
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

  const bool    fits = (k_dirs > 0) && (k_dirs <= WY_MAX_K);
  const int32_t posed = fits ? n_poses : 0;

  for (int32_t n = 0; n < posed; n++)
  {
    const wy_pose_t pose = {poses[((size_t)n * 3U) + 0U], poses[((size_t)n * 3U) + 1U], sy[n], cy[n], cy[n],
                            -sy[n]};
    double         *orow = &out[(size_t)n * (size_t)m_things];

    for (int32_t k = 0; k < k_dirs; k++)
    {
      const double d0 = (cos_phi[k] * pose.ah0) + (sin_phi[k] * pose.lf0);
      const double d1 = (cos_phi[k] * pose.ah1) + (sin_phi[k] * pose.lf1);
      nd0[k] = d0;
      nd1[k] = d1;
      at_dot_d[k] = (0.0 + (pose.at0 * d0)) + (pose.at1 * d1);
    }
    for (int32_t m = 0; m < m_things; m++)
    {
      if (meets[m] == 0U)
      {
        orow[m] = INFINITY;
        continue;
      }
      const size_t    ao = (size_t)m * 4U;
      const wy_box_t  box = {centres[((size_t)m * 2U) + 0U], centres[((size_t)m * 2U) + 1U],
                             axes[ao + 0U], axes[ao + 1U], axes[ao + 2U], axes[ao + 3U],
                             half[((size_t)m * 2U) + 0U], half[((size_t)m * 2U) + 1U]};
      const double   *tw = &toward[(size_t)m * (size_t)k_dirs];
      const double    mine = wy_gap_mine(&box, nd0, nd1, at_dot_d, tw, k_dirs);
      const double    theirs = wy_gap_theirs(&box, &pose, tw, k_dirs, two_pi, step_rad, cos_pi_k);
      orow[m] = lm_nan(mine) ? mine : (lm_nan(theirs) ? theirs : ((mine >= theirs) ? mine : theirs));
    }
  }
  return fits ? 0 : -1;
}
