/** raster_inst.c - SIMD C11 2D instrument kernels for cross_section (16x Super-RGSS + L2). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_rook.h"

/* Where a magnet sits in its pitch: the gap between two a tenth either side (shutter.MAGNET_FROM, MAGNET_TO). */
#define RI_MAGNET_FROM 0.1
#define RI_MAGNET_TO 0.9
/* What a sample falls on (cross_section.py _FIXED, _TOOTH, _MAGNET): a line of the stator's, its class known; a tooth or a
 * slot; the magnets' ring. */
#define RI_FIXED  0
#define RI_TOOTH  1
#define RI_MAGNET 2
/* The classes the votes are cast for (cross_frame.py): the bore's line and the yoke's, the first of the three phases'
 * teeth, the magnets' two poles, the can's line; how many there are. */
#define RI_BORE       1
#define RI_YOKE       2
#define RI_PHASE_FROM 3
#define RI_PHASES     3
#define RI_SOUTH      6
#define RI_NORTH      7
#define RI_CAN        8
#define RI_CLASSES    9

extern void rs_l2_cell(const uint8_t cov[8], int *out_bits, int *out_alpha);

/* The library's entries, as tools.cores.raster_draw calls them. */
int  rs_csec_seat(int width, int height, const double *restrict g11, int8_t *restrict out_kind,
                  double *restrict out_a, double *restrict out_b, int32_t *restrict out_x,
                  int32_t *restrict out_y);
void rs_csec_body(int n_dots, const int8_t *restrict kind, const double *restrict a,
                  const double *restrict b, const int32_t *restrict xs, const int32_t *restrict ys,
                  int width, int height, const double *restrict pars8, int slots, int poles,
                  int coast, uint8_t *restrict north_grid, int32_t *restrict north_idx,
                  uint8_t *restrict north_cov, uint8_t *restrict cell_cov,
                  int32_t *restrict cell_own, uint8_t *restrict track_cov,
                  int32_t *restrict tally9, int32_t *restrict out_dots,
                  int32_t *restrict out_owner, int32_t *restrict out_alpha);

static inline int8_t ri_seat_pick(double radius, double phi, const double *restrict g11,
                                  double *restrict ah, double *restrict bh)
{
  const double can = g11[3];
  const double mag_out = g11[4];
  const double mag_in = g11[5];
  const double tooth_out = g11[6];
  const double tooth_in = g11[7];
  const double bore = g11[8];
  const double can_in = g11[9];
  const double line = g11[10];
  int8_t       kh = -1;
  *ah = 0.0;
  *bh = 0.0;
  if (fabs(radius - bore) <= line)
  {
    kh = 0;
    *ah = 1.0;
    *bh = 1.0;
  }
  else if (fabs(radius - tooth_in) <= line)
  {
    kh = 0;
    *ah = 2.0;
    *bh = 1.0;
  }
  else if ((radius <= tooth_out) && (tooth_in <= radius))
  {
    kh = 1;
    *ah = radius;
    *bh = phi;
  }
  else if ((mag_in <= radius) && (radius <= mag_out))
  {
    kh = 2;
    *ah = radius;
    *bh = phi;
  }
  else if ((fabs(radius - can) <= line) || (fabs(radius - can_in) <= line))
  {
    kh = 0;
    *ah = 8.0;
    *bh = 1.0;
  }
  else
  {
    /* Sample outside every cross-section ring. */
  }
  return kh;
}

static int ri_seat_dot(int x, int y, const double *restrict g11, int8_t k16[16], double a16[16],
                       double b16[16])
{
  const double cx = g11[0];
  const double cy = g11[1];
  const double stretch = g11[2];
  int          cnt = 0;
  for (int s = 0; s < 16; s++)
  {
    const double dx = ((double)x + ri_rook_x(s)) - cx;
    const double dy = ((cy - (double)y) - ri_rook_y(s)) * stretch;
    const double radius = hypot(dx, dy);
    const double phi = atan2(dy, dx);
    double       ah = 0.0;
    double       bh = 0.0;
    const int8_t kh = ri_seat_pick(radius, phi, g11, &ah, &bh);
    if (kh >= 0)
    {
      k16[cnt] = kh;
      a16[cnt] = ah;
      b16[cnt] = bh;
      cnt++;
    }
  }
  return cnt;
}

static void ri_seat_store(int m, int x, int y, int cnt, const int8_t k16[16], const double a16[16],
                          const double b16[16], int8_t *restrict out_kind, double *restrict out_a,
                          double *restrict out_b, int32_t *restrict out_x, int32_t *restrict out_y)
{
  const size_t off = (size_t)m * 16u;
  for (int j = 0; j < cnt; j++)
  {
    out_kind[off + (size_t)j] = k16[j];
    out_a[off + (size_t)j] = a16[j];
    out_b[off + (size_t)j] = b16[j];
  }
  for (int j = cnt; j < 16; j++)
  {
    out_kind[off + (size_t)j] = -1;
    out_a[off + (size_t)j] = 0.0;
    out_b[off + (size_t)j] = 0.0;
  }
  out_x[m] = (int32_t)x;
  out_y[m] = (int32_t)y;
}

/** Build `cross_section._seat_arrayed` 16x sample tables in C, returning `n_dots`. */
int rs_csec_seat(int width, int height, const double *restrict g11, int8_t *restrict out_kind,
                 double *restrict out_a, double *restrict out_b, int32_t *restrict out_x,
                 int32_t *restrict out_y)
{
  /* A dot is counted and placed in an `int`: a frame of more dots than one counts is refused,
   * its sides widened before they are multiplied. */
  const bool fits = (width > 0) && (height > 0)
                    && ((((int64_t)width * 2) * ((int64_t)height * 4)) <= (int64_t)INT32_MAX);
  const int  dot_h = fits ? (height * 4) : 0;
  const int  dot_w = fits ? (width * 2) : 0;
  int        m = 0;
  for (int y = 0; y < dot_h; y++)
  {
    for (int x = 0; x < dot_w; x++)
    {
      int8_t    k16[16];
      double    a16[16];
      double    b16[16];
      const int cnt = ri_seat_dot(x, y, g11, k16, a16, b16);
      if (cnt > 0)
      {
        ri_seat_store(m, x, y, cnt, k16, a16, b16, out_kind, out_a, out_b, out_x, out_y);
        m++;
      }
    }
  }
  return m;
}

static inline double ri_exposed(double place, double blur, int pole)
{
  const double width = RI_MAGNET_TO - RI_MAGNET_FROM;
  double       exposed = 0.0;
  if (fabs(blur) < 1e-9)
  {
    const double x = place - (double)pole;
    const double at = x - (2.0 * floor(x / 2.0));
    exposed = ((RI_MAGNET_FROM <= at) && (at < RI_MAGNET_TO)) ? 1.0 : 0.0;
  }
  else
  {
    const double x1 = (place + blur) - (double)pole;
    const double k1 = floor(x1 / 2.0);
    double       c1 = (x1 - (2.0 * k1)) - RI_MAGNET_FROM;
    c1 = (c1 < 0.0) ? 0.0 : ((c1 > width) ? width : c1);
    const double x0 = place - (double)pole;
    const double k0 = floor(x0 / 2.0);
    double       c0 = (x0 - (2.0 * k0)) - RI_MAGNET_FROM;
    c0 = (c0 < 0.0) ? 0.0 : ((c0 > width) ? width : c0);
    exposed = (((k1 * width) + c1) - ((k0 * width) + c0)) / blur;
  }
  return exposed;
}

/* The phase of the tooth a sample lies on, -1 where it lies on none or the drive coasts. */
static inline int ri_tooth_at(double bj, double tau, double slot_step, int coast, double tooth_in, double aj,
                              double tooth_out)
{
  int cj = -1;
  const double place = ri_mod_pos(bj, tau) / slot_step;
  const double whole = floor(place);

  if ((isfinite(place) != 0) && (coast == 0) && (tooth_in <= aj) && (aj <= tooth_out) && !((place - whole) > 0.5))
  {
    const int phase = ((int)whole) % RI_PHASES;
    cj = RI_PHASE_FROM + ((phase < 0) ? (phase + RI_PHASES) : phase);
  }
  return cj;
}

/* The pole a sample lies on, blurred by the turn: north past the dither, south on the magnets' own line, else -1. */
static inline int ri_magnet_at(double bj, double rotor, double tau, double pole_step, double blur, double thresh,
                               double aj, double mag_mid, double line)
{
  int cj = -1;
  const double place = ri_mod_pos(bj - rotor, tau) / pole_step;
  if (isfinite(place) != 0)
  {
    const bool is_n = ri_exposed(place, blur, 0) > thresh;
    const bool is_s = (fabs(aj - mag_mid) <= line) && (ri_exposed(place, blur, 1) > thresh);
    cj = is_n ? RI_NORTH : (is_s ? RI_SOUTH : cj);
  }
  return cj;
}

static inline int ri_vote_sample(int kj, double aj, double bj, const double *restrict pars8,
                                 double thresh, double slot_step, double pole_step,
                                 double mag_mid, int coast)
{
  const double tooth_in = pars8[0];
  const double tooth_out = pars8[1];
  const double line = pars8[4];
  const double rotor = pars8[5];
  const double blur = pars8[6];
  const double tau = pars8[7];
  int          cj = -1;
  if (kj == RI_FIXED)
  {
    cj = (int)aj;
  }
  else if (kj == RI_TOOTH)
  {
    cj = ri_tooth_at(bj, tau, slot_step, coast, tooth_in, aj, tooth_out);
  }
  else if (kj == RI_MAGNET)
  {
    cj = ri_magnet_at(bj, rotor, tau, pole_step, blur, thresh, aj, mag_mid, line);
  }
  else
  {
    /* Unused sample kind keeps -1. */
  }
  return cj;
}

/** A dot's 16 samples' vote (`cross_section._body`): how many are of each class, and the winning owner (`-1` none). */
static int ri_vote(const int8_t *restrict kind, const double *restrict a, const double *restrict b,
                   const double *restrict pars8, double thresh, double slot_step, double pole_step,
                   double mag_mid, int coast, int *owner)
{
  int cnt[RI_CLASSES] = {0};
  for (int j = 0; j < 16; j++)
  {
    const int kj = (int)kind[j];
    if (kj < 0)
    {
      break;
    }
    const int cj = ri_vote_sample(kj, a[j], b[j], pars8, thresh, slot_step, pole_step, mag_mid, coast);
    if ((cj >= 0) && (cj < RI_CLASSES))
    {
      cnt[cj] += 1;
    }
  }
  int total = 0;
  int best = -1;
  int own = -1;
  for (int c = 0; c < RI_CLASSES; c++)
  {
    total += cnt[c];
    if ((cnt[c] > 0) && ((cnt[c] > best) || ((cnt[c] == best) && (c > own))))
    {
      best = cnt[c];
      own = c;
    }
  }
  *owner = own;
  return total;
}

static inline int ri_cell_owner(const int32_t *t9)
{
  int best_line = -1;
  int best_cnt = -1;
  int best_c = -1;
  for (int c = 0; c < RI_CLASSES; c++)
  {
    if (t9[c] <= 0)
    {
      continue;
    }
    const int is_line = ((c == RI_BORE) || (c == RI_YOKE) || (c == RI_CAN)) ? 1 : 0;
    if ((is_line > best_line) || ((is_line == best_line)
                                  && ((t9[c] > best_cnt) || ((t9[c] == best_cnt) && (c > best_c)))))
    {
      best_line = is_line;
      best_cnt = (int)t9[c];
      best_c = c;
    }
  }
  return best_c;
}

/* A lit cell laid: its dots, its cover and the owner most of them are. */
static void ri_cell_lit(int32_t *restrict out_dots, int cell, int bits, int32_t *restrict out_alpha, int alpha,
                        int32_t *restrict tally9, int32_t own8[8], int32_t *restrict out_owner)
{
  static const uint8_t RI_BFLAT[8] = {0x01u, 0x02u, 0x04u, 0x40u, 0x08u, 0x10u, 0x20u, 0x80u};
  out_dots[cell] = bits;
  out_alpha[cell] = alpha;
  int32_t *t9 = &tally9[(size_t)cell * 9u];
  for (int k = 0; k < 8; k++)
  {
    if (((bits & (int)RI_BFLAT[k]) != 0) && (own8[k] >= 0))
    {
      t9[own8[k]] += 1;
    }
  }
  out_owner[cell] = (int32_t)ri_cell_owner(t9);
}

/** Cell `cell`'s L2 Braille (rs_l2_cell): area dots if present, else track dots; owner set if lit. */
static void ri_cell(int cell, const uint8_t *restrict cell_cov, const int32_t *restrict cell_own,
                    const uint8_t *restrict track_cov, int32_t *restrict tally9,
                    int32_t *restrict out_dots, int32_t *restrict out_owner,
                    int32_t *restrict out_alpha)
{
  uint8_t              cov8[8];
  int32_t              own8[8];
  bool                 has_area = false;
  for (int k = 0; k < 8; k++)
  {
    const size_t slot = ((size_t)cell * 8u) + (size_t)k;
    cov8[k] = cell_cov[slot];
    own8[k] = cell_own[slot];
    if ((cov8[k] > 0u) && (own8[k] >= RI_PHASE_FROM) && (own8[k] <= RI_NORTH))
    {
      has_area = true;
    }
  }
  for (int k = 0; !has_area && (k < 8); k++)
  {
    const size_t slot = ((size_t)cell * 8u) + (size_t)k;
    if ((cov8[k] == 0u) && (track_cov[slot] > 0u))
    {
      cov8[k] = track_cov[slot];
      own8[k] = 0;
    }
  }
  int bits = 0;
  int alpha = 0;
  rs_l2_cell(cov8, &bits, &alpha);
  if (bits != 0)
  {
    ri_cell_lit(out_dots, cell, bits, out_alpha, alpha, tally9, own8, out_owner);
  }
}

/* A dot's cover into its cell's slot: the track's own, else the owner's. */
static void ri_slot_laid(int x, int y, int row, int width, int col, int owner, uint8_t *restrict track_cov, uint8_t tc,
                         uint8_t *restrict cell_cov, int32_t *restrict cell_own)
{
  const uint32_t x_bit = (uint32_t)x & 1u;
  const uint32_t y_bit = (uint32_t)y & 3u;
  const int      sub = ((int)x_bit * 4) + (int)y_bit;
  const int slot = (((row * width) + col) * 8) + sub;
  if (owner == 0)
  {
    track_cov[slot] = tc;
  }
  else
  {
    cell_cov[slot] = tc;
    cell_own[slot] = owner;
  }
}

/* A dot's cover laid where its cell is on the screen. */
static void ri_vote_laid(int x, int y, int height, int width, int owner, uint8_t *restrict track_cov, uint8_t tc,
                         uint8_t *restrict cell_cov, int32_t *restrict cell_own)
{
  const int col = x / 2;
  const int row = y / 4;
  if ((row >= 0) && (row < height) && (col >= 0) && (col < width))
  {
    ri_slot_laid(x, y, row, width, col, owner, track_cov, tc, cell_cov, cell_own);
  }
}

/* A dot of the north pole kept for its rim: its cover, and its place on the grid where most of it is lit. */
static int ri_north_kept(int total, int x, int dot_w, int y, int dot_h, uint8_t *restrict north_grid,
                         int32_t *restrict north_idx, int i, uint8_t *restrict north_cov, uint8_t tc, int n_north_was)
{
  int n_north = n_north_was;

  if ((total >= 8) && ((uint32_t)x < (uint32_t)dot_w) && ((uint32_t)y < (uint32_t)dot_h))
  {
    north_grid[(y * dot_w) + x] = 1u;
  }
  north_idx[n_north] = i;
  north_cov[n_north] = tc;
  n_north++;
  return n_north;
}

static int ri_body_votes(int n_dots, const int8_t *restrict kind, const double *restrict a,
                         const double *restrict b, const int32_t *restrict xs,
                         const int32_t *restrict ys, int width, int height,
                         const double *restrict pars8, double slot_step, double pole_step,
                         double mag_mid, int coast, uint8_t *restrict north_grid,
                         int32_t *restrict north_idx, uint8_t *restrict north_cov,
                         uint8_t *restrict cell_cov, int32_t *restrict cell_own,
                         uint8_t *restrict track_cov)
{
  static const int RI_BAYER[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
  const int        dot_w = width * 2;
  const int        dot_h = height * 4;
  int              n_north = 0;
  for (int i = 0; i < n_dots; i++)
  {
    const size_t base = (size_t)i * 16u;
    const int    x = (int)xs[i];
    const int    y = (int)ys[i];
    const uint32_t bidx_u = (((uint32_t)y & 3u) * 4u) + ((uint32_t)x & 3u);
    const int      bidx = (int)bidx_u;
    const double thresh = ((double)RI_BAYER[bidx] + 0.5) / 16.0;
    int          owner = -1;
    const int    total = ri_vote(&kind[base], &a[base], &b[base], pars8, thresh, slot_step, pole_step,
                                 mag_mid, coast, &owner);
    if ((owner < 0) || (total <= 0))
    {
      continue;
    }
    const uint8_t tc = (uint8_t)((total > 16) ? 16 : total);
    if (owner == RI_NORTH)
    {
      n_north = ri_north_kept(total, x, dot_w, y, dot_h, north_grid, north_idx, i, north_cov, tc, n_north);
    }
    else
    {
      ri_vote_laid(x, y, height, width, owner, track_cov, tc, cell_cov, cell_own);
    }
  }
  return n_north;
}

/* A dot on the north pole's rim laid where its cell is on the screen. */
static void ri_north_rim(int x, int y, int height, int width, uint8_t *restrict cell_cov,
                         const uint8_t *restrict north_cov, int k, int32_t *restrict cell_own)
{
  const int col = x / 2;
  const int row = y / 4;
  if ((row >= 0) && (row < height) && (col >= 0) && (col < width))
  {
    const uint32_t x_bit = (uint32_t)x & 1u;
    const uint32_t y_bit = (uint32_t)y & 3u;
    const int      sub = ((int)x_bit * 4) + (int)y_bit;
    const int slot = (((row * width) + col) * 8) + sub;
    cell_cov[slot] = north_cov[k];
    cell_own[slot] = 7;
  }
}

static void ri_body_north(int n_north, const int32_t *restrict north_idx,
                          const uint8_t *restrict north_cov, const int32_t *restrict xs,
                          const int32_t *restrict ys, int width, int height,
                          const uint8_t *restrict north_grid, uint8_t *restrict cell_cov,
                          int32_t *restrict cell_own)
{
  const int dot_w = width * 2;
  const int dot_h = height * 4;
  for (int k = 0; k < n_north; k++)
  {
    const int i = north_idx[k];
    const int x = (int)xs[i];
    const int y = (int)ys[i];
    if ((x <= 0) || ((x + 1) >= dot_w) || (y <= 0) || ((y + 1) >= dot_h)
        || (north_grid[((y * dot_w) + x) + 1] == 0u) || (north_grid[((y * dot_w) + x) - 1] == 0u)
        || (north_grid[((y + 1) * dot_w) + x] == 0u) || (north_grid[((y - 1) * dot_w) + x] == 0u))
    {
      ri_north_rim(x, y, height, width, cell_cov, north_cov, k, cell_own);
    }
  }
}

/** Run `cross_section._body` 16x vote reduction (`ri_vote`), hollow north outline, and L2 Braille (`ri_cell`) in C. */
void rs_csec_body(int n_dots, const int8_t *restrict kind, const double *restrict a,
                  const double *restrict b, const int32_t *restrict xs, const int32_t *restrict ys,
                  int width, int height, const double *restrict pars8, int slots, int poles,
                  int coast, uint8_t *restrict north_grid, int32_t *restrict north_idx,
                  uint8_t *restrict north_cov, uint8_t *restrict cell_cov,
                  int32_t *restrict cell_own, uint8_t *restrict track_cov,
                  int32_t *restrict tally9, int32_t *restrict out_dots,
                  int32_t *restrict out_owner, int32_t *restrict out_alpha)
{
  /* A cell's eight dots are placed in an `int`: a frame of more cells than an eighth of what one
   * counts is refused. */
  const bool valid = (width > 0) && (height > 0) && (slots > 0) && (poles > 0)
                     && (((int64_t)width * (int64_t)height) <= (int64_t)(INT32_MAX / 8))
                     && (pars8[7] > 0.0);
  if (valid)
  {
    const double slot_step = pars8[7] / (double)slots;
    const double pole_step = pars8[7] / (double)poles;
    const double mag_mid = (pars8[2] + pars8[3]) * 0.5;
    const int    dot_w = width * 2;
    const int    dot_h = height * 4;
    const int    ncells = width * height;
    (void)memset(north_grid, 0, (size_t)dot_w * (size_t)dot_h);
    (void)memset(cell_cov, 0, (size_t)ncells * 8u);
    (void)memset(track_cov, 0, (size_t)ncells * 8u);
    (void)memset(tally9, 0, (size_t)ncells * 9u * sizeof(int32_t));
    (void)memset(out_dots, 0, (size_t)ncells * sizeof(int32_t));
    for (int i = 0; i < (ncells * 8); i++)
    {
      cell_own[i] = -1;
    }
    for (int i = 0; i < ncells; i++)
    {
      out_owner[i] = -1;
      out_alpha[i] = 255;
    }
    const int n_north = ri_body_votes(n_dots, kind, a, b, xs, ys, width, height, pars8, slot_step,
                                      pole_step, mag_mid, coast, north_grid, north_idx, north_cov,
                                      cell_cov, cell_own, track_cov);
    ri_body_north(n_north, north_idx, north_cov, xs, ys, width, height, north_grid, cell_cov, cell_own);
    for (int cell = 0; cell < ncells; cell++)
    {
      ri_cell(cell, cell_cov, cell_own, track_cov, tally9, out_dots, out_owner, out_alpha);
    }
  }
}
