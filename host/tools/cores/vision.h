/** vision.h - Shared prototypes and persistent worker pool for host C11 vision kernels. */
#ifndef VISION_H
#define VISION_H

#include <stddef.h>
#include <stdint.h>

#define VS_MAX_D_STRIDE 128
#define VS_MAX_THREADS  8

typedef void (*vs_task_fn)(void *ctx, int32_t tid, int32_t nt);

static inline int32_t vs_clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* The bits set in `x`: known(the parallel sum of bits by twos, fours and bytes, the bytes' sum in the top one). */
static inline int32_t vs_popcount64(uint64_t x)
{
#if defined(__GNUC__) || defined(__clang__)
  return __builtin_popcountll(x);
#else
  x = x - ((x >> 1U) & 0x5555555555555555ULL);
  x = (x & 0x3333333333333333ULL) + ((x >> 2U) & 0x3333333333333333ULL);
  return (int32_t)((((x + (x >> 4U)) & 0x0F0F0F0F0F0F0F0FULL) * 0x0101010101010101ULL) >> 56U);
#endif
}

int32_t vs_threads_acquire(int32_t max_want);
void    vs_threads_release(int32_t nt);
void    vs_parallel(int32_t nt, vs_task_fn fn, void *ctx);

void vs_grey_u8(const uint8_t *restrict rgb, int64_t *restrict out, int32_t npix);
void vs_box_i64(const int64_t *restrict src, int64_t *restrict dst, int64_t *restrict hsum, int64_t *restrict vsum,
                int32_t height, int32_t width, int32_t rad);
int32_t vs_stereo_core(const int64_t *restrict gl, const int64_t *restrict gr, int32_t height, int32_t width,
                       int32_t d_count, int32_t d_stride, int32_t rx, int32_t ry, int64_t quantum, int32_t rad,
                       float p1, float p2, uint64_t *restrict census_buf, uint8_t *restrict cost_u8,
                       float *restrict total_hwd, float *restrict wave_buf, int64_t *restrict ring_buf,
                       int64_t *restrict vsum_buf, int64_t *restrict best_out, float *restrict tbest_out,
                       float *restrict second_out, int64_t *restrict seen_out, float *restrict c0_out,
                       float *restrict lo_out, float *restrict hi_out);
void vs_stereo_post(const int64_t *restrict gl, const int64_t *restrict best, const float *restrict tbest,
                    const float *restrict second, const int64_t *restrict seen, const float *restrict c0,
                    const float *restrict lo, const float *restrict hi, int32_t height, int32_t width,
                    int32_t d_count, int32_t rad, double texture, float unique_f, double edge_px,
                    int64_t *restrict box_a, int64_t *restrict box_b, int64_t *restrict box_c,
                    int64_t *restrict vsum_buf, double *restrict disp_out, uint8_t *restrict kept_out);
void vs_voxel_add(const double *restrict xyz, const float *restrict rgb, int32_t n_pts, const double *restrict eye,
                  int32_t nx, int32_t ny, int32_t nz, double ox, double floor_m, double oz, double voxel,
                  double ceil_m, double near_m, double far_m, double step_vox, double sd, double fvb,
                  int32_t hits_min, int32_t told_min, int32_t *restrict hits, int32_t *restrict told,
                  int32_t *restrict free_arr, double *restrict top, double *restrict moments, float *restrict colour,
                  double *restrict noise_sum, uint8_t *restrict occ_buf, int32_t *restrict pass_cnt,
                  int32_t *restrict counts_buf, int64_t *restrict out_flat);
double vs_voxel_noise(const double *restrict xyz, int32_t n_pts, const double *restrict eye, double fvb, int32_t nx,
                      int32_t ny, int32_t nz, double ox, double floor_m, double oz, double voxel,
                      const uint8_t *restrict top, int32_t hits_min, double mad, int32_t *restrict count_buf,
                      double *restrict sum_buf, double *restrict z_buf);
/* numpy's median of `v` (n > 0 of them), `v` left in another order: its middle, the mean of its two middles where n is
   even. */
double vs_noise_median(double *v, int32_t n);
/* Of a look's `kept` pixels into `out`, those on every `shape[4]`th row and column whose disparities round them lie on
   no one surface let go: their scatter about their own best plane, `shape[2]` rows and `shape[3]` columns round, past
   `told[1]` times all theirs' median. `shape` begins with the picture's height and width; `told[0]` the whole numbers a
   pixel of disparity is summed as, `grains` room for them, a picture, `room` for two. */
void vs_plane_kept(const uint8_t *restrict kept, const double *restrict disp, const int32_t *restrict shape,
                   const double *restrict told, int32_t *restrict grains, double *restrict room, uint8_t *restrict out);
/* A look's points `xyz` (`count` of them, x y z each) seen from `eye` into the relief's rings `heights` (`shape`: its
   cells along x and z, a ring's heights): each cell's heights this look, a ring's at most, written from `to` on over its
   oldest, `to` moved on. `told`: the grid's least x and z, a cell's edge, the heights taken between, the squares of the
   ranges taken between; `taken` a byte a cell, 0 as it comes and as it is left. */
void vs_relief_add(const double *restrict xyz, int64_t count, const double *restrict eye, const int32_t *restrict shape,
                   const double *restrict told, float *restrict heights, int64_t *restrict to, uint8_t *restrict taken);
/* Into `out`, a bin each, the height `told[7]` of the heights kept across a lane lie under, NaN where under `shape[6]`
   are kept: the bins `shape[4]` from the `shape[3]`th along the lane from (`told[0]`, `told[1]`) along (`told[2]`,
   `told[3]`), `shape[5]` cells either side; `shape` begins as `vs_relief_add`'s, `told[4]` and `told[5]` the grid's least
   x and z, `told[6]` a cell's edge. Returns 0, nothing told, where a bin's lane holds more than the room for it. */
int32_t vs_relief_along(const float *restrict heights, const int32_t *restrict shape, const double *restrict told,
                        double *restrict out);
int32_t vs_voxel_met(const uint8_t *restrict on, int32_t nx, int32_t ny, int32_t nz, const int32_t *restrict offs,
                     int32_t n_off, const double *restrict moments, const double *restrict noise, double ox, double oy,
                     double oz, double voxel, double meets, int32_t *restrict pos_of, int32_t *restrict at,
                     int32_t *restrict parent, int32_t *restrict counts, double *restrict lo, double *restrict hi,
                     double *restrict tol, int64_t *restrict coords_out, int32_t *restrict starts_out);
void    vs_voxel_reach(const uint8_t *restrict cells, int32_t j, int32_t nx, int32_t ny, int32_t nz,
                       const double *restrict moments, const double *restrict noise, double ox, double oy, double oz,
                       double voxel, double meets, uint8_t *restrict out);
void vs_warp_u8(const uint8_t *restrict src, const int32_t *restrict at4, const int32_t *restrict wt4,
                const uint8_t *restrict on_mask, int32_t height, int32_t width, int32_t bits, uint8_t *restrict dst);
void vs_epi_from_d(const double *restrict d_xyz, int32_t height, int32_t width, double f_px, int32_t bits, int32_t fine,
                   int64_t *restrict v_out, int64_t *restrict u_out, uint8_t *restrict on_out,
                   int32_t *restrict at4_out, int32_t *restrict wt4_out);
void vs_epi_kept(const uint8_t *restrict inner0, const uint8_t *restrict inner1, const double *restrict disp,
                 int32_t height, int32_t width, uint8_t *restrict out);
/* A surface's cells: the level their middle stands at (the median of `jj`); whether their floor box spans `span` cells
   both ways (`pts` (n, 2) their i and k); and the count of those ahead along `axis`, their rectangle's longer, where
   `carved_min` cells between them - in their hull `hull` of `m` corners - are seen free at `level` with none of theirs at
   or beside them - `order` and `pts` then laid those ahead first, each side in its order -, 0 where they stay whole.
   `occ` holds the box a cell round. */
int32_t vs_surface_level(const int64_t *restrict jj, int32_t n);
int32_t vs_surface_wide(const double *restrict pts, int32_t n, int32_t span);
int32_t vs_surface_split(int32_t *restrict order, double *restrict pts, int32_t n, const double *restrict axis,
                         const double *restrict hull, int32_t m, const int32_t *restrict free_arr,
                         const int32_t *restrict told, int32_t ny, int32_t nz, int32_t level, int32_t carved_min,
                         double *restrict along, double *restrict pts_buf, int32_t *restrict order_buf,
                         uint8_t *restrict occ);
int32_t vs_convex_f64(const double *restrict pts_in, int32_t n_pts, double *restrict work_xy, double *restrict out_xy);
int32_t vs_grid_cc(const uint8_t *restrict on_u8, const int64_t *restrict codes, int32_t ndim, int32_t d0, int32_t d1,
                   int32_t d2, const int32_t *restrict offs3, int32_t n_off, int32_t *restrict pos_buf,
                   int32_t *restrict parent_buf, int32_t *restrict aux_buf, int64_t *restrict coords_out,
                   int32_t *restrict label_out, int32_t *restrict starts_out);
/* A look's kept pixels on every `shape[2]`th row and column of its `shape[0]` x `shape[1]` picture, in row order
   (`sight_eyes._lattice_twin`): their rows, columns, disparities and colours, each array a lattice long. Returns their count. */
int32_t vs_lattice(const uint8_t *restrict kept, const double *restrict disp, const uint8_t *restrict rgb,
                   const int32_t *restrict shape, int64_t *restrict rows, int64_t *restrict cols,
                   double *restrict disp_out, uint8_t *restrict rgb_out);
/* Which voxels of a map are a top's (`tops.topped_twin`): `occ` (nx, ny, nz) the occupied, `moments` (.., 7) their
   points' count and sums, `free_arr` how often each was seen through, `shape` (nx, ny, nz), `lim` (how much higher
   a neighbour above stands over one, the spread a voxel's points lie level within); `top` the tops, `mean` and
   `grows` scratch a grid each. Returns the rounds they were grown. */
int32_t vs_topped(const uint8_t *restrict occ, const double *restrict moments, const int32_t *restrict free_arr,
                  const int32_t *restrict shape, const double *restrict lim, double *restrict mean,
                  uint8_t *restrict grows, uint8_t *restrict top);
/* A look's tiles matched (`squint._matched_twin`): each left window about (`rows`, `cols`) its mean off into `lw_out`
   (n, side, side), and into `best_out` the first of its greatest normalised correlations on the right picture about
   (`rows`, `right`), `reach` (side, rows either way, columns either way), rows before columns. */
void vs_squint_ncc(const double *restrict gl, const double *restrict gr, int32_t width, const int64_t *restrict rows,
                   const int64_t *restrict cols, const int64_t *restrict right, int32_t n, const int32_t *restrict reach,
                   double *restrict lw_out, int32_t *restrict best_out);
/* Windows `lw` followed on picture `g` from `yx` (n, 2) along `slope` (n, 2) by Lucas-Kanade (`squint._followed_twin`):
   `shape` (height, width, side), `lim` (the furthest row and column a window's pixel lies on, the stillness squared);
   `yx` where they end, `held` whether each holds, `start` (n, 2) scratch. Returns the steps taken. */
int32_t vs_squint_follow(const double *restrict g, const int32_t *restrict shape, const double *restrict lw,
                         const double *restrict slope, int32_t n, const double *restrict lim, double *restrict yx,
                         double *restrict start, uint8_t *restrict held);

#endif
