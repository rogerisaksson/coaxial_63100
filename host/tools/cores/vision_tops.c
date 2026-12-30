/** vision_tops.c - C11 tops kernel: which of a map's occupied voxels are a top's, grown through their level
    neighbours. `machine.eyes.tops.topped_twin` is its bit-exact oracle. */
#include "vision.h"

#include <math.h>
#include <stddef.h>

/* A voxel's moments: its points' count, then their sums; the sum of their heights and of those squared among them. */
#define VS_TOP_MOMENTS 7U
#define VS_TOP_Y       5U
#define VS_TOP_YY      6U

/* The grid: its counts along x, y and z, a layer's and a column's strides. */
typedef struct
{
  size_t nx;
  size_t ny;
  size_t nz;
} vs_top_grid_t;

/* Each voxel's points' mean height into `mean`, `stood` cleared. */
static void vs_top_means(const double *restrict moments, size_t cells, double *restrict mean, uint8_t *restrict stood)
{
  for (size_t c = 0U; c < cells; c++)
  {
    const double count = moments[c * VS_TOP_MOMENTS];
    mean[c] = moments[(c * VS_TOP_MOMENTS) + VS_TOP_Y] / ((count > 1.0) ? count : 1.0);
    stood[c] = 0U;
  }
}

/* The row beside, by its cells: the cell before, the one straight above, the cell after. */
#define VS_TOP_LAST     0U
#define VS_TOP_STRAIGHT 1U
#define VS_TOP_NEXT     2U

/* Row (i, j) of `stood` told of the row a layer up and (di, dk) aside: a voxel occupied there stands over one here
 * where it is the one straight above, holds no points, or holds them more than `half` higher. */
static void vs_top_over(const vs_top_grid_t *g, const uint8_t *restrict occ, const double *restrict moments,
                        const double *restrict mean, const size_t at[4], double half, uint8_t *restrict stood)
{
  const size_t   here = ((at[0] * g->ny) + at[1]) * g->nz;
  const size_t   there = (((at[2] * g->ny) + at[1] + 1U) * g->nz) + at[3];
  const size_t   first = (at[3] == VS_TOP_LAST) ? 1U : 0U;
  const size_t   last = g->nz - ((at[3] == VS_TOP_NEXT) ? 1U : 0U);
  const uint32_t straight = ((at[2] == at[0]) && (at[3] == VS_TOP_STRAIGHT)) ? 1U : 0U;
  for (size_t k = first; k < last; k++)
  {
    const size_t   d = (there + k) - 1U;
    const uint32_t bare = (moments[d * VS_TOP_MOMENTS] == 0.0) ? 1U : 0U;
    const uint32_t high = ((mean[d] - mean[here + k]) > half) ? 1U : 0U;
    const uint32_t over = (uint32_t)stood[here + k] | ((uint32_t)occ[d] & (straight | bare | high));
    stood[here + k] = (uint8_t)over;
  }
}

/* `stood` told of every voxel's nine neighbours a layer up. */
static void vs_top_stood(const vs_top_grid_t *g, const uint8_t *restrict occ, const double *restrict moments,
                         const double *restrict mean, double half, uint8_t *restrict stood)
{
  for (size_t i = 0U; i < g->nx; i++)
  {
    const size_t lo = (i > 0U) ? (i - 1U) : i;
    const size_t hi = ((i + 1U) < g->nx) ? (i + 1U) : i;
    for (size_t j = 0U; (j + 1U) < g->ny; j++)
    {
      for (size_t beside = lo; beside <= hi; beside++)
      {
        for (size_t dk = 0U; dk < 3U; dk++)
        {
          const size_t at[4] = {i, j, beside, dk};
          vs_top_over(g, occ, moments, mean, at, half, stood);
        }
      }
    }
  }
}

/* Layer `j` of the tops (`top`, over `stood` laid there) and of what they grow through (`grows`): a top is occupied,
 * seen through above and stood over by none; it grows through an occupied voxel seen through above with nothing
 * straight over it whose points lie within `level` of their mean height. */
static void vs_top_layer(const vs_top_grid_t *g, const uint8_t *restrict occ, const double *restrict moments,
                         const int32_t *restrict free_arr, const double *restrict mean, const double *restrict lim,
                         size_t j, uint8_t *restrict top, uint8_t *restrict grows)
{
  const size_t   up = ((j + 1U) < g->ny) ? g->nz : 0U;
  const uint32_t under = ((j + 1U) < g->ny) ? 1U : 0U;
  for (size_t i = 0U; i < g->nx; i++)
  {
    const size_t row = ((i * g->ny) + j) * g->nz;
    for (size_t k = 0U; k < g->nz; k++)
    {
      const size_t   c = row + k;
      const double   count = moments[c * VS_TOP_MOMENTS];
      const double   many = (count > 1.0) ? count : 1.0;
      const double   spread = (moments[(c * VS_TOP_MOMENTS) + VS_TOP_YY] / many) - (mean[c] * mean[c]);
      const double   sd = sqrt((spread > 0.0) ? spread : 0.0);
      const uint32_t above = under & ((free_arr[c + up] > 0) ? 1U : 0U);
      const uint32_t capped = under & (uint32_t)occ[c + up];
      const uint32_t flat = ((count > 0.0) ? 1U : 0U) & ((sd < lim[1]) ? 1U : 0U);
      const uint32_t is_top = (uint32_t)occ[c] & (1U - (uint32_t)top[c]) & above;
      const uint32_t through = (uint32_t)occ[c] & (1U - is_top) & (1U - capped) & above & flat;
      top[c] = (uint8_t)is_top;
      grows[c] = (uint8_t)through;
    }
  }
}

/* Row `row` of the tops grown once through `grows` to its four neighbours in its layer, the rows beside it `back`
 * and `on` cells off: whether any was added. */
static uint32_t vs_top_row(const uint8_t *restrict grows, size_t row, size_t nz, size_t back, size_t on, uint8_t *restrict top)
{
  uint32_t added = 0U;
  for (size_t k = 0U; k < nz; k++)
  {
    const size_t   c = row + k;
    const size_t   left = c - ((k > 0U) ? 1U : 0U);
    const size_t   right = c + (((k + 1U) < nz) ? 1U : 0U);
    const uint32_t by = (uint32_t)top[c - back] | (uint32_t)top[c + on] | (uint32_t)top[left] | (uint32_t)top[right];
    const uint32_t more = (uint32_t)top[c] | ((uint32_t)grows[c] & by);
    added |= more ^ (uint32_t)top[c];
    top[c] = (uint8_t)more;
  }
  return added;
}

/* The tops grown once through `grows` in every layer: whether any was added. */
static uint32_t vs_top_grown(const vs_top_grid_t *g, const uint8_t *restrict grows, uint8_t *restrict top)
{
  const size_t layer = g->ny * g->nz;
  uint32_t     added = 0U;
  for (size_t i = 0U; i < g->nx; i++)
  {
    const size_t back = (i > 0U) ? layer : 0U;
    const size_t on = ((i + 1U) < g->nx) ? layer : 0U;
    for (size_t j = 0U; j < g->ny; j++)
    {
      added |= vs_top_row(grows, ((i * g->ny) + j) * g->nz, g->nz, back, on, top);
    }
  }
  return added;
}

int32_t vs_topped(const uint8_t *restrict occ, const double *restrict moments, const int32_t *restrict free_arr,
                  const int32_t *restrict shape, const double *restrict lim, double *restrict mean,
                  uint8_t *restrict grows, uint8_t *restrict top)
{
  const vs_top_grid_t g = {(size_t)shape[0], (size_t)shape[1], (size_t)shape[2]};
  int32_t             rounds = 0;
  uint32_t            added = 1U;
  vs_top_means(moments, g.nx * g.ny * g.nz, mean, top);
  vs_top_stood(&g, occ, moments, mean, lim[0], top);
  for (size_t j = 0U; j < g.ny; j++)
  {
    vs_top_layer(&g, occ, moments, free_arr, mean, lim, j, top, grows);
  }
  while (added != 0U)
  {
    added = vs_top_grown(&g, grows, top);
    rounds++;
  }
  return rounds;
}
