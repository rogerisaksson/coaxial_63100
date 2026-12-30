/** way_search.c - Bit-exact C11 wayfinding searches over the grid: 8-way A*, the nearest free cell, walked distance. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "way.h"
#include "wbc_libm_arc.h"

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
    const int32_t right_c = left_c + 1;
    const int32_t best_c = ((right_c < hlen)
                            && wy_heap_less(heap_f[right_c], heap_n[right_c], heap_f[left_c], heap_n[left_c]))
                           ? right_c : left_c;

    sifting = (left_c < hlen) && wy_heap_less(heap_f[best_c], heap_n[best_c], lf, ln);
    if (sifting)
    {
      heap_f[idx] = heap_f[best_c];
      heap_n[idx] = heap_n[best_c];
      idx = best_c;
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

/* A grid search's frontier: the binary heap's keys and cells, its length and its room. */
typedef struct
{
  double  *f;
  int32_t *n;
  int32_t  len;
  int32_t  cap;
} wy_heap_t;

/* `here`'s eight neighbours relaxed toward the goal (gi, gj), a diagonal only between two free cells: false where
 * the heap has no room for one. */
static bool wy_astar_relax(const double *cost, int32_t nx, int32_t nz, int32_t gi, int32_t gj, int32_t here,
                           double *spent, int32_t *came, wy_heap_t *heap)
{
  static const int32_t di[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static const int32_t dj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  const double         root2 = sqrt(2.0);
  const double         step_w[8] = {1.0, 1.0, 1.0, 1.0, root2, root2, root2, root2};
  const int32_t        hi = here / nz;
  const int32_t        hj = here % nz;
  const double         chere = cost[here];
  const double         shere = spent[here];
  const int32_t        dirs = ((chere >= 0.0) && (isinf(chere) == 0)) ? 8 : 0;
  bool                 room = true;

  for (int32_t dir = 0; dir < dirs; dir++)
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
    if (!(cand < spent[nxt]))
    {
      /* No shorter. */
    }
    else if (heap->len < heap->cap)
    {
      const int32_t to_i = ni - gi;
      const int32_t to_j = nj - gj;
      spent[nxt] = cand;
      came[nxt] = here;
      wy_heap_up(heap->f, heap->n, heap->len, cand + wbc_hypot((double)to_i, (double)to_j), nxt);
      heap->len++;
    }
    else
    {
      room = false;
      break;
    }
  }
  return room;
}

/* Whether cell (i, j) lies in a grid `nx` by `nz`. */
static inline bool wy_within(int32_t i, int32_t j, int32_t nx, int32_t nz)
{
  return (i >= 0) && (i < nx) && (j >= 0) && (j < nz);
}

/* The search itself, on cells laid anew: the path's length, 0 where there is none, -1 where the heap is full. */
static int32_t wy_astar_run(int32_t nx, int32_t nz, double *restrict spent, int32_t *restrict came, int32_t si,
                            int32_t sj, int32_t gi, int32_t gj, double *restrict heap_f, int32_t *restrict heap_n,
                            int32_t heap_cap, const double *restrict cost, int32_t *restrict out_path)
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
  wy_heap_t     heap = {heap_f, heap_n, 1, heap_cap};
  bool          searching = true;
  bool          reached = false;
  int32_t       found = 0;

  spent[start_n] = 0.0;
  heap_f[0] = wbc_hypot((double)off_i, (double)off_j);
  heap_n[0] = start_n;
  while (searching && (heap.len > 0))
  {
    const int32_t here = heap_n[0];
    heap.len--;
    if (heap.len > 0)
    {
      wy_heap_down(heap_f, heap_n, heap.len);
    }
    if (here == goal_n)
    {
      reached = true;
      break;
    }
    if (!wy_astar_relax(cost, nx, nz, gi, gj, here, spent, came, &heap))
    {
      found = -1;
      searching = false;
    }
  }
  if (reached)
  {
    found = wy_path(came, goal_n, ncells, nz, out_path);
  }
  return found;
}

int32_t wy_astar(const double *restrict cost, int32_t nx, int32_t nz, int32_t si, int32_t sj, int32_t gi, int32_t gj,
                 double *restrict spent, int32_t *restrict came, double *restrict heap_f, int32_t *restrict heap_n,
                 int32_t heap_cap, int32_t *restrict out_path)
{
  const bool bad = (nx <= 0) || (nz <= 0) || (((int64_t)nx * (int64_t)nz) > INT32_MAX) || (heap_cap < 1);
  int32_t    found = bad ? -1 : 0;

  if ((!bad) && wy_within(si, sj, nx, nz) && wy_within(gi, gj, nx, nz))
  {
    found = wy_astar_run(nx, nz, spent, came, si, sj, gi, gj, heap_f, heap_n, heap_cap, cost, out_path);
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
      const int64_t dj = (int64_t)j - (int64_t)cj;
      const int64_t d2 = di2 + (dj * dj);

      if ((blocked[row_o + (size_t)j] == 0U) && (d2 < best_d2))
      {
        best_d2 = d2;
        best_i = i;
        best_j = j;
      }
    }
  }
  out_ij[0] = best_i;
  out_ij[1] = best_j;
}

/* `here`'s eight free neighbours relaxed from its distance `shere`, `step_w` each direction's step: false where
 * the heap has no room for one. */
static bool wy_walk_relax(const uint8_t *blocked, int32_t nx, int32_t nz, int32_t here, double shere,
                          const double *step_w, double *out, wy_heap_t *heap)
{
  static const int32_t di[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  static const int32_t dj[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  const int32_t        hi = here / nz;
  const int32_t        hj = here % nz;
  bool                 room = true;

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
    if (!(cand < out[nxt]))
    {
      /* No shorter. */
    }
    else if (heap->len < heap->cap)
    {
      out[nxt] = cand;
      wy_heap_up(heap->f, heap->n, heap->len, cand, nxt);
      heap->len++;
    }
    else
    {
      room = false;
    }
  }
  return room;
}

/* The spreading itself, on cells laid anew: 0, -1 where the heap is full. */
static int32_t wy_walked_run(int32_t nx, int32_t nz, double *restrict out, int32_t si, int32_t sj,
                             double *restrict heap_f, int32_t *restrict heap_n, int32_t heap_cap, double d0,
                             const uint8_t *restrict blocked, const double step_w[8])
{
  const int32_t ncells = nx * nz;
  for (int32_t k = 0; k < ncells; k++)
  {
    out[k] = INFINITY;
  }
  const int32_t start_n = (si * nz) + sj;
  wy_heap_t     heap = {heap_f, heap_n, 1, heap_cap};
  bool          room = true;

  out[start_n] = d0;
  heap_f[0] = d0;
  heap_n[0] = start_n;
  while (room && (heap.len > 0))
  {
    const double  shere = heap_f[0];
    const int32_t here = heap_n[0];
    heap.len--;
    if (heap.len > 0)
    {
      wy_heap_down(heap_f, heap_n, heap.len);
    }
    if (!(shere > out[here]))
    {
      room = wy_walk_relax(blocked, nx, nz, here, shere, step_w, out, &heap);
    }
  }
  return room ? 0 : -1;
}

int32_t wy_walked(const uint8_t *restrict blocked, int32_t nx, int32_t nz, int32_t si, int32_t sj, double d0,
                  double w_card, double w_diag, double *restrict out, double *restrict heap_f, int32_t *restrict heap_n,
                  int32_t heap_cap)
{
  const double step_w[8] = {w_diag, w_card, w_diag, w_card, w_card, w_diag, w_card, w_diag};
  int32_t      walked = -1;

  if ((nx > 0) && (nz > 0) && (((int64_t)nx * (int64_t)nz) <= INT32_MAX) && (si >= 0) && (si < nx) && (sj >= 0)
      && (sj < nz) && (heap_cap >= 1))
  {
    walked = wy_walked_run(nx, nz, out, si, sj, heap_f, heap_n, heap_cap, d0, blocked, step_w);
  }
  return walked;
}
