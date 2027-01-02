/** vision_voxel.c - C11 voxel raycast/scatter kernel: a cloud carved along its rays and laid into the grid with its
    depth noise; a look's disparity noise told on the grid's tops; a bridged surface's cells split round the free space
    seen between them; a look's kept pixels gathered off its lattice. */
#include "vision.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

/* The voxel grid: its origin, a voxel's edge and its counts along x, y and z. */
typedef struct
{
  double ox;
  double floor_m;
  double oz;
  double voxel;
  double fnx;
  double fny;
  double fnz;
  size_t ny;
  size_t nz;
} vs_vox_t;

/* Whether (x, y, z) lies in the grid, `f` then its voxel's flat index. */
static inline bool vs_vox_at(const vs_vox_t *g, double x, double y, double z, size_t *f)
{
  const double fx = (x - g->ox) / g->voxel;
  const double fy = (y - g->floor_m) / g->voxel;
  const double fz = (z - g->oz) / g->voxel;
  const bool   inside = ((fx >= 0.0) && (fx < g->fnx) && (fy >= 0.0) && (fy < g->fny) && (fz >= 0.0) && (fz < g->fnz));
  if (inside)
  {
    *f = ((((size_t)fx * g->ny) + (size_t)fy) * g->nz) + (size_t)fz;
  }
  return inside;
}

/* A ray's step at `p`: the voxel there counted where it is free, at or under its top and not the one `prev_f` just passed;
 * whether it is occupied, where the ray stops. */
static inline bool vs_vox_passed(const vs_vox_t *g, const double p[3], const uint8_t *occ_buf, const double *top,
                                 int64_t *prev_f, int32_t *pass_cnt)
{
  size_t     f = 0U;
  const bool in = vs_vox_at(g, p[0], p[1], p[2], &f);
  const bool stopped = in && (occ_buf[f] != 0U);

  if (in && !stopped && ((int64_t)f != *prev_f) && ((p[1] <= top[f]) || !isfinite(top[f])))
  {
    pass_cnt[f] += 1;
  }
  *prev_f = stopped ? *prev_f : (in ? (int64_t)f : -1);
  return stopped;
}

/* A ray from the eye `e` along `d` to a point `away` off walked in steps of `step_m` up to a voxel short of the
 * point or the first occupied voxel: each free voxel the ray passes at or under its top counted once. */
static void vs_vox_ray(const vs_vox_t *g, const double e[3], const double d[3], double away, double step_m,
                       const uint8_t *occ_buf, const double *top, int32_t *pass_cnt)
{
  const double last = away - g->voxel;
  const double reach = (away > 1e-6) ? away : 1e-6;
  int64_t      prev_f = -1;

  for (int64_t s = 0; s < 1000000LL; s++)
  {
    const double t = (double)s * step_m;
    bool         stopped = !(t < last);
    if (!stopped)
    {
      const double sc = t / reach;
      const double p[3] = {e[0] + (d[0] * sc), e[1] + (d[1] * sc), e[2] + (d[2] * sc)};
      stopped = vs_vox_passed(g, p, occ_buf, top, &prev_f, pass_cnt);
    }
    if (stopped)
    {
      break;
    }
  }
}

/* A point `q` of colour `c` laid into its voxel: its hit, its top, its moments, its colour and its depth noise's
 * variances along x and z - its range's noise, `k` (a look's disparity noise over fv B) its range r squared, along its
 * ray off the eye `e` (noise.spread's) -; the voxel's flat index, -1 outside the grid. */
static int64_t vs_vox_hit(const vs_vox_t *g, const double q[3], const float c[3], const double e[3], double k,
                          int32_t *hits, int32_t *counts_buf, double *top, double *moments, float *colour,
                          double *noise_sum)
{
  size_t  f = 0U;
  int64_t flat = -1;

  if (vs_vox_at(g, q[0], q[1], q[2], &f))
  {
    const double d[3] = {q[0] - e[0], q[1] - e[1], q[2] - e[2]};
    const double kr = k * sqrt(((d[0] * d[0]) + (d[1] * d[1])) + (d[2] * d[2]));
    const double sx = kr * d[0];
    const double sz = kr * d[2];
    double      *ns = &noise_sum[f * 2U];
    ns[0] += sx * sx;
    ns[1] += sz * sz;
    flat = (int64_t)f;
    hits[f] += 1;
    counts_buf[f] += 1;
    top[f] = (q[1] > top[f]) ? q[1] : top[f];
    double *m = &moments[f * 7U];
    m[0] += 1.0;
    m[1] += q[0];
    m[2] += q[0] * q[0];
    m[3] += q[2];
    m[4] += q[2] * q[2];
    m[5] += q[1];
    m[6] += q[1] * q[1];
    float *col = &colour[f * 3U];
    col[0] += c[0];
    col[1] += c[1];
    col[2] += c[2];
  }
  return flat;
}

/* The cloud's counts told: a voxel passed at least as often as hit one more time free, one hit `hits_min` times
 * one more time told, both counts at rest again. */
static void vs_vox_tally(size_t nvox, int32_t hits_min, int32_t *pass_cnt, int32_t *counts_buf, int32_t *free_arr,
                         int32_t *told)
{
  for (size_t f = 0U; f < nvox; f++)
  {
    const int32_t pc = pass_cnt[f];
    const int32_t hc = counts_buf[f];
    if (pc != 0)
    {
      free_arr[f] += (pc >= hc) ? 1 : 0;
      pass_cnt[f] = 0;
    }
    if (hc != 0)
    {
      told[f] += (hc >= hits_min) ? 1 : 0;
      counts_buf[f] = 0;
    }
  }
}

/* The ray to point `q` of the cloud sent through its voxels (`vs_vox_ray`): 0, or -1 where the point lies nowhere, below
 * `band` or over it, or nearer the eye `e` than the band reaches or farther: `band` floor, ceiling, near, far. */
static int64_t vs_vox_sent(const vs_vox_t *g, const double e[3], const double *q, const double band[4], double step_m,
                           const uint8_t *occ_buf, const double *top, int32_t *pass_cnt)
{
  const double d[3] = {q[0] - e[0], q[1] - e[1], q[2] - e[2]};
  const double away = sqrt(((d[0] * d[0]) + (d[1] * d[1])) + (d[2] * d[2]));
  const bool   within = (isfinite(away) != 0) && (q[1] > band[0]) && (q[1] < band[1]) && (away > band[2]) && (away < band[3]);

  if (within)
  {
    vs_vox_ray(g, e, d, away, step_m, occ_buf, top, pass_cnt);
  }
  return within ? 0 : -1;
}

void vs_voxel_add(const double *restrict xyz, const float *restrict rgb, int32_t n_pts, const double *restrict eye,
                  int32_t nx, int32_t ny, int32_t nz, double ox, double floor_m, double oz, double voxel,
                  double ceil_m, double near_m, double far_m, double step_vox, double sd, double fvb,
                  int32_t hits_min, int32_t told_min, int32_t *restrict hits, int32_t *restrict told,
                  int32_t *restrict free_arr, double *restrict top, double *restrict moments, float *restrict colour,
                  double *restrict noise_sum, uint8_t *restrict occ_buf, int32_t *restrict pass_cnt,
                  int32_t *restrict counts_buf, int64_t *restrict out_flat)
{
  const bool     sized = (n_pts > 0) && (nx > 0) && (ny > 0) && (nz > 0) && (voxel > 0.0) && (step_vox > 0.0);
  const double   e[3] = {sized ? eye[0] : 0.0, sized ? eye[1] : 0.0, sized ? eye[2] : 0.0};
  const double   step_m = step_vox * voxel;
  const double   k = sd / fvb;
  const double   band[4] = {floor_m, ceil_m, near_m, far_m};
  const vs_vox_t g = {ox, floor_m, oz, voxel, (double)nx, (double)ny, (double)nz, (size_t)ny, (size_t)nz};
  /* none told where a step is none, or the eye or the grid stands nowhere */
  const bool     told_of = sized && (step_m > 0.0) && (isfinite(e[0] + e[1] + e[2] + ox + floor_m + oz) != 0);
  const size_t   nvox = told_of ? ((size_t)nx * (size_t)ny * (size_t)nz) : 0U;
  const int32_t  points = told_of ? n_pts : 0;

  for (size_t f = 0U; f < nvox; f++)
  {
    occ_buf[f] = ((told[f] >= told_min) && (told[f] > free_arr[f])) ? 1U : 0U;
  }
  for (int32_t p = 0; p < points; p++)
  {
    out_flat[p] = vs_vox_sent(&g, e, &xyz[(size_t)p * 3U], band, step_m, occ_buf, top, pass_cnt);
  }
  for (int32_t p = 0; p < points; p++)
  {
    if (out_flat[p] >= 0)
    {
      out_flat[p] = vs_vox_hit(&g, &xyz[(size_t)p * 3U], &rgb[(size_t)p * 3U], e, k, hits, counts_buf, top,
                               moments, colour, noise_sum);
    }
  }
  vs_vox_tally(nvox, hits_min, pass_cnt, counts_buf, free_arr, told);
}

/* Whether point `q` tells its look's noise (1U) or not (0U): in the grid, in a top's voxel (`top`), off the eye's height
 * `ey`; `*f` its voxel's flat index, 0 off the grid. */
static inline uint32_t vs_noise_on(const vs_vox_t *g, const double q[3], double ey, const uint8_t *top, size_t *f)
{
  size_t         at = 0U;
  const uint32_t inside = vs_vox_at(g, q[0], q[1], q[2], &at) ? 1U : 0U;
  *f = at;
  return inside & ((top[at] != 0U) ? 1U : 0U) & (((q[1] - ey) != 0.0) ? 1U : 0U);
}

/* Each point of `xyz` that tells the noise (vs_noise_on) counted into its voxel's `count_buf`, its height into its
 * `sum_buf`, in the points' order; the others add none (-0.0, which leaves a sum's bits as they were). */
static void vs_noise_count(const vs_vox_t *g, const double *xyz, int32_t n_pts, double ey, const uint8_t *top,
                           int32_t *count_buf, double *sum_buf)
{
  for (int32_t p = 0; p < n_pts; p++)
  {
    const double  *q = &xyz[(size_t)p * 3U];
    size_t         f = 0U;
    const uint32_t on = vs_noise_on(g, q, ey, top, &f);
    count_buf[f] += (int32_t)on;
    sum_buf[f] += (on != 0U) ? q[1] : -0.0;
  }
}

/* The voxels of the points of `xyz` (voxel 0 for those off the grid) put at rest again: every one `vs_noise_count`
 * counted into among them. */
static void vs_noise_rest(const vs_vox_t *g, const double *xyz, int32_t n_pts, int32_t *count_buf, double *sum_buf)
{
  for (int32_t p = 0; p < n_pts; p++)
  {
    const double *q = &xyz[(size_t)p * 3U];
    size_t        f = 0U;
    (void)vs_vox_at(g, q[0], q[1], q[2], &f);
    count_buf[f] = 0;
    sum_buf[f] = 0.0;
  }
}

/* Into `z_buf`, how far each telling point's height in a voxel of `hits_min` points or more lies off their mean, over
 * the lift a pixel of disparity gives it (r |dy| / fvb), times root n / (n - 1); how many. Each point's is laid where
 * the next is, kept where it tells - the others' denominators held off zero, their sizes laid over. */
static int32_t vs_noise_z(const vs_vox_t *g, const double *xyz, int32_t n_pts, const double e[3], double fvb,
                          const uint8_t *top, int32_t hits_min, const int32_t *count_buf, const double *sum_buf,
                          double *z_buf)
{
  const int32_t need = (hits_min > 2) ? hits_min : 2;
  int32_t       m = 0;

  for (int32_t p = 0; p < n_pts; p++)
  {
    const double  *q = &xyz[(size_t)p * 3U];
    size_t         f = 0U;
    const uint32_t keep = vs_noise_on(g, q, e[1], top, &f) & ((count_buf[f] >= need) ? 1U : 0U);
    const double   n = (keep != 0U) ? (double)count_buf[f] : 2.0;
    const double   d[3] = {q[0] - e[0], q[1] - e[1], q[2] - e[2]};
    const double   r = sqrt(((d[0] * d[0]) + (d[1] * d[1])) + (d[2] * d[2]));
    const double   lift = (keep != 0U) ? ((r * fabs(d[1])) / fvb) : 1.0;
    z_buf[m] = fabs(((q[1] - (sum_buf[f] / n)) / lift) * sqrt(n / (n - 1.0)));
    m += (int32_t)keep;
  }
  return m;
}

/* `v`'s (n of them) `k`th least, `v` ordered round it as Hoare's selection leaves it, its middle's value the pivot:
 * none before it more. Each scan is held to the range it selects in, `i` to `hi` and `j` to `lo`: what stops a scan
 * stands in that range already - the pivot's own element, or one a swap laid -, so the bound moves no result. Unbound,
 * a scan a compiler vectorises is read ahead of where it stops: GCC 16's two loads a pass of the scan downward, built
 * for AVX2 or AVX-512, lay across a 64-byte line, and the lower one read 32 bytes below `v` - an access violation where
 * no page stood under it. */
static double vs_noise_kth(double *v, int32_t n, int32_t k)
{
  int32_t lo = 0;
  int32_t hi = n - 1;

  while (lo < hi)
  {
    const double pivot = v[lo + ((hi - lo) / 2)];
    int32_t      i = lo;
    int32_t      j = hi;
    while (i <= j)
    {
      while ((i < hi) && (v[i] < pivot))
      {
        i++;
      }
      while ((j > lo) && (v[j] > pivot))
      {
        j--;
      }
      if (i <= j)
      {
        const double t = v[i];
        v[i] = v[j];
        v[j] = t;
        i++;
        j--;
      }
    }
    if (k <= j)
    {
      hi = j;
    }
    else if (k >= i)
    {
      lo = i;
    }
    else
    {
      lo = hi; /* between the two: the pivot's value, in place */
    }
  }
  return v[k];
}

double vs_noise_median(double *v, int32_t n)
{
  const int32_t k = n / 2;
  const double  hi = vs_noise_kth(v, n, k);
  double        lo = hi;

  if ((n % 2) == 0)
  {
    lo = v[0];
    for (int32_t p = 1; p < k; p++)
    {
      lo = (v[p] > lo) ? v[p] : lo;
    }
    lo = (lo + hi) / 2.0;
  }
  return lo;
}

double vs_voxel_noise(const double *restrict xyz, int32_t n_pts, const double *restrict eye, double fvb, int32_t nx,
                      int32_t ny, int32_t nz, double ox, double floor_m, double oz, double voxel,
                      const uint8_t *restrict top, int32_t hits_min, double mad, int32_t *restrict count_buf,
                      double *restrict sum_buf, double *restrict z_buf)
{
  double sd = 0.0;

  if ((n_pts > 0) && (nx > 0) && (ny > 0) && (nz > 0) && (voxel > 0.0))
  {
    const double   e[3] = {eye[0], eye[1], eye[2]};
    const vs_vox_t g = {ox, floor_m, oz, voxel, (double)nx, (double)ny, (double)nz, (size_t)ny, (size_t)nz};
    vs_noise_count(&g, xyz, n_pts, e[1], top, count_buf, sum_buf);
    const int32_t m = vs_noise_z(&g, xyz, n_pts, e, fvb, top, hits_min, count_buf, sum_buf, z_buf);
    vs_noise_rest(&g, xyz, n_pts, count_buf, sum_buf);
    sd = (m > 0) ? (mad * vs_noise_median(z_buf, m)) : 0.0;
  }
  return sd;
}

int32_t vs_surface_level(const int64_t *restrict jj, int32_t n)
{
  const int64_t rank_lo = ((int64_t)n - 1) / 2;
  const int64_t rank_hi = (int64_t)n / 2;
  int64_t       lo = jj[0];
  int64_t       hi = jj[0];
  int64_t       under_lo = 0;
  int64_t       under_hi = 0;
  for (int32_t e = 1; e < n; e++)
  {
    lo = (jj[e] < lo) ? jj[e] : lo;
    hi = (jj[e] > hi) ? jj[e] : hi;
  }
  /* Sorted, the middle two stand at ranks (n - 1) / 2 and n / 2: a level under one of them holds no more cells. */
  for (int64_t v = lo; v < hi; v++)
  {
    int64_t held = 0;
    for (int32_t e = 0; e < n; e++)
    {
      held += (jj[e] <= v) ? 1 : 0;
    }
    under_lo += (held <= rank_lo) ? 1 : 0;
    under_hi += (held <= rank_hi) ? 1 : 0;
  }
  return (int32_t)((((lo + under_lo) + lo) + under_hi) / 2);
}

int32_t vs_surface_wide(const double *restrict pts, int32_t n, int32_t span)
{
  double lo_i = pts[0];
  double hi_i = pts[0];
  double lo_k = pts[1];
  double hi_k = pts[1];
  for (int32_t e = 1; e < n; e++)
  {
    lo_i = fmin(lo_i, pts[(size_t)e * 2U]);
    hi_i = fmax(hi_i, pts[(size_t)e * 2U]);
    lo_k = fmin(lo_k, pts[((size_t)e * 2U) + 1U]);
    hi_k = fmax(hi_k, pts[((size_t)e * 2U) + 1U]);
  }
  return (((hi_i - lo_i) >= (double)span) && ((hi_k - lo_k) >= (double)span)) ? 1 : 0;
}

/* The cells' floor box `box` (lo_i, hi_i, lo_k, hi_k) and each's reach `along` the axis `axis` off their centre: how
   many reach on. */
static int32_t vs_surface_reach(const double *restrict pts, int32_t n, const double *restrict axis, double *restrict box,
                                double *restrict along)
{
  double  ctr[2];
  double  sum_i = 0.0;
  double  sum_k = 0.0;
  int32_t on = 0;
  box[0] = pts[0];
  box[1] = pts[0];
  box[2] = pts[1];
  box[3] = pts[1];
  for (int32_t e = 0; e < n; e++)
  {
    const double x = pts[(size_t)e * 2U];
    const double z = pts[((size_t)e * 2U) + 1U];
    sum_i += x;
    sum_k += z;
    box[0] = fmin(box[0], x);
    box[1] = fmax(box[1], x);
    box[2] = fmin(box[2], z);
    box[3] = fmax(box[3], z);
  }
  ctr[0] = sum_i / (double)n;
  ctr[1] = sum_k / (double)n;
  for (int32_t e = 0; e < n; e++)
  {
    const double dx = pts[(size_t)e * 2U] - ctr[0];
    const double dz = pts[((size_t)e * 2U) + 1U] - ctr[1];
    const double al = (dx * axis[0]) + (dz * axis[1]);
    along[e] = al;
    on += (al >= 0.0) ? 1 : 0;
  }
  return on;
}

/* 1 where cell (x, z) lies in the hull `hull` of `m` corners, counter-clockwise, or on its edge: whole numbers, exact. */
static uint32_t vs_hull_holds(const double *restrict hull, int32_t m, double x, double z)
{
  uint32_t in = 1U;
  for (int32_t e = 0; e < m; e++)
  {
    const size_t p = (size_t)e * 2U;
    const size_t q = (size_t)(((e + 1) < m) ? (e + 1) : 0) * 2U;
    const double turn = ((hull[q] - hull[p]) * (z - hull[p + 1U])) - ((hull[q + 1U] - hull[p + 1U]) * (x - hull[p]));
    in &= (turn >= 0.0) ? 1U : 0U;
  }
  return in;
}

/* The cells of the box seen free at `level` (`seen`, the level's first voxels), between the surface's own - in their
   hull `hull` of `m` corners -, with none of the surface's at them or beside them (`occ`, the box a cell round, `row`
   its stride). */
static int32_t vs_surface_carved(const double *restrict box, const double *restrict hull, int32_t m,
                                 const int32_t *restrict free_arr, const int32_t *restrict told, size_t ny, size_t nz,
                                 size_t level, const uint8_t *restrict occ)
{
  const size_t lo_i = (size_t)box[0];
  const size_t lo_k = (size_t)box[2];
  const size_t wide = ((size_t)box[1] - lo_i) + 1U;
  const size_t deep = ((size_t)box[3] - lo_k) + 1U;
  const size_t row = deep + 2U;
  uint32_t     carved = 0U;
  for (size_t gi = 0U; gi < wide; gi++)
  {
    const size_t at_i = lo_i + gi;
    for (size_t gk = 0U; gk < deep; gk++)
    {
      const size_t at_k = lo_k + gk;
      const size_t c = ((gi + 1U) * row) + (gk + 1U);
      const size_t f = (((at_i * ny) + level) * nz) + at_k;
      const uint32_t between = vs_hull_holds(hull, m, (double)at_i, (double)at_k);
      const uint32_t beside = (uint32_t)occ[c] | (uint32_t)occ[c - 1U] | (uint32_t)occ[c + 1U]
                              | (uint32_t)occ[c - row] | (uint32_t)occ[c + row];
      carved += between & (1U - beside) & ((free_arr[f] > told[f]) ? 1U : 0U);
    }
  }
  return (int32_t)carved;
}

int32_t vs_lattice(const uint8_t *restrict kept, const double *restrict disp, const uint8_t *restrict rgb,
                   const int32_t *restrict shape, int64_t *restrict rows, int64_t *restrict cols,
                   double *restrict disp_out, uint8_t *restrict rgb_out)
{
  const size_t width = (size_t)shape[1];
  const size_t every = (size_t)shape[2];
  size_t       n = 0U;
  for (size_t r = 0U; r < (size_t)shape[0]; r += every)
  {
    for (size_t c = 0U; c < width; c += every)
    {
      const size_t p = (r * width) + c;
      rows[n] = (int64_t)r;
      cols[n] = (int64_t)c;
      disp_out[n] = disp[p];
      rgb_out[n * 3U] = rgb[p * 3U];
      rgb_out[(n * 3U) + 1U] = rgb[(p * 3U) + 1U];
      rgb_out[(n * 3U) + 2U] = rgb[(p * 3U) + 2U];
      n += (kept[p] != 0U) ? 1U : 0U;
    }
  }
  return (int32_t)n;
}

/* `order` and `pts` laid those reaching on along a first (`on` of them), each side in its order. */
static void vs_surface_sided(int32_t *restrict order, double *restrict pts, int32_t n, int32_t on,
                             const double *restrict along, double *restrict pts_buf, int32_t *restrict order_buf)
{
  size_t front = 0U;
  size_t back = (size_t)on;
  for (int32_t e = 0; e < n; e++)
  {
    const size_t ahead = (along[e] >= 0.0) ? 1U : 0U;
    const size_t to = (ahead * front) + ((1U - ahead) * back);
    order_buf[to] = order[e];
    pts_buf[to * 2U] = pts[(size_t)e * 2U];
    pts_buf[(to * 2U) + 1U] = pts[((size_t)e * 2U) + 1U];
    front += ahead;
    back += 1U - ahead;
  }
  for (int32_t e = 0; e < n; e++)
  {
    order[e] = order_buf[e];
    pts[(size_t)e * 2U] = pts_buf[(size_t)e * 2U];
    pts[((size_t)e * 2U) + 1U] = pts_buf[((size_t)e * 2U) + 1U];
  }
}

int32_t vs_surface_split(int32_t *restrict order, double *restrict pts, int32_t n, const double *restrict axis,
                         const double *restrict hull, int32_t m, const int32_t *restrict free_arr,
                         const int32_t *restrict told, int32_t ny, int32_t nz, int32_t level, int32_t carved_min,
                         double *restrict along, double *restrict pts_buf, int32_t *restrict order_buf,
                         uint8_t *restrict occ)
{
  double        box[4];
  const int32_t on = vs_surface_reach(pts, n, axis, box, along);
  const size_t  lo_i = (size_t)box[0];
  const size_t  lo_k = (size_t)box[2];
  const size_t  row = ((size_t)box[3] - lo_k) + 3U;
  const size_t  cells = (((size_t)box[1] - lo_i) + 3U) * row;
  int32_t       mid = 0;
  for (size_t c = 0U; c < cells; c++)
  {
    occ[c] = 0U;
  }
  for (int32_t e = 0; e < n; e++)
  {
    const size_t at_i = ((size_t)pts[(size_t)e * 2U] - lo_i) + 1U;
    const size_t at_k = ((size_t)pts[((size_t)e * 2U) + 1U] - lo_k) + 1U;
    occ[(at_i * row) + at_k] = 1U;
  }
  if ((on > 0) && (on < n)
      && (vs_surface_carved(box, hull, m, free_arr, told, (size_t)ny, (size_t)nz, (size_t)level, occ) >= carved_min))
  {
    vs_surface_sided(order, pts, n, on, along, pts_buf, order_buf);
    mid = on;
  }
  return mid;
}
