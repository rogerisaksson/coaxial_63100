/** vision_voxel.c - C11 voxel raycast/scatter kernel: a cloud carved along its rays and laid into the grid. */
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

  if (in && !stopped)
  {
    const double tp = top[f];
    if (((int64_t)f != *prev_f) && ((p[1] <= tp) || !isfinite(tp)))
    {
      pass_cnt[f] += 1;
    }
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

/* A point `q` of colour `c` laid into its voxel: its hit, its top, its moments and its colour; the voxel's flat
 * index, -1 outside the grid. */
static int64_t vs_vox_hit(const vs_vox_t *g, const double q[3], const float c[3], int32_t *hits,
                          int32_t *counts_buf, double *top, double *moments, float *colour)
{
  size_t  f = 0U;
  int64_t flat = -1;

  if (vs_vox_at(g, q[0], q[1], q[2], &f))
  {
    flat = (int64_t)f;
    hits[f] += 1;
    counts_buf[f] += 1;
    if (q[1] > top[f])
    {
      top[f] = q[1];
    }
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
      if (pc >= hc)
      {
        free_arr[f] += 1;
      }
      pass_cnt[f] = 0;
    }
    if (hc != 0)
    {
      if (hc >= hits_min)
      {
        told[f] += 1;
      }
      counts_buf[f] = 0;
    }
  }
}

void vs_voxel_add(const double *restrict xyz, const float *restrict rgb, int32_t n_pts, const double *restrict eye,
                  int32_t nx, int32_t ny, int32_t nz, double ox, double floor_m, double oz, double voxel,
                  double ceil_m, double near_m, double far_m, double step_vox, int32_t hits_min, int32_t told_min,
                  int32_t *restrict hits, int32_t *restrict told, int32_t *restrict free_arr, double *restrict top,
                  double *restrict moments, float *restrict colour, uint8_t *restrict occ_buf,
                  int32_t *restrict pass_cnt, int32_t *restrict counts_buf, int64_t *restrict out_flat)
{
  if ((n_pts > 0) && (nx > 0) && (ny > 0) && (nz > 0) && (voxel > 0.0) && (step_vox > 0.0))
  {
    const size_t   nvox = (size_t)nx * (size_t)ny * (size_t)nz;
    const double   e[3] = {eye[0], eye[1], eye[2]};
    const double   step_m = step_vox * voxel;
    const vs_vox_t g = {ox, floor_m, oz, voxel, (double)nx, (double)ny, (double)nz, (size_t)ny, (size_t)nz};
    if ((step_m > 0.0) && (isfinite(e[0] + e[1] + e[2] + ox + floor_m + oz) != 0))
    {
      for (size_t f = 0U; f < nvox; f++)
      {
        occ_buf[f] = ((told[f] >= told_min) && (told[f] > free_arr[f])) ? 1U : 0U;
      }
      for (int32_t p = 0; p < n_pts; p++)
      {
        const double *q = &xyz[(size_t)p * 3U];
        const double  d[3] = {q[0] - e[0], q[1] - e[1], q[2] - e[2]};
        const double  away = sqrt(((d[0] * d[0]) + (d[1] * d[1])) + (d[2] * d[2]));
        if (!isfinite(away) || !((q[1] > floor_m) && (q[1] < ceil_m) && (away > near_m) && (away < far_m)))
        {
          out_flat[p] = -1;
          continue;
        }
        out_flat[p] = 0;
        vs_vox_ray(&g, e, d, away, step_m, occ_buf, top, pass_cnt);
      }
      for (int32_t p = 0; p < n_pts; p++)
      {
        if (out_flat[p] >= 0)
        {
          out_flat[p] = vs_vox_hit(&g, &xyz[(size_t)p * 3U], &rgb[(size_t)p * 3U], hits, counts_buf, top, moments,
                                   colour);
        }
      }
      vs_vox_tally(nvox, hits_min, pass_cnt, counts_buf, free_arr, told);
    }
  }
}
