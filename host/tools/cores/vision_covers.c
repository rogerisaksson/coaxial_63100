/** vision_covers.c - C11 covers of the map's voxels by their points (machine.eyes.covers' twin, bit for bit): each one's
    ends along x, y and z and their uncertainty; the voxels one where their covers meet within it; a layer's tops grown
    a cell round where their points reach a cell's edge. */
#include "vision.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

/* A map's voxels as their covers read them: its moments (7 a voxel: count, x, x^2, z, z^2, y, y^2) and its points'
 * depth noise (2 a voxel: x and z, summed), its first voxel's corner, a voxel's edge, its counts along y and z. */
typedef struct
{
  const double *moments;
  const double *noise;
  double        origin[3];
  double        voxel;
  size_t        ny;
  size_t        nz;
} vs_cov_t;

/* Voxel (i, j, k)'s cover by its points into `lo`, `hi` and `tol` (3 each, x y z): along each axis its points' mean -+
 * root 3 their spread less their depth noise's, held to its cell, and each end's uncertainty - their noise's and their
 * mean's standard error; a voxel of no points its cell, sure (covers.covers). */
static void vs_cov_of(const vs_cov_t *c, const size_t at[3], double lo[3], double hi[3], double tol[3])
{
  const size_t  f = (((at[0] * c->ny) + at[1]) * c->nz) + at[2];
  const double *m = &c->moments[f * 7U];
  const double *nv = &c->noise[f * 2U];
  const double  n = m[0];
  const double  cnt = (n >= 1.0) ? n : 1.0;
  const bool    none = n <= 0.0;
  const double  first[3] = {m[1], m[5], m[3]};
  const double  second[3] = {m[2], m[6], m[4]};
  const double  noisy[3] = {nv[0], 0.0, nv[1]};

  for (size_t a = 0U; a < 3U; a++)
  {
    const size_t next = at[a] + 1U;
    const double cell = c->origin[a] + ((double)at[a] * c->voxel);
    const double edge = c->origin[a] + ((double)next * c->voxel); /* the next cell's low edge, laid alike */
    const double mean = first[a] / cnt;
    const double spread = (second[a] / cnt) - (mean * mean);
    const double var = (spread >= 0.0) ? spread : 0.0;
    const double told = noisy[a] / cnt;
    const double less = var - told;
    const double half = sqrt(3.0) * sqrt((less >= 0.0) ? less : 0.0);
    const double l0 = ((mean - half) >= cell) ? (mean - half) : cell;
    const double h0 = ((mean + half) >= cell) ? (mean + half) : cell;
    lo[a] = none ? cell : ((l0 <= edge) ? l0 : edge);
    hi[a] = none ? edge : ((h0 <= edge) ? h0 : edge);
    tol[a] = none ? 0.0 : sqrt(told + (var / cnt));
  }
}

/* Whether the covers of the voxels at `a` and `b` among the ends `lo`, `hi` and uncertainties `tol` (3 a voxel), `b`
 * at offset `off` from `a`, meet along each axis within `meets` of their ends' uncertainty: across their shared face
 * where the offset steps, overlapping where they lie side by side (covers.met's `meets`). */
static bool vs_cov_meet(const double *lo, const double *hi, const double *tol, size_t a, size_t b, const int32_t *off,
                        double meets)
{
  uint32_t ok = 1U;

  for (size_t x = 0U; x < 3U; x++)
  {
    const double ab = lo[(b * 3U) + x] - hi[(a * 3U) + x];
    const double ba = lo[(a * 3U) + x] - hi[(b * 3U) + x];
    const double gap = (off[x] > 0) ? ab : ((off[x] < 0) ? ba : ((ab >= ba) ? ab : ba));
    const double ta = tol[(a * 3U) + x];
    const double tb = tol[(b * 3U) + x];
    ok &= (gap <= (meets * sqrt((ta * ta) + (tb * tb)))) ? 1U : 0U;
  }
  return ok != 0U;
}

/* `parent`'s root of `p`, the way to it halved. */
static int32_t vs_cov_root(int32_t *parent, int32_t p)
{
  int32_t r = p;

  while (parent[r] != r)
  {
    parent[r] = parent[parent[r]];
    r = parent[r];
  }
  return r;
}

/* `p` and `q` one: the greater root under the lesser, every root its group's least. */
static void vs_cov_union(int32_t *parent, int32_t p, int32_t q)
{
  const int32_t a = vs_cov_root(parent, p);
  const int32_t b = vs_cov_root(parent, q);

  if (a < b)
  {
    parent[b] = a;
  }
  else
  {
    parent[a] = b;
  }
}

/* The set voxels of `on` (nvox) in flat order into `at`, each one's place among them into `pos_of` (-1 the rest);
 * how many. */
static int32_t vs_cov_placed(const uint8_t *on, size_t nvox, int32_t *pos_of, int32_t *at)
{
  int32_t m = 0;

  for (size_t f = 0U; f < nvox; f++)
  {
    const int32_t set = (on[f] != 0U) ? 1 : 0;
    at[m] = (int32_t)f;
    pos_of[f] = (set != 0) ? m : -1;
    m += set;
  }
  return m;
}

/* Voxel `f`'s (i, j, k) in a grid of `ny` by `nz` along y and z. */
static void vs_cov_ijk(size_t f, size_t ny, size_t nz, size_t ijk[3])
{
  ijk[0] = f / (ny * nz);
  ijk[1] = (f / nz) % ny;
  ijk[2] = f % nz;
}

/* Each of the `k` set voxels `at` joined to each set neighbour by `offs` (n_off, 3 each) whose cover meets its within
 * `meets` of their uncertainty (vs_cov_meet, the covers' ends `lo`, `hi` and `tol` 3 a voxel), in `parent`: a
 * neighbour off the grid or not set its own voxel, which joins nothing. */
static void vs_cov_joined(const vs_cov_t *c, const int32_t dims[3], const int32_t *at, int32_t k, const int32_t *offs,
                          int32_t n_off, const int32_t *pos_of, const double *lo, const double *hi, const double *tol,
                          double meets, int32_t *parent)
{
  for (int32_t p = 0; p < k; p++)
  {
    size_t ijk[3];
    vs_cov_ijk((size_t)at[p], c->ny, c->nz, ijk);
    for (int32_t o = 0; o < n_off; o++)
    {
      const int32_t *off = &offs[(size_t)o * 3U];
      const int32_t  ii = (int32_t)ijk[0] + off[0];
      const int32_t  jj = (int32_t)ijk[1] + off[1];
      const int32_t  kk = (int32_t)ijk[2] + off[2];
      const bool     inside = (ii >= 0) && (ii < dims[0]) && (jj >= 0) && (jj < dims[1]) && (kk >= 0) && (kk < dims[2]);
      const int32_t  q = inside ? pos_of[((((size_t)ii * c->ny) + (size_t)jj) * c->nz) + (size_t)kk] : -1;
      const int32_t  other = (q >= 0) ? q : p;
      if (vs_cov_meet(lo, hi, tol, (size_t)p, (size_t)other, off, meets))
      {
        vs_cov_union(parent, p, other);
      }
    }
  }
}

/* The `k` voxels `at` (their roots in `parent`) laid out by their groups, each group's least first and its own in flat
 * order: each one's (i, j, k) into `coords_out` (3 rows of `k`), where each group begins into `starts_out` (and its
 * end, `k`, after the last); how many groups. `counts` k of scratch. */
static int32_t vs_cov_grouped(const vs_cov_t *c, const int32_t *at, int32_t k, int32_t *parent, int32_t *counts,
                              int64_t *coords_out, int32_t *starts_out)
{
  int32_t groups = 0;
  int32_t acc = 0;

  for (int32_t p = 0; p < k; p++)
  {
    counts[p] = 0;
  }
  for (int32_t p = 0; p < k; p++)
  {
    parent[p] = vs_cov_root(parent, p);
    counts[parent[p]] += 1;
  }
  for (int32_t r = 0; r < k; r++)
  {
    const int32_t n = counts[r];
    counts[r] = acc;
    starts_out[groups] = acc;
    groups += (n > 0) ? 1 : 0;
    acc += n;
  }
  starts_out[groups] = acc;
  for (int32_t p = 0; p < k; p++)
  {
    const int32_t s = counts[parent[p]];
    size_t        ijk[3];
    counts[parent[p]] = s + 1;
    vs_cov_ijk((size_t)at[p], c->ny, c->nz, ijk);
    coords_out[s] = (int64_t)ijk[0];
    coords_out[(size_t)k + (size_t)s] = (int64_t)ijk[1];
    coords_out[(2U * (size_t)k) + (size_t)s] = (int64_t)ijk[2];
  }
  return groups;
}

int32_t vs_voxel_met(const uint8_t *restrict on, int32_t nx, int32_t ny, int32_t nz, const int32_t *restrict offs,
                     int32_t n_off, const double *restrict moments, const double *restrict noise, double ox, double oy,
                     double oz, double voxel, double meets, int32_t *restrict pos_of, int32_t *restrict at,
                     int32_t *restrict parent, int32_t *restrict counts, double *restrict lo, double *restrict hi,
                     double *restrict tol, int64_t *restrict coords_out, int32_t *restrict starts_out)
{
  int32_t groups = 0;

  if ((nx > 0) && (ny > 0) && (nz > 0) && (n_off >= 0) && (voxel > 0.0))
  {
    const vs_cov_t c = {moments, noise, {ox, oy, oz}, voxel, (size_t)ny, (size_t)nz};
    const int32_t  dims[3] = {nx, ny, nz};
    const int32_t  k = vs_cov_placed(on, (size_t)nx * (size_t)ny * (size_t)nz, pos_of, at);

    for (int32_t p = 0; p < k; p++)
    {
      size_t ijk[3];
      vs_cov_ijk((size_t)at[p], c.ny, c.nz, ijk);
      vs_cov_of(&c, ijk, &lo[(size_t)p * 3U], &hi[(size_t)p * 3U], &tol[(size_t)p * 3U]);
      parent[p] = p;
    }
    vs_cov_joined(&c, dims, at, k, offs, n_off, pos_of, lo, hi, tol, meets, parent);
    groups = vs_cov_grouped(&c, at, k, parent, counts, coords_out, starts_out);
  }
  return groups;
}

void vs_voxel_reach(const uint8_t *restrict cells, int32_t j, int32_t nx, int32_t ny, int32_t nz,
                    const double *restrict moments, const double *restrict noise, double ox, double oy, double oz,
                    double voxel, double meets, uint8_t *restrict out)
{
  const vs_cov_t c = {moments, noise, {ox, oy, oz}, voxel, (size_t)ny, (size_t)nz};
  const bool     sized = (nx > 0) && (ny > 0) && (nz > 0) && (j >= 0) && (j < ny) && (voxel > 0.0);
  const int32_t  rows = sized ? nx : 0;
  const size_t   n_cells = (size_t)rows * (size_t)(sized ? nz : 0);

  for (size_t f = 0U; f < n_cells; f++)
  {
    out[f] = cells[f];
  }
  for (int32_t i = 0; i < rows; i++)
  {
    for (int32_t k = 0; k < nz; k++)
    {
      const size_t f = ((size_t)i * (size_t)nz) + (size_t)k;
      if (cells[f] != 0U)
      {
        const size_t at[3] = {(size_t)i, (size_t)j, (size_t)k};
        double       lo[3];
        double       hi[3];
        double       tol[3];
        vs_cov_of(&c, at, lo, hi, tol);
        const double x0 = ox + ((double)i * voxel);
        const double z0 = oz + ((double)k * voxel);
        const int32_t i1 = i + 1;
        const int32_t k1 = k + 1;
        const double  x1 = ox + ((double)i1 * voxel);
        const double  z1 = oz + ((double)k1 * voxel);
        out[((i > 0) && ((lo[0] - (meets * tol[0])) <= x0)) ? (f - (size_t)nz) : f] = 1U;
        out[((i < (nx - 1)) && ((hi[0] + (meets * tol[0])) >= x1)) ? (f + (size_t)nz) : f] = 1U;
        out[((k > 0) && ((lo[2] - (meets * tol[2])) <= z0)) ? (f - 1U) : f] = 1U;
        out[((k < (nz - 1)) && ((hi[2] + (meets * tol[2])) >= z1)) ? (f + 1U) : f] = 1U;
      }
    }
  }
}
