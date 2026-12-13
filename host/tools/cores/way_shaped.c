/** way_shaped.c - Bit-exact C11 wayfinding costmap shaping kernel (thalweg, mover wakes, steps, slopes, crowding). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "way.h"
#include "wbc_libm_arc.h"

#define WY_MAX_GRID 256

/* The thalweg's pull toward the middle between walls, across x and then z, laid on `base` into `out`; `lo_idx` and
 * `hi_idx` the nearest wall below and above each cell of a line. */
static void wy_thalweg(const double *restrict base, int32_t nx, int32_t nz, double th_gain, double decay_m,
                       double cell_m, double span_m, int32_t *restrict lo_idx, int32_t *restrict hi_idx,
                       double *restrict out)
{
  for (int32_t j = 0; j < nz; j++)
  {
    int32_t cur_lo = -nx;
    for (int32_t i = 0; i < nx; i++)
    {
      if (isinf(base[((size_t)i * (size_t)nz) + (size_t)j]) != 0)
      {
        cur_lo = i;
      }
      lo_idx[i] = cur_lo;
    }
    int32_t cur_hi = 2 * nx;
    for (int32_t i = nx - 1; i >= 0; i--)
    {
      if (isinf(base[((size_t)i * (size_t)nz) + (size_t)j]) != 0)
      {
        cur_hi = i;
      }
      hi_idx[i] = cur_hi;
    }
    for (int32_t i = 0; i < nx; i++)
    {
      const size_t idx = (size_t)i * (size_t)nz + (size_t)j;
      const bool   free_c = !isinf(base[idx]);
      if ((lo_idx[i] >= 0) && (hi_idx[i] < nx) && free_c)
      {
        const int32_t cells_l = i - lo_idx[i];
        const int32_t cells_r = hi_idx[i] - i;
        const double  dl = (double)cells_l * cell_m;
        const double  dr = (double)cells_r * cell_m;
        const double  ax = (dr - dl) / ((dl + dr) + decay_m);
        const double  wx = wbc_exp(-((dl + dr) / span_m));
        out[idx] = (ax * ax) * wx;
      }
      else
      {
        out[idx] = 0.0;
      }
    }
  }
  for (int32_t i = 0; i < nx; i++)
  {
    const size_t row = (size_t)i * (size_t)nz;
    int32_t      cur_lo = -nz;
    for (int32_t j = 0; j < nz; j++)
    {
      if (isinf(base[row + (size_t)j]) != 0)
      {
        cur_lo = j;
      }
      lo_idx[j] = cur_lo;
    }
    int32_t cur_hi = 2 * nz;
    for (int32_t j = nz - 1; j >= 0; j--)
    {
      if (isinf(base[row + (size_t)j]) != 0)
      {
        cur_hi = j;
      }
      hi_idx[j] = cur_hi;
    }
    for (int32_t j = 0; j < nz; j++)
    {
      const size_t idx = row + (size_t)j;
      const bool   free_c = !isinf(base[idx]);
      double       tz_term = 0.0;
      if ((lo_idx[j] >= 0) && (hi_idx[j] < nz) && free_c)
      {
        const int32_t cells_b = j - lo_idx[j];
        const int32_t cells_f = hi_idx[j] - j;
        const double  db = (double)cells_b * cell_m;
        const double  df = (double)cells_f * cell_m;
        const double  az = (df - db) / ((db + df) + decay_m);
        const double  wz = wbc_exp(-((db + df) / span_m));
        tz_term = (az * az) * wz;
      }
      out[idx] = base[idx] + (th_gain * (out[idx] + tz_term));
    }
  }
}

int32_t wy_shaped(const double *restrict base, int32_t nx, int32_t nz, const double *restrict pts, double th_gain,
                  double decay_m, double cell_m, double span_m, int32_t n_mov, const double *restrict movers,
                  const double *restrict wake_t, double wake_cost, int32_t n_low, const double *restrict low_d,
                  const double *restrict low_h, double rough_gain, double step_pad_m, int32_t n_slp,
                  const double *restrict slp_d, const double *restrict slp_c, double slp_pad_m, int32_t n_crd,
                  const double *restrict crowd, double crowd_cost, double inv_2s2, double *restrict out)
{
  int32_t lo_idx[WY_MAX_GRID];
  int32_t hi_idx[WY_MAX_GRID];
  int32_t shaped = -1;

  if ((nx > 0) && (nz > 0) && (nx <= WY_MAX_GRID) && (nz <= WY_MAX_GRID))
  {
    const int32_t ncells = nx * nz;
    for (int32_t k = 0; k < ncells; k++)
    {
      out[k] = base[k];
    }
    if (th_gain > 0.0)
    {
      wy_thalweg(base, nx, nz, th_gain, decay_m, cell_m, span_m, lo_idx, hi_idx, out);
    }
    if ((n_mov > 0) || (n_low > 0) || (n_slp > 0) || (n_crd > 0))
    {
      for (int32_t k = 0; k < ncells; k++)
      {
        if (isinf(base[k]) != 0)
        {
          out[k] = out[k] + 0.0;
          continue;
        }
        const double gx = pts[((size_t)k * 2U) + 0U];
        const double gz = pts[((size_t)k * 2U) + 1U];
        double       ex = 0.0;
        for (int32_t m = 0; m < n_mov; m++)
        {
          const size_t mo = (size_t)m * 5U;
          const double cx = movers[mo + 0U];
          const double cz = movers[mo + 1U];
          const double vx = movers[mo + 2U];
          const double vz = movers[mo + 3U];
          const double inv_2r2 = movers[mo + 4U];
          for (int32_t ti = 0; ti < 3; ti++)
          {
            const double tau = wake_t[ti];
            const double dx = gx - (cx + (vx * tau));
            const double dz = gz - (cz + (vz * tau));
            ex += wake_cost * wbc_exp((-((dx * dx) + (dz * dz))) * inv_2r2);
          }
        }
        if ((n_low > 0) && (rough_gain > 0.0))
        {
          double       best_l = 0.0;
          const size_t lo = (size_t)k * (size_t)n_low;
          for (int32_t m = 0; m < n_low; m++)
          {
            const double dlw = low_d[lo + (size_t)m];
            if (dlw <= step_pad_m)
            {
              const double v = (rough_gain * low_h[m]) * wbc_exp(-dlw / decay_m);
              if (v > best_l)
              {
                best_l = v;
              }
            }
          }
          ex += best_l;
        }
        if (n_slp > 0)
        {
          double       best_s = 0.0;
          const size_t so = (size_t)k * (size_t)n_slp;
          for (int32_t m = 0; m < n_slp; m++)
          {
            if ((slp_d[so + (size_t)m] <= slp_pad_m) && (slp_c[m] > best_s))
            {
              best_s = slp_c[m];
            }
          }
          ex += best_s;
        }
        for (int32_t m = 0; m < n_crd; m++)
        {
          const size_t co = (size_t)m * 3U;
          const double dx = gx - crowd[co + 0U];
          const double dz = gz - crowd[co + 1U];
          ex += (crowd_cost * crowd[co + 2U]) * wbc_exp((-((dx * dx) + (dz * dz))) * inv_2s2);
        }
        out[k] = out[k] + ex;
      }
    }
    shaped = 0;
  }
  return shaped;
}
