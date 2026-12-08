/** wbc_gmo_factor.c - the observer's split's factor kept as pushes join and leave. */
#include "wbc_gmo_factor.h"
#include "wbc_libm_arc.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* eps top lies on K's diagonal, so no Schur complement of it is smaller than `least`. 53 factorizations of 26 a
 * step from scratch were half the robot's observer's time. */
int wbc_gmo_joined(wbc_gmo_t *restrict o, int *restrict at, int n, int b, double least)
{
  double *restrict       kn = o->k[n];
  const double *restrict hb = o->h[b];
  double                 d = hb[b];

  /* each of the row's entries less its terms along its row of lower-triangular K */
  for (int y = 0; y < n; y++)
  {
    const double *restrict ky = o->k[y];
    double                 s = hb[at[y]];
    double                 a0 = 0.0, a1 = 0.0, a2 = 0.0, a3 = 0.0;
    int                    x = 0;

    for (; x + 4 <= y; x += 4)
    {
      a0 += kn[x] * ky[x];
      a1 += kn[x + 1] * ky[x + 1];
      a2 += kn[x + 2] * ky[x + 2];
      a3 += kn[x + 3] * ky[x + 3];
    }
    s -= (a0 + a1) + (a2 + a3);
    for (; x < y; x++)
    {
      s -= kn[x] * ky[x];
    }
    const double ky_n = s / ky[y];

    kn[y] = ky_n;
    d -= ky_n * ky_n;
  }
  at[n] = b;
  kn[n] = sqrt(fmax(d, least));
  return n + 1;
}

/* L L' is K less the push's row and column. */
int wbc_gmo_left(wbc_gmo_t *restrict o, int *restrict at, int n, int p)
{
  for (int r = p; r < n - 1; r++)
  {
    at[r] = at[r + 1];
    memcpy(o->k[r], o->k[r + 1], (size_t)(r + 2) * sizeof(double));
  }
  for (int j = p; j < n - 1; j++)
  {
    const double a = o->k[j][j], b = o->k[j][j + 1], r = wbc_hypot(a, b), c = a / r, s = b / r;

    for (int i = j; i < n - 1; i++)
    {
      const double t1 = o->k[i][j], t2 = o->k[i][j + 1];

      o->k[i][j] = c * t1 + s * t2;
      o->k[i][j + 1] = c * t2 - s * t1;
    }
  }
  return n - 1;
}

void wbc_gmo_solve(int n, const wbc_gmo_t *restrict o, const double *restrict b, int from,
                   double *restrict y, double *restrict x)
{
  for (int i = from; i < n; i++)
  {
    const double *restrict row = o->k[i];
    double                 s = b[i];
    double                 a0 = 0.0, a1 = 0.0, a2 = 0.0, a3 = 0.0;
    int                    k = 0;

    for (; k + 4 <= i; k += 4)
    {
      a0 += row[k] * y[k];
      a1 += row[k + 1] * y[k + 1];
      a2 += row[k + 2] * y[k + 2];
      a3 += row[k + 3] * y[k + 3];
    }
    s -= (a0 + a1) + (a2 + a3);
    for (; k < i; k++)
    {
      s -= row[k] * y[k];
    }
    y[i] = s / row[i];
  }
  if (n > 0)
  {
    memcpy(x, y, (size_t)n * sizeof(double));
  }
  for (int j = n - 1; j >= 0; j--)
  {
    const double *restrict row = o->k[j];
    const double           xj = x[j] / row[j];

    x[j] = xj;
    for (int i = 0; i < j; i++)
    {
      x[i] -= row[i] * xj;
    }
  }
}

void wbc_gmo_added(wbc_gmo_t *restrict o, int x, int m, int weighed, const double *restrict c0,
                   const double *restrict c1)
{
  int nz[WBC_N], nnz = 0;

  if (c1 != NULL)
  {
    o->h[x][x] = 0.0;
    for (int k = 0; k < weighed; k++)
    {
      o->h[x][x] += c0[k] * o->ag[k][x];
    }
    for (int k = 0; k < weighed; k++)
    {
      nz[nnz] = k;
      nnz += (c0[k] != 0.0) || (c1[k] != 0.0);
    }
    for (int y0 = x + 1; y0 < m; y0 += WBC_GMO_LANES)
    {
      const int lanes = (m - y0 < WBC_GMO_LANES) ? (m - y0) : WBC_GMO_LANES;
      double    s0[WBC_GMO_LANES], s1[WBC_GMO_LANES];

      for (int j = 0; j < WBC_GMO_LANES; j++)
      {
        s0[j] = 0.0;
        s1[j] = 0.0;
      }
      for (int t = 0; t < nnz; t++)
      {
        const int              k = nz[t];
        const double           v0 = c0[k], v1 = c1[k];
        const double *restrict agk = &o->ag[k][y0];

        for (int j = 0; j < WBC_GMO_LANES; j++)
        {
          s0[j] += v0 * agk[j];
          s1[j] += v1 * agk[j];
        }
      }
      for (int j = 0; j < lanes; j++)
      {
        o->h[x][y0 + j] = s0[j];
        o->h[x + 1][y0 + j] = s1[j];
      }
    }
    return;
  }
  for (int k = 0; k < weighed; k++)
  {
    nz[nnz] = k;
    nnz += (c0[k] != 0.0);
  }
  for (int y0 = x; y0 < m; y0 += WBC_GMO_LANES)
  {
    const int lanes = (m - y0 < WBC_GMO_LANES) ? (m - y0) : WBC_GMO_LANES;
    double    sum[WBC_GMO_LANES];

    for (int j = 0; j < WBC_GMO_LANES; j++)
    {
      sum[j] = 0.0;
    }
    for (int t = 0; t < nnz; t++)
    {
      const int              k = nz[t];
      const double           v0 = c0[k];
      const double *restrict agk = &o->ag[k][y0];

      for (int j = 0; j < WBC_GMO_LANES; j++)
      {
        sum[j] += v0 * agk[j];
      }
    }
    for (int j = 0; j < lanes; j++)
    {
      o->h[x][y0 + j] = sum[j];
    }
  }
}

double wbc_gmo_gram(wbc_gmo_t *restrict o, int m, int weighed, const double *restrict wrow)
{
  double scale0[WBC_N], scale1[WBC_N], top = 0.0;

  for (int x = 0; x < m; x += 2)
  {
    for (int k = 0; k < weighed; k++)
    {
      scale0[k] = wrow[k] * o->ag[k][x];
    }
    if (x + 1 < m)
    {
      for (int k = 0; k < weighed; k++)
      {
        scale1[k] = wrow[k] * o->ag[k][x + 1];
      }
      wbc_gmo_added(o, x, m, weighed, scale0, scale1);
    }
    else
    {
      wbc_gmo_added(o, x, m, weighed, scale0, NULL);
    }
  }
  for (int x = 0; x < m; x++)
  {
    for (int y = 0; y < x; y++)
    {
      o->h[x][y] = o->h[y][x];
    }
    top = fmax(top, o->h[x][x]);
  }
  for (int x = 0; x < m; x++)
  {
    o->h[x][x] += o->eps * top;
  }
  return top;
}

void wbc_gmo_lessened(wbc_gmo_t *restrict o, int m, int pushing, const int *restrict on,
                      const double *restrict g, const double *restrict f)
{
  double *restrict w = o->w;
  int              k = 0;

  if (m > 0)
  {
    memcpy(w, g, (size_t)m * sizeof(double));
  }
  for (; k + 2 <= pushing; k += 2)
  {
    const int              r0 = on[k], r1 = on[k + 1];
    const double *restrict h0 = o->h[r0], *restrict h1 = o->h[r1];
    const double           f0 = f[r0], f1 = f[r1];

    for (int x = 0; x < m; x++)
    {
      w[x] = (w[x] - h0[x] * f0) - h1[x] * f1;
    }
  }
  if (k < pushing)
  {
    const int              r0 = on[k];
    const double *restrict h0 = o->h[r0];
    const double           f0 = f[r0];

    for (int x = 0; x < m; x++)
    {
      w[x] -= h0[x] * f0;
    }
  }
}
