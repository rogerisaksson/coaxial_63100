/** wbc_solve.c - the loop's numerics: Cholesky, a 6 by 6 inverse, a level's dual active set in
    the null space of the levels above (Goldfarb and Idnani), the drives' loads through their
    rods. */
#include "wbc_solve.h"
#include "wbc_libm_arc.h"

#include <math.h>
#include <string.h>

int wbc_cholesky(int n, int ld, double *a)
{
  int ok = 1;

  for (int j = 0; j < n; j++)
  {
    double d = a[(j * ld) + j];

    for (int k = 0; k < j; k++)
    {
      d -= a[(j * ld) + k] * a[(j * ld) + k];
    }
    if (d <= 0.0)
    {
      ok = 0;
      break;
    }
    d = sqrt(d);
    a[(j * ld) + j] = d;
    for (int i = j + 1; i < n; i++)
    {
      double s = a[(i * ld) + j];

      for (int k = 0; k < j; k++)
      {
        s -= a[(i * ld) + k] * a[(j * ld) + k];
      }
      a[(i * ld) + j] = s / d;
    }
  }
  return ok;
}

/** x = (L^T)^-1 x in place: each x[i] less l[k][i] x[k] in k's order from i + 1, over l[i][i]. */
static void backed(int n, int ld, const double *restrict l, double *restrict x)
{
  for (int i = n - 1; i >= 0; i--)
  {
    double s = x[i];

    for (int k = i + 1; k < n; k++)
    {
      s -= l[(k * ld) + i] * x[k];
    }
    x[i] = s / l[(i * ld) + i];
  }
}

void wbc_chol_solve(int n, int ld, const double *restrict l, const double *restrict b, double *restrict x)
{
  /* forward: each b[i] less l[i][k] x[k] along row i in k's order from 0, held in a register */
  for (int i = 0; i < n; i++)
  {
    const double *row = &l[i * ld];
    double        s = b[i];

    for (int k = 0; k < i; k++)
    {
      s -= row[k] * x[k];
    }
    x[i] = s / row[i];
  }
  backed(n, ld, l, x);
}

void wbc_chol_solve_from(int n, int ld, const double *restrict l, const double *restrict b, int from,
                         double *restrict y, double *restrict x)
{
  /* the rows from `from` anew, each less l[i][k] y[k] along row i in k's order from 0, as wbc_chol_solve's */
  for (int i = from; i < n; i++)
  {
    const double *row = &l[i * ld];
    double        s = b[i];

    for (int k = 0; k < i; k++)
    {
      s -= row[k] * y[k];
    }
    y[i] = s / row[i];
  }
  (void)memcpy(x, y, (size_t)n * sizeof(double));
  backed(n, ld, l, x);
}

int wbc_invert6(double a[6][6], double inv[6][6])
{
  int ok = 1;

  (void)memset(inv, 0, 36U * sizeof(double));
  for (int i = 0; i < 6; i++)
  {
    inv[i][i] = 1.0;
  }
  for (int c = 0; c < 6; c++)
  {
    int    best = c;
    double d;

    for (int r = c + 1; r < 6; r++)
    {
      best = (fabs(a[r][c]) > fabs(a[best][c])) ? r : best;
    }
    if (fabs(a[best][c]) < 1e-300)
    {
      ok = 0;
      break;
    }
    for (int k = 0; k < 6; k++)
    {
      const double x = a[c][k];
      const double y = inv[c][k];

      a[c][k] = a[best][k];
      a[best][k] = x;
      inv[c][k] = inv[best][k];
      inv[best][k] = y;
    }
    d = 1.0 / a[c][c];
    for (int k = 0; k < 6; k++)
    {
      a[c][k] *= d;
      inv[c][k] *= d;
    }
    for (int r = 0; r < 6; r++)
    {
      const double f = (r == c) ? 0.0 : a[r][c];

      for (int k = 0; k < 6; k++)
      {
        a[r][k] -= f * a[c][k];
        inv[r][k] -= f * inv[c][k];
      }
    }
  }
  return ok;
}

void wbc_quat_of(const double r[9], double q[4])
{
  const double tr = r[0] + r[4] + r[8];

  if (tr > 0.0)
  {
    const double s = sqrt(tr + 1.0) * 2.0;

    q[0] = 0.25 * s;
    q[1] = (r[7] - r[5]) / s;
    q[2] = (r[2] - r[6]) / s;
    q[3] = (r[3] - r[1]) / s;
  }
  else if ((r[0] > r[4]) && (r[0] > r[8]))
  {
    const double s = sqrt(1.0 + r[0] - r[4] - r[8]) * 2.0;

    q[0] = (r[7] - r[5]) / s;
    q[1] = 0.25 * s;
    q[2] = (r[1] + r[3]) / s;
    q[3] = (r[2] + r[6]) / s;
  }
  else if (r[4] > r[8])
  {
    const double s = sqrt(1.0 + r[4] - r[0] - r[8]) * 2.0;

    q[0] = (r[2] - r[6]) / s;
    q[1] = (r[1] + r[3]) / s;
    q[2] = 0.25 * s;
    q[3] = (r[5] + r[7]) / s;
  }
  else
  {
    const double s = sqrt(1.0 + r[8] - r[0] - r[4]) * 2.0;

    q[0] = (r[3] - r[1]) / s;
    q[1] = (r[2] + r[6]) / s;
    q[2] = (r[5] + r[7]) / s;
    q[3] = 0.25 * s;
  }
}

void wbc_turn_error(const double want[4], const double have[4], double out[3])
{
  const double w0 = have[0];
  const double x0 = have[1];
  const double y0 = have[2];
  const double z0 = have[3];
  const double w1 = want[0];
  const double x1 = want[1];
  const double y1 = want[2];
  const double z1 = want[3];
  double       w = (w1 * w0) + (x1 * x0) + (y1 * y0) + (z1 * z0);
  double       v[3] = {(-w1 * x0) + (x1 * w0) - (y1 * z0) + (z1 * y0),
                       (-w1 * y0) + (y1 * w0) - (z1 * x0) + (x1 * z0),
                       (-w1 * z0) + (z1 * w0) - (x1 * y0) + (y1 * x0)};

  if (w < 0.0)
  {
    w = -w;
    v[0] = -v[0];
    v[1] = -v[1];
    v[2] = -v[2];
  }
  const double s = sqrt((v[0] * v[0]) + (v[1] * v[1]) + (v[2] * v[2]));

  for (int k = 0; k < 3; k++)
  {
    out[k] = (s > 1e-12) ? v[k] * (2.0 * wbc_arctan2(s, w) / s) : (2.0 * v[k]);
  }
}

void wbc_loads(const double tau[WBC_X], double load[WBC_DRIVEN])
{
  int map[WBC_LINKS];

  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    load[j] = tau[j];
  }
  for (int i = 0; i < WBC_LINKS; i++)
  {
    map[i] = -1;
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    map[wbc_driven[j]] = j;
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int pair = wbc_pair[wbc_driven[j]];

    if (pair > 0)
    {
      const int other = map[pair - 1];

      if (other >= 0)
      {
        const double kj = wbc_kt[wbc_driven[j]];
        const double ko = wbc_kt[wbc_driven[other]];
        const double a = tau[j] / kj;
        const double c = tau[other] / ko;

        load[j] = (a + c) * kj;
        load[other] = (a - c) * ko;
      }
    }
  }
}

void wbc_unload(const double load[WBC_DRIVEN], double tau[WBC_X])
{
  int map[WBC_LINKS];

  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    tau[j] = load[j];
  }
  for (int i = 0; i < WBC_LINKS; i++)
  {
    map[i] = -1;
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    map[wbc_driven[j]] = j;
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int pair = wbc_pair[wbc_driven[j]];

    if (pair > 0)
    {
      const int other = map[pair - 1];

      if (other >= 0)
      {
        const double kj = wbc_kt[wbc_driven[j]];
        const double ko = wbc_kt[wbc_driven[other]];
        const double a = 0.5 * ((load[j] / kj) + (load[other] / ko));
        const double c = 0.5 * ((load[j] / kj) - (load[other] / ko));

        tau[j] = a * kj;
        tau[other] = c * ko;
      }
    }
  }
}
