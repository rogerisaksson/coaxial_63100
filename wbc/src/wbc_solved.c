/** wbc_solved.c - the robot's own least squares and eigensystems (wbc_solved.h), machine.blas_twin's step for step.

    A QR's columns pivoted by their sums of squares laid anew at each step, its reflectors as LAPACK's dgeqr2 lays
    them and each sum along one numpy's pairwise (npsum), as wbc_qr's; a least squares through a's rows (the QR of
    its transpose), its kept pivots solved by a second QR whose reflectors are taken to the right side in turn; a
    cyclic Jacobi eigensystem. Portable C11, no allocation. */
#include "wbc_solved.h"
#include "wbc_fixed.h"
#include "wbc_np.h"

#include <float.h>
#include <math.h>

/** The largest tangent argument whose square stays finite in a rotation (the square of 1.3e154 overflows): past it
    the tangent is half its reciprocal, the square's 1 lost against it. */
#define THETA_BIG 1e150
/** The most sweeps an eigensystem makes. */
#define SWEEPS 64

static int fx_min(int a, int b)
{
  return (a < b) ? a : b;
}

/** Reflector k of `af` (m, n C-ordered: its column k below row k, 1 at k) on columns j0..cols-1 of `x` (m, cols):
    each column's sum along it - its row k and numpy's pairwise sum of the rest's products (`t` m doubles) - times
    tau, taken down it. */
static void fx_reflect(const double *af, int m, int n, int k, double tau, double *x, int cols, int j0, double *t)
{
  const int len = m - k - 1;

  for (int j = j0; j < cols; j++)
  {
    for (int i = 0; i < len; i++)
    {
      t[i] = af[((k + 1 + i) * n) + k] * x[((k + 1 + i) * cols) + j];
    }
    const double c = tau * (x[(k * cols) + j] + npsum(t, len));

    x[(k * cols) + j] -= c;
    for (int i = 0; i < len; i++)
    {
      x[((k + 1 + i) * cols) + j] -= af[((k + 1 + i) * n) + k] * c;
    }
  }
}

/** The column of the largest of `norms` from k to n (np.argmax: the first of equals, a nan the first one). */
static int fx_largest(const double *norms, int k, int n)
{
  int at = k;

  for (int j = k + 1; j < n; j++)
  {
    const int held = (isnan(norms[at]) != 0) ? 1 : 0;
    const int over = ((isnan(norms[j]) != 0) ? 1 : 0) + ((norms[j] > norms[at]) ? 1 : 0);

    at = (((1 - held) * over) > 0) ? j : at;
  }
  return at;
}

/** Columns k and j of `af` (m, n) swapped, and their places in `perm`. */
static void fx_swap(double *af, int m, int n, int *perm, int k, int j)
{
  const int p = perm[k];

  perm[k] = perm[j];
  perm[j] = p;
  for (int i = 0; i < m; i++)
  {
    const double v = af[(i * n) + k];

    af[(i * n) + k] = af[(i * n) + j];
    af[(i * n) + j] = v;
  }
}

/** `af` (m, n C-ordered) factored in place, its columns pivoted (`perm`) and its reflectors below the diagonal, their
    taus `tau` (min(m, n)); `t` m and `norms` n doubles. */
static void fx_factor(double *af, int m, int n, int *perm, double *tau, double *t, double *norms)
{
  for (int j = 0; j < n; j++)
  {
    perm[j] = j;
  }
  for (int k = 0; k < fx_min(m, n); k++)
  {
    for (int j = k; j < n; j++)
    {
      for (int i = k; i < m; i++)
      {
        t[i - k] = af[(i * n) + j] * af[(i * n) + j];
      }
      norms[j] = npsum(t, m - k);
    }
    const int at = fx_largest(norms, k, n);

    if (at != k)
    {
      fx_swap(af, m, n, perm, k, at);
    }
    const int    len = m - k - 1;
    const double alpha = af[(k * n) + k];

    for (int i = 0; i < len; i++)
    {
      t[i] = af[((k + 1 + i) * n) + k] * af[((k + 1 + i) * n) + k];
    }
    const double xnorm2 = npsum(t, len);

    tau[k] = 0.0;
    if (xnorm2 != 0.0)
    {
      const double beta = -copysign(sqrt((alpha * alpha) + xnorm2), alpha);
      const double s = 1.0 / (alpha - beta);

      tau[k] = (beta - alpha) / beta;
      af[(k * n) + k] = beta;
      for (int i = 0; i < len; i++)
      {
        af[((k + 1 + i) * n) + k] *= s;
      }
      fx_reflect(af, m, n, k, tau[k], af, n, k + 1, t);
    }
  }
}

/** q (m, m) of the reflectors of `af` (m, n): the identity, each reflector taken to it from the last (dorg2r). */
static void fx_q(const double *af, int m, int n, const double *tau, double *q, double *t)
{
  for (int i = 0; i < m; i++)
  {
    for (int j = 0; j < m; j++)
    {
      q[(i * m) + j] = (i == j) ? 1.0 : 0.0;
    }
  }
  for (int k = fx_min(m, n) - 1; k >= 0; k--)
  {
    if (tau[k] != 0.0)
    {
      fx_reflect(af, m, n, k, tau[k], q, m, k, t);
    }
  }
}

int wbc_fx_qrp_work(int m, int n)
{
  return (m * n) + m + n + fx_min(m, n);
}

void wbc_fx_qrp(wbc_view_t a, int m, int n, double *q, double *r, int *perm, double *work)
{
  double *af = work;
  double *t = &af[m * n];
  double *norms = &t[m];
  double *tau = &norms[n];

  for (int i = 0; i < m; i++)
  {
    for (int j = 0; j < n; j++)
    {
      af[(i * n) + j] = a.at[(i * a.s0) + (j * a.s1)];
    }
  }
  fx_factor(af, m, n, perm, tau, t, norms);
  fx_q(af, m, n, tau, q, t);
  for (int i = 0; i < m; i++)
  {
    for (int j = 0; j < n; j++)
    {
      r[(i * n) + j] = (j >= i) ? af[(i * n) + j] : 0.0;
    }
  }
}

int wbc_fx_lstsq_work(int m, int n, int p)
{
  const int mn = fx_min(m, n);

  return wbc_fx_qrp_work(n, m) + (n * n) + (n * m) + (m * p) + (m * mn) + m + mn + mn + (2 * mn * p);
}

/** a's rows through the pivoted QR of its transpose (`wbc_fx_qrp` of a', its q (n, n) and r (n, m) into `q` and
    `r`, its pivots into `perm`): the rank past `rcond` of the largest pivot, or of `floor_` where that is larger. */
static int fx_rows(wbc_view_t a, int m, int n, double rcond, double floor_, double *q, double *r, int *perm,
                   double *work)
{
  const wbc_view_t at = {a.at, a.s1, a.s0};
  const int        steps = fx_min(m, n);
  int              rank = 0;

  wbc_fx_qrp(at, n, m, q, r, perm, work);
  const double biggest = (steps > 0) ? fabs(r[0]) : 0.0;
  const double top = (biggest > floor_) ? biggest : floor_;
  const double cut = ((rcond < 0.0) ? (DBL_EPSILON * (double)((m > n) ? m : n)) : rcond) * top;

  for (int k = 0; k < steps; k++)
  {
    rank += (fabs(r[(k * m) + k]) > cut) ? 1 : 0;
  }
  return rank;
}

/** null (n, n - rank) C-ordered: q's columns from `rank` on. */
static void fx_null(const double *q, int n, int rank, double *null)
{
  for (int i = 0; i < n; i++)
  {
    for (int j = rank; j < n; j++)
    {
      null[(i * (n - rank)) + (j - rank)] = q[(i * n) + j];
    }
  }
}

int wbc_fx_null(wbc_view_t a, int m, int n, double rcond, double floor_, double *null, double *work, int *iwork)
{
  double   *q = &work[wbc_fx_qrp_work(n, m)];
  double   *r = &q[n * n];
  const int rank = fx_rows(a, m, n, rcond, floor_, q, r, iwork, work);

  fx_null(q, n, rank, null);
  return rank;
}

/** xs (rank, p) of the upper rank by rank of `l` (its rows `ln` long) against y (rank, p): each row from the last,
    its known terms summed from zero in turn. */
static void fx_back(const double *l, int ln, int rank, const double *y, int p, double *xs)
{
  for (int i = rank - 1; i >= 0; i--)
  {
    for (int c = 0; c < p; c++)
    {
      double known = 0.0;

      for (int j = i + 1; j < rank; j++)
      {
        known = known + (l[(i * ln) + j] * xs[(j * p) + c]);
      }
      xs[(i * p) + c] = (y[(i * p) + c] - known) / l[(i * ln) + i];
    }
  }
}

int wbc_fx_lstsq(wbc_view_t a, wbc_view_t b, int m, int n, int p, double rcond, double floor_, double *x, double *null,
                 double *work, int *iwork)
{
  const int mn = fx_min(m, n);
  double   *q = &work[wbc_fx_qrp_work(n, m)];
  double   *r = &q[n * n];
  double   *rhs = &r[n * m];
  double   *l = &rhs[m * p];
  double   *t = &l[m * mn];
  double   *tau = &t[m];
  double   *norms = &tau[mn];
  double   *xs = &norms[mn];
  double   *w = &xs[mn * p];
  int      *perm = iwork;
  int      *perm2 = &iwork[m];
  const int rank = fx_rows(a, m, n, rcond, floor_, q, r, perm, work);

  fx_null(q, n, rank, null);
  for (int i = 0; i < m; i++)
  {
    for (int c = 0; c < p; c++)
    {
      rhs[(i * p) + c] = (b.at == NULL) ? ((perm[i] == c) ? 1.0 : 0.0) : b.at[(perm[i] * b.s0) + (c * b.s1)];
    }
  }
  for (int i = 0; i < (n * p); i++)
  {
    x[i] = 0.0;
  }
  if (rank > 0)
  {
    for (int i = 0; i < m; i++)
    {
      for (int j = 0; j < rank; j++)
      {
        l[(i * rank) + j] = (i >= j) ? r[(j * m) + i] : 0.0;
      }
    }
    fx_factor(l, m, rank, perm2, tau, t, norms);
  }
  for (int k = 0; k < rank; k++)
  {
    if (tau[k] != 0.0)
    {
      fx_reflect(l, m, rank, k, tau[k], rhs, p, 0, t);
    }
  }
  if (rank > 0)
  {
    fx_back(l, rank, rank, rhs, p, xs);
    for (int i = 0; i < rank; i++)
    {
      for (int c = 0; c < p; c++)
      {
        w[(perm2[i] * p) + c] = xs[(i * p) + c];
      }
    }
    wbc_fx_matmul((wbc_view_t){q, n, 1}, (wbc_view_t){w, p, 1}, x, p, 1, n, rank, p);
  }
  return rank;
}

int wbc_fx_eigh_work(int n)
{
  return (n * n) + (3 * n);
}

/** Columns p and q of `x` (n, n) turned by (c, sn), its rows too where `rows`: each element's two products, rounded,
    then their difference or sum; `sp` and `sq` n doubles. */
static void fx_turn(double *x, int n, int p, int q, double c, double sn, int rows, double *sp, double *sq)
{
  const int along = (rows != 0) ? 1 : n;
  const int across = (rows != 0) ? n : 1;

  for (int i = 0; i < n; i++)
  {
    sp[i] = x[(p * across) + (i * along)];
    sq[i] = x[(q * across) + (i * along)];
  }
  for (int i = 0; i < n; i++)
  {
    x[(p * across) + (i * along)] = (c * sp[i]) - (sn * sq[i]);
    x[(q * across) + (i * along)] = (sn * sp[i]) + (c * sq[i]);
  }
}

/** One sweep of `s` (n, n) and its vectors `v`: each pair turned whose element is not negligible, set zero; whether
    any was turned. */
static int fx_sweep(double *s, double *v, int n, double *sp, double *sq)
{
  int turned = 0;

  for (int p = 0; p < (n - 1); p++)
  {
    for (int q = p + 1; q < n; q++)
    {
      const double apq = s[(p * n) + q];

      if ((apq != 0.0) && (fabs(apq) > (DBL_EPSILON * sqrt(fabs(s[(p * n) + p] * s[(q * n) + q])))))
      {
        const double theta = (s[(q * n) + q] - s[(p * n) + p]) / (2.0 * apq);
        const double t = (fabs(theta) < THETA_BIG) ? (copysign(1.0, theta) / (fabs(theta) + sqrt((theta * theta) + 1.0)))
                                                   : (0.5 / theta);
        const double c = 1.0 / sqrt((t * t) + 1.0);
        const double sn = t * c;

        turned = 1;
        fx_turn(s, n, p, q, c, sn, 0, sp, sq);
        fx_turn(s, n, p, q, c, sn, 1, sp, sq);
        fx_turn(v, n, p, q, c, sn, 0, sp, sq);
      }
      s[(p * n) + q] = 0.0;
      s[(q * n) + p] = 0.0;
    }
  }
  return turned;
}

/** w (n) rising, each move of one taking its column of `v` (n, n) along - a stable insertion, np.argsort's 'stable'
    order; then each column's first element of the largest magnitude made positive. `col` n doubles. */
static void fx_ordered(double *w, double *v, int n, double *col)
{
  for (int k = 1; k < n; k++)
  {
    const double key = w[k];
    int          j = k - 1;

    for (int i = 0; i < n; i++)
    {
      col[i] = v[(i * n) + k];
    }
    while ((j >= 0) && (w[j] > key))
    {
      w[j + 1] = w[j];
      for (int i = 0; i < n; i++)
      {
        v[(i * n) + j + 1] = v[(i * n) + j];
      }
      j--;
    }
    w[j + 1] = key;
    for (int i = 0; i < n; i++)
    {
      v[(i * n) + j + 1] = col[i];
    }
  }
  for (int k = 0; k < n; k++)
  {
    int lead = 0;

    for (int i = 1; i < n; i++)
    {
      lead = (fabs(v[(i * n) + k]) > fabs(v[(lead * n) + k])) ? i : lead;
    }
    if (v[(lead * n) + k] < 0.0)
    {
      for (int i = 0; i < n; i++)
      {
        v[(i * n) + k] = -1.0 * v[(i * n) + k];
      }
    }
  }
}

void wbc_fx_eigh(wbc_view_t a, int n, double *w, double *v, double *work)
{
  double *s = work;
  double *sp = &s[n * n];
  double *sq = &sp[n];
  double *col = &sq[n];
  int     turned = 1;

  for (int i = 0; i < n; i++)
  {
    for (int j = 0; j < n; j++)
    {
      s[(i * n) + j] = (j <= i) ? (a.at[(i * a.s0) + (j * a.s1)] + 0.0) : (0.0 + a.at[(j * a.s0) + (i * a.s1)]);
      v[(i * n) + j] = (i == j) ? 1.0 : 0.0;
    }
  }
  for (int sweep = 0; (sweep < SWEEPS) && (turned != 0); sweep++)
  {
    turned = fx_sweep(s, v, n, sp, sq);
  }
  for (int i = 0; i < n; i++)
  {
    w[i] = s[(i * n) + i];
  }
  fx_ordered(w, v, n, col);
}
